# 机械臂重力补偿数据采集 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 把 J2/J3 两个关节的「指令 — 实际 — 力矩」数据以 13 列 CSV 的形式，经 USB CDC 虚拟串口非阻塞地送到电脑，为后续 MATLAB 重力补偿拟合提供数据。

**Architecture:** 新增一个与电机型号无关的模块 `modules/data_logger/`，内含 8 槽环形缓冲 + CSV 格式化；一个最低优先级（`osPriorityLow`）的 FreeRTOS 任务每 10 ms 采样一次，把 `gimbal.c` 里的电机反馈组包入队，并在 USB 空闲时提交一行。槽位所有权通过 USB 发送完成回调（`CDCInitRxbufferNcallback` 注册）交还，因此 `CDC_Transmit_FS` 引用的缓冲区在传输期间绝不会被改写。

**Tech Stack:** STM32F407 / HAL、FreeRTOS（CMSIS-RTOS v1）、STM32 USB Device CDC（FS）、arm-none-eabi-gcc 16.1.0、Python 3.13 + pyserial。

**Spec:** [docs/superpowers/specs/2026-10-09-arm-gravity-data-logger-design.md](../specs/2026-10-09-arm-gravity-data-logger-design.md)

## Global Constraints

- **CSV 必须恰好 13 列**，顺序为 `timestamp_us,pose_id,q2_actual,q3_actual,dq2_actual,dq3_actual,tau2_fb,tau3_fb,q2_des,q3_des,dq2_des,dq3_des,stable`，行尾 `\r\n`。
- 环形缓冲：`LOGGER_RING_SLOTS = 8`，`LOGGER_LINE_SIZE = 160`，可用 7 槽。
- 采样周期 **10 ms（100 Hz）**；任务优先级 **`osPriorityLow`**；任务栈 **512 字（= 2048 字节）**。
  **`osThreadDef` 的最后一个参数单位是「字」，不是字节** —— 它被原样传给 `xTaskCreate` 的
  `usStackDepth`（`task.h:275` 明确写 "number of variables - not the number of bytes"），
  `cmsis_os.c` 中间**没有**除以 `sizeof(StackType_t)`。所以写 `1024` 实际分配的是 **4096 字节**。
  详见 Task 4 Step 4/7。
- 因此同时把 `configTOTAL_HEAP_SIZE` 由 **15360** 提到 **20480**（生效文件是 **`Inc/FreeRTOSConfig.h:67`**，
  **不是** `Core/Inc/` 下的同名副本 —— `Makefile` 只 `-IInc`，详见 Task 4 Step 4）。
  15360 的堆装不下新任务：现有 6 个动态任务的栈就要 11776 字节，加上 TCB 与 heap_4 块头后余量很小。
- **绝不阻塞电机控制循环。** 采集模块内**不得出现 `__disable_irq()`**（会扰动 1 kHz 控制时序）。缓冲区满或 USB 忙时只允许丢弃 + 计数。
- `stable` 恒为 `0`；`pose_id` 提供 setter 但第一阶段无调用方，恒为 `0`。
- 只修改 `Src/`、`Inc/`、`bsp/`、`modules/`、`application/`、`Makefile`、`tools/`。
  **不要修改** `Src/usbd_cdc_if.c`、`Src/usbd_conf.c`、`Src/usb_device.c`（Cube 生成，会被覆盖）。
  **不要修改** `Core/Inc/`、`Core/Src/` 与 `USB_DEVICE/App/` 下的镜像副本（它们**不参与编译**：
  `Makefile` 只 `-IInc`、`C_SOURCES` 里没有 `Core/`。改了不报错、也不生效 —— 本计划的作者
  就先在这上面栽过一次，见 Task 4 Step 4）。
- 构建命令必须带 PATH 前缀，否则 `cc1.exe` **静默**失败（表现为「无任何编译器输出的 Error 1」，看起来像工具链坏了）：
  ```bash
  export PATH="/d/msys2/ucrt64/bin:$PATH" && make -j8
  ```
- 构建必须 `-Werror` 零警告通过（`CFLAGS` 里已含 `-Werror`）。
- **本工程不是 git 仓库**（`git rev-parse` 报 `not a git repository`），因此本计划用 **Checkpoint** 步骤代替 commit：完整 `make` 通过 + 记录 flash/RAM 数字。若你想有版本控制，先 `git init` 再开始。
- Python 一律用 **`py -3`**，不要用裸 `python`（它是 Windows Store 的残缺 stub，执行无输出）。

### 验证手段的限制（重要，不要自创测试框架）

本机**没有主机端 C 编译器**（`/d/msys2/ucrt64/bin` 下只有 `arm-none-eabi-*`，无 `gcc.exe`；mingw64 与 MSVC 也未安装），因此**无法运行 C 代码的单元测试**。C 侧的验证手段只有四种，本计划只使用这四种：

1. `arm-none-eabi-gcc -fsyntax-only` —— 单文件类型检查（快，不链接）
2. 完整 `make -j8` —— `-Werror` 必须零警告
3. `arm-none-eabi-nm build/<文件>.o` —— 证明某函数**被编译出来了**
4. `grep build/ENGINEER.map` —— 证明某符号**被链进了固件**
5. 台架实测（Task 6）

**规则（已实测，不要自创断言）：**

- **不要用 `arm-none-eabi-nm build/ENGINEER.elf | grep <函数名>` 来断言"这个函数被链接了"。** 本工程开了 `-flto`，**只有一个调用点的函数会被内联掉**，ELF 符号表里就没有它 —— 断言"必须出现"会**假失败**。实测反例：`RSMotorSMCInit` 明明被 `gimbal.c:65` 调用，`arm-none-eabi-nm build/ENGINEER.elf | grep -c RSMotorSMCInit` → **`0`**。
- **能在 ELF / `.map` 里安全断言的，只有「地址被取走的函数」** —— 即线程入口。它们的地址要写进 `osThreadDef`，编译器必须保留实体。实测：`GimbalTask`、`StartMOTORTASK`、`StartROBOTTASK` 在 ELF 里都是 `T`。所以 `StartDATALOGTASK` 是可断言的，`DataLogger_Push` 不是。
- **`.o` 的符号表则不受内联影响**：全局符号仍然在（`-flto` 下 `.o` 存的是 GIMPLE，但符号表完整）。实测：`arm-none-eabi-nm build/rsmotor.o` → 41 个符号含 `T RSMotorSMCInit`。**要证明某函数写出来了，就查它所在的 `.o`。**
- **不要靠 `grep` ELF 里的字符串常量来验证。** `Makefile:223` 定义了 `-DDISABLE_LOG_SYSTEM`，所有 `LOGINFO`/`LOGERROR` 的格式串都被编译掉了。实测：`grep -ac "USB init success" build/ENGINEER.elf` → **`0`**。
- 裸 `nm` **不可用**（PATH 里只有 `arm-none-eabi-nm`），必须写全名。
- **日志系统在整个工程里是关掉的，不要把任何验证建立在 `LOGINFO`/`LOGERROR` 的输出上。**
  `Makefile:223` 在 `C_DEFS` 里定义了 `-DDISABLE_LOG_SYSTEM`（作用于所有 C 文件），于是
  `bsp/log/bsp_log.h:40-43` 把 `LOGINFO`/`LOGWARNING`/`LOGERROR` 全部宏展开成**空**。
  后果有两个，都要记住：
  1. 现有四条 `[freeRTOS] xxx Task is being DELAY!`（`application/robot_task.h:73/90/109/126`）
     **不在固件里**，运行时永远不会打印 —— 实测 `grep -ac "MOTOR Task is being DELAY" build/ENGINEER.elf` → `0`。
  2. 宏展开成空后，**括号里的参数根本不会求值**。所以 `LOGINFO("... %u", f())` 里的 `f()` 不会被调用，
     编译也不会因 `f` 未声明而报错。写代码时不要指望这类表达式有副作用。
  - 台架上要看这些信息，只有两条路：**(a)** 用调试器（J-Link）直接读变量；
    **(b)** 临时用**不带** `-DDISABLE_LOG_SYSTEM` 的**台架专用**构建（RTT 走 J-Link，与 USB CDC 数据流互不干扰）。
    注意 (b) 会改变被测固件的时序与体积，只能当**辅助**证据，不能当成验收依据。
  - 另注：`LOGERROR("... dt = [%f]", &motor_dt)` 传的是**指针**，而 `%f` 要的是 `double` —— 这是既有写法，
    且因为日志被关掉而不生效。**本计划不改它**（超出范围），但如果谁打开了 (b)，看到乱码的 dt 是这个原因。

Python 侧有真实的测试（Python 3.13 可用，`unittest` 是标准库）。

## Review Focus

以下五类输入/失败模式是 spec 蕴含、但**没有**任何自动化测试覆盖的，最可能在实际使用时咬人。每一行都对应到某个任务里的验证步骤。

1. **USB 未枚举完成，或运行中拔线。** 期望：不 HardFault，只丢数据，电机控制不受影响。依据：`CDC_Transmit_FS` 在 `pClassData == NULL` 时直接解引用空指针。→ Task 1 的守卫 + Task 6 台架测试 2、3。
2. **主机只插线、不读取数据。** 期望：`CDC_Transmit_FS` 长期返回 BUSY → 队满后只增 `dropped`，**绝不阻塞**，恢复读取后能继续。→ Task 3 的索引推演 + Task 6 台架测试 4。
3. **单行超过 160 字节**（某个浮点异常大，`%.6f` 会展开成 40+ 字符）。期望：整行**丢弃并计数**，绝不发出列数不对的残缺行。→ Task 3 的截断判定 + 最坏行长核算步骤。
4. **`head == tail` 的满/空歧义，以及「在途槽位」被覆盖。** 期望：不重发、不漏发，尤其在有传输在途时调用 `SetEnable(0)` 不得让索引错位。→ Task 3 的索引推演表。
5. **`q_des` 在停止状态下等于 `q_actual`**（SMC 每周期把目标锁到当前角度）。这是**如实反映**，不是 bug；但拟合时不能把停止态样本当成「指令 = 某姿态」。→ Task 6 台架测试 5。

---

## 文件结构

| 文件 | 职责 | 动作 |
|---|---|---|
| `bsp/usb/bsp_usb.h` | USB BSP 接口：就绪判断 + 返回状态的发送 | 修改 |
| `bsp/usb/bsp_usb.c` | 上述实现；堵住 `CDC_Transmit_FS` 的空指针解引用 | 修改 |
| `modules/data_logger/data_logger.h` | 采样记录结构 + 采集模块 API | 创建 |
| `modules/data_logger/data_logger.c` | 环形缓冲、CSV 格式化、丢弃计数、发送完成回调 | 创建 |
| `application/gimbal/gimbal.h` | 增加 `GimbalDataLogTask` 声明 | 修改 |
| `application/gimbal/gimbal.c` | 胶水层：电机反馈 → `DataLoggerSample` | 修改 |
| `application/robot_task.h` | 注册 100 Hz 最低优先级采集任务 | 修改 |
| `Makefile` | 新源文件、新 include 路径、`-u _printf_float` | 修改 |
| `tools/record_data.py` | 主机端接收 + 存 CSV | 创建 |
| `tools/test_record_data.py` | `parse_line` 的单元测试（标准库 unittest） | 创建 |

---

### Task 1: `bsp_usb` 就绪判断与空指针保护

**为什么先做这个：** `modules/data_logger` 依赖 `USBTransmit` 的返回值来决定是否保留槽位，所以接口必须先定下来。同时这一步修掉一个**既有 latent bug**。

**Files:**
- Modify: `bsp/usb/bsp_usb.h`
- Modify: `bsp/usb/bsp_usb.c`

**Interfaces:**
- Consumes: `CDC_Transmit_FS(uint8_t*, uint16_t)`（`Inc/usbd_cdc_if.h`）、`hUsbDeviceFS`（`Src/usb_device.c:44` 定义）、`USBD_STATE_CONFIGURED`（`usbd_def.h:162`）、`USBD_OK/USBD_BUSY/USBD_FAIL`（`usbd_def.h:281` 的枚举）
- Produces:
  - `uint8_t USBIsReady(void)` —— 1 = 已枚举完成，可安全发送
  - `uint8_t USBTransmit(uint8_t *buffer, uint16_t len)` —— 返回 `USBD_OK` / `USBD_BUSY` / `USBD_FAIL`

- [ ] **Step 1: 修改 `bsp/usb/bsp_usb.h`，把 `USBTransmit` 的声明换成带返回值 + 就绪判断的版本**

把文件末尾这段：

```c
uint8_t *USBInit(USB_Init_Config_s usb_conf); // bsp初始化时调用会重新枚举设备

void USBTransmit(uint8_t *buffer, uint16_t len); // 通过usb发送数据
```

替换为：

```c
uint8_t *USBInit(USB_Init_Config_s usb_conf); // bsp初始化时调用会重新枚举设备

/* USB 是否已完成枚举, 可以安全发送。
 *
 * ! 发送前必须过这一关: CDC_Transmit_FS 里没有判空, 它直接解引用
 *   hUsbDeviceFS.pClassData (见 Src/usbd_cdc_if.c), 而这个指针只在主机完成枚举、
 *   USBD_CDC_Init 跑过之后才被分配。MX_USB_DEVICE_Init 只是启动外设, 枚举是主机
 *   异步完成的, 所以中间有一段窗口 pClassData == NULL, 此时发送会 HardFault。 */
uint8_t USBIsReady(void);

/* 通过usb发送数据, 非阻塞。
 *
 * @note 与 CDC_Transmit_FS 一样不拷贝数据: buffer 在本函数返回后仍被 USB 协议栈占用,
 *       直到发送完成回调 (CDCInitRxbufferNcallback 注册的那个) 触发为止。
 *       调用方必须保证 buffer 在此期间不被改写。
 *
 * @return USBD_OK   已提交
 *         USBD_BUSY 上一次传输尚未完成, 本次未提交
 *         USBD_FAIL USB 未就绪(未枚举完成 / pClassData 为空), 本次未提交 */
uint8_t USBTransmit(uint8_t *buffer, uint16_t len);
```

- [ ] **Step 2: 修改 `bsp/usb/bsp_usb.c`，加入实现**

在 `#include "bsp_dwt.h"` 之后加入 `hUsbDeviceFS` 的声明（与 `Src/usbd_cdc_if.c:110` 的写法保持一致，因为 `hUsbDeviceFS` 没有在头文件里声明）：

```c
/* 定义在 Src/usb_device.c:44。声明方式与 Src/usbd_cdc_if.c:110 一致 ——
 * hUsbDeviceFS 只定义在 .c 里, 没有对外声明的头文件 */
extern USBD_HandleTypeDef hUsbDeviceFS;
```

把原来的 `USBTransmit` 实现：

```c
void USBTransmit(uint8_t *buffer, uint16_t len)
{
    CDC_Transmit_FS(buffer, len); // 发送
}
```

替换为：

```c
uint8_t USBIsReady(void)
{
    return (hUsbDeviceFS.pClassData != NULL) &&
           (hUsbDeviceFS.dev_state == USBD_STATE_CONFIGURED);
}

uint8_t USBTransmit(uint8_t *buffer, uint16_t len)
{
    if (!USBIsReady())
    {
        return USBD_FAIL; // 堵住 CDC_Transmit_FS 里 hcdc->TxState 的空指针解引用
    }
    return CDC_Transmit_FS(buffer, len);
}
```

- [ ] **Step 3: 单文件语法检查**

```bash
export PATH="/d/msys2/ucrt64/bin:$PATH"
arm-none-eabi-gcc -fsyntax-only \
  -IInc -IDrivers/STM32F4xx_HAL_Driver/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc/Legacy \
  -IMiddlewares/Third_Party/FreeRTOS/Source/include \
  -IMiddlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS \
  -IMiddlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F \
  -IMiddlewares/ST/STM32_USB_Device_Library/Core/Inc \
  -IMiddlewares/ST/STM32_USB_Device_Library/Class/CDC/Inc \
  -IDrivers/CMSIS/Device/ST/STM32F4xx/Include -IDrivers/CMSIS/Include \
  -IMiddlewares/Third_Party/SEGGER/RTT -IMiddlewares/Third_Party/SEGGER/Config \
  -Ibsp -Ibsp/usb -Ibsp/log -Ibsp/dwt \
  -DSTM32F407xx -DUSE_HAL_DRIVER \
  bsp/usb/bsp_usb.c && echo "EXITCODE=0 SYNTAX OK"
```

Expected: 打印 `EXITCODE=0 SYNTAX OK`，无任何错误。

**注意那两个 SEGGER 路径不能省：** `bsp_usb.c:13` include 了 `bsp_log.h`，而 `bsp_log.h:4-5` 又 include 了 `SEGGER_RTT.h` 与 `SEGGER_RTT_Conf.h`。少了它们会报 `SEGGER_RTT.h: No such file or directory`，看起来像代码有错，其实是 include 列表不全。这两条与 `Makefile:243-244` 一致。

- [ ] **Step 4: 完整构建**

```bash
export PATH="/d/msys2/ucrt64/bin:$PATH" && make -j8
```

Expected: 退出码 0，无警告（`-Werror`）。末尾打印 flash/RAM 占用。

**关键点：** `USBTransmit` 从 `void` 改成返回 `uint8_t` 后，`modules/master_machine/host_communication.c:73` 与 `master_process.c:152` 这两个**当前未被调用**的老调用点必须仍然编译通过（C 允许忽略返回值）。如果这里报错，说明改动破坏了源码兼容性，必须修。

- [ ] **Step 5: 符号检查**

```bash
export PATH="/d/msys2/ucrt64/bin:$PATH"
arm-none-eabi-nm build/bsp_usb.o | grep -E "USBIsReady|USBTransmit"
```

Expected: 两行，形如 `00000000 T USBIsReady` / `00000000 T USBTransmit`（`T` 表示已定义的全局符号）。

查的是 `build/bsp_usb.o` 而不是 `ENGINEER.elf`：`-flto` 会把只有一个调用点的函数内联掉，ELF 里可能查不到它们（原因见上文「验证手段的限制」）。

- [ ] **Step 6: Checkpoint**

记录本次构建的 FLASH / RAM 数字（供 Task 2 对比）。基线（改动前）：FLASH ~70040 B（6.68%），RAM 33856 B（25.83%）。

---

### Task 2: 打开 `%f` 支持（`-u _printf_float`）

**为什么单独一个任务：** 这是一个影响全工程的构建改动，有可独立验证的结果（map 文件），而且如果它撑爆 flash 预算，要在采集模块写出来之前就知道。

**背景：** `Makefile` 用了 `-specs=nano.specs`，但**没有** `-u _printf_float`。newlib-nano 的浮点 printf 是空壳，`%f` **什么都不输出**。方案文档里的 `snprintf(... "%.6f" ...)` 会产生浮点列**全空**的行，而 Python 的 `split(",")` 仍然得到 13 个字段（空字符串），所以是**静默失败**，只有到 MATLAB 里才会暴露。

**Files:**
- Modify: `Makefile:315`

**Interfaces:**
- Consumes: 无
- Produces: 全工程可用的 `%f` 形式的 `printf`/`snprintf`（Task 3 依赖）

- [ ] **Step 1: 先确认问题确实存在**

**查 `vfprintf_float`，不要查 `_printf_float`** —— 后者在改动前就已经是 1（见下方说明），
拿它做"改动前应为 0"的判断会直接得到错误结论。

```bash
export PATH="/d/msys2/ucrt64/bin:$PATH"
printf 'vfprintf_float -> '; grep -c "vfprintf_float" build/ENGINEER.map
printf '_printf_float  -> '; grep -c "_printf_float"  build/ENGINEER.map
```

Expected: `vfprintf_float -> 0`，`_printf_float -> 1`（两个数都要记下来，Step 3 要对比）。

**为什么 `_printf_float` 基线是 1 而不是 0：** `LDFLAGS` 里有 `--cref`，map 会带一张交叉引用表；
而 newlib-nano 的**整数版** `libc_nano.a(libc_a-nano-svfprintf.o)` 本来就把 `_printf_float`
列为它要引用的符号，所以这个名字**在加 flag 之前就出现在 map 里**（实测：出现在 map 第 11565 行，
来源就是那个 `.o`）。真正只在链接了浮点引擎后才出现的是 `vfprintf_float`。

如果 `build/ENGINEER.map` 不存在，先跑一次完整构建再查。

- [ ] **Step 2: 修改 `Makefile` 的 LDFLAGS**

把 `Makefile:315` 这一行：

```make
LDFLAGS = $(MCU) -specs=nano.specs -T$(LDSCRIPT) $(LIBDIR) $(LIBS) -Wl,-Map=$(BUILD_DIR)/$(TARGET).map,--cref -Wl,--gc-sections -flto -Wl,--no-warn-rwx-segments -Wl,--print-memory-usage
```

改为（只多了 `-u _printf_float`）：

```make
# -u _printf_float: 强制链接 newlib 的浮点 printf。
# ! 不加这个, -specs=nano.specs 会让 %f 整段不输出(静默产生空字段), 见设计文档 §7.1
LDFLAGS = $(MCU) -specs=nano.specs -u _printf_float -T$(LDSCRIPT) $(LIBDIR) $(LIBS) -Wl,-Map=$(BUILD_DIR)/$(TARGET).map,--cref -Wl,--gc-sections -flto -Wl,-no-warn-rwx-segments -Wl,--print-memory-usage
```

**注意：** 只保留原有的 `-Wl,--no-warn-rwx-segments` 写法，不要照抄上面注释里的排版错误。

- [ ] **Step 3: 完整构建并确认浮点 printf 被链接进来**

```bash
export PATH="/d/msys2/ucrt64/bin:$PATH" && make -j8
printf 'vfprintf_float -> '; grep -c "vfprintf_float" build/ENGINEER.map
printf '_printf_float  -> '; grep -c "_printf_float"  build/ENGINEER.map
```

Expected: 构建退出码 0；**`vfprintf_float` 从 `0` 变成 ≥ 1**（实测 31 —— 这才是"浮点 printf
真的被链接进来了"的证据）；`_printf_float` 从 `1` 变成更大（实测 3）。

**这一步的判据只能是 `vfprintf_float` 的 `0 → 非 0`。** 若只查 `_printf_float` 是否 `≥ 1`，
那么**改动前后都成立**，这一步就什么也没验证 —— 一个永远通过的检查比没有检查更糟。

可选的旁证：`grep -n "libc_a-dtoa\|libc_a-mprec" build/ENGINEER.map` 应能查到
浮点转换的核心目标文件被拉进来。

- [ ] **Step 4: 确认 flash 增量可接受**

对比 Task 1 记录的 FLASH 数字。**实测增量 ≈ +15980 B（约 15.6 KB）**，即
FLASH `70588 B (6.73%)` → `86568 B (8.26%)`；RAM `33864 B` → `34240 B`。

原计划写的"预期 1.5–3 KB"和"超过 10 KB 就停下来"**都被实测推翻了，以本节的数字为准**。
多出来的量在 newlib 的浮点转换引擎上（`libc_a-dtoa` / `libc_a-mprec` / `libc_a-locale` /
`libc_a-localeconv`），不是浪费。裁定：**接受**这个增量，不改为手写定点格式化。理由：
余量充足（1 MB 里还剩约 955 KB），而手写格式化要新写并新验一套容易出错的浮点转字符串代码，
拿它换 15 KB 在这颗芯片上不划算。

**仍然要做的判断**是 CPU 开销而非 flash：`%.6f` × 10 列 @ 100 Hz 的格式化耗时，
由 Task 6 Step 6 用「电机控制任务是否被拖慢」来兜（见设计文档 §9.6 的退路）。

- [ ] **Step 5: Checkpoint**

记录新的 FLASH / RAM 数字。

---

### Task 3: `modules/data_logger` 模块

**Files:**
- Create: `modules/data_logger/data_logger.h`
- Create: `modules/data_logger/data_logger.c`
- Modify: `Makefile`（`C_SOURCES` 与 `C_INCLUDES`）

**Interfaces:**
- Consumes: `uint8_t USBIsReady(void)`、`uint8_t USBTransmit(uint8_t*, uint16_t)`（Task 1）；`USBInit`、`USB_Init_Config_s`（`bsp/usb/bsp_usb.h`）；`USBCallback`（`Inc/usbd_cdc_if.h:67`，类型是 `void (*)(uint16_t)`）
- Produces:
  - `typedef struct {...} DataLoggerSample;`（13 个字段，与 CSV 列一一对应）
  - `typedef struct { uint32_t sent; uint32_t dropped; } DataLogger_Stats_s;`
  - `void DataLogger_Init(void)`
  - `void DataLogger_SetEnable(uint8_t on)`
  - `void DataLogger_SetPoseId(uint16_t pose_id)` / `uint16_t DataLogger_GetPoseId(void)`
  - `void DataLogger_Push(const DataLoggerSample *s)`
  - `void DataLogger_Drain(void)`
  - `void DataLogger_OnTxComplete(uint16_t len)`
  - `void DataLogger_GetStats(DataLogger_Stats_s *out)`

#### 关键类型约束

`DataLogger_OnTxComplete` 的签名**必须**是 `void (uint16_t)`，因为 `USBCallback` 在 `Inc/usbd_cdc_if.h:67` 定义为 `typedef void (*USBCallback)(uint16_t);`。写成 `void (void)` 会因函数指针类型不匹配而编译失败。

- [ ] **Step 1: 创建 `modules/data_logger/data_logger.h`**

```c
/**
 * @file data_logger.h
 * @brief 机械臂重力补偿数据采集: 把电机反馈格式化成 13 列 CSV 行, 经 USB CDC 非阻塞发出.
 *
 * 本模块与电机型号无关 —— 不 include dmmotor.h / rsmotor.h, 取数由应用层胶水负责
 * (见 application/gimbal/gimbal.c 的 GimbalDataLogTask).
 *
 * ! 非阻塞保证: Push/Drain 从不等待 USB, 队满或 USB 忙时只丢弃并累加 dropped.
 *   模块内不使用 __disable_irq(), 以免扰动 1kHz 电机控制中断的时序.
 */

#ifndef DATA_LOGGER_H
#define DATA_LOGGER_H

#include <stdint.h>

/* 一条采样记录。字段与 CSV 的 13 列一一对应 */
typedef struct
{
    uint32_t timestamp_us; /* 字段名是微秒, 实际分辨率 1ms (osKernelSysTick*1000) */
    uint16_t pose_id;      /* 姿态编号, 第一阶段恒为 0 */

    float q2_actual;
    float q3_actual;

    float dq2_actual;
    float dq3_actual;

    float tau2_fb;
    float tau3_fb;

    float q2_des;
    float q3_des;

    float dq2_des;
    float dq3_des;

    uint8_t stable; /* 第一阶段恒为 0 (未实现静止判定) */
} DataLoggerSample;

typedef struct
{
    uint32_t sent;    /* 已提交给 USB 的行数(含表头) */
    uint32_t dropped; /* 因环形缓冲满 或 格式化截断 而丢弃的行数 */
} DataLogger_Stats_s;

/**
 * @brief 注册 USB 发送完成回调并预装表头行, 采样默认使能.
 * @note  放在采集任务开头调用一次. 内部会调 USBInit() 注册回调.
 */
void DataLogger_Init(void);

/**
 * @brief 开关采样.
 * @note  关闭时 Push 直接返回且不计数; 队列中已有数据仍由 Drain 排空.
 *        开关不动环形索引, 因此与"传输在途"不冲突.
 */
void DataLogger_SetEnable(uint8_t on);

/* 姿态编号接口(第一阶段无调用方, 留给后续的姿态采集状态机) */
void DataLogger_SetPoseId(uint16_t pose_id);
uint16_t DataLogger_GetPoseId(void);

/**
 * @brief 非阻塞入队: 格式化成一行 CSV 写进空闲槽位.
 * @note  队满或行被截断时丢弃并累加 dropped. 绝不阻塞.
 */
void DataLogger_Push(const DataLoggerSample *s);

/**
 * @brief 非阻塞提交: USB 就绪且空闲时提交队首一行.
 * @note  刻意不检查使能位 —— 关闭采样后仍要把队列里已有数据排空.
 */
void DataLogger_Drain(void);

/**
 * @brief 由 USB 发送完成回调调用(中断上下文), 释放正在传输的槽位.
 * @param len 本次实际发送字节数, 当前未使用
 * @note  签名必须与 Inc/usbd_cdc_if.h 的 USBCallback = void (*)(uint16_t) 一致
 */
void DataLogger_OnTxComplete(uint16_t len);

void DataLogger_GetStats(DataLogger_Stats_s *out);

#endif /* DATA_LOGGER_H */
```

- [ ] **Step 2: 创建 `modules/data_logger/data_logger.c`**

```c
#include "data_logger.h"
#include "bsp_usb.h"

#include <stdio.h>
#include <string.h>

/* 8 槽: 牺牲一个槽做"满/空"区分, 可用 7 槽. 100Hz 下 = 70ms 的缓冲深度,
 * 足以吸收 USB 主机端的抖动 */
#define LOGGER_RING_SLOTS 8

/* 单行上限. 最坏情况约 130 字节(timestamp_us 10 + pose_id 5 + 10个宽浮点
 * "-12.570000" 共 100 + 12个逗号 + stable 1 + "\r\n" 2), 160 有余量.
 * 超过则整行丢弃 —— 宁可丢, 不发行数不对的残缺行 */
#define LOGGER_LINE_SIZE 160

/* 表头当作一条普通记录预装进第 0 槽, 不需要任何特判逻辑。
 * Python 侧本来就会跳过以 "timestamp_us," 开头的行并自己写表头,
 * 这个主要是给串口助手/screen 调试看的 */
static const char logger_header[] =
    "timestamp_us,pose_id,"
    "q2_actual,q3_actual,"
    "dq2_actual,dq3_actual,"
    "tau2_fb,tau3_fb,"
    "q2_des,q3_des,"
    "dq2_des,dq3_des,"
    "stable\r\n";

static char slots[LOGGER_RING_SLOTS][LOGGER_LINE_SIZE];
static uint16_t slot_len[LOGGER_RING_SLOTS];

static volatile uint8_t head;    /* 下一个可写槽位 */
static volatile uint8_t tail;    /* 队首(可能是待发, 也可能正在传输) */
static volatile uint8_t tx_busy; /* 1 = USB 正在占用 slots[tail] */
static uint8_t enabled;
static uint16_t pose_id;
static DataLogger_Stats_s stats;

static void DataLogger_LoadHeader(void)
{
    uint16_t len = (uint16_t)(sizeof(logger_header) - 1U); /* 去掉结尾的 '\0' */
    memcpy(slots[head], logger_header, len);
    slot_len[head] = len;
    head = (uint8_t)((head + 1U) % LOGGER_RING_SLOTS);
}

void DataLogger_Init(void)
{
    USB_Init_Config_s usb_conf = {
        .tx_cbk = DataLogger_OnTxComplete,
        .rx_cbk = NULL,
    };

    /* 注册发送完成回调; 返回值是接收缓冲指针, 本模块不用 */
    (void)USBInit(usb_conf);

    head = 0U;
    tail = 0U;
    tx_busy = 0U;
    pose_id = 0U;
    stats.sent = 0U;
    stats.dropped = 0U;

    DataLogger_LoadHeader();
    enabled = 1U;
}

void DataLogger_SetEnable(uint8_t on)
{
    enabled = (on != 0U) ? 1U : 0U;
}

void DataLogger_SetPoseId(uint16_t id)
{
    pose_id = id;
}

uint16_t DataLogger_GetPoseId(void)
{
    return pose_id;
}

void DataLogger_Push(const DataLoggerSample *s)
{
    int len;

    if (enabled == 0U || s == NULL)
    {
        return;
    }

    if ((uint8_t)((head + 1U) % LOGGER_RING_SLOTS) == tail)
    {
        stats.dropped++; /* 队满: 丢弃并计数, 绝不阻塞 */
        return;
    }

    len = snprintf(slots[head], LOGGER_LINE_SIZE,
                   "%lu,%u,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%u\r\n",
                   (unsigned long)s->timestamp_us, (unsigned int)s->pose_id,
                   (double)s->q2_actual,  (double)s->q3_actual,
                   (double)s->dq2_actual, (double)s->dq3_actual,
                   (double)s->tau2_fb,    (double)s->tau3_fb,
                   (double)s->q2_des,     (double)s->q3_des,
                   (double)s->dq2_des,    (double)s->dq3_des,
                   (unsigned int)s->stable);

    if (len <= 0 || len >= LOGGER_LINE_SIZE)
    {
        /* 截断: 宁可丢, 不发行数不对的残缺行. 不推进 head, 槽位复用 */
        stats.dropped++;
        return;
    }

    slot_len[head] = (uint16_t)len;
    head = (uint8_t)((head + 1U) % LOGGER_RING_SLOTS);
}

void DataLogger_Drain(void)
{
    /* 刻意不检查 enabled: 关闭采样后仍要把队列里已有数据排空 */
    if (tx_busy != 0U)
    {
        return; /* USB 仍占用 slots[tail] */
    }
    if (head == tail)
    {
        return; /* 空 */
    }

    if (USBTransmit((uint8_t *)slots[tail], slot_len[tail]) == USBD_OK)
    {
        tx_busy = 1U; /* 槽位所有权交给 USB, tail 暂不推进 */
        stats.sent++;
    }
    /* USBD_BUSY / USBD_FAIL: 本次不提交, 下个周期重试. 不计入 dropped ——
     * 丢弃只由 Push 的队满/截断产生, 保持计数语义单一 */
}

void DataLogger_OnTxComplete(uint16_t len)
{
    (void)len;

    tail = (uint8_t)((tail + 1U) % LOGGER_RING_SLOTS);
    __DMB(); /* 保证 tail 的更新先于 tx_busy 对任务侧可见 */
    tx_busy = 0U;
}

void DataLogger_GetStats(DataLogger_Stats_s *out)
{
    if (out == NULL)
    {
        return;
    }
    out->sent = stats.sent;
    out->dropped = stats.dropped;
}
```

- [ ] **Step 3: 把新模块加进 `Makefile`**

`C_SOURCES`（`Makefile:39` 起）中，在 `modules/BMI088/bmi088.c \` 之后插入一行：

```make
modules/data_logger/data_logger.c \
```

`C_INCLUDES`（`Makefile:230` 起）中，在 `-Imodules/BMI088 \` 之后插入一行：

```make
-Imodules/data_logger \
```

- [ ] **Step 4: 单文件语法检查**

```bash
export PATH="/d/msys2/ucrt64/bin:$PATH"
arm-none-eabi-gcc -fsyntax-only \
  -IInc -Ibsp -Ibsp/usb -Imodules/data_logger \
  -IDrivers/STM32F4xx_HAL_Driver/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc/Legacy \
  -IMiddlewares/ST/STM32_USB_Device_Library/Core/Inc \
  -IMiddlewares/ST/STM32_USB_Device_Library/Class/CDC/Inc \
  -IDrivers/CMSIS/Device/ST/STM32F4xx/Include -IDrivers/CMSIS/Include \
  -DSTM32F407xx -DUSE_HAL_DRIVER \
  modules/data_logger/data_logger.c && echo "EXITCODE=0 SYNTAX OK"
```

Expected: `EXITCODE=0 SYNTAX OK`。

特别确认这里**没有**报 `DataLogger_OnTxComplete` 的类型不匹配错误。若报错，检查签名是否为 `void (uint16_t)`。

- [ ] **Step 5: 核对最坏行长（可运行的检查）**

```bash
py -3 -c "
import re
fmt = '%lu,%u,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%u\r\n'
toks = re.findall(r'%[lu.0-9f]+', fmt)
lit = len(fmt) - sum(len(t) for t in toks)
widths = {'%lu': 10, '%u': 5, '%.6f': 10}   # 4294967295 / 65535 / -12.570000
worst = lit + sum(widths[t] for t in toks)
print('specifiers =', len(toks), '(must be 13)')
print('worst-case line length =', worst)
assert len(toks) == 13, len(toks)
assert worst < 160, 'LOGGER_LINE_SIZE=160 is too small'
print('OK: 13 columns, fits in LOGGER_LINE_SIZE')
"
```

Expected: `specifiers = 13`、`worst-case line length = 134`、`OK: 13 columns, fits in LOGGER_LINE_SIZE`。

这一步同时验证了 **列数正好 13** 和 **行长有余量**。

- [ ] **Step 6: 完整构建**

```bash
export PATH="/d/msys2/ucrt64/bin:$PATH" && make -j8
```

Expected: 退出码 0，无警告。

- [ ] **Step 7: 符号检查**

```bash
export PATH="/d/msys2/ucrt64/bin:$PATH"
arm-none-eabi-nm build/data_logger.o | grep DataLogger
```

Expected: 8 个 `T` 符号 —— `DataLogger_Init`、`DataLogger_SetEnable`、`DataLogger_SetPoseId`、`DataLogger_GetPoseId`、`DataLogger_Push`、`DataLogger_Drain`、`DataLogger_OnTxComplete`、`DataLogger_GetStats`。

注意：这一步**只查 `.o`，不要去查 `ENGINEER.elf`**。此时这些函数还没人调用；Task 4 接上以后，`-flto` 会把它们**内联进调用点**，ELF 符号表里**依然可能一个都查不到** —— 那是正常的，不是接线断了。要验证"接线成功"，查 `StartDATALOGTASK` / `GimbalDataLogTask`（Task 4 Step 6），它们是线程入口，地址被取走，必须保留。

- [ ] **Step 8: 索引推演（没有单元测试，这是替代品）**

逐条核对下面这张表，确认代码行为与表一致。**这是本任务最重要的验证步骤** —— 本机没有主机端 C 编译器，环形的满/空歧义与在途保护只能靠推演 + Task 6 台架实测来兜。

`N = LOGGER_RING_SLOTS = 8`。判满条件是 `(head+1)%N == tail`；可容纳未发送记录数为 `(head-tail+N)%N`，判满时为 7。

| # | 操作序列 | 期望状态 / 行为 | 对应代码 |
|---|---|---|---|
| 1 | `Init()` | `head=1, tail=0, tx_busy=0, enabled=1`；`slots[0]` = 表头，`slot_len[0]=len(表头)` | `DataLogger_LoadHeader` 在 `head=0` 时写入并 `head→1` |
| 2 | `Push(帧1)` | 写 `slots[1]`，`head=2` | `(1+1)%8=2 != tail(0)` → 不丢弃 |
| 3 | `Drain()` | 发 `slots[0]`（**表头先出**），`tx_busy=1, sent=1, tail` 仍为 0 | `tx_busy=0`、`head(2)!=tail(0)` → `USBTransmit` 返回 OK |
| 4 | 再 `Drain()` | **什么都不做**（`tx_busy=1`） | 第一道 `if` 挡住 |
| 5 | `OnTxComplete()` | `tail=1, tx_busy=0` | 先写 `tail` 再 `__DMB()` 再清 `tx_busy` |
| 6 | `Drain()` | 发 `slots[1]`（帧1），`sent=2, tail` 仍为 1 | 顺序正确：表头 → 帧1 |
| 7 | 连续 `Push` 到 `head` 使 `(head+1)%8 == tail` | 该次 `Push` **丢弃**、`dropped++`、`head` 不变 | 判满分支 |
| 8 | 从 `head=7, tail=3` 连推 2 条 | 第 1 条写 `slots[7]`→`head=0`；第 2 条写 `slots[0]`→`head=1` | `%N` 回绕正确 |
| 9 | `head=5, tail=2, tx_busy=1`（`slots[2]` 在途）时 `SetEnable(0)` | `enabled=0`，**`head`/`tail` 不变** | `SetEnable` 只改 `enabled` |
| 10 | 承接 #9，`OnTxComplete()` | `tail=3, tx_busy=0` —— **索引不错位** | 若 `SetEnable(0)` 曾把 `head=tail=0`，这里 `tail` 会变 1 而 `head` 是 0，`Drain` 就会去发没写过的 `slots[1]` |
| 11 | 承接 #9，`Drain()` | 继续排空 `slots[3]`、`slots[4]` | `Drain` 不检查 `enabled` |
| 12 | 使能关闭时 `Push()` | 直接返回，**不推进 `head`、不计 `dropped`** | `enabled==0` 分支 |
| 13 | 某浮点异常大导致 `snprintf` 返回 ≥160 | 丢弃、`dropped++`、**`head` 不变**（槽位复用） | `len >= LOGGER_LINE_SIZE` 分支 |

若有任何一行与代码不符，修代码，不要改表。

- [ ] **Step 9: Checkpoint**

记录 FLASH / RAM 数字。

---

### Task 4: 应用层胶水与任务注册

**Files:**
- Modify: `application/gimbal/gimbal.h`
- Modify: `application/gimbal/gimbal.c`
- Modify: `application/robot_task.h`
- Modify: `Inc/FreeRTOSConfig.h:67`（`configTOTAL_HEAP_SIZE` 15360 → 20480）
  —— 是根 `Inc/`，**不是** `Core/Inc/`；后者是不参与编译的 CubeMX 残留，改它毫无反应也不报错。见 Step 4。

**Interfaces:**
- Consumes: `DataLoggerSample`、`DataLogger_Push`、`DataLogger_Drain`、`DataLogger_GetPoseId`、`DataLogger_Init`（Task 3）；`USBIsReady`（Task 1）；`arm_4310_test->measure.{angle,speed,torque}`、`arm_4310_test->smc.{angle_ref,speed_ref}`（J2，达妙 DM4310）；`arm_04_test` 的同名字段（J3，灵足 RS04）
- Produces: `void GimbalDataLogTask(void)`（`gimbal.h` 导出）；`StartDATALOGTASK` 任务（`robot_task.h` 内）

- [ ] **Step 1: 在 `application/gimbal/gimbal.h` 增加声明**

在 `void GimbalTask();` 之后插入：

```c
/**
 * @brief 数据采集采样一次(100Hz, 由 robot_task.h 里的最低优先级任务调用).
 * @note  取数在这里而不是在 data_logger 模块里, 因为电机实例是本文件的 static 变量;
 *        实际发送是非阻塞的, 队列满了只丢数据, 不会拖慢调用者.
 */
void GimbalDataLogTask(void);
```

- [ ] **Step 2: 在 `application/gimbal/gimbal.c` 增加 include**

在文件顶部的 include 块里，`#include "host_communication.h"` 之后加两行：

```c
#include "data_logger.h"
#include "main.h"
```

> **回填（终审修复后）：** 时间戳原先取 `HAL_GetTick()`，实测其**恒为 0**（本工程 HAL 时基回调
> 缺失，`.text.HAL_IncTick` 在 map 里被 `--gc-sections` 丢弃、零引用方）。已改用
> `osKernelSysTick() * 1000U`（CMSIS-RTOS v1，频率 = `configTICK_RATE_HZ` = 1000）。
> 若编译器报 `osKernelSysTick` 隐式声明，再补一行 `#include "cmsis_os.h"`；
> 本工程开 `-Werror`，该问题不会静默溜过。

- [ ] **Step 3: 在 `application/gimbal/gimbal.c` 末尾（`GimbalTask` 之后）加入胶水函数**

```c
/**
 * @brief 采集一次 J2/J3 数据并交给 data_logger. 100Hz 调用.
 *
 * 映射(与 GimbalTask 里的约定一致):
 *   J2 = arm_4310_test (达妙 DM4310, can1 tx_id 9)
 *   J3 = arm_04_test    (灵足 RS04,   can1 tx_id 6)
 *
 * q_des/dq_des 取 smc.angle_ref / smc.speed_ref 而不是 gimbal_cmd_recv.target_arm_angle[]:
 * 前者与 measure.angle/speed 在同一坐标系(都是符号翻转之后的), 误差列才有物理意义;
 * 后者是翻转之前的应用层指令, motor_reverse_flag 置位时误差列就是错的.
 *
 * ! 停止状态下 SMC 每周期把目标锁到当前角度, 所以那时 q_des == q_actual —— 这是如实反映,
 *   不是 bug. 拟合时不要把停止态样本当成"指令 = 某姿态".
 */
void GimbalDataLogTask(void)
{
    DataLoggerSample s;

    /* USB 未枚举完成时不采样: 否则环形缓冲会先攒满 70ms 陈旧数据,
     * 等主机连上再一次性倒出去 */
    if (!USBIsReady())
    {
        return;
    }

    /* 实测: 本工程 HAL 时基是坏的(HAL_GetTick 恒 0), 改用 FreeRTOS 那路 tick */
    s.timestamp_us = osKernelSysTick() * 1000U;
    s.pose_id = DataLogger_GetPoseId();

    /* J2 = 达妙 DM4310 */
    s.q2_actual = arm_4310_test->measure.angle;
    s.dq2_actual = arm_4310_test->measure.speed;
    s.tau2_fb = arm_4310_test->measure.torque;
    s.q2_des = arm_4310_test->smc.angle_ref;
    s.dq2_des = arm_4310_test->smc.speed_ref;

    /* J3 = 灵足 RS04 */
    s.q3_actual = arm_04_test->measure.angle;
    s.dq3_actual = arm_04_test->measure.speed;
    s.tau3_fb = arm_04_test->measure.torque;
    s.q3_des = arm_04_test->smc.angle_ref;
    s.dq3_des = arm_04_test->smc.speed_ref;

    s.stable = 0; /* 第一阶段不做静止判定 */

    DataLogger_Push(&s);
    DataLogger_Drain();
}
```

注意 `USBIsReady` 由 `bsp_usb.h` 提供，而 `gimbal.c` 当前没有 include 它。在 Step 2 的 include 块里**再加一行**：

```c
#include "bsp_usb.h"
```

- [ ] **Step 4: 抬高堆，再在 `application/robot_task.h` 注册任务**

**先改 `Inc/FreeRTOSConfig.h:67`：**

> **注意路径：是根目录的 `Inc/`，不是 `Core/Inc/`。** 本工程同时存在 `Inc/FreeRTOSConfig.h` 与
> `Core/Inc/FreeRTOSConfig.h` 两份配置内容相同的副本，但 `Makefile:232` 的 `C_INCLUDES` 只有
> `-IInc`、**没有** `-ICore/Inc`，而全工程唯一的引用点 `Middlewares/Third_Party/FreeRTOS/Source/include/FreeRTOS.h:56`
> 是 `#include "FreeRTOSConfig.h"` —— 引号形式先搜引用者自身目录（该目录无同名文件），再按 `-I` 列表
> 落到 `Inc/`。所以**生效的是 `Inc/FreeRTOSConfig.h`**；改 `Core/Inc/` 那份编译毫无反应、也不报错。
> 实证：只改 `Core/Inc/` 时 map 里 `ucHeap` 仍是 `0x3c00`，改 `Inc/` 后才变 `0x5000`。
> `Core/Inc` + `Core/Src` 整棵是不参与编译的 CubeMX 残留（`Core/` 不出现在 `C_SOURCES` 里）。
> 为免后人再踩（**本计划的作者就先踩了一次**），`Core/Inc/FreeRTOSConfig.h` 顶部已加注释指明它不是
> 生效副本；当前两份数值保持一致。

```c
#define configTOTAL_HEAP_SIZE                    ((size_t)20480)
```

（原值 `((size_t)15360)`。）

为什么非改不可：FreeRTOS 的任务栈是从这个堆里 `pvPortMalloc` 出来的，而现有 6 个动态任务的栈
就已经占掉 11776 字节 —— 见 Step 7 的账。15360 的堆再塞一个任务，`xTaskCreate` 会失败，
而**失败是静默的**：`osThreadCreate` 返回 `NULL`，任务根本不会启动，既不报错也不崩，
表现就是"电脑上一行数据都收不到"。RAM 现在只用了 26%（34240 B / 128 KB），加 5 KB 完全付得起。

**再在 `application/robot_task.h` 的 include 块中，`#include "dmmotor.h"` 之后加入：**

```c
#include "gimbal.h"
#include "data_logger.h"
```

在 `osThreadId uiTaskHandle;` 之后加入：

```c
osThreadId dataLogTaskHandle;
```

在 `void StartUITASK(void const *argument);` 之后加入：

```c
void StartDATALOGTASK(void const *argument);
```

在 `OSTaskInit()` 内，`uitask` 那两行之后、`// HTMotorControlInit();` 之前插入：

```c
    /* 采集任务: 优先级最低, 低于 Normal 的 motortask/robottask, 不可能拖慢控制.
     *
     * ! 最后一个参数的单位是"字"(4 字节), 不是字节 —— 它原样进 xTaskCreate 的 usStackDepth
     *   (task.h:275). 所以 512 字 = 2048 字节. 写 1024 会是 4096 字节, 直接撑爆堆.
     *   给到 2KB 是因为每周期要格式化 10 个浮点, newlib 的浮点 printf 栈开销不小;
     *   且本工程没开 configCHECK_FOR_STACK_OVERFLOW, 栈溢出不会报错, 只会静默踩内存. */
    osThreadDef(datalogtask, StartDATALOGTASK, osPriorityLow, 0, 512);
    dataLogTaskHandle = osThreadCreate(osThread(datalogtask), NULL);
```

在文件末尾（`StartUITASK` 之后）加入任务函数：

```c
__attribute__((noreturn)) void StartDATALOGTASK(void const *argument)
{
    /* 注册 USB 发送完成回调 + 预装表头. 必须在收数之前跑,
     * 否则槽位永远不会被释放(第一个槽发出去就再也回不来) */
    DataLogger_Init();

    LOGINFO("[freeRTOS] DataLog Task Start, free heap = %u",
            (unsigned int)xPortGetFreeHeapSize());

    for (;;)
    {
        // 100Hz
        GimbalDataLogTask();
        osDelay(10);
    }
}
```

- [ ] **Step 5: 完整构建**

```bash
export PATH="/d/msys2/ucrt64/bin:$PATH" && make -j8
```

Expected: 退出码 0，无警告。

若报 `osPriorityLow` 未定义，确认 `cmsis_os.h` 已被 `robot_task.h` include（它已经在 includes 里）。

- [ ] **Step 6: 确认采集模块现在真的被链进固件**

本工程开了 `-flto`，**不能靠"`DataLogger_Push` 出现在 ELF 里"来判断接线成功** —— 只有一个调用点的函数会被内联掉（反例见上文「验证手段的限制」）。改用**地址被 `osThreadDef` 取走的线程入口**，编译器必须保留它的实体：

```bash
export PATH="/d/msys2/ucrt64/bin:$PATH"

echo "=== 线程入口必须在 ELF 里(地址被取走, 内联不掉) ==="
arm-none-eabi-nm build/ENGINEER.elf | grep -E "GimbalDataLogTask|StartDATALOGTASK"

echo "=== 链接器 map 里也应有 (期望 >=1) ==="
grep -c "StartDATALOGTASK" build/ENGINEER.map

echo "=== DataLogger_* 查 .o —— 实体一定在, 只是不一定留在 ELF (期望 9) ==="
arm-none-eabi-nm build/data_logger.o | grep -c DataLogger
```

Expected:
- 第一条打印两行，形如 `0801xxxx T GimbalDataLogTask` / `0801xxxx T StartDATALOGTASK`；
- 第二条输出 **≥ 1**；
- 第三条输出 **9**（8 个公开符号 + 静态内部函数 `DataLogger_LoadHeader`；原先写 8 是漏算了它）。

若 `StartDATALOGTASK` 或 `GimbalDataLogTask` 在 ELF 里缺失，说明**调用链没接上**（最常见的是 `osThreadCreate` 没注册，或函数体被 `#if 0` 之类包住了）—— 这是真正的失败信号。

- [ ] **Step 7: 核堆的账（静态算法 + 一条可执行的检查）**

**注意：这一步不能靠"看 `free heap` 打印"** —— `LOGINFO` 被 `-DDISABLE_LOG_SYSTEM` 编译掉了，
任何日志都不会输出（见「验证手段的限制」）。改用静态算法 + map 检查。

`osThreadDef` 的栈参数单位是**字**，每个字 4 字节。堆的账只算**动态创建**的任务：

| 任务 | 创建处 | `osThreadDef` 实参(字) | 字节 |
|---|---|---|---|
| defaultTask | `Src/freertos.c:106` | 128 | 512 |
| motortask | `application/robot_task.h` | 512 | 2048 |
| daemontask | `application/robot_task.h` | 128 | 512 |
| robottask | `application/robot_task.h` | 1024 | 4096 |
| uitask | `application/robot_task.h` | 1024 | 4096 |
| **datalogtask**（本任务新增） | `application/robot_task.h` | **512** | **2048** |
| dmmotor 任务 | `modules/motor/DMmotor/dmmotor.c:528`（`OSTaskInit` 末尾的 `DMMotorControlInit()` 创建；`arm_4310_test` 已注册故 `idx ≥ 1`） | 128 | 512 |
| **合计（7 个动态任务）** | | **3456 字** | **13824 B** |

**Idle 任务不在上表里，因为它不吃这个堆。** `Inc/FreeRTOSConfig.h:59` 的
`configSUPPORT_STATIC_ALLOCATION = 1`，于是 FreeRTOS 走 `xTaskCreateStatic` +
`vApplicationGetIdleTaskMemory()`，栈与 TCB 由 `Src/freertos.c:66-67` 的
`xIdleStack[configMINIMAL_STACK_SIZE]` / `xIdleTaskTCBBuffer` 静态提供（落在 `.bss`）。
（`configUSE_TIMERS` 未定义 = 0，所以也没有 Timer 任务。）Idle 仍占 512 B 静态 RAM，只是不占这个堆。

> 原先此处只列 5 个任务、合计 **11264 B —— 是错的，漏了 dmmotor 任务**。
> 这正是 20480 这个数的依据，所以按实测重算：7 个动态任务栈 **13824 B**、
> TCB 约 130–150 B × 7、每个任务两次分配（栈 + TCB）故 heap_4 块头 14 × 8 B，
> 合计约 **14850–14990 B**，20480 仍余约 **5.4–5.5 KB**。**结论不变（20480 够用），但账本必须是对的。**

另外，原先写的"6 条消息总线占 ~1.5K **FreeRTOS 堆**"也不对：`message_center` 用的是 newlib 的
`malloc`（最终走 `_sbrk`），**不占 FreeRTOS 堆**（`pvPortMalloc` 的消费者只有任务）。这条偏保守，
去掉之后余量更大。

改完之后堆的账变成：20480 − 13824（7 个动态任务栈）− ~1050（7 个 TCB，按 150 B 上限）
− 112（14 个 heap_4 块头）≈ **5.4 KB 余量**。可接受。

**可执行的检查（LTO 免疫，因为它量的是 `.bss` 尺寸）：**

```bash
export PATH="/d/msys2/ucrt64/bin:$PATH" && make -j8
grep -n "ucHeap" build/ENGINEER.map
```

Expected: `.bss.ucHeap ... 0x5000`（20480 = 0x5000）。若是 `0x3c00`（15360），说明
`configTOTAL_HEAP_SIZE` 没改到，或改完没有重新链接。

**运行时怎么确认没爆堆：** 堆的剩余量只能用调试器（J-Link）读 `xPortGetFreeHeapSize()`
或看 `dataLogTaskHandle` 是否为 `NULL`。**但这在 Task 6 有更省事的替代** —— 如果堆不够，
`xTaskCreate` 会失败，`osThreadCreate` 返回 `NULL`，任务压根不启动，**表现是"一行数据都收不到"**。
所以"Task 6 能收到 13 列数据"本身就证明了堆够用。反过来说，**若 Task 6 收不到任何数据，
第一嫌疑就是这里**（而不是 USB 或接线），第二嫌疑才是 Step 6 的调用链。

**不要**为了让栈更大去动 `LOGGER_LINE_SIZE`。

- [ ] **Step 8: Checkpoint**

记录 FLASH / RAM 数字。

---

### Task 5: 主机端 Python 接收脚本

**Files:**
- Create: `tools/record_data.py`
- Create: `tools/test_record_data.py`

**Interfaces:**
- Produces: `parse_line(line) -> (status, fields)`，其中 `status ∈ {"data", "skip", "bad"}`；`FIELDNAMES`（13 个列名）

**为什么先写测试：** 解析逻辑是纯函数，可以在本机真正跑起来。而串口循环无法在无硬件时测试，所以把可测的部分单独摘出来。**`import serial` 必须放在函数内部**（延迟导入），否则没装 pyserial 时连测试都跑不了。

- [ ] **Step 1: 写失败的测试 `tools/test_record_data.py`**

```python
"""record_data 的单元测试. 只依赖标准库, 不需要 pyserial 与硬件.

运行: py -3 tools/test_record_data.py -v
"""

import unittest

from record_data import FIELDNAMES, parse_line

# 一行正常的 13 列数据
GOOD = (
    "1234567890,0,0.123456,0.234567,0.000000,0.000000,"
    "1.500000,-2.500000,0.123456,0.234567,0.000000,0.000000,0"
)


class TestParseLine(unittest.TestCase):
    def test_field_names_are_the_13_columns(self):
        self.assertEqual(len(FIELDNAMES), 13)
        self.assertEqual(FIELDNAMES[0], "timestamp_us")
        self.assertEqual(FIELDNAMES[12], "stable")

    def test_good_line_yields_all_fields(self):
        status, fields = parse_line(GOOD)
        self.assertEqual(status, "data")
        self.assertEqual(len(fields), 13)
        self.assertEqual(fields[0], "1234567890")
        self.assertEqual(fields[12], "0")

    def test_trailing_crlf_is_stripped(self):
        status, fields = parse_line(GOOD + "\r\n")
        self.assertEqual(status, "data")
        self.assertEqual(fields[12], "0")  # 不能是 "0\r"

    def test_negative_values_survive(self):
        status, fields = parse_line(GOOD)
        self.assertEqual(fields[7], "-2.500000")

    def test_firmware_header_is_skipped(self):
        status, _ = parse_line("timestamp_us,pose_id,q2_actual,q3_actual")
        self.assertEqual(status, "skip")

    def test_blank_line_is_skipped(self):
        self.assertEqual(parse_line("")[0], "skip")
        self.assertEqual(parse_line("   \r\n")[0], "skip")

    def test_short_line_is_bad(self):
        status, _ = parse_line("1,2,3")
        self.assertEqual(status, "bad")

    def test_extra_column_is_bad(self):
        status, _ = parse_line(GOOD + ",99")
        self.assertEqual(status, "bad")

    def test_all_empty_float_fields_still_parse_as_data(self):
        """%f 未生效时, 浮点列会是空字符串而字段数仍是 13。

        解析层无法区分"空字段"和"合法空值", 所以它必须放行 —— 这个测试把
        "为什么构建必须加 -u _printf_float" 固定下来: 靠 Python 端是兜不住的。
        """
        empty_floats = "1234567890,0" + "," * 11 + "0"  # 12 个逗号 → 13 个字段, 中间 10 个空
        status, fields = parse_line(empty_floats)
        self.assertEqual(status, "data")
        self.assertEqual(len(fields), 13)
        self.assertEqual(fields[2], "")  # 空 → 解析层放行, 只能靠构建期保证非空

    def test_leading_zero_padded_numbers_not_mangled(self):
        status, fields = parse_line(GOOD)
        self.assertEqual(fields[4], "0.000000")


if __name__ == "__main__":
    unittest.main()
```

- [ ] **Step 2: 运行测试，确认失败**

```bash
py -3 tools/test_record_data.py -v
```

Expected: FAIL —— `ModuleNotFoundError: No module named 'record_data'`（文件还没建）。

- [ ] **Step 3: 创建 `tools/record_data.py`**

```python
"""接收 C 板经 USB CDC 发来的 13 列 CSV 数据并保存.

用法:
    py -3 -m pip install pyserial          # 首次
    py -3 tools/record_data.py --port COM5
    py -3 tools/record_data.py --port COM5 --duration 30

数据格式见 docs/superpowers/specs/2026-10-09-arm-gravity-data-logger-design.md §4
"""

import argparse
import csv
import sys
import time
from datetime import datetime
from pathlib import Path

FIELDNAMES = [
    "timestamp_us", "pose_id",
    "q2_actual", "q3_actual",
    "dq2_actual", "dq3_actual",
    "tau2_fb", "tau3_fb",
    "q2_des", "q3_des",
    "dq2_des", "dq3_des",
    "stable",
]

# C 端也会发一行表头, 它同样以 timestamp_us, 开头
SKIP_PREFIX = "timestamp_us,"

DEFAULT_BAUDRATE = 115200  # USB CDC 下这不是实际 USB 速率
DEFAULT_OUTDIR = "gravity_data"


def parse_line(line):
    """把一行 C 端输出分类。

    返回 (status, fields):
      ("data", [13 个 str])  正常数据行
      ("skip", None)         C 端表头 或 空行
      ("bad",  None)         列数不是 13
    """
    line = line.strip()
    if not line:
        return ("skip", None)
    if line.startswith(SKIP_PREFIX):
        return ("skip", None)

    fields = line.split(",")
    if len(fields) != len(FIELDNAMES):
        return ("bad", None)
    return ("data", fields)


def capture(port, baudrate, outdir, duration):
    """接收并存盘. 返回统计字典。

    pyserial 在这里延迟导入: 这样没有硬件的环境下 test_record_data.py 仍然可跑。
    """
    import serial  # noqa: E402  (故意延迟导入)

    outdir = Path(outdir)
    outdir.mkdir(parents=True, exist_ok=True)
    output_path = outdir / ("gravity_" + datetime.now().strftime("%Y%m%d_%H%M%S") + ".csv")

    stats = {"rows": 0, "skipped": 0, "bad": 0, "path": str(output_path.resolve())}

    print(f"端口：{port}")
    print(f"输出文件：{stats['path']}")
    print("按 Ctrl+C 停止采集")

    error = None
    started = time.monotonic()
    try:
        with serial.Serial(port, baudrate, timeout=1) as ser, \
                output_path.open("w", newline="", encoding="utf-8-sig") as f:
            time.sleep(1.0)          # 等 CDC 稳定
            ser.reset_input_buffer()

            writer = csv.writer(f)
            writer.writerow(FIELDNAMES)
            f.flush()

            while True:
                if duration is not None and (time.monotonic() - started) >= duration:
                    print(f"\n到达 --duration {duration}s, 停止采集")
                    break

                raw = ser.readline()
                if not raw:
                    continue

                status, fields = parse_line(raw.decode("utf-8", errors="replace"))

                if status == "skip":
                    stats["skipped"] += 1
                    continue
                if status == "bad":
                    stats["bad"] += 1
                    print(f"忽略异常数据（列数不是 {len(FIELDNAMES)}）：{raw!r}")
                    continue

                writer.writerow(fields)
                stats["rows"] += 1
                if stats["rows"] % 10 == 0:
                    f.flush()

    except KeyboardInterrupt:
        print("\n用户停止采集")
    except OSError as exc:              # 包含 serial.SerialException
        print(f"串口或文件错误：{exc}")
        error = exc

    elapsed = time.monotonic() - started
    rate = stats["rows"] / elapsed if elapsed > 0 else 0.0
    print(
        f"\n写入 {stats['rows']} 行 | 跳过 {stats['skipped']}（表头/空行）"
        f" | 异常 {stats['bad']} | 用时 {elapsed:.1f}s | 平均 {rate:.1f} Hz"
    )
    return stats, (1 if error is not None else 0)


def main(argv=None):
    parser = argparse.ArgumentParser(description="接收 C 板 USB 虚拟串口发来的 CSV 数据")
    parser.add_argument("--port", required=True, help="串口号, 如 COM5")
    parser.add_argument("--baud", type=int, default=DEFAULT_BAUDRATE, help="波特率(USB CDC 下无实际意义)")
    parser.add_argument("--outdir", default=DEFAULT_OUTDIR, help="输出目录")
    parser.add_argument("--duration", type=float, default=None, help="采集秒数, 缺省则为一直采集到 Ctrl+C")
    args = parser.parse_args(argv)

    _, code = capture(args.port, args.baud, args.outdir, args.duration)
    return code


if __name__ == "__main__":
    sys.exit(main())
```

- [ ] **Step 4: 运行测试，确认通过**

```bash
py -3 tools/test_record_data.py -v
```

Expected: `Ran 10 tests` + `OK`。

- [ ] **Step 5: 确认不需要硬件也能跑 CLI 的帮助**

```bash
py -3 tools/record_data.py --help
```

Expected: 打印 usage，列出 `--port` / `--baud` / `--outdir` / `--duration`。这证明模块导入链里没有把 pyserial 拉进来。

- [ ] **Step 6: 装 pyserial（台架实采前必须）**

```bash
py -3 -m pip install pyserial
py -3 -c "import serial; print('pyserial', serial.__version__)"
```

Expected: 打印版本号。当前本机**未安装**，所以这一步在台架前必须做。

---

### Task 6: 端到端台架验收

**Files:** 无（纯验证）

**前置：** 已完成 `py -3 -m pip install pyserial`（Task 5 Step 6）；固件已烧录（`build/ENGINEER.hex` 或 `.elf`）。

> **回填（终审修复后必读）：** 本清单里 Step 3 与 Step 5 的 Expected 是在终审两条 Important
> 修复**之前**写下的，当时它们**必然失败**：
> ① `timestamp_us` 取的是坏掉的 `HAL_GetTick()`，每行都是 0，Step 3 的"单调递增、步长 ≈10000"
>    恒假；② USB 传输途中拔线会让 `tx_busy` 永久卡死，Step 5 的"重插后能重新收到数据"恒假
>    （`DataLogger_Drain` 会永久提前返回，直到重启固件）。
> 两处已在终审修复轮中改掉。**因此上台架前必须重新 `rm -rf build && make` 并重新烧录**，
> 否则你验证的是修之前的固件。
>
> （Step 4 不在这个名单里：只插线不读取时 USB 仍处于已配置状态，脚本一打开端口，在途传输
> 就会完成，`tx_busy` 自行放掉，所以它能自愈。确定性失败的是 **Step 5 的拔线重插**。）

- [ ] **Step 1: 不插 USB 线开机（安全测试 1）**

拔掉 USB 线，上电。

Expected:
- **不死机**（不 HardFault）。判断方法：接调试器看是否停在 `HardFault_Handler`；或观察状态灯/蜂鸣器行为与平时一致。
- 电机控制正常（云台能按指令动）。
- **不发数据**（USB 未枚举，`USBIsReady()` 应为假，采集任务每周期直接返回）。
  **这一条不能用「看日志」来判** —— `-DDISABLE_LOG_SYSTEM` 把 `LOGINFO` 编译成了空，
  `StartDATALOGTASK` 里那句 `free heap` 一行都不会输出（见「验证手段的限制」，本任务 Step 4/6 同理）。
  想验证它，靠 Step 2：**若插上线后 Step 2 收到的第一行就是实时数据、且速率约 100 Hz**，
  就说明未插线期间确实没攒数据（否则会先冒出一批陈旧行再跟上）。
  所以 **Step 1 的判据只有两条：不死机 + 控制正常**，其余交给 Step 2。

若死机：`USBIsReady` 的门没起作用。回到 Task 1 Step 2 核对 `USBTransmit` 的守卫，以及 `GimbalDataLogTask` 开头的 `USBIsReady()` 判断。

- [ ] **Step 2: 插线，确认 COM 口与基本链路**

插上 USB 线，在设备管理器的「端口 (COM 和 LPT)」里找到新增的 COM 口。

```bash
py -3 tools/record_data.py --port COMx --duration 10
```

Expected:
- 文件 `gravity_data/gravity_YYYYmmdd_HHMMSS.csv` 生成。
- 汇总行形如 `写入 ~1000 行 | 跳过 1（表头/空行） | 异常 0 | 用时 10.0s | 平均 ~100.0 Hz`。
- **`异常 0`** —— 若不为 0，说明有行的列数不是 13，先解决（最可能是 `-u _printf_float` 没生效，见 Step 3）。
- 平均速率在 **90–100 Hz** 之间。明显偏低说明 `osDelay(10)` 之外还有额外阻塞。

- [ ] **Step 3: 检查数值非空且物理合理（Review Focus #5）**

打开 CSV，检查：

- **浮点列必须有数值，不能是空单元格。** 如果 10 个浮点列全空 → `-u _printf_float` 没生效，回 Task 2 Step 2。
- `timestamp_us` 单调递增，步长约 10000（=10 ms）。
- 静止时 `dq*_actual` 接近 0。
- 手动缓慢掰动 J2（达妙）：`q2_actual` 应跟着变，且 `q2_des` 在稳定后接近 `q2_actual`。
- 手动缓慢掰动 J3（灵足）：`q3_actual` 同上。
- 确认 `q2_des`/`q3_des` 与 `q_actual` 同号同坐标系（若反向，说明取数取错了，回 Task 4 Step 3 核对用的是 `smc.angle_ref` 而非 `pid_ref`）。
- `stable` 列全为 0；`pose_id` 列全为 0（第一阶段预期如此）。

- [ ] **Step 4: 主机只插线不读取（Review Focus #2）**

只插 USB 线，**不运行** Python 脚本，让固件跑 30 秒以上，然后运行脚本采 10 秒。

Expected:
- 固件不死机，电机控制不受影响。
- 累积的 `dropped` 在增长（队满后丢弃）。**这不能靠打印看** —— `LOGINFO` 被
  `-DDISABLE_LOG_SYSTEM` 编译掉了，什么都不会输出（见「验证手段的限制」）。要看就用调试器
  （J-Link）读 `DataLogger_GetStats` 的计数；否则以下一条「不死机 + 控制正常」为准。
- 脚本开始运行后能立刻收到数据，速率正常。

- [ ] **Step 5: 运行中拔线（安全测试 2，本计划最重要的一条）**

让脚本正常采集，然后**直接拔掉 USB 线**，观察 5–10 秒。

Expected:
- **固件不死机**，电机控制完全不受影响（云台继续按指令动）。
- Python 侧退出并打印串口错误（这是主机侧的正常表现，不是固件问题）。
- 重新插上线，**重新运行脚本**，数据能重新收到（不要求续传，只要求能恢复）。

- [ ] **Step 6: 检查电机控制任务没有被拖慢**

**原计划让观察 `[freeRTOS] MOTOR Task is being DELAY!` 日志 —— 这条路走不通。**
那四条 `LOGERROR`（`application/robot_task.h:73/90/109/126`）被 `-DDISABLE_LOG_SYSTEM`
编译掉了，固件里根本不存在；而且 RTT 也不是串口。

改用下面两条：

1. **功能性判据（默认，够用）**：一边以 100 Hz 采集，一边给云台发连续变化的指令。
   期望：手臂平稳跟随，不抖、不卡顿；采集期间与不采集期间的手感没有可察觉差别。
   这是"控制没被拖慢"的直接用户级证据。
2. **精确判据（可选，需要台架专用构建）**：临时把 `C_DEFS` 里的 `-DDISABLE_LOG_SYSTEM`
   去掉（**不要提交**），用 J-Link RTT Viewer 观察那四条 DELAY 警告。期望：**不出现**。
   注意这是**辅助**证据 —— 打开日志本身会增加 CPU 开销、改变时序与体积，不能当成验收依据。
   （另：那些 `dt` 会打印成乱码，因为既有代码传的是指针而不是 `double`，见「验证手段的限制」。）

若确实出现拖慢，最大嫌疑是 `%f` 格式化的 CPU 开销，退路见设计文档 §9.6
（把 `%.6f` 降到 `%.3f`，或改正点格式化）。

- [ ] **Step 7: 记录基线数据**

采一组「J4/J5/J6 固定在同一姿态、J2/J3 手动停在若干个不同角度」的数据，
确认每个姿态下 `tau2_fb` / `tau3_fb` 的数值稳定可读。这组文件就是后续 MATLAB 拟合的输入。

**注意（Review Focus #5）：** 停止态下 `q_des == q_actual`，所以不要把「停止时的目标角」当成
「命令姿态」来构建训练集。

---

## 完成判据

- [ ] Task 1–6 全部 Checkpoint 通过
- [ ] `make -j8` 在 `-Werror` 下零警告
- [ ] `py -3 tools/test_record_data.py -v` 全部通过
- [ ] `arm-none-eabi-nm build/ENGINEER.elf` 里能看到 `StartDATALOGTASK` 与 `GimbalDataLogTask`（线程入口，地址被取走，不受 `-flto` 内联影响）
- [ ] `grep -c vfprintf_float build/ENGINEER.map` ≥ 1（**不要用 `_printf_float` 判**，它的基线就已经是 1，见 Task 2 Step 1）
- [ ] Task 6 的 6 项台架测试全部通过，尤其是不插线开机与运行中拔线**都不死机**
- [ ] 采到至少一组 13 列、~100 Hz、浮点列非空的 CSV
