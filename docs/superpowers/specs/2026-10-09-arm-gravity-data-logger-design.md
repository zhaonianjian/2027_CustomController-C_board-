# 机械臂重力补偿数据采集系统 —— 设计文档（第一阶段）

日期：2026-10-09
状态：待评审
来源方案：《六轴主从示教主臂_C板数据采集方案》

> **回填说明（实现期修订，2026-10-09）：** 本文是设计期的快照。实现过程中实测纠正了若干处
> 数值与路径，已就地改在本文件中，凡改动处均以「**实测**」标出。执行时以
> `docs/superpowers/plans/2026-10-09-arm-gravity-data-logger.md` 为准。
> 三处最要紧的纠正：① 生效的 FreeRTOS 配置头是根 `Inc/FreeRTOSConfig.h`，**不是** `Core/Inc/`
> 下的同名副本（后者不参与编译，改它不报错也不生效）；② `osThreadDef` 的栈参数单位是**字**不是字节，
> 采集任务栈是 512 字 = 2048 B（不是设计时以为的 1024 B），堆随之由 15360 抬到 20480；
> ③ 本工程全局定义了 `-DDISABLE_LOG_SYSTEM`，**所有日志都不输出**，设计里以"看打印"为判据的地方
> 均已改；④ **本工程的 HAL 时基是坏的** —— `HAL_GetTick()` 恒返回 0（详见 §5 的第 1 列），
> 时间戳改取 FreeRTOS 那路 tick。**这条是既存的全工程隐患，不在本功能范围内修**，详见 §5 的注。

---

## 1. 背景与目标

为后续用 MATLAB 拟合机械臂的**重力补偿模型**，需要先拿到 J2、J3 两个关节在不同静态姿态下的
「指令 — 实际 — 力矩」配对数据。本工程是 STM32F407 的 RoboMaster 工程（Engineer_arm），
需要把方案文档里的采集链路落到本工程代码中：

```
J2/J3 电机反馈
      │
      ▼
低优先级采集任务（非阻塞）
      │
      ▼
USB CDC 虚拟串口（逐行 CSV 文本）
      │
      ▼
电脑上的 Python 脚本
      │
      ▼
gravity_data/*.csv   →   后续 MATLAB 拟合
```

**成功判据：**

1. 插上 USB 后，电脑出现 COM 口，Python 脚本能持续收到**17 列**的 CSV 行。
2. 采样约 100 Hz，数值物理上合理（手动掰关节，`q_actual` 跟着变）。
3. **采集与 USB 发送绝不阻塞电机控制循环**；运行中拔线、开机不插线，都不许 HardFault。
4. 构建保持 `-Werror` 干净通过。

## 2. 范围

### 本阶段做

- 新增与电机型号无关的采集模块 `modules/data_logger/`。
- 新增一个最低优先级的 FreeRTOS 采集任务。
- 非阻塞 USB 发送：环形缓冲 + 发送完成回调 + 队满丢弃计数。
- 17 列 CSV 行格式（方案文档 §3 的 13 列 + 前馈/积分 4 列，见 §4）。
- 主机端 Python 接收脚本。
- USB 层的就绪判断与空指针保护（见 §6.1）。

### 本阶段明确不做

| 项 | 说明 |
|---|---|
| 静止判定 | `stable` 列硬编码为 `0`。判定逻辑属方案文档 §9.1。 |
| 姿态采集状态机 | 不自动设置目标角度、不自动切换姿态。属方案文档 §9.2。 |
| MATLAB 拟合 / 独立验证 / C 端部署 | 全部属后续阶段。 |
| J4/J5/J6 | 本阶段模型只用 J2、J3。采集时请把末端三个关节固定在**同一姿态**。 |
| `pose_id` 的实际赋值 | 只提供 setter 接口，本阶段没有任何地方调用它，恒为 0。 |

## 3. 现状勘察结论（工程侧事实）

这些是设计开始前已核实的事实，实现阶段不必重新发现：

| 事实 | 位置 |
|---|---|
| 构建用 `Src/` 下的文件，**不是** `Core/Src/` 或 `USB_DEVICE/App/` | [Makefile:39-58](../../../Makefile#L39-L58) |
| `Core/Src/`、`USB_DEVICE/App/` 与 `Src/` 下同名文件**内容完全一致**（是镜像，不参与编译） | `diff -q` 已验证 |
| 编译选项 `-Og -Werror -ffunction-sections`，链接 `-flto --gc-sections -specs=nano.specs` | [Makefile:293](../../../Makefile#L293)、[Makefile:315](../../../Makefile#L315) |
| `C_SOURCES` / `C_INCLUDES` 是**显式列表**，不是通配 | [Makefile:39](../../../Makefile#L39)、[Makefile:230](../../../Makefile#L230) |
| FreeRTOS 堆仅 15360 B（**实测**：实现时抬到 **20480**，见计划 Task 4） | [Inc/FreeRTOSConfig.h:67](../../../Inc/FreeRTOSConfig.h#L67) —— 生效的是根 `Inc/`，**不是** `Core/Inc/` 下的同名副本（后者不参与编译） |
| 现有任务栈（单位是**字**，4 字节）：defaultTask 128、motortask 512、daemontask 128、robottask 1024、uitask 1024、**dmmotor 128**（`dmmotor.c:528`，**实测**补漏） | [Src/freertos.c:106](../../../Src/freertos.c#L106)、[robot_task.h:43-53](../../../application/robot_task.h#L43-L53)、[dmmotor.c:528](../../../modules/motor/DMmotor/dmmotor.c#L528) |
| `MX_USB_DEVICE_Init()` 在 `StartDefaultTask`（Normal 优先级）开头调用 | [Src/freertos.c:125](../../../Src/freertos.c#L125) |
| `USBInit()` / `USBTransmit()` 已存在，但**当前无任何有效调用点**（`HostInit`、`VisionInit` 的调用处都被注释掉了） | [bsp_usb.c:19](../../../bsp/usb/bsp_usb.c#L19)、[bsp_usb.c:28](../../../bsp/usb/bsp_usb.c#L28) |
| 发送完成回调机制已存在且**未被使用**：`CDCInitRxbufferNcallback(tx_cbk, rx_cbk)` | [Src/usbd_cdc_if.c:326](../../../Src/usbd_cdc_if.c#L326) |
| 回调类型：`typedef void (*USBCallback)(uint16_t)` | [Inc/usbd_cdc_if.h:67](../../../Inc/usbd_cdc_if.h#L67) |
| `hUsbDeviceFS` 定义在 `Src/usb_device.c:44`，`Src/usbd_cdc_if.c:110` 里以局部 `extern` 引用 | — |
| `USBD_HandleTypeDef` 有 `__IO uint8_t dev_state`；`USBD_STATE_CONFIGURED == 0x03` | `usbd_def.h:371`、`usbd_def.h:162` |
| J2 = `arm_4310_test`（达妙 DM4310，can1 tx_id 9），J3 = `arm_04_test`（灵足 RS04，can1 tx_id 6） | [gimbal.c:33-72](../../../application/gimbal/gimbal.c#L33-L72) |
| 两个电机实例是 `gimbal.c` 的 `static` 变量 | [gimbal.c:15-16](../../../application/gimbal/gimbal.c#L15-L16) |
| 两个电机都走 SMC，`SMCInstance` 内嵌为 `motor->smc` | [rsmotor.h:134](../../../modules/motor/RSmotor/rsmotor.h#L134) |
| `SMCInstance` 有 `angle_ref` / `speed_ref` 字段 | [smc.h:56-57](../../../modules/algorithm/smc.h#L56-L57) |

### 3.1 与方案文档不一致之处（已与用户确认）

方案文档假定 J2、J3 **都是达妙电机**。本工程实际是 **J2 = 达妙 DM4310，J3 = 灵足 RS04**。
用户已确认按此映射。采集模块因此必须与电机型号无关，由应用层胶水负责取数。

方案文档的另一版本提到 23 列格式；本设计采用随附文档的 **13 列**格式，因为多出来的列需要
J4–J6 编码器关节和 MIT 增益，本工程都没有接线。

> **后续增补（重力补偿落地后）：** 13 列里没有任何一列能反映控制器**内部**在出多大力，
> 于是无法自证重力前馈是否真的生效 —— 前馈接上前后 `tau_fb` 是同一个值（重力总得有人扛，
> 只是从积分项换成了前馈）。为此在 `tau*_fb` 之后插入 4 列：`tau2_ff`、`tau3_ff`
> （前馈指令）、`i2_term`、`i3_term`（SMC 积分项），共 **17 列**。方案文档的 23 列格式
> 仍未采用，理由同上。

## 4. 数据格式

每行 17 列，`\r\n` 结尾：

| # | 列名 | 含义 | 单位 | 本工程取值 |
|---|---|---|---|---|
| 1 | `timestamp_us` | 时间戳（字段名是微秒，实际分辨率 1 ms） | us | `osKernelSysTick() * 1000` **实测** |
| 2 | `pose_id` | 姿态编号 | — | 恒为 0（§2） |
| 3 | `q2_actual` | J2 实际角度 | rad | `arm_4310_test->measure.angle` |
| 4 | `q3_actual` | J3 实际角度 | rad | `arm_04_test->measure.angle` |
| 5 | `dq2_actual` | J2 实际速度 | rad/s | `arm_4310_test->measure.speed` |
| 6 | `dq3_actual` | J3 实际速度 | rad/s | `arm_04_test->measure.speed` |
| 7 | `tau2_fb` | J2 反馈力矩 | N·m | `arm_4310_test->measure.torque` |
| 8 | `tau3_fb` | J3 反馈力矩 | N·m | `arm_04_test->measure.torque` |
| 9 | `tau2_ff` | J2 重力前馈指令 | N·m | `arm_4310_test->smc.ff_torque` |
| 10 | `tau3_ff` | J3 重力前馈指令 | N·m | `arm_04_test->smc.ff_torque` |
| 11 | `i2_term` | J2 SMC 积分项累加值 | N·m | `arm_4310_test->smc.i_term` |
| 12 | `i3_term` | J3 SMC 积分项累加值 | N·m | `arm_04_test->smc.i_term` |
| 13 | `q2_des` | J2 目标角度 | rad | `arm_4310_test->smc.angle_ref` |
| 14 | `q3_des` | J3 目标角度 | rad | `arm_04_test->smc.angle_ref` |
| 15 | `dq2_des` | J2 目标速度 | rad/s | `arm_4310_test->smc.speed_ref` |
| 16 | `dq3_des` | J3 目标速度 | rad/s | `arm_04_test->smc.speed_ref` |
| 17 | `stable` | 是否静止 | — | 恒为 0（§2） |

### 4.0 第 9–12 列（诊断量）为什么存在

前 8 列只有**电机反馈**，看不到控制器内部在算什么。而重力前馈这一项有个性质：它接上之后
`tau_fb` **不会变**——重力矩总得有人扛，接上前是积分项扛，接上后是前馈扛，电机反馈的力矩
是同一个值。所以「前馈到底有没有在出力」光靠 `tau_fb` 是分不出来的，模型对错也自证不了。

第 9–12 列补上这个缺口：

- `tau*_ff` 是 `SMCSetFeedforward` 写进去的**原始请求值**，不含 `smc.c` 内部那次按
  `torque_limit` 的限幅——所以它如实反映模型输出，**包括模型写错时的越界值**（那正是要看的）。
  与同拍的 `tau*_fb` 相减即「模型预测 − 实测载荷」的残差。
- `i*_term` 是积分项**累加值**（已按 `i_limit` 限幅，见 [smc.c:203](../../../modules/algorithm/smc.c#L203)）。
  它贴在 `±i_limit` 上就是积分饱和，说明静态重力矩超过了积分能力 —— 这正是 §9.3「缓慢下沉」
  的判据。前馈接上后它应当退回线性区。

**坐标系一致性：** 四列与 `tau*_fb` 同源（都取自 `motor->smc` 或 `motor->measure`），
因此同坐标系、可直接相减。台架模式（`Ks=Ki=0`）下 `Ki=0` 使 `i*_term` 恒为 0 —— 那是如实
反映，不是没采到。

**顺带修不掉的一个残留：** 这四列由电机任务（1 kHz）写、采集任务（100 Hz）读，是跨任务
无锁读。32 位对齐浮点在 Cortex-M4 上单指令完成，不会读到半个数；与既有的
`smc.angle_ref` / `smc.speed_ref` 读法完全一致。值可能陈旧至上一次控制周期，但两条任务
本来就不同步，这点滞后不影响判读。

> **注（实现期实测，2026-10-09）：本工程的 HAL 时基是坏的，`HAL_GetTick()` 恒返回 0。**
> `Src/stm32f4xx_hal_timebase_tim.c` 把 HAL 时基改成 TIM14 并开了 `TIM8_TRG_COM_TIM14_IRQn`，
> 但该文件里**没有**那个会调 `HAL_IncTick()` 的回调（CubeMX 标准模板里本该有）；
> TIM14 的溢出中断最终被 `bsp/tim/bsp_tim.c` 那份 `HAL_TIM_PeriodElapsedCallback` 接走，
> 而它只转派注册过的 `tim_instance[]`，完全不碰 HAL。链接图上 `.text.HAL_IncTick`
> 落在 `build/ENGINEER.map` 的 "Discarded input sections" 区段内，**全工程零引用方**。
>
> 因此本功能的第 1 列改取 FreeRTOS 那路 tick（`osKernelSysTick()`，频率 =
> `configTICK_RATE_HZ` = 1000，该符号在 ELF 中本就存在）。
>
> **这是既存的全工程隐患，不在本功能范围内修**：全工程 HAL 驱动内部有 256 处 `HAL_GetTick`，
> 恢复 `uwTick` 会一并改变所有 HAL 超时等待的行为（最要紧的是 `HAL_Delay` 会从当前的
> "立即返回"变成"真的阻塞"）。是否修复应由用户在了解全部影响后单独决定。

### 4.1 `*_des` 为什么取 `smc.angle_ref` 而不是 `gimbal_cmd_recv.target_arm_angle[]`

`measure.angle` / `measure.speed` 是**符号翻转之后**的量（SMC 就是拿它们做误差的）。
`gimbal_cmd_recv.target_arm_angle[]` 是**翻转之前**的应用层指令。只要 `motor_reverse_flag`
置位，用后者算 `q_des − q_actual` 就是错的。取 `smc.angle_ref` / `smc.speed_ref` 同时满足：

- 与反馈在**同一坐标系**，误差列有物理意义；
- 对达妙和灵足**取法完全一致**，胶水层不需要知道各自的方向约定。

停止状态下 `DMMotorSMCControl` / `RSMotorSMCControl` 每周期把目标锁到当前角度，
所以那时 `q_des == q_actual` —— 这是**如实反映**，不是 bug。

### 4.2 行宽

最坏情况：`timestamp_us` 10 位 + `pose_id` 5 位 + 14 个宽浮点（如 `-12.570000`，10 字符）
+ 16 个逗号 + `stable` 3 位 + `\r\n` 2 字符 = **176 字节**
（实测渲染：14 个浮点全取 `-12.570000` 得 174 字节，与手算一致）。

因此行缓冲取 **192 字节**（原为 160，加 4 列后放不下）。若 `snprintf` 返回 `>= 192`
（说明实际超了），该条记录**丢弃并计数**，绝不发送被截断的行。

> **`10 字符/浮点`是量程估算，不是 `%.6f` 的数学上界。** 本工程角度、力矩都在 ±18 以内，
> 10 字符（含符号与小数点）覆盖得住；反馈若变成 NaN 或失控的大数会超出该估算 ——
> 那种情况由上面的截断检查兜底，不会发出发行数不对的残缺行。

## 5. 架构

### 5.1 分层

```
┌──────────────────────────────────────────────────────────────┐
│ application/gimbal/gimbal.c                                  │
│   GimbalDataLogTask()      ← 胶水：知道 arm_4310_test/       │
│                                arm_04_test 是哪个关节         │
│   依赖: data_logger.h, bsp_usb.h, gimbal 内的 static 电机实例 │
└───────────────────────────┬──────────────────────────────────┘
                            │  DataLogger_Push(&sample)
                            │  DataLogger_Drain()
┌───────────────────────────▼──────────────────────────────────┐
│ modules/data_logger/       ← 与电机型号无关, 不含 dmmotor.h/  │
│   DataLoggerSample         rsmotor.h                          │
│   环形缓冲 + CSV 格式化 + 丢弃计数                            │
│   依赖: bsp_usb.h  (USBIsReady / USBTransmit)                 │
└───────────────────────────┬──────────────────────────────────┘
                            │  USBTransmit(buf, len)
┌───────────────────────────▼──────────────────────────────────┐
│ bsp/usb/bsp_usb.c                                            │
│   USBIsReady()      ← 新增: 枚举是否完成                      │
│   USBTransmit()     ← 改: 返回值 + 空指针保护                 │
│   依赖: usb_device.h (hUsbDeviceFS), usbd_cdc_if.h           │
└───────────────────────────┬──────────────────────────────────┘
                            │  CDC_Transmit_FS()
┌───────────────────────────▼──────────────────────────────────┐
│ Src/usbd_cdc_if.c  (Cube 生成, 不修改)                        │
│   CDC_TransmitCplt_FS → tx_cbk → DataLogger_OnTxComplete()    │
│   (在 USB 中断上下文执行)                                     │
└──────────────────────────────────────────────────────────────┘
```

`DataLogger_OnTxComplete` 由 `DataLogger_Init` 通过 `USBInit({.tx_cbk = ..., .rx_cbk = NULL})`
注册。**不修改** `Src/usbd_cdc_if.c`。

### 5.2 模块划分与职责

| 单元 | 它做什么 | 怎么用 | 依赖 |
|---|---|---|---|
| `DataLoggerSample` | 一条采样的统一格式 | 调用方填字段后 `Push` | 无 |
| 环形缓冲（`data_logger.c` 内部） | 解耦「格式化」与「USB 占用」 | 无形，隐藏在两个函数后 | 无 |
| `DataLogger_Push` | 格式化成 CSV 入队 | 每采样周期调一次 | 无（不碰 USB） |
| `DataLogger_Drain` | USB 就绪且空闲时提交一行 | 每采样周期调一次 | `bsp_usb.h` |
| `DataLogger_OnTxComplete` | 释放槽位 | USB 回调自动调 | 无 |
| `USBIsReady` / `USBTransmit` | USB 就绪判断与非阻塞发送 | — | `usb_device.h` |
| `GimbalDataLogTask` | 取数 + 组包 | 采集任务每周期调一次 | `gimbal.c` 的静态电机实例 |

每个单元都能在不读其他单元内部实现的情况下理解。

## 6. 详细设计

### 6.1 `bsp/usb` 改动（既有的 bug 修复）

**问题：** [Src/usbd_cdc_if.c:290](../../../Src/usbd_cdc_if.c#L290) 里
`USBD_CDC_HandleTypeDef *hcdc = (USBD_CDC_HandleTypeDef*)hUsbDeviceFS.pClassData;`
之后**没有判空**就直接 `hcdc->TxState`。而 `pClassData` 只在主机完成枚举、
`USBD_CDC_Init` 执行后才由 `USBD_malloc` 分配。`MX_USB_DEVICE_Init()` 只启动外设，
枚举是主机**异步**完成的。因此存在一个窗口 `pClassData == NULL`，此时调用
`CDC_Transmit_FS` 会 HardFault。

**修法：** 在工程自己的 `bsp_usb.c` 里加保护（不碰 Cube 生成的文件）。

`bsp_usb.h`：

```c
/* USB 是否已完成枚举, 可以安全发送。未枚举完成时 USBTransmit 会直接失败返回,
 * 不会解引用空的 pClassData —— 这一点很重要: CDC_Transmit_FS 内部无判空 */
uint8_t USBIsReady(void);

/* 非阻塞发送。
 * @return USBD_OK   已提交(缓冲区在本函数返回后仍被 USB 占用, 直到发送完成回调触发)
 *         USBD_BUSY 上一次传输尚未完成
 *         USBD_FAIL USB 未就绪(未枚举完成 / pClassData 为空)
 * @note 与 CDC_Transmit_FS 一样: 不拷贝数据。调用方必须保证 buffer 在收到
 *       发送完成回调之前不被改写或释放 */
uint8_t USBTransmit(uint8_t *buffer, uint16_t len);
```

`bsp_usb.c`：

```c
/* hUsbDeviceFS 定义在 Src/usb_device.c, 声明方式与 Src/usbd_cdc_if.c:110 保持一致 */
extern USBD_HandleTypeDef hUsbDeviceFS;

uint8_t USBIsReady(void)
{
    return (hUsbDeviceFS.pClassData != NULL) &&
           (hUsbDeviceFS.dev_state == USBD_STATE_CONFIGURED);
}

uint8_t USBTransmit(uint8_t *buffer, uint16_t len)
{
    if (!USBIsReady())
    {
        return USBD_FAIL;   /* 堵住 CDC_Transmit_FS 里 hcdc->TxState 的空指针解引用 */
    }
    return CDC_Transmit_FS(buffer, len);
}
```

`USBTransmit` 由 `void` 改为返回 `uint8_t` 是**源码兼容**的：C 语言允许忽略返回值，
所以 `host_communication.c:73` 与 `master_process.c:152` 那两个（当前未被调用的）
调用点不需要改。

### 6.2 `modules/data_logger/data_logger.h`

```c
#ifndef DATA_LOGGER_H
#define DATA_LOGGER_H

#include <stdint.h>

/* 一条采样记录。字段与 CSV 的 17 列一一对应, 单位见设计文档 §4 */
typedef struct
{
    uint32_t timestamp_us;
    uint16_t pose_id;

    float q2_actual;
    float q3_actual;

    float dq2_actual;
    float dq3_actual;

    float tau2_fb;
    float tau3_fb;

    /* 前馈指令 = 重力模型的输出(smc.ff_torque)。与 tau_fb 相减即模型残差,
     * 是本功能唯一的自证量: 前馈生效前后 tau_fb 是同一个值 */
    float tau2_ff;
    float tau3_ff;

    /* 积分项累加值(smc.i_term, 已按 i_limit 限幅)。贴在 ±i_limit 上即积分饱和 */
    float i2_term;
    float i3_term;

    float q2_des;
    float q3_des;

    float dq2_des;
    float dq3_des;

    uint8_t stable;
} DataLoggerSample;

typedef struct
{
    uint32_t sent;    /* 已提交给 USB 的行数(含表头) */
    uint32_t dropped; /* 因环形缓冲满 或 格式化截断 而丢弃的行数 */
} DataLogger_Stats_s;

/* 注册 USB 发送完成回调并预装表头行。默认使能。放在采集任务开头调用。 */
void DataLogger_Init(void);

/* 开关采集。关闭时 Push 直接返回且不计数, 队列中已有数据继续由 Drain 排空;
 * 开关不影响环形索引, 因此与在途传输不冲突。默认开(Init 里置位)。 */
void DataLogger_SetEnable(uint8_t on);

/* 姿态编号(第一阶段无人调用, 恒为 0) */
void DataLogger_SetPoseId(uint16_t pose_id);
uint16_t DataLogger_GetPoseId(void);

/* 非阻塞入队。格式化成一行 CSV 写进空闲槽位; 缓冲满则丢弃并累加 dropped。 */
void DataLogger_Push(const DataLoggerSample *s);

/* 非阻塞提交。USB 就绪且空闲时提交队首一行。 */
void DataLogger_Drain(void);

/* 由 USB 发送完成回调调用(中断上下文)。释放正在传输的槽位。
 * ! 签名必须与 Inc/usbd_cdc_if.h:67 的 USBCallback = void (*)(uint16_t) 一致,
 *   写成 void(void) 会导致函数指针类型不匹配、编译失败 */
void DataLogger_OnTxComplete(uint16_t len);

void DataLogger_GetStats(DataLogger_Stats_s *out);

#endif /* DATA_LOGGER_H */
```

注：函数名用 `DataLogger_Push` 而非方案文档的 `DataLogger_SendSample`，因为发送已经
是延迟的，`Send` 这个名字会误导。

### 6.3 环形缓冲与并发模型

```c
#define LOGGER_RING_SLOTS 8
#define LOGGER_LINE_SIZE  160

static char     slots[LOGGER_RING_SLOTS][LOGGER_LINE_SIZE]; /* 1280 B */
static uint16_t slot_len[LOGGER_RING_SLOTS];

static volatile uint8_t head;     /* 下一个可写槽位 */
static volatile uint8_t tail;     /* 队首(可能是待发, 也可能正在传输) */
static volatile uint8_t tx_busy;  /* 1 = USB 正在占用 slots[tail] */
static uint8_t enabled;
static uint16_t pose_id;
static DataLogger_Stats_s stats;
```

**容量：** 环形缓冲牺牲一个槽做「满/空」区分，可用 **7** 槽。100 Hz 下 7 槽 = 70 ms 的
缓冲深度，足以吸收 USB 主机端的抖动。

**生产者 / 消费者：**

| 函数 | 执行上下文 |
|---|---|
| `DataLogger_Push` | 采集任务（`StartDATALOGTASK`） |
| `DataLogger_Drain` | 采集任务（同上，同一次循环内） |
| `DataLogger_OnTxComplete` | **USB 中断上下文** |

`Push` 与 `Drain` 在同一个任务里，彼此之间不存在竞争。任务与中断之间共享的只有
`tail` 和 `tx_busy` 这一对，用**无锁**单生产者/单消费者方式处理：

```c
void DataLogger_OnTxComplete(void)
{
    tail = (uint8_t)((tail + 1) % LOGGER_RING_SLOTS);
    __DMB();            /* 保证 tail 的更新先于 tx_busy 对任务可见 */
    tx_busy = 0;
}
```

中断里**先写 `tail` 再清 `tx_busy`**，配合 `__DMB()`，任务侧只要读到 `tx_busy == 0`
就一定能看到正确的 `tail`。因此**全程不需要 `__disable_irq()`** —— 这一点是刻意的：
采集任务优先级最低，任何形式的关中断都可能扰动 1 kHz 的电机控制时序。

```c
void DataLogger_Push(const DataLoggerSample *s)
{
    if (!enabled || s == NULL) return;

    if ((uint8_t)((head + 1) % LOGGER_RING_SLOTS) == tail)
    {
        stats.dropped++;                 /* 队满, 丢弃, 绝不阻塞 */
        return;
    }

    int len = snprintf(slots[head], LOGGER_LINE_SIZE,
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
        stats.dropped++;                 /* 截断: 宁可丢, 不发行数不对的残缺行 */
        return;
    }

    slot_len[head] = (uint16_t)len;
    head = (uint8_t)((head + 1) % LOGGER_RING_SLOTS);
}

void DataLogger_Drain(void)
{
    /* 刻意不检查 enabled: 关闭采集后仍要把队列里已有数据排空 */
    if (tx_busy)  return;                /* USB 仍占用 slots[tail] */
    if (head == tail) return;            /* 空 */

    if (USBTransmit((uint8_t *)slots[tail], slot_len[tail]) == USBD_OK)
    {
        tx_busy = 1;                     /* 槽位所有权交给 USB, tail 暂不推进 */
        stats.sent++;
    }
    /* USBD_BUSY / USBD_FAIL: 本次不提交, 下个周期重试。不计入 dropped ——
     * 丢弃只由 Push 的队满/截断产生, 保持计数语义单一 */
}
```

**表头：** `DataLogger_Init()` 把表头当作一条普通记录预装进第 0 槽，把 `head` 置 1。
不需要任何特判逻辑。Python 侧本来就会跳过 `timestamp_us,` 开头的行并自己写表头，
C 端的表头主要是给 `screen`/串口助手调试用的。

**使能开关：** 关闭时 `Push` 直接返回且**不计数**，队列中已有的数据仍由 `Drain` 排空
（所以 `Drain` 不检查 `enabled`，见上面代码）。开关**不动环形索引** —— 这一点是刻意的：
若 `SetEnable(0)` 把 `head`/`tail` 归零，而此时恰有一次传输在途，`OnTxComplete` 醒来仍会执行
`tail = (tail + 1) % N`，索引随即错位，`Drain` 会去发送一个从未写过的槽位。
`DataLogger_Init()` = 注册回调 + 预装表头 + 置使能。

**栈与堆：** 槽位与长度表是 `static`（进 `.bss`，1280 B + 16 B），不吃 FreeRTOS 堆。
新任务栈 **2048 B（512 字，不是设计时以为的 1024 B —— `osThreadDef` 末参单位是字）** 从堆里出；
堆同时由 15360 抬到 20480。

### 6.4 应用层胶水 `GimbalDataLogTask`

放在 `gimbal.c` 里，因为 `arm_4310_test`、`arm_04_test` 是本文件的 `static` 变量。

```c
void GimbalDataLogTask(void)
{
    /* USB 未枚举完成时不采样: 否则环形缓冲会先攒满 70ms 陈旧数据,
     * 等主机连上再一次性倒出去 */
    if (!USBIsReady()) return;

    DataLoggerSample s;
    /* 实测: 本工程的 HAL 时基是坏的 —— 时基回调缺失, uwTick 全工程零调用者,
     * HAL_GetTick() 恒返回 0. 改用 FreeRTOS 那路 tick(CMSIS-RTOS v1 的
     * osKernelSysTick, 频率 = configTICK_RATE_HZ = 1000), 分辨率 1 ms */
    s.timestamp_us = osKernelSysTick() * 1000U;
    s.pose_id      = DataLogger_GetPoseId();

    /* J2 = 达妙 DM4310 */
    s.q2_actual  = arm_4310_test->measure.angle;
    s.dq2_actual = arm_4310_test->measure.speed;
    s.tau2_fb    = arm_4310_test->measure.torque;
    s.q2_des     = arm_4310_test->smc.angle_ref;
    s.dq2_des    = arm_4310_test->smc.speed_ref;

    /* J3 = 灵足 RS04 */
    s.q3_actual  = arm_04_test->measure.angle;
    s.dq3_actual = arm_04_test->measure.speed;
    s.tau3_fb    = arm_04_test->measure.torque;
    s.q3_des     = arm_04_test->smc.angle_ref;
    s.dq3_des    = arm_04_test->smc.speed_ref;

    /* 前馈指令与积分项(见 §4.0)。取自 motor->smc, 与上面同坐标系,
     * 可直接与 tau*_fb 相减 */
    s.tau2_ff = arm_4310_test->smc.ff_torque;
    s.tau3_ff = arm_04_test->smc.ff_torque;
    s.i2_term = arm_4310_test->smc.i_term;
    s.i3_term = arm_04_test->smc.i_term;

    s.stable = 0;   /* 第一阶段不做静止判定, 见设计文档 §2 */

    DataLogger_Push(&s);
    DataLogger_Drain();
}
```

`gimbal.h` 增加 `void GimbalDataLogTask(void);` 声明。

### 6.5 任务注册 `application/robot_task.h`

```c
osThreadId dataLogTaskHandle;

void StartDATALOGTASK(void const *argument);

/* OSTaskInit() 内, 与其它任务并列: */
osThreadDef(datalogtask, StartDATALOGTASK, osPriorityLow, 0, 512);   /* 512 字 = 2048 B */
dataLogTaskHandle = osThreadCreate(osThread(datalogtask), NULL);

__attribute__((noreturn)) void StartDATALOGTASK(void const *argument)
{
    DataLogger_Init();   // 注册 USB 发送完成回调 + 预装表头
    LOGINFO("[freeRTOS] DataLog Task Start, free heap = %u",
            (unsigned int)xPortGetFreeHeapSize());
    for (;;)
    {
        GimbalDataLogTask();   // 100Hz
        osDelay(10);
    }
}
```

**优先级 `osPriorityLow`**：低于 Normal 的 motortask 与 robottask，不可能拖慢控制。

**栈 2048 B = 512 字（不是 4096 B，也不是设计初稿写的 1024 B）**：`osThreadDef` 的末参单位是
**字**不是字节，它被原样传给 `xTaskCreate` 的 `usStackDepth`（`task.h:275`），中间不除以
`sizeof(StackType_t)` —— 所以 512 字 = 2048 B，写 1024 会变成 4096 B 直接撑爆堆。给到 2 KB 是因为
每个周期要格式化 14 个浮点，newlib 的浮点 printf 栈开销不小；且本工程没开
`configCHECK_FOR_STACK_OVERFLOW`，栈溢出不会报错、只会静默踩内存。

**顺序安全性：** `defaultTask`（Normal）在让出前会先跑完 `MX_USB_DEVICE_Init()`；
而本任务（Low）优先级更低，必然后跑。何况 `USBIsReady()` 与 `USBTransmit()`
的双重判断已经兜底，即使顺序不成立也只是不发送，不会 HardFault。

### 6.6 构建系统 `Makefile`

三处改动：

```make
# C_SOURCES 中按字母序插入(modules/algorithm/ 之后, modules/bluetooth/ 之前)
modules/data_logger/data_logger.c \

# C_INCLUDES 中新增
-Imodules/data_logger \

# LDFLAGS 中新增(见 §7.1)
LDFLAGS = $(MCU) -specs=nano.specs -u _printf_float -T$(LDSCRIPT) ...
```

### 6.7 主机端 `tools/record_data.py`

基于方案文档 §7 的脚本，改动：

- `argparse`：`--port`（必填）、`--baud`（默认 115200）、`--outdir`（默认 `gravity_data`）、
  `--duration`（可选，秒；缺省则跑到 Ctrl+C）。
- 保留 17 列 `FIELDNAMES` 与 `utf-8-sig` 编码（Excel 友好）。
- 跳过 `timestamp_us,` 开头的行（C 端表头）与空行，计入 `lines_skipped`。
- 字段数不等于 17 的行：打印并计入 `bad_lines`，**不写文件**。
- 每 10 行 `flush()` 一次（保留方案文档的做法，断电最多丢 10 行）。
- 退出时打印汇总：`rows_written` / `lines_skipped`（表头与空行）/ `bad_lines`（列数不对）
  / 平均速率（Hz）。

## 7. 关键决策与理由

### 7.1 `-u _printf_float`（必须加）

**问题：** [Makefile:315](../../../Makefile#L315) 用了 `-specs=nano.specs`，但**没有**
`-u _printf_float`。newlib-nano 的浮点 printf 是空壳，`%f` **什么都不输出**。
方案文档的 `snprintf(... "%.6f" ...)` 会产生浮点列全空的行；Python 的 `split(",")`
仍然得到 17 个字段（空字符串），所以**静默失败**，只有到 MATLAB 里才会暴露。

**代价：** 链接进浮点 printf 支持，flash 增加约 1.5–3 KB。当前占用 1 MB 的 6.68%，
余量充足。CPU 上每行 10 个 `%f` 约 0.3–0.8 ms，发生在**最低优先级**任务上，
可以接受（实现后实测确认）。

**副作用（需知悉）：** 这是全局行为变更 —— 工程里既有的
`LOGERROR("[freeRTOS] INS Task is being DELAY! dt = [%f]", &ins_dt)`
之类调用目前打印的是 `[]`，改动后会打印真实数值。这是修复，但要知情。

### 7.2 环形缓冲 + 发送完成回调（而非单缓冲直接发）

`CDC_Transmit_FS` 把调用方的指针**不拷贝**地交给 USB 协议栈，直到发送完成回调触发前
都一直在引用它。方案文档 §5 的「基础示例」用单个 `static char tx_line`，在 100 Hz 下
下一次 `snprintf` 就会破坏正在传输的数据 —— 文档自己也警告了这一点。

**备选（已否决）：** 双缓冲乒乓。状态少一半，但**仍然**需要发送完成回调（否则缓冲照样
被踩），所以几乎没省下什么，却让突发丢包率翻倍。

### 7.3 一个任务，不是两个

方案文档 §6 建议「采样与 USB 发送拆成两个任务」。100 Hz 下环形缓冲已经把 USB 中断和
生产者解耦，再开一个任务只是多占 15 KB 堆里的 1 KB 和一次上下文切换，没有收益。YAGNI。

### 7.4 就绪判断放在 `bsp_usb.c`

放在 `bsp_usb.c` 而非 `data_logger.c`，因为：

- 它修的是一个**既有 latent bug**（`CDC_Transmit_FS` 无判空），所有调用方都受益；
- `data_logger` 因此不必 include USB 相关头文件，保持干净。

## 8. 测试与验证

### 8.1 构建

```
export PATH="/d/msys2/ucrt64/bin:$PATH" && make -j8
```

必须 `-Werror` 零警告通过。记录 flash / RAM 占用，与改动前对比
（改动前：FLASH ~70040 B / 6.68%，RAM 33856 B / 25.83%）。

*knowhow：* `make` 只有在 `/d/msys2/ucrt64/bin` 在 PATH 上时才能工作，否则 `cc1.exe`
会**静默**失败，表现为「无任何编译器输出的 Error 1」，看起来像工具链坏了。

### 8.2 符号检查

因为 `-Wl,--gc-sections` 会裁掉未被引用的段，必须查**目标文件**而不是只看链接通过：

```
nm build/data_logger.o | grep DataLogger
```

应能看到 `Push` / `Drain` / `OnTxComplete` / `Init` / `SetEnable` / `SetPoseId` /
`GetStats`。同时确认 `build/usbd_cdc_if.o` 里 `CDC_Transmit_FS` 存在。

### 8.3 堆余量

**实测：这一步不能靠读打印。** `-DDISABLE_LOG_SYSTEM` 把 `LOGINFO` 展开成了空，`StartDATALOGTASK`
里那句 `xPortGetFreeHeapSize()` 一行都不会输出 —— 要看只能用 J-Link 读变量。

静态账（`osThreadDef` 末参单位是**字**，×4 = 字节）：原有 6 个动态任务栈共 2944 字 = **11776 B**，
新增 `datalogtask` 512 字 = 2048 B，7 个动态任务共 3456 字 = **13824 B**；加 7 个 TCB
（实测 `TCB_t` ≈ 100 B）与 heap_4 的 14 个 8 B 块头，合计约 15.0 KB。堆抬到 20480 后余
**约 5.5–5.7 KB**。Idle 任务走 `configSUPPORT_STATIC_ALLOCATION` 静态分配，**不占这个堆**。

所以**不需要**降栈。运行时若堆真的不够，表现是 `xTaskCreate` **静默失败** —— `osThreadCreate`
返回 `NULL`，任务压根不启动，既不报错也不崩，症状就是"电脑上一行数据都收不到"。
反过来说，"台架能收到 17 列数据"本身就是堆够用的充分证据。

### 8.4 链路验证（台架）

1. 把 J4/J5/J6 固定在**同一姿态**。
2. 插 USB，在设备管理器确认出现 COM 口。
3. `py tools/record_data.py --port COMx`
4. 检查：持续收到数据、**每行 17 列**、速率约 100 Hz。
5. **数值合理性：** 手动缓慢掰动 J2 或 J3，确认对应的 `q_actual` 跟着变化，
   且 `q_actual` 与 `q_des` 在稳定后接近。
6. 停止采集，抽查时间戳单调递增、速度在静止时接近 0。

### 8.5 安全测试（本阶段最重要的测试）

| 测试 | 期望 |
|---|---|
| 运行中**拔掉** USB 线 | 不 HardFault；电机控制不受影响；`dropped` 持续增长 |
| **不插线开机** | 不 HardFault；采集任务空转；电机控制正常 |
| 拔线后**重新插上** | 干净恢复发送（不要求续传） |
| 主机端不读取（只插不跑脚本） | `CDC_Transmit_FS` 返回 BUSY → `Drain` 一直重试 → 队满后 `Push` 丢弃计数增长，**不阻塞** |

判定 HardFault 的方法：观察是否死机 / 用调试器看是否停在 `HardFault_Handler`。
同时用 `LOGERROR` 的「Task is being DELAY!」检查电机任务未被拖慢。

### 8.6 主机脚本

- `--duration 5` 跑一轮，确认文件生成、列数正确、汇总统计合理。
- 故意喂入一行 12 列的数据（可手动改一行），确认脚本计入 `bad_lines` 而非写坏文件。

## 9. 风险与注意事项

1. **`tau*_fb` 不等于纯重力矩。** 方案文档 §3 已警告：MIT 位置控制下，反馈力矩会混入
   位置误差项、控制器弹性项、摩擦、减速机构与零点偏置。**不能未经验证就把 `tau*_fb`
   当作训练标签。** 必须先分析数据再决定标签怎么生成。
2. **达妙与灵足的 `measure.torque` 需要实测对齐。** 两者量纲都是 N·m，但零点与符号
   约定是各自协议决定的，必须实测确认（例如：让 J3 承载已知负载，看 `tau3_fb` 的
   符号与大小）。
3. **第一阶段没有重力前馈。** 恒定重力矩全靠 SMC 的积分项顶（`i_limit = 2.5 N·m`）。
   若某轴静态重力矩超过 2.5 N·m，电机会缓慢下沉 —— 下沉过程的 `tau_fb` 不是静态值，
   这类样本在拟合前必须剔除。
4. **`-u _printf_float` 是全局行为变更**，见 §7.1。
5. **重复目录树。** `Core/Src/`、`USB_DEVICE/App/` 与 `Src/` 下同名文件内容一致，
   但**只有 `Src/` 参与编译**。只改 `Src/`。另：
   [bsp_usb.h:5](../../../bsp/usb/bsp_usb.h#L5) 已警告 `usbd_cdc_if.c` 被本工程改过，
   一旦用 CubeMX 重新生成就会被覆盖 —— 本设计刻意**不修改**该文件（回调注册走
   `CDCInitRxbufferNcallback` 这个既有接口），以规避这个风险。
6. **CPU 开销需实测。** §7.1 的 0.3–0.8 ms/行是估算值。若实测超出预期，
   退路是把 `%.6f` 降到 `%.3f`（rad 量程 ±12.57 下 0.001 分辨率对拟合足够），
   或改用手写定点格式化函数以完全摆脱浮点 printf。

## 10. 后续阶段（不在本 spec 范围内）

按方案文档 §9，依次为：静止判定 → 姿态采集状态机 → 数据质量分析 → MATLAB 拟合
→ 独立验证 → C 端部署。本设计的 `pose_id` setter、`stable` 列与 `DataLogger_Stats_s`
已为第一阶段之后留好接口。
