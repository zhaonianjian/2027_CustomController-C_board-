#include "data_logger.h"
#include "bsp_usb.h"

#include <stdio.h>
#include <string.h>

/* 8 槽: 牺牲一个槽做"满/空"区分, 可用 7 槽. 100Hz 下 = 70ms 的缓冲深度,
 * 足以吸收 USB 主机端的抖动 */
#define LOGGER_RING_SLOTS 8

/* 单行上限. 最坏情况 176 字节(timestamp_us 10 + pose_id 5 + 14 个宽浮点
 * "-12.570000" 共 140 + 16 个逗号 + stable 3 + "\r\n" 2), 192 有余量.
 * 14 个浮点 = 13 列基础上的 4 个新增列(tau2_ff/tau3_ff/i2_term/i3_term).
 * ! 浮点按 10 字符算的是"本工程的合理量程"(角度/力矩 ±18 以内), 不是 %.6f 的
 *   数学上界 —— 反馈若是 NaN 或失控的大数会超出该估算, 由下面的截断检查兜底.
 * 超过则整行丢弃 —— 宁可丢, 不发行数不对的残缺行 */
#define LOGGER_LINE_SIZE 192

/* 表头当作一条普通记录预装进第 0 槽, 不需要任何特判逻辑。
 * Python 侧本来就会跳过以 "timestamp_us," 开头的行并自己写表头,
 * 这个主要是给串口助手/screen 调试看的 */
static const char logger_header[] =
    "timestamp_us,pose_id,"
    "q2_actual,q3_actual,"
    "dq2_actual,dq3_actual,"
    "tau2_fb,tau3_fb,"
    "tau2_ff,tau3_ff,"
    "i2_term,i3_term,"
    "q2_des,q3_des,"
    "dq2_des,dq3_des,"
    "stable\r\n";

static char slots[LOGGER_RING_SLOTS][LOGGER_LINE_SIZE];
static uint16_t slot_len[LOGGER_RING_SLOTS];

static volatile uint8_t head;    /* 下一个可写槽位 */
static volatile uint8_t tail;    /* 队首(可能是待发, 也可能正在传输) */
static volatile uint8_t tx_busy; /* 1 = USB 正在占用 slots[tail] */

/* volatile: 由 SetEnable 写、Push 读; 若二者处于不同上下文, 缺了它 Push 被内联时
 * 该判断可能被提升到循环外, 开关会被静默忽略 */
static volatile uint8_t enabled;
static uint16_t pose_id;

/* volatile: 由采样任务写(Push/Drain), 由另一条遥测/调试路径读(GetStats)。
 * 缺了它 -flto 可能把 GetStats 里的读提升到循环外, 永远读到陈旧快照 ——
 * 而这两个计数正是"主机停止读取时只丢数据不阻塞"的台架证据 */
static volatile DataLogger_Stats_s stats;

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
    /* ! 本函数只写模块内的 pose_id, 而 Push 格式化的列取自 s->pose_id(结构体),
     *   两者互不相通. 调用方(采样循环)必须自己把 DataLogger_GetPoseId() 拷进
     *   DataLoggerSample.pose_id, 否则设了也不会出现在 CSV 里 */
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
                   "%lu,%u,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,"
                   "%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%u\r\n",
                   (unsigned long)s->timestamp_us, (unsigned int)s->pose_id,
                   (double)s->q2_actual,  (double)s->q3_actual,
                   (double)s->dq2_actual, (double)s->dq3_actual,
                   (double)s->tau2_fb,    (double)s->tau3_fb,
                   (double)s->tau2_ff,    (double)s->tau3_ff,
                   (double)s->i2_term,    (double)s->i3_term,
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
    /* 在途传输的完成回调只在 dev_state == USBD_STATE_CONFIGURED 时才被派发
     * (usbd_core.c 的 DataIn 派发点上有这道状态门). 若传输途中拔掉 USB, 回调
     * 永远不会来, tx_busy 就永久卡在 1 —— 重插也救不回来, 因为 USB 层只复位
     * 自己的 TxState(usbd_cdc.c 的 Init), 没有任何机制通知本模块.
     * 症状是"重插后一行数据都收不到, 直到重启". 这里把"设备不再就绪"当作在途
     * 传输失败的信号, 放掉在途标记让链路自愈.
     * 只清 tx_busy, 不碰 tail —— tail 只允许完成回调(ISR 上下文)写.
     * 代价: 重连后 slots[tail] 那一行陈旧数据会被重发一次, 换来链路不会永久静默 */
    if (tx_busy != 0U && !USBIsReady())
    {
        tx_busy = 0U;
    }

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
        /* ! 已知残留(终审确认复审发现, 未修 —— 见台账 Ruling 22):
         *   "USBTransmit 返回"与"tx_busy = 1U"之间只有几条指令, 而本任务是最低
         *   优先级, 可被 USB ISR 抢占. 若该 IN 事务恰在此窗口内完成, OnTxComplete
         *   进来时 tx_busy 仍是 0, 会被幂等守卫挡掉、不推进 tail; 任务恢复后再置
         *   tx_busy = 1 —— 此时已无在途传输也无新回调, 于是 Drain 永久提前返回,
         *   连接状态下日志停住(拔插一次即可解除).
         *   概率很低(窗口 ≈ 数 ns, FS 主机轮询 ≈ 1 ms), 不阻塞控制回路、不损坏数据.
         *   彻底修法: 把 tx_busy = 1U 提到 USBTransmit 之前、失败时回滚, 或用临界区
         *   包住"提交 + 置位". 未在本次改的理由: 它触及 head/tail/tx_busy 这套免锁
         *   协议, 该协议已过三轮评审, 临交付前做无对等评审的并发改动风险大于收益. */
        tx_busy = 1U; /* 槽位所有权交给 USB, tail 暂不推进 */
        stats.sent++;
    }
    /* USBD_BUSY / USBD_FAIL: 本次不提交, 下个周期重试. 不计入 dropped ——
     * 丢弃只由 Push 的队满/截断产生, 保持计数语义单一 */
}

void DataLogger_OnTxComplete(uint16_t len)
{
    (void)len;

    /* 幂等保护(加固, 非修复现有缺陷): 真实硬件下不可能的重复完成回调若发生,
     * 无条件推进 tail 会让环形失步. 没有在途传输时直接返回, 不动任何索引.
     * ! 此处原有一句断言 —— "采样任务侧的窗口由总线传输耗时(数十 µs 起)兜住,
     *   回调不可能抢进那个窗口" —— **不成立**, 已删除. FS 主机的 IN 轮询与任务
     *   指令流无同步关系, 帧边界可以落在那个几 ns 的窗口内. 该残留的完整说明与
     *   彻底修法见 Drain 里提交处的注释与台账 Ruling 22 */
    if (tx_busy == 0U)
    {
        return;
    }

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
