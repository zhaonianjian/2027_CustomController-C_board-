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
