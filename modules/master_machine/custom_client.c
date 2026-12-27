/**
 * @file custom_client.c
 * @brief 自定义客户端 USB CDC 二进制通信 (0xAC 帧), 协议见 custom_client.h
 */
#include "custom_client.h"
#include "bsp_usb.h"
#include "crc16.h"

#include <string.h>

/* USB 接收原始缓冲指针 (由 USBInit 返回, 内容在 rx_cbk 里消费) */
static uint8_t *raw_rx_buffer;

/* ---- 发送 ---------------------------------------------------- */
static CustomClient_TxData_s tx_data;        /* 最近一次 Send 的数据 */
static CustomClient_TxFrame_s tx_frame;      /* 交给 USB 的在途帧, 发送完成前不得改写 */
static volatile uint8_t tx_pending;          /* 1 = 有新数据待发 (被忙/未就绪挡住) */
static volatile uint8_t tx_busy;             /* 1 = USB 正在占用 tx_frame */

/* ---- 接收 ---------------------------------------------------- */
static uint8_t rx_buf[CUSTOM_CLIENT_RX_FRAME_SIZE]; /* 逐字节组帧缓冲 */
static uint16_t rx_idx;                             /* 已收字节数, 0 = 等帧头 */
static volatile CustomClient_RxData_s rx_data;
static volatile uint8_t rx_updated;

static void CustomClient_OnTxComplete(uint16_t len)
{
    (void)len;
    tx_busy = 0U; /* 释放 tx_frame */
}

static void CustomClient_OnRx(uint16_t len)
{
    if (raw_rx_buffer == NULL)
    {
        return;
    }

    for (uint16_t i = 0U; i < len; i++)
    {
        uint8_t byte = raw_rx_buffer[i];

        if (rx_idx == 0U)
        {
            /* 等帧头: 帧头之前的垃圾字节直接丢掉 */
            if (byte == CUSTOM_CLIENT_HEADER)
            {
                rx_buf[rx_idx++] = byte;
            }
            continue;
        }

        rx_buf[rx_idx++] = byte;
        if (rx_idx < CUSTOM_CLIENT_RX_FRAME_SIZE)
        {
            continue;
        }

        /* 收满一整帧 */
        {
            CustomClient_RxFrame_s frame;
            memcpy(&frame, rx_buf, sizeof(frame));
            rx_idx = 0U;

            if (crc_16((const uint8_t *)&frame.data, (uint16_t)sizeof(frame.data)) == frame.crc16)
            {
                rx_data = frame.data;
                rx_updated = 1U;
            }
            /* CRC 不过: 丢弃这一帧, 状态机已复位到等帧头 */
        }
    }
}

void CustomClient_Init(void)
{
    USB_Init_Config_s conf = {
        .tx_cbk = CustomClient_OnTxComplete,
        .rx_cbk = CustomClient_OnRx,
    };

    raw_rx_buffer = USBInit(conf);

    tx_pending = 0U;
    tx_busy = 0U;
    memset(&tx_data, 0, sizeof(tx_data));
    memset(&tx_frame, 0, sizeof(tx_frame));

    rx_idx = 0U;
    rx_updated = 0U;
    memset((void *)&rx_data, 0, sizeof(rx_data));
    memset(rx_buf, 0, sizeof(rx_buf));

    /* 预热 crc16 查找表: 避免第一次在 USB 中断里做表初始化 */
    (void)crc_16((const uint8_t *)&tx_data, 0U);
}

void CustomClient_Poll(void)
{
    /* 拔线自愈: 传输途中掉线, 完成回调不会再来, tx_busy 会永久卡 1.
     * 设备不再就绪时放掉在途标记, 重插后可继续发送 */
    if (tx_busy != 0U && !USBIsReady())
    {
        tx_busy = 0U;
    }

    if (tx_pending == 0U || tx_busy != 0U)
    {
        return;
    }

    tx_frame.header = CUSTOM_CLIENT_HEADER;
    tx_frame.data = tx_data;
    tx_frame.crc16 = crc_16((const uint8_t *)&tx_frame.data, (uint16_t)sizeof(tx_frame.data));

    /* 先置 tx_busy 再提交: 若完成回调极快、在 USBTransmit 返回前就执行,
     * 它看到的是 1 并清 0; 不会出现"回调先清、返回后才置 1"导致永久忙 */
    tx_busy = 1U;
    if (USBTransmit((uint8_t *)&tx_frame, (uint16_t)sizeof(tx_frame)) == USBD_OK)
    {
        tx_pending = 0U;
    }
    else
    {
        tx_busy = 0U; /* USBD_BUSY / USBD_FAIL: 保留 pending, 下个周期重试 */
    }
}

void CustomClient_Send(const CustomClient_TxData_s *data)
{
    if (data != NULL)
    {
        tx_data = *data;
        tx_pending = 1U;
    }
    CustomClient_Poll();
}

uint8_t CustomClient_GetRxData(CustomClient_RxData_s *out)
{
    uint8_t updated;
    uint32_t primask;

    if (out == NULL)
    {
        return 0U;
    }

    primask = __get_PRIMASK();
    __disable_irq();
    updated = rx_updated;
    *out = (CustomClient_RxData_s)rx_data;
    rx_updated = 0U;
    __set_PRIMASK(primask);

    return updated;
}
