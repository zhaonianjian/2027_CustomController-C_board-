/**
 * @file encoder_recv_uart.c
 * @brief 编码器角度接收的 UART 胶水层
 *
 * 用 bsp/usart 的 DMA + IDLE 接收：每次中断把本批收到的字节逐字节喂给
 * encoder_recv 的状态机。16 字节/帧、500Hz，DMA 缓冲 64 字节足够。
 */
#include "encoder_recv_uart.h"
#include "encoder_recv.h"
#include "bsp_usart.h"

#define ENC_RECV_DMA_BUFF_SIZE 64U /* 至少容纳两帧，给调度抖动留余量 */

static void EncoderRecvUsartCallback(USARTInstance *_instance)
{
    uint16_t n = _instance->recv_len;

    if (n > _instance->recv_buff_size)
    {
        n = _instance->recv_buff_size;
    }

    for (uint16_t i = 0; i < n; i++)
    {
        EncoderRecvFeed(_instance->recv_buff[i]);
    }
}

void EncoderRecvUartInit(UART_HandleTypeDef *huart)
{
    EncoderRecvInit();

    USART_Init_Config_s conf = {
        .recv_buff_size = ENC_RECV_DMA_BUFF_SIZE,
        .usart_handle = huart,
        .module_callback = EncoderRecvUsartCallback,
        .id = &enc_angles,
    };

    USARTRegister(&conf);
}
