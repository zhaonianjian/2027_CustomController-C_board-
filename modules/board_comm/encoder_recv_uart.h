/**
 * @file encoder_recv_uart.h
 * @brief 编码器角度接收的 UART 胶水层（DMA + IDLE，经 bsp/usart）
 */
#ifndef ENCODER_RECV_UART_H
#define ENCODER_RECV_UART_H

#include "main.h"

/**
 * @brief 在指定串口上启动编码器角度接收
 *
 * @param huart C 板 4pin UART2 对应的 USART1 句柄（PB7 RX / PA9 TX）
 *
 * @note 该串口会被注册到 bsp/usart，独占使用；同一 handle 不能再注册其它模块。
 */
void EncoderRecvUartInit(UART_HandleTypeDef *huart);

#endif /* ENCODER_RECV_UART_H */
