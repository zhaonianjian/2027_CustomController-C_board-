/**
 * @file encoder_recv.h
 * @brief 板间 UART 编码器角度接收协议（纯逻辑，不依赖 HAL）
 *
 * 与发送端（自定义板 USART3 @115200）协议一致：
 *   's'(0x73) | len(=12) | 3 个 float 共 12 字节（小端，弧度） | crc8 | 'e'(0x65)
 *
 * 本文件只管帧解析；串口注册/接收在 encoder_recv_uart.c 里。
 */
#ifndef ENCODER_RECV_H
#define ENCODER_RECV_H

#include <stdint.h>

#define ENC_RECV_HEADER   's' /* 帧头 0x73 */
#define ENC_RECV_TAIL     'e' /* 帧尾 0x65 */
#define ENC_RECV_OFFSET   4   /* 's' + len + crc8 + 'e' */
#define ENC_RECV_DATA_MAX 60  /* 数据段最大长度，与发送端 BOARD_COMM_MAX_BUFFSIZE 对应 */

/* 与发送端完全一致的负载结构体（pack(1)，小端）
 * 单位是**弧度**（0~2π），不是度。 */
#pragma pack(1)
typedef struct
{
    float angle_rad[3]; /* 3 路编码器角度，单位：弧度，0~2π */
} EncoderAngles;
#pragma pack()

extern EncoderAngles enc_angles;
extern volatile uint8_t enc_angles_updated;

/* 调试计数（只增不减，EncoderRecvInit 时清零），用于在调试器里定位链路断点：
 *   enc_rx_bytes == 0            -> 串口/DMA 根本没收到字节
 *   bytes 在涨但 frames_ok == 0  -> 收到了，但波特率/接线/协议不对
 *   frames_ok 在涨但角度全 0     -> 发送端编码器读数本身是 0
 */
extern volatile uint32_t enc_rx_bytes;
extern volatile uint32_t enc_rx_frames_ok;
extern volatile uint32_t enc_rx_crc_fail;
extern volatile uint32_t enc_rx_tail_fail;
extern volatile uint32_t enc_rx_len_fail;

/**
 * @brief 清空解析状态机
 */
void EncoderRecvInit(void);

/**
 * @brief 复位解析状态机（丢弃当前半帧，等待下一个帧头）
 */
void EncoderRecvReset(void);

/**
 * @brief 每收到一个字节喂一次。可在中断或任务上下文调用。
 */
void EncoderRecvFeed(uint8_t byte);

/* ---- 弧度角辅助函数 ------------------------------------------------------
 * 弧度下 0 和 2π 是同一个物理位置（跟度下的 0°/360° 同一个坑），
 * 直接相减/相加会在跨界处出错。下面两个函数把这件事包掉。 */

#define ENC_PI      3.14159265358979323846f
#define ENC_TWO_PI  6.28318530717958647692f

/**
 * @brief 归一化弧度到 [0, 2π)
 */
float EncoderAngleNormRad(float rad);

/**
 * @brief 求两角的最短差值 a - b，结果落在 [-π, π)
 *
 * 直接写 `a - b` 会在跨界处得到接近 ±2π 的假差值：
 * 例如 a=0.01、b=6.27，实际只差 0.02，直减却得到 -6.26。
 */
float EncoderAngleDiffRad(float a, float b);

#endif /* ENCODER_RECV_H */
