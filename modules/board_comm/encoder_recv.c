#include "encoder_recv.h"
#include "crc8.h"

#include <string.h>

EncoderAngles enc_angles;
volatile uint8_t enc_angles_updated = 0;

volatile uint32_t enc_rx_bytes = 0;
volatile uint32_t enc_rx_frames_ok = 0;
volatile uint32_t enc_rx_crc_fail = 0;
volatile uint32_t enc_rx_tail_fail = 0;
volatile uint32_t enc_rx_len_fail = 0;

typedef enum
{
    RX_WAIT_HEADER = 0, /* 等帧头 's' */
    RX_WAIT_LEN,        /* 读长度 */
    RX_WAIT_DATA,       /* 读数据 */
    RX_WAIT_CRC,        /* 读 crc8 */
    RX_WAIT_TAIL        /* 读帧尾 'e' 并校验 */
} RxState;

static RxState rx_state;
static uint8_t rx_len;  /* 期望的数据段长度 */
static uint8_t rx_idx;  /* 已收到的数据字节数 */
static uint8_t rx_buf[ENC_RECV_DATA_MAX + 1]; /* 数据段 + crc8 */

void EncoderRecvInit(void)
{
    EncoderRecvReset();
}

void EncoderRecvReset(void)
{
    rx_state = RX_WAIT_HEADER;
    rx_len = 0;
    rx_idx = 0;
    enc_angles_updated = 0;
    enc_rx_bytes = 0;
    enc_rx_frames_ok = 0;
    enc_rx_crc_fail = 0;
    enc_rx_tail_fail = 0;
    enc_rx_len_fail = 0;
}

float EncoderAngleNormRad(float rad)
{
    /* 用 while 而不是 fmodf：省掉 libm 依赖，且输入只可能是几圈之内 */
    while (rad >= ENC_TWO_PI)
    {
        rad -= ENC_TWO_PI;
    }
    while (rad < 0.0f)
    {
        rad += ENC_TWO_PI;
    }
    return rad;
}

float EncoderAngleDiffRad(float a, float b)
{
    /* 先把差值抬到 [0, 2π)，减掉 π 后就是 [-π, π) —— 最短差值。
     * 复用 Norm 顺带把「转了好几圈」的输入也一并折掉。 */
    return EncoderAngleNormRad(a - b + ENC_PI) - ENC_PI;
}

void EncoderRecvFeed(uint8_t byte)
{
    enc_rx_bytes++;

    switch (rx_state)
    {
    case RX_WAIT_HEADER:
        if (byte == ENC_RECV_HEADER)
        {
            rx_state = RX_WAIT_LEN;
        }
        break;

    case RX_WAIT_LEN:
        /* 只接受与本地结构体长度一致的帧，避免 memcpy 越界 */
        if (byte != sizeof(EncoderAngles))
        {
            enc_rx_len_fail++;
            rx_state = RX_WAIT_HEADER;
            break;
        }
        rx_len = byte;
        rx_idx = 0;
        rx_state = RX_WAIT_DATA;
        break;

    case RX_WAIT_DATA:
        rx_buf[rx_idx++] = byte;
        if (rx_idx >= rx_len)
        {
            rx_state = RX_WAIT_CRC;
        }
        break;

    case RX_WAIT_CRC:
        rx_buf[rx_len] = byte;
        rx_state = RX_WAIT_TAIL;
        break;

    case RX_WAIT_TAIL:
    default:
        if (byte != ENC_RECV_TAIL)
        {
            enc_rx_tail_fail++;
        }
        else if (crc_8(rx_buf, rx_len) != rx_buf[rx_len])
        {
            enc_rx_crc_fail++;
        }
        else
        {
            memcpy(&enc_angles, rx_buf, rx_len);
            enc_angles_updated = 1;
            enc_rx_frames_ok++;
        }
        rx_state = RX_WAIT_HEADER;
        break;
    }
}
