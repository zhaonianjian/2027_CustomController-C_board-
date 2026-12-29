/**
 * @file key_board.c
 * @brief 按键板 USART 帧接收, 协议见 key_board.h
 */
#include "key_board.h"
#include "bsp_usart.h"

#include <string.h>

#define KEY_BOARD_RECV_BUFF_SIZE 64U /* 至少容纳三帧 (20 字节/帧), 给调度抖动留余量 */

/* 与对端 UsartData_t 必须逐字节一致: 长度字节、DMA 组帧和整包拷贝都依赖它 */
_Static_assert(sizeof(KeyBoardData_t) == 16U, "KeyBoardData_t must match key_board UsartData_t (16 bytes)");

typedef enum
{
    KB_WAIT_HEAD0 = 0,
    KB_WAIT_HEAD1,
    KB_WAIT_LEN,
    KB_WAIT_DATA,
    KB_WAIT_SUM
} KeyBoardRxState;

static KeyBoardRxState rx_state;
static uint8_t rx_len;
static uint8_t rx_idx;
static uint8_t rx_buf[sizeof(KeyBoardData_t)];
static uint8_t rx_sum; /* LEN + 已收数据字节的累加和 */
static volatile KeyBoardData_t key_data;
static volatile uint8_t key_updated;

/* 测试用: 每收到一帧 mining_2 == 1 就加一 (对端按键每点击一次只发一帧 1) */
static volatile uint32_t s_k3_click_cnt = 0;

static void KeyBoard_Reset(void)
{
    rx_state = KB_WAIT_HEAD0;
    rx_len = 0U;
    rx_idx = 0U;
    rx_sum = 0U;
}

static void KeyBoard_Feed(uint8_t byte)
{
    switch (rx_state)
    {
    case KB_WAIT_HEAD0:
        if (byte == KEY_BOARD_FRAME_HEAD_0)
        {
            rx_state = KB_WAIT_HEAD1;
        }
        break;

    case KB_WAIT_HEAD1:
        if (byte == KEY_BOARD_FRAME_HEAD_1)
        {
            rx_state = KB_WAIT_LEN;
        }
        else if (byte == KEY_BOARD_FRAME_HEAD_0)
        {
            /* 0xAA 0xAA 0x55: 前一个 0xAA 当作帧头, 当前这个当作新的帧头 */
            rx_state = KB_WAIT_HEAD1;
        }
        else
        {
            rx_state = KB_WAIT_HEAD0;
        }
        break;

    case KB_WAIT_LEN:
        if (byte != (uint8_t)sizeof(KeyBoardData_t))
        {
            /* 长度不匹配, 丢弃并重新找帧头, 避免 memcpy 越界 */
            KeyBoard_Reset();
            break;
        }
        rx_len = byte;
        rx_idx = 0U;
        rx_sum = byte; /* 校验范围: LEN + 数据, 帧头不参与 */
        rx_state = KB_WAIT_DATA;
        break;

    case KB_WAIT_DATA:
        rx_buf[rx_idx++] = byte;
        rx_sum = (uint8_t)(rx_sum + byte);
        if (rx_idx >= rx_len)
        {
            rx_state = KB_WAIT_SUM;
        }
        break;

    case KB_WAIT_SUM:
    default:
        if (byte == rx_sum)
        {
            memcpy((void *)&key_data, rx_buf, rx_len);
            key_updated = 1U;
            if (key_data.mining_2 == 1U)
            {
                s_k3_click_cnt++;
            }
        }
        /* 校验失败同样丢弃整帧 */
        KeyBoard_Reset();
        break;
    }
}

static void KeyBoard_UsartCallback(USARTInstance *_instance)
{
    uint16_t n = _instance->recv_len;

    if (n > _instance->recv_buff_size)
    {
        n = _instance->recv_buff_size;
    }

    for (uint16_t i = 0U; i < n; i++)
    {
        KeyBoard_Feed(_instance->recv_buff[i]);
    }
}

void KeyBoard_Init(UART_HandleTypeDef *huart)
{
    USART_Init_Config_s conf = {
        .recv_buff_size = KEY_BOARD_RECV_BUFF_SIZE,
        .usart_handle = huart,
        .module_callback = KeyBoard_UsartCallback,
        .id = NULL,
    };

    KeyBoard_Reset();
    memset((void *)&key_data, 0, sizeof(key_data));
    key_updated = 0U;

    (void)USARTRegister(&conf);
}

uint8_t KeyBoard_GetData(KeyBoardData_t *out)
{
    uint8_t updated;
    uint32_t primask;

    if (out == NULL)
    {
        return 0U;
    }

    primask = __get_PRIMASK();
    __disable_irq();
    updated = key_updated;
    *out = (KeyBoardData_t)key_data;
    key_updated = 0U;
    __set_PRIMASK(primask);

    return updated;
}
