/**
 * @file key_board.h
 * @brief 按键板 (key_board 工程) USART 帧接收
 *
 * 对端协议 (key_board USART1, 115200 8N1):
 *   [0]       帧头 0xAA
 *   [1]       帧头 0x55
 *   [2]       数据长度 LEN (= sizeof(KeyBoardData_t) = 16)
 *   [3..18]   KeyBoardData_t 的 16 个字节
 *   [19]      校验和 = (LEN + 16 个数据字节) 累加和取低 8 位
 *
 * 接收走 bsp/usart 的 DMA + IDLE, 逐字节喂给状态机; 同一 UART 句柄不能
 * 再注册到其它模块。
 */
#ifndef KEY_BOARD_H
#define KEY_BOARD_H

#include <stdint.h>
#include "main.h"

#define KEY_BOARD_FRAME_HEAD_0 0xAAU
#define KEY_BOARD_FRAME_HEAD_1 0x55U

/* 与 key_board 的 UsartData_t 字段一一对应, 共 16 字节 */
typedef struct
{
    uint8_t auto_or_manual;     /* 自锁开关: 自定义控制器 or 自动动作 */
    uint8_t reserved_0;

    uint8_t grasp;              /* 夹爪开合 开:1, 合:0 */
    uint8_t mining_1;           /* 取矿动作 取矿:1, 停止:0 */
    uint8_t mining_2;
    uint8_t mining_3;
    uint8_t mining_4;
    uint8_t reset;              /* 复位动作 复位:1, 停止:0 */
    uint8_t four_claw_mining_1; /* 一键取矿 预夹取 */
    uint8_t four_claw_mining_2; /* 一键取矿 夹取并复位 */
    uint8_t forklift_1;         /* 叉车取发射机构 */
    uint8_t forklift_2;
    uint8_t go_up_the_stairs;   /* 上台阶 */
    uint8_t reserved_1;
    uint8_t reserved_2;
    uint8_t reserved_3;
} KeyBoardData_t;

/**
 * @brief 在指定串口上启动按键板接收 (注册到 bsp/usart, 独占该串口)
 * @param huart 主控板接按键板 TX 的串口句柄 (当前为 &huart6)
 */
void KeyBoard_Init(UART_HandleTypeDef *huart);

/**
 * @brief 取最新一帧按键板数据
 * @param out 输出缓冲, 不能为 NULL
 * @return 1 = 自上次成功取走之后收到过新帧 (同时清更新标志);
 *         0 = 无新帧, out 为上一次的旧内容 (或全零)
 */
uint8_t KeyBoard_GetData(KeyBoardData_t *out);

#endif /* KEY_BOARD_H */
