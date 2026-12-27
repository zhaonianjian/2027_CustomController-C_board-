/**
 * @file custom_client.h
 * @brief 自定义客户端 USB CDC 二进制通信 (0xAC 帧)
 *
 * 帧格式 (packed, 小端), 与 host_communication 的 Host_Send_s 约定一致:
 *
 *   [0xAC] [payload: CustomClient_TxData_s / CustomClient_RxData_s] [crc16]
 *
 *   crc16 = crc_16(payload, sizeof(payload))   // 只校验数据段, 不覆盖帧头
 *
 * 发送: 本板 -> 客户端   payload = CustomClient_TxData_s
 * 接收: 客户端 -> 本板   payload = CustomClient_RxData_s
 *
 * ! 两个结构体都是"可扩展"的: 后面要加字段直接往结构体里加即可, 帧长、
 *   收发解析和 CRC 都会自动跟着 sizeof 变 (收发两端定义必须保持一致)。
 *
 * ! USB 的 tx/rx 回调是全局单例 (CDCInitRxbufferNcallback 只保存一份),
 *   本模块 CustomClient_Init() 会调用 USBInit() 覆盖之前注册的回调 ——
 *   host_communication / data_logger 也各注册了一份。同一时刻只能有一个模块
 *   占用 USB 回调, 接入本模块时请把旧的 USBInit 调用点撤掉。
 */
#ifndef CUSTOM_CLIENT_H
#define CUSTOM_CLIENT_H

#include <stdint.h>
#include <stdbool.h>

/* 帧头字节: 收发统一用 0xAC */
#define CUSTOM_CLIENT_HEADER 0xACU

#pragma pack(1)

/* 本板 -> 客户端 的数据段 */
typedef struct
{
    float target_arm_angle[7]; /* 3 路编码器角度, 单位 rad; 后续字段直接加在这里 */
    bool gimbal_cmd;//给机械臂发送使能控制命令
} CustomClient_TxData_s;

/* 客户端 -> 本板 的数据段 (占位, 后续替换成客户端实际下发的字段) */
typedef struct
{
    float feedback_gimbal_torque[4]; /* [0] = 从板 J2 外部力矩残差, [1] = J3, N*m */
    uint8_t feedback_torque_valid;   /* 1 = 上面两路残差有效 */
    bool gimbal_motor_init_finish;
    bool aution_or_manual; // 1 = 自动动作, 0 = 自定义控制器控制
} CustomClient_RxData_s;

typedef struct
{
    uint8_t header;
    CustomClient_TxData_s data;
    uint16_t crc16;
} CustomClient_TxFrame_s;

typedef struct
{
    uint8_t header;
    CustomClient_RxData_s data;
    uint16_t crc16;
} CustomClient_RxFrame_s;

#pragma pack()

#define CUSTOM_CLIENT_TX_FRAME_SIZE (sizeof(CustomClient_TxFrame_s))
#define CUSTOM_CLIENT_RX_FRAME_SIZE (sizeof(CustomClient_RxFrame_s))

/**
 * @brief 注册 USB 收发回调并清空收发状态. 放在初始化阶段调用一次.
 */
void CustomClient_Init(void);

/**
 * @brief 非阻塞发送一帧.
 * @param data 待发送数据; 传 NULL 则沿用上一次的数据重发.
 * @note  数据会先拷进模块内的缓冲, 调用返回后 data 可以立刻改写.
 *        上一帧还没发完 / USB 未就绪时不会等待, 最新数据留在 pending,
 *        由下一次 Send 或轮询周期里的 CustomClient_Poll() 重试.
 */
void CustomClient_Send(const CustomClient_TxData_s *data);

/**
 * @brief 轮询重试未发出的帧 (以及掉线自愈). 建议放在周期任务里每拍调用一次.
 */
void CustomClient_Poll(void);

/**
 * @brief 取最新收到的数据段.
 * @param out 输出缓冲, 不能为 NULL.
 * @return 1 = 自上次成功取走之后收到过新帧 (同时清掉更新标志); 0 = 无新数据,
 *         out 里是上一次的旧内容 (或全零).
 * @note 在任务上下文调用即可; 内部用极短的关中断临界区拷贝, 避免和 USB 中断撕包.
 */
uint8_t CustomClient_GetRxData(CustomClient_RxData_s *out);

#endif /* CUSTOM_CLIENT_H */
