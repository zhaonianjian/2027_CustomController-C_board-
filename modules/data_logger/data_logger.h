/**
 * @file data_logger.h
 * @brief 机械臂重力补偿数据采集: 把电机反馈格式化成 17 列 CSV 行, 经 USB CDC 非阻塞发出.
 *
 * 本模块与电机型号无关 —— 不 include dmmotor.h / rsmotor.h, 取数由应用层胶水负责
 * (见 application/gimbal/gimbal.c 的 GimbalDataLogTask).
 *
 * ! 非阻塞保证: Push/Drain 从不等待 USB, 队满或 USB 忙时只丢弃并累加 dropped.
 *   模块内不使用 __disable_irq(), 以免扰动 1kHz 电机控制中断的时序.
 */

#ifndef DATA_LOGGER_H
#define DATA_LOGGER_H

#include <stdint.h>

/* 一条采样记录。字段与 CSV 的 17 列一一对应 */
typedef struct
{
    uint32_t timestamp_us; /* 字段名是微秒, 实际分辨率 1ms (osKernelSysTick*1000) */
    uint16_t pose_id;      /* 姿态编号, 第一阶段恒为 0 */

    float q2_actual;
    float q3_actual;

    float dq2_actual;
    float dq3_actual;

    float tau2_fb;
    float tau3_fb;

    /* 前馈指令 = 重力模型的输出(smc.ff_torque), 与 tau_fb 同坐标系、同量纲(N*m).
     * 这两列是本功能的自证量: 前馈生效前后 tau_fb 是同一个值(重力总得有人扛, 只是
     * 从积分项换成了前馈), 光看 tau_fb 分不出好坏; 只有 tau_ff 能与 tau_fb 相减,
     * 得到"模型预测 - 实测载荷"的残差。
     * 记的是 SMCSetFeedforward 写进去的原始请求值, 不含 smc.c 内部那次按
     * torque_limit 的限幅 —— 所以它如实反映模型输出, 包括模型写错时的越界值 */
    float tau2_ff;
    float tau3_ff;

    /* 积分项累加值(smc.i_term, 已按 i_limit 限幅). 它贴在 ±i_limit 上就是积分饱和:
     * 前馈没接上时静态重力全靠它扛, 这正是"缓慢下沉"的判据(见设计文档 §9.3)。
     * 台架模式下 Ki 被压到 0, 这两列恒为 0 —— 那是如实反映, 不是没采到 */
    float i2_term;
    float i3_term;

    float q2_des;
    float q3_des;

    float dq2_des;
    float dq3_des;

    uint8_t stable; /* 第一阶段恒为 0 (未实现静止判定) */
} DataLoggerSample;

typedef struct
{
    uint32_t sent;    /* 已提交给 USB 的行数(含表头) */
    uint32_t dropped; /* 因环形缓冲满 或 格式化截断 而丢弃的行数 */
} DataLogger_Stats_s;

/**
 * @brief 注册 USB 发送完成回调并预装表头行, 采样默认使能.
 * @note  放在采集任务开头调用一次. 内部会调 USBInit() 注册回调.
 */
void DataLogger_Init(void);

/**
 * @brief 开关采样.
 * @note  关闭时 Push 直接返回且不计数; 队列中已有数据仍由 Drain 排空.
 *        开关不动环形索引, 因此与"传输在途"不冲突.
 */
void DataLogger_SetEnable(uint8_t on);

/* 姿态编号接口(第一阶段无调用方, 留给后续的姿态采集状态机) */
void DataLogger_SetPoseId(uint16_t pose_id);
uint16_t DataLogger_GetPoseId(void);

/**
 * @brief 非阻塞入队: 格式化成一行 CSV 写进空闲槽位.
 * @note  队满或行被截断时丢弃并累加 dropped. 绝不阻塞.
 */
void DataLogger_Push(const DataLoggerSample *s);

/**
 * @brief 非阻塞提交: USB 就绪且空闲时提交队首一行.
 * @note  刻意不检查使能位 —— 关闭采样后仍要把队列里已有数据排空.
 */
void DataLogger_Drain(void);

/**
 * @brief 由 USB 发送完成回调调用(中断上下文), 释放正在传输的槽位.
 * @param len 本次实际发送字节数, 当前未使用
 * @note  签名必须与 Inc/usbd_cdc_if.h 的 USBCallback = void (*)(uint16_t) 一致
 */
void DataLogger_OnTxComplete(uint16_t len);

void DataLogger_GetStats(DataLogger_Stats_s *out);

#endif /* DATA_LOGGER_H */
