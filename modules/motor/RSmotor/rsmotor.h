/**
 * @file rsmotor.h
 * @author lh
 * @brief RS02电机
 * @version 1.0
 * @date 2025-06-26
 *
 */

#ifndef _RSMOTOR_H__
#define _RSMOTOR_H__

#include <stdint.h>
#include "bsp_can.h"
#include "controller.h"
#include "smc.h"
#include "motor_def.h"
#include "daemon.h"

#define RS_MOTOR_CNT 6

#define RS_P_MIN -12.57f
#define RS_P_MAX 12.57f
#define RS_V_MIN -44.0f
#define RS_V_MAX 44.0f
#define RS_KP_MIN 0.0f
#define RS_KP_MAX 500.0f
#define RS_KD_MIN 0.0f
#define RS_KD_MAX 5.0f
#define RS_T_MIN -17.0f
#define RS_T_MAX 17.0f

/* 滑模控制里速度误差(微分通道)的一阶低通时间常数 RC=1/(2*pi*fc),单位s,置0=不滤波.
 *
 * 达妙那一路必须用 0.004s(DM_SMC_DERIV_LPF_RC),因为它的速度反馈只有12位
 * (±45rad/s 摊到 12bit,1LSB=0.022rad/s),量化抖动会被边界层内的等效增益
 * Kd_eq=Ks/phi 放大成顶满整个切换增益的力矩,表现为啸叫/抖振.
 *
 * RS的速度反馈是16位(±44rad/s 摊到 16bit,1LSB=0.00134rad/s),比达妙细约16倍,
 * 同样的抖动幅度小得多,所以这里可以把滤波器放到轻得多 —— 滤得越重,微分通道
 * 相位滞后越大,位置环越容易超调.
 *
 * ! 这个值是"按反馈分辨率推出来的起点",不是整定值: 上机后若仍有啸叫/抖振就加大,
 *   若位置响应被拖慢/超调就减小. */
#define RS_SMC_DERIV_LPF_RC 0.001f

/**
 * @brief 写入参数类型指引
 */
typedef enum
{
    RS_RUN_MODE = 0x7005,
    RS_ANGLE_SET = 0x7016,
    RS_SPEED_LIMIT = 0x7017,
} RSMotor_ParamIndex_e;

/**
 * @brief  电机配置类型
 */
typedef enum
{
    RS_ENABLE = 0x3,
    RS_DISABLE = 0x4,
    RS_SET_ZERO_POSITION = 0x6,
    RS_SET_CANID = 0x7,
} RSMotor_ConfigType_e;

/**
 * @brief 力矩来源(软件分派用),注意与协议的 RS_RUN_MODE(0x7005) 不是一回事:
 *        RS_RUN_MODE 是发给电机固件的运行模式,这个是本驱动内部"谁来算力矩".
 *
 * 结构体初始化时memset为0,所以RSMotorInit出来的电机默认走RS_CTRL_TYPE_MIT(PID串级),
 * 与加SMC之前的的行为完全一致.
 */
typedef enum
{
    RS_CTRL_TYPE_MIT = 0, // PID串级算力矩,填进MIT帧(原行为)
    RS_CTRL_TYPE_SMC,     // 滑模控制算力矩(见RSMotorSMCInit)
} RS_Motor_Ctrl_Type_e;

/**
 * @brief RS02使用CAN扩展帧的29位CANID，该结构体为扩展帧29位CANID的组成
 */
typedef struct
{
    uint32_t id:8;          // 目标地址，电机ID
    uint32_t data:16;       // 数据区
    uint32_t mode:5;        // 通信类型
    uint32_t reserved:3;    // 保留位
} RSMotor_ExCanIdInfo_t;

typedef struct 
{
    uint16_t motor_ID:8;        // bit 8~15
    uint16_t undervoltage:1;    // bit 16
    uint16_t overcurrent:1;     // bit 17
    uint16_t overheat:1;        // bit 18
    uint16_t encoder_error:1;   // bit 19
    uint16_t overload:1;        // bit 20
    uint16_t no_calibrated:1;   // bit 21
    uint16_t motor_status:2;    // bit 22~23

    float last_angle;
    float angle;            // 角度，单位rad
    float total_angle;      // 总角度，单位rad
    float speed;            // 角速度，单位rad/s
    float torque;           // 力矩，单位Nm
    float temperature;      // 温度，摄氏度
    int16_t total_round;    // 记录电机转过的圈数,正转加1,反转减1,在计算总角度时使用
    RSMotor_ExCanIdInfo_t rxCanIdEx;
} RSMotor_Measure_s;

typedef struct 
{
    float angle_des;
    float speed_des;
    float torque_des;
    float Kp;
    float Kd;
    RSMotor_ExCanIdInfo_t txCanIdEx;
} RSMotor_Send_s;

typedef struct
{
    Motor_Control_Setting_s motor_settings;     // 电机控制设置
    Motor_Controller_s motor_controller;        // 电机控制器
    Motor_Working_Type_e stop_flag;             // 电机使能标志
    RSMotor_Measure_s measure;
    RSMotor_Send_s send_mailbox;
    CANInstance *can_instace;             // 电机CAN实例
    DaemonInstance* daemon;                     // 电机守护实例
    uint8_t if_cmd;
    RS_Motor_Ctrl_Type_e motor_ctrl_type;       // 力矩来源:PID串级 或 滑模
    SMCInstance smc;                            // 滑模控制器(RS_CTRL_TYPE_SMC时使用)
} RSMotorInstance;

extern void RSMotorSetAngle(RSMotorInstance *motor, float _angle);
extern void RSMotorSetSpeed(RSMotorInstance *motor, float _speed);
extern void RSMotorSetTorque(RSMotorInstance *motor, float _torque);
extern void RSMotorSetCoefficient(RSMotorInstance *motor, float _Kp, float _Kd);
extern void RSMotorSetRef(RSMotorInstance *motor, float ref);
extern void RSMotorEnable(RSMotorInstance *motor);
extern void RSMotorStop(RSMotorInstance *motor);
extern void RSMotorConfig(RSMotorInstance* motor, RSMotor_ConfigType_e _type, ...);
extern RSMotorInstance* RSMotorInit(Motor_Init_Config_s *config);
extern void RSMotorControl();

/* ---------------------------------------------------------------------------------------
 * 滑模控制(SMC). 算法本体在 modules/algorithm/smc.c(smc.h),控制律与调参说明见该文件头部,
 * 这里只保留灵足侧的接线: 把电机反馈/协议范围接进SMC实例. 与达妙侧(DMMotorSMCInit等)
 * 一一对应, 换电机不用换调参思路.
 *
 * ! 一旦调用 RSMotorSMCInit, RSMotorControl 就走RS_CTRL_TYPE_SMC分支, 不再做PID串级,
 *   力矩完全由SMC给出(Kp=Kd=0的MIT帧), 直到改回 motor_ctrl_type 为止.
 *
 * ! 调用 RSMotorSMCInit 之后必须改用 RSMotorSMCSetRef 设目标: 它设的是 motor->smc.angle_ref,
 *   而 RSMotorSetRef 设的是 motor_controller.pid_ref, SMC分支根本不读这个值.
 *
 * ! 与达妙侧的差异: RS 的 RSMotorControl 每周期会读 motor_settings.motor_reverse_flag,
 *   PID分支用它翻转目标(PID分支的 pid_ref *= -1). 为了不出现"同一个电机换SMC后转向相反",
 *   RSMotorSMCSetRef 也按同一约定翻转目标. 详见该函数注释.
 * --------------------------------------------------------------------------------------- */

/**
 * @brief 初始化滑模控制. 会把 motor_ctrl_type 置为 RS_CTRL_TYPE_SMC,
 *        之后由RSMotorControl按该类型分派,不要再手动调控制函数
 *
 * @param motor         电机实例
 * @param lambda        滑模面参数 λ, 决定误差收敛时间常数 1/λ
 * @param Ks            切换增益, 必须大于扰动上界(该机构的摩擦+模型误差; 有重力前馈时可只盖这部分)
 * @param phi           边界层厚度 φ, 越大越线性越不抖, 但线性区增益越低
 * @param torque_limit  输出安全限幅, 应当 >= Ks + i_limit, 内部会再按 RS_T_MAX 夹一次
 *
 * @note 不在这里设置目标角:初始化时往往一帧反馈都还没收到,读到的必然是0,
 *       直接当目标会让电机一使能就朝编码器零位甩过去. 目标由调用方在拿到有效反馈后
 *       用RSMotorSMCSetRef设置; 停止状态下RSMotorSMCControl会自动锁定为当前角度(就地保持)
 */
extern void RSMotorSMCInit(RSMotorInstance *motor,
                           float lambda,
                           float Ks,
                           float phi,
                           float torque_limit);

/**
 * @brief 设置滑模控制目标
 * @param angle_ref 目标角度 rad
 * @param speed_ref 目标速度 rad/s (速度前馈; 不用时填0, SMC退化为纯位置调节)
 * @note  可以在运行中随时调用, 不会清积分
 */
extern void RSMotorSMCSetRef(RSMotorInstance *motor,
                             float angle_ref,
                             float speed_ref);

/**
 * @brief 设置积分项(消静态误差), Ki=0 即关闭积分回到纯滑模
 * @param Ki      积分增益
 * @param i_limit 积分项限幅, 建议取Ks量级
 */
extern void RSMotorSMCSetIntegral(RSMotorInstance *motor,
                                  float Ki,
                                  float i_limit);

/**
 * @brief 设置滑模切换增益 Ks (台架调试用: Ks=Ki=0 即"纯重力补偿/自由拖动")
 * @note  常规整定不要用这个, 一次给全的入口是 RSMotorSMCInit
 * !      Ks=0 = 位置反馈完全断开, 手臂只被前馈托着, 只在受控台架实验里用
 */
extern void RSMotorSMCSetSwitchingGain(RSMotorInstance *motor,
                                       float Ks);

/**
 * @brief 设置前馈力矩(如机械臂重力补偿), 单位 N*m
 * @note  每控制周期写一次. 停止/失能时RSMotorSMCControl会做SMCReset, 前馈自动清零, 不用手动清
 */
extern void RSMotorSMCSetFeedforward(RSMotorInstance *motor,
                                     float ff_torque);

/**
 * @brief 切换力矩来源(PID串级 / 滑模), 与DMMotorSetCtrlType对应
 */
extern void RSMotorSetCtrlType(RSMotorInstance *motor, RS_Motor_Ctrl_Type_e _type);

#endif // _RSMOTOR_H__