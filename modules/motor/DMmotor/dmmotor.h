#ifndef DMMOTOR_H
#define DMMOTOR_H
#include <stdint.h>
#include "bsp_can.h"
#include "controller.h"
#include "smc.h"
#include "motor_def.h"
#include "daemon.h"

#define DM_MOTOR_CNT 4

#define DM_P_MIN  (-12.5f)
#define DM_P_MAX  12.5f
#define DM_V_MIN  (-45.0f)
#define DM_V_MAX  45.0f
#define DM_T_MIN  (-18.0f)
#define DM_T_MAX   18.0f
#define DM_KP_MIN  0.0f
#define DM_KP_MAX  500.0f
#define DM_KD_MIN  0.0f
#define DM_KD_MAX  5.0f

/* 滑模控制里速度误差(微分通道)的一阶低通时间常数 RC=1/(2*pi*fc),单位s,置0=不滤波.
 *
 * 达妙的速度反馈是12位的(DM_V_MIN~DM_V_MAX 对应 12bit, 1LSB=0.022rad/s),
 * 1个LSB的量化抖动会被边界层内的等效增益 Kd_eq=Ks/phi 放大成顶满整个切换增益的
 * 力矩,表现为啸叫/抖振. 所以达妙这一路的微分通道必须滤; RS电机反馈是16位,
 * 噪声小得多,不适用同一套值(见rsmotor.h). */
#define DM_SMC_DERIV_LPF_RC 0.004f


/**
 * @brief 达妙电机错误枚举类型
 */
typedef enum 
{
    DM_Motor_Error_NOERROR = 0,
    DM_Motor_Error_OVERVOLTAGE,
    DM_Motor_Error_UNDERVOLTAGE,
    DM_Motor_Error_OVERCURRENT,
    DM_Motor_Error_OVERTEMPERATURE_MOS,
    DM_Motor_Error_OVERTEMPERATURE_Rotor,
    DM_Motor_Error_NOCOMMUNICATION,
    DM_Motor_Error_OVERLOAD,
}DM_Motor_Errors_e;

typedef enum
{
    DM_CMD_MOTOR_MODE = 0xfc,       // 使能,会响应指令
    DM_CMD_RESET_MODE = 0xfd,       // 停止
    DM_CMD_ZERO_POSITION = 0xfe,    // 将当前的位置设置为编码器零位
    DM_CMD_CLEAR_ERROR = 0xfb       // 清除电机过热错误
}DM_Motor_Mode_e;

typedef enum
{
    DM_CTRL_TYPE_PosVel = 0,        // 速度位置控制
    DM_CTRL_TYPE_MIT,               // MIT控制
    DM_CTRL_TYPE_Pos,               // 位置控制
    DM_CTRL_TYPE_SMC,               // 滑模控制(见DMMotorSMCInit),同样按MIT帧发力矩
}DM_Motor_Ctrl_Type_e;

/**
 * @brief 达妙电机经过处理数据，均为标准单位
 */
typedef struct 
{
    uint8_t id;
    // uint8_t state;
    float last_angle;
    float angle;
    float speed;
    float torque;
    uint8_t temperature_MOS;
    uint8_t temperature_Rotor;
    DM_Motor_Errors_e error;
    int32_t total_round;
}DM_Motor_Measure_s;

typedef struct
{
    float angle_des;
    float speed_des;
    float torque_des;
    float Kp;
    float Kd;
}DM_Motor_Send_s;

typedef struct 
{
    DM_Motor_Measure_s measure;                 // 电机测量数据
    Motor_Control_Setting_s motor_settings;     // 电机控制设置
    Motor_Controller_s motor_controller;        // 电机控制器
    Motor_Working_Type_e stop_flag;             // 电机停止标志
    CANInstance *motor_can_instace;             // 电机CAN实例
    DaemonInstance* daemon;                     // 电机守护实例
    DM_Motor_Send_s motor_send_mailbox;         // 电机发送数据
    DM_Motor_Ctrl_Type_e motor_ctrl_type;       // 电机控制类型
    uint8_t if_cmd;                             // 电机是否使能
    uint32_t lost_cnt;
    SMCInstance smc;                            // 滑模控制器(DM_CTRL_TYPE_SMC时使用)

}DMMotorInstance;


DMMotorInstance *DMMotorInit(Motor_Init_Config_s *config);
void DMMotorSetRef(DMMotorInstance *motor, float ref);
void DMMotorSetAngle(DMMotorInstance *motor, float _angle);
void DMMotorSetSpeed(DMMotorInstance *motor, float _speed);
void DMMotorSetTorque(DMMotorInstance *motor, float _torque);
void DMMotorSetCoefficient(DMMotorInstance *motor, float _kp, float _kd);
void DMMotorSetMode(DM_Motor_Mode_e mode, DMMotorInstance *motor);
void DMMotorSetCtrlType(DMMotorInstance *motor, DM_Motor_Ctrl_Type_e _type);
void DMMotorOuterLoop(DMMotorInstance *motor,Closeloop_Type_e closeloop_type);
void DMMotorEnable(DMMotorInstance *motor);
void DMMotorStop(DMMotorInstance *motor);
void DMMotorControlInit();

/* ---------------------------------------------------------------------------------------
 * 滑模控制(SMC). 算法本体在 modules/algorithm/smc.c(smc.h),控制律与调参说明见该文件头部,
 * 这里只保留达妙侧的接线:把电机反馈/协议范围接进SMC实例.
 *
 * ! 一旦调用 DMMotorSMCInit, DMMotorTask 就不再做PID串级,力矩完全由SMC给出
 *   (Kp=Kd=0的MIT帧),直到改回 motor_ctrl_type 为止.
 *
 * ! 调用 DMMotorSMCInit 之后必须改用 DMMotorSMCSetRef 设目标: 它设的是 motor->smc.angle_ref,
 *   而 DMMotorSetRef 设的是 motor_controller.pid_ref, SMC分支根本不读这个值.
 * --------------------------------------------------------------------------------------- */

/**
 * @brief 初始化滑模控制. 会把 motor_ctrl_type 置为 DM_CTRL_TYPE_SMC,
 *        之后由DMMotorTask按该类型分派,不要再手动调控制函数
 *
 * @param motor         电机实例
 * @param lambda        滑模面参数 λ, 决定误差收敛时间常数 1/λ
 * @param Ks            切换增益, 必须大于扰动上界(该机构的摩擦+模型误差; 有重力前馈时可只盖这部分)
 * @param phi           边界层厚度 φ, 越大越线性越不抖, 但线性区增益越低
 * @param torque_limit  输出安全限幅, 应当 >= Ks + i_limit, 内部会再按 DM_T_MAX 夹一次
 *
 * @note 不在这里设置目标角:初始化时往往一帧反馈都还没收到,读到的必然是0,
 *       直接当目标会让电机一使能就朝编码器零位甩过去. 目标由调用方在拿到有效反馈后
 *       用 DMMotorSMCSetRef 设置; 停止状态下DMMotorSMCControl会自动锁定为当前角度(就地保持)
 */
void DMMotorSMCInit(DMMotorInstance *motor,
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
void DMMotorSMCSetRef(DMMotorInstance *motor,
                      float angle_ref,
                      float speed_ref);

/**
 * @brief 设置积分项(消静态误差), Ki=0 即关闭积分回到纯滑模
 * @param Ki      积分增益
 * @param i_limit 积分项限幅, 建议取Ks量级
 */
void DMMotorSMCSetIntegral(DMMotorInstance *motor,
                           float Ki,
                           float i_limit);

/**
 * @brief 设置滑模切换增益 Ks (台架调试用: Ks=Ki=0 即"纯重力补偿/自由拖动")
 * @note  常规整定不要用这个, 一次给全的入口是 DMMotorSMCInit
 * !      Ks=0 = 位置反馈完全断开, 手臂只被前馈托着, 只在受控台架实验里用
 */
void DMMotorSMCSetSwitchingGain(DMMotorInstance *motor,
                                float Ks);

/**
 * @brief 设置前馈力矩(如机械臂重力补偿), 单位 N*m
 * @note  每控制周期写一次. 停止/失能时DMMotorSMCControl会做SMCReset, 前馈自动清零, 不用手动清
 */
void DMMotorSMCSetFeedforward(DMMotorInstance *motor,
                              float ff_torque);
#endif // !DMMOTOR