#include "gimbal.h"
#include "robot_def.h"
#include "dji_motor.h"
#include "dmmotor.h"
#include "rsmotor.h"
#include "LKmotor.h"
#include "ins_task.h"
#include "message_center.h"
#include "general_def.h"
#include "bmi088.h"
#include "servo_motor.h"
#include "trajectory_planning.h"
#include "host_communication.h"
#include "data_logger.h"
#include "main.h" /* 提供 HAL 头与引脚定义 */
#include "bsp_usb.h"
#include "cmsis_os.h"

static DMMotorInstance *arm_4310_test; //测试电机
static RSMotorInstance *arm_04_test;

static Publisher_t *gimbal_pub;                   // 云台应用消息发布者(云台反馈给cmd)
static Subscriber_t *gimbal_sub;                  // cmd控制消息订阅者
static Gimbal_Upload_Data_s gimbal_feedback_data; // 回传给cmd的云台状态信息
static Gimbal_Ctrl_Cmd_s gimbal_cmd_recv;         // 来自cmd的控制信息
static ServoInstance *img_pitch, *img_yaw;        // 图传舵机

// static BMI088Instance *bmi088;                          // 云台IMU

void GimbalInit()
{

    /*---初始化电机结构体---*/
    /* 只保留CAN与型号: 本电机走SMC, 不经过PID串级.
     * DMMotorInit内部仍会调PIDInit, 但零配置是安全的 —— PIDInit只是memcpy,
     * 增益全0不会被SMC分支读到(DMMotorTask里SMC与PID是if/else互斥的两条路) */
    Motor_Init_Config_s m4310_test_motor_config = {
        .can_init_config = {
            .can_handle = &hcan1,
            .tx_id = 9, // can2
        },
        .motor_type = DM4310,
    };
    arm_4310_test = DMMotorInit(&m4310_test_motor_config);

    /* 滑模控制参数: 取自源工程(basic_framework_mc02)对DM4310的整定值.
     *
     * ! 那套值是在"开着重力前馈"的前提下调出来的, 本工程没有重力补偿,
     *   恒定的重力矩只能靠积分项顶(i_limit=2.5N*m). 若这一轴的静态重力矩
     *   超过2.5N*m, 电机会慢慢往下沉 —— 届时先调大 i_limit, 再考虑加大 Ks.
     * ! Ks 要盖住该机构的最大扰动(摩擦+模型误差), 换机构必须重测, 不能跨机构复用 */
    DMMotorSMCInit(arm_4310_test,
                   8.0f,  // lambda: 滑模面参数λ, 决定误差收敛时间常数 1/λ
                   1.2f,  // Ks:     切换增益, 必须大于扰动上界
                   3.0f,  // phi(φ): 边界层厚度, 越小越硬也越容易抖
                   5.0f); // torque_limit: 输出安全限幅, 应当 >= Ks + i_limit
    DMMotorSMCSetIntegral(arm_4310_test,
                          40.0f, // Ki:      积分增益, 消掉常值扰动(重力/摩擦)留下的静差
                          2.5f); // i_limit: 积分项限幅

    Motor_Init_Config_s mRS_04_test_motor_config = {
        .can_init_config = {
            .can_handle = &hcan1,
            .tx_id = 6, // can2
        },
        .motor_type =RS, 
    };
    arm_04_test = RSMotorInit(&mRS_04_test_motor_config);
    RSMotorSMCInit(arm_04_test,
                  8.0f,  // lambda: 滑模面参数λ, 决定误差收敛时间常数 1/λ
                  1.2f,  // Ks:     切换增益, 必须大于扰动上界
                  3.0f,  // phi(φ): 边界层厚度, 越小越硬也越容易抖
                  5.0f); // torque_limit: 输出安全限幅, 应当 >= Ks + i_limit
    RSMotorSMCSetIntegral(arm_04_test,
                        40.0f, // Ki:      积分增益, 消掉常值扰动(重力/摩擦)留下的静差
                        2.5f); // i_limit: 积分项限幅

    gimbal_pub = PubRegister("gimbal_feed", sizeof(Gimbal_Upload_Data_s));
    gimbal_sub = SubRegister("gimbal_cmd", sizeof(Gimbal_Ctrl_Cmd_s));
}

/**
 * @brief 机械臂电机存活检测
 * @note 该函数用于检测机械臂电机是否存活，仅检测四个电机
 */
// static void GimbalAliveCheck()
// {
//     static uint16_t delay_time = 0; // 延时计数，避免上电瞬间检测误判
//     if ((DaemonIsOnline(arm_06_1->daemon) == 0) &&
//         (DaemonIsOnline(arm_04_2->daemon) == 0) &&
//         (DaemonIsOnline(arm_06_3->daemon) == 0) &&
//         (DaemonIsOnline(arm_4310_4->daemon) == 0))
//     {
//         gimbal_feedback_data.gimbal_state = GIMBAL_DIE;
//         RSMotorStop(arm_06_1);
//         RSMotorStop(arm_04_2);
//         RSMotorStop(arm_06_3);
//         DMMotorStop(arm_4310_4);
//     }
//     else if ((DaemonIsOnline(arm_06_1->daemon) == 1) &&
//              (DaemonIsOnline(arm_04_2->daemon) == 1) &&
//              (DaemonIsOnline(arm_06_3->daemon) == 1) &&
//              (DaemonIsOnline(arm_4310_4->daemon) == 1))
//     {
//         if (delay_time < 300) // 上电后前200次检测不做处理
//         {
//             delay_time++;
//             return;
//         }
//         delay_time = 0;
//         gimbal_feedback_data.gimbal_state = GIMBAL_ALIVE;
//     }
// }

int a = 0;

/* 机器人云台控制核心任务,后续考虑只保留IMU控制,不再需要电机的反馈 */
void GimbalTask()
{
    // 获取云台控制数据
    // 后续增加未收到数据的处理
    SubGetMessage(gimbal_sub, &gimbal_cmd_recv);

    if (gimbal_cmd_recv.motor_init_finish) // 等待电机收到反馈值，且目标值被初始化为当前值
    {
        switch (gimbal_cmd_recv.gimbal_mode)
        {
        case GIMBAL_MODE_STOP:

            /* 只置stop_flag就够了: DMMotorSMCControl的停止分支每周期会做一次SMCReset
             * (含前馈清零)并把目标锁到当前角度, 这里不需要再设目标 */
            DMMotorStop(arm_4310_test);
            RSMotorStop(arm_04_test);

            break;
        case GIMBAL_MODE_ENABLE:

            DMMotorEnable(arm_4310_test);

            /* SMC模式必须用DMMotorSMCSetRef: 它设的是motor->smc.angle_ref,
             * 而DMMotorSetRef设的是motor_controller.pid_ref, SMC分支根本不读这个值 */
            DMMotorSMCSetRef(arm_4310_test,
                             gimbal_cmd_recv.target_arm_angle[1],
                             0.0f); // 速度前馈: 本工程Gimbal_Ctrl_Cmd_s没有该字段, 填0=SMC退化为纯位置调节

            RSMotorEnable(arm_04_test);
            RSMotorSMCSetRef(arm_04_test,
                             gimbal_cmd_recv.target_arm_angle[0],
                             0.0f); // 速度前馈: 本工程Gimbal_Ctrl_Cmd_s没有该字段, 填0=SMC退化为纯位置调节
            break;
        default:
            break;
        }
    }
    // else
    // {
    //     DMMotorSetMode(DM_CMD_MOTOR_MODE, arm_4310_4);  // 使能电机
    //     DMMotorSetMode(DM_CMD_MOTOR_MODE, arm_4310_5);  // 使能电机
    // }

    // 机械臂电机存活检测
    //GimbalAliveCheck();

    // if ((gimbal_feedback_data.gimbal_state == GIMBAL_DIE) || (gimbal_cmd_recv.DM4310ReCmd))
    // {
    //     DMMotorSetMode(DM_CMD_MOTOR_MODE, arm_4310_4); // 使能电机
    //     DMMotorSetMode(DM_CMD_MOTOR_MODE, arm_4310_5); // 使能电机
    // }

    // //
    // //     DMMotorSetMode(DM_CMD_ZERO_POSITION, arm_4310_4);
    // if (a)
    // {
    //     DMMotorSetMode(DM_CMD_ZERO_POSITION, arm_4310_5);
    //     a = 0;
    // }

    gimbal_feedback_data.feedback_arm_angle[1] = arm_4310_test->measure.angle;
    gimbal_feedback_data.feedback_arm_angle[0] = arm_04_test->measure.angle;

    // 推送消息
    PubPushMessage(gimbal_pub, (void *)&gimbal_feedback_data);
}

/**
 * @brief 采集一次 J2/J3 数据并交给 data_logger. 100Hz 调用.
 *
 * 映射(与 GimbalTask 里的约定一致):
 *   J2 = arm_4310_test (达妙 DM4310, can1 tx_id 9)
 *   J3 = arm_04_test    (灵足 RS04,   can1 tx_id 6)
 *
 * q_des/dq_des 取 smc.angle_ref / smc.speed_ref 而不是 gimbal_cmd_recv.target_arm_angle[]:
 * 前者与 measure.angle/speed 在同一坐标系(都是符号翻转之后的), 误差列才有物理意义;
 * 后者是翻转之前的应用层指令, motor_reverse_flag 置位时误差列就是错的.
 *
 * ! 停止状态下 SMC 每周期把目标锁到当前角度, 所以那时 q_des == q_actual —— 这是如实反映,
 *   不是 bug. 拟合时不要把停止态样本当成"指令 = 某姿态".
 */
void GimbalDataLogTask(void)
{
    DataLoggerSample s;

    /* USB 未枚举完成时不采样: 否则环形缓冲会先攒满 70ms 陈旧数据,
     * 等主机连上再一次性倒出去 */
    if (USBIsReady())
    {
        s.timestamp_us = osKernelSysTick() * 1000U;
        s.pose_id = DataLogger_GetPoseId();

        /* J2 = 达妙 DM4310 */
        s.q2_actual = arm_4310_test->measure.angle;
        s.dq2_actual = arm_4310_test->measure.speed;
        s.tau2_fb = arm_4310_test->measure.torque;
        s.q2_des = arm_4310_test->smc.angle_ref;
        s.dq2_des = arm_4310_test->smc.speed_ref;

        /* J3 = 灵足 RS04 */
        s.q3_actual = arm_04_test->measure.angle;
        s.dq3_actual = arm_04_test->measure.speed;
        s.tau3_fb = arm_04_test->measure.torque;
        s.q3_des = arm_04_test->smc.angle_ref;
        s.dq3_des = arm_04_test->smc.speed_ref;

        s.stable = 0; /* 第一阶段不做静止判定 */

        DataLogger_Push(&s);
    }

    /* ! 这一句必须在 if 外面, 不要挪回去. 掉线期间任务走的是"不采样"那条路,
     *   但 Drain 仍要执行 —— 它是把卡在 1 的 tx_busy 放掉的唯一机会
     *   (见 data_logger.c 里 Drain 开头的自愈分支). 掉线时不执行, tx_busy
     *   就永远清不掉, 重插后 Drain 会永久提前返回, 一行数据都发不出去 */
    DataLogger_Drain();
}
