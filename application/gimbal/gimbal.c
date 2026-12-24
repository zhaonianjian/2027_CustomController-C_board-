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
#include "gravity_comp.h"
#include "main.h" /* 提供 HAL 头与引脚定义 */
#include "bsp_usb.h"
#include "cmsis_os.h"

static DJIMotorInstance *arm_6020_0; 
static DMMotorInstance *arm_4310_test; // 测试电机
static RSMotorInstance *arm_04_test;

static float arm_s[2]={0.9f, 0.7f};

/* 总前馈上限: 重力最大 1.80/3.66, 反馈最大 1.5, 留一点余量.
 * DM4310 的 torque_limit = 6.0, RS04 = 8.0, 不会撞到. */
#define FB_FF_LIMIT_J2 4.0f
#define FB_FF_LIMIT_J3 5.5f

static float FBClamp(float v, float lo, float hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}


/* ==========================================================================
 * 控制模式(编译期三选一)
 *
 * 控制律   tau = Ks*sat(s/phi) + i_term + ff_torque
 * ========================================================================== */
#define ARM_MODE_GRAVITY_ONLY 0 /* 只重力前馈(位置环断开): 仅台架拖动测试用 */
#define ARM_MODE_GRAVITY_SMC 1  /* 前馈 + SMC: 正常模式 */
#define ARM_MODE_SMC_ONLY 2     /* 只 SMC(前馈关掉): 加前馈之前的基线 */

#define ARM_CTRL_MODE ARM_MODE_GRAVITY_ONLY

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
    Motor_Init_Config_s m6020_test_motor_config = {
        .can_init_config = {
            .can_handle = &hcan1,
            .tx_id = 1, // can2
        },
        .motor_type = GM6020,
    };
    arm_6020_0 = DJIMotorInit(&m6020_test_motor_config);

    Motor_Init_Config_s m4310_test_motor_config = {
        .can_init_config = {
            .can_handle = &hcan1,
            .tx_id = 3, // can2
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
                   2.5f,  // Ks:     切换增益, 必须大于扰动上界
                   3.0f,  // phi(φ): 边界层厚度, 越小越硬也越容易抖
                   6.0f); // torque_limit: 输出安全限幅, 应当 >= Ks + i_limit
    DMMotorSMCSetIntegral(arm_4310_test,
                          -40.0f, // Ki:      积分增益, 消掉常值扰动(重力/摩擦)留下的静差
                          2.5f); // i_limit: 积分项限幅

    Motor_Init_Config_s mRS_04_test_motor_config = {
        .can_init_config = {
            .can_handle = &hcan1,
            .IDE = CAN_ID_EXT,
            .tx_id = 2, // can2
        },
        .motor_type = RS,
    };
    arm_04_test = RSMotorInit(&mRS_04_test_motor_config);
    RSMotorSMCInit(arm_04_test,
                   10.0f,  // lambda: 滑模面参数λ, 决定误差收敛时间常数 1/λ
                   3.0f,  // Ks:     切换增益, 必须大于扰动上界
                   3.0f,  // phi(φ): 边界层厚度, 越小越硬也越容易抖
                   8.0f); // torque_limit: 输出安全限幅, 应当 >= Ks + i_limit
    RSMotorSMCSetIntegral(arm_04_test,
                          40.0f, // Ki:      积分增益, 消掉常值扰动(重力/摩擦)留下的静差
                          2.5f); // i_limit: 积分项限幅

    gimbal_pub = PubRegister("gimbal_feed", sizeof(Gimbal_Upload_Data_s));
    gimbal_sub = SubRegister("gimbal_cmd", sizeof(Gimbal_Ctrl_Cmd_s));

    /* 重力前馈模型(系数在 modules/algorithm/gravity_comp.c 里, 换零位后必须重辨识) */
    GravityCompInit();


#if ARM_CTRL_MODE == ARM_MODE_SMC_ONLY
    GravityCompSetEnable(0);
#else
    GravityCompSetEnable(1);
#endif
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
    SubGetMessage(gimbal_sub, &gimbal_cmd_recv);

    if (gimbal_cmd_recv.motor_init_finish) // 等待电机收到反馈值，且目标值被初始化为当前值
    {
        switch (gimbal_cmd_recv.gimbal_mode)
        {
        case GIMBAL_MODE_STOP:

            DJIMotorStop(arm_6020_0);
            DMMotorStop(arm_4310_test);
            RSMotorStop(arm_04_test);

            /* SMCReset只清电机侧的ff_torque, 清不到本模块的爬升状态. 不同步清的话,
             * 下次使能第一拍会从上一轮的输出值开始, 与电机侧的0对不上 */
            GravityCompReset();

            break;
        case GIMBAL_MODE_ENABLE:

#if ARM_CTRL_MODE == ARM_MODE_GRAVITY_ONLY
            /* 断开位置环, 只留前馈(见文件头"控制模式"说明)
             * 用 0 作为 Ki 传参会顺带把 i_term 清零, 不会有残留积分. */
            DMMotorSMCSetSwitchingGain(arm_4310_test, 0.0f);
            DMMotorSMCSetIntegral(arm_4310_test, 0.0f, 0.0f);
            RSMotorSMCSetSwitchingGain(arm_04_test, 0.0f);
            RSMotorSMCSetIntegral(arm_04_test, 0.0f, 0.0f);
#endif

            /* 重力前馈: 每周期重算并写入. 用 measure.angle(电机原始坐标系)而不是
             * target_arm_angle —— 模型是在这个坐标系里辨识的, 两者不能混.
             *
             * 三个模式都走这一段:
             *   GRAVITY_ONLY / GRAVITY_SMC -> 输出模型算出的力矩
             *   SMC_ONLY                   -> 模型已在上电时被 GravityCompSetEnable(0)
             *                                 关掉, Calculate 直接返回 0, 这里写进去的
             *                                 就是 0. 仍然每周期显式写一遍, 而不是靠
             *                                 SMCReset 把 ff_torque 留在 0 —— 依赖重置
             *                                 语义的话, 一旦有位图之外的路径进来就是
             *                                 残留前馈. */
            {
                float tau2_ff = 0.0f;
                float tau3_ff = 0.0f;
                GravityCompCalculate(arm_4310_test->measure.angle,
                                     arm_04_test->measure.angle,
                                     &tau2_ff, &tau3_ff);
            /* 力反馈叠加: cmd 已做滤波/死区/限幅/斜坡, 这里只相加和总限幅.
                 * [0]=RS04(从板J2), [1]=DM4310(从板J3), 与 target_arm_angle 的索引一致. */
                tau2_ff = FBClamp(tau2_ff + gimbal_cmd_recv.arm_fb_torque[1],
                                  -FB_FF_LIMIT_J2, FB_FF_LIMIT_J2);
                tau3_ff = FBClamp(tau3_ff + gimbal_cmd_recv.arm_fb_torque[0],
                                  -FB_FF_LIMIT_J3, FB_FF_LIMIT_J3);
                tau2_ff *= arm_s[1];
                tau3_ff *= arm_s[0];
                DMMotorSMCSetFeedforward(arm_4310_test, tau2_ff);
                RSMotorSMCSetFeedforward(arm_04_test, tau3_ff);
            }

            DJIMotorEnable(arm_6020_0);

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
    // GimbalAliveCheck();

    // if ((gimbal_feedback_data.gimbal_state == GIMBAL_DIE) || (gimbal_cmd_recv.DM4310ReCmd))
    // {
    //     DMMotorSetMode(DM_CMD_MOTOR_MODE, arm_4310_4); // 使能电机
    //     DMMotorSetMode(DM_CMD_MOTOR_MODE, arm_4310_5); // 使能电机
    // }

    gimbal_feedback_data.feedback_arm_angle[0] = arm_04_test->measure.angle;
    gimbal_feedback_data.feedback_arm_angle[1] = arm_4310_test->measure.angle;
    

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

        /* 前馈与积分项: 与上面同源(都取自 motor->smc), 所以和 measure/smc.angle_ref
         * 处在同一坐标系, 可以直接和 tau_fb 相减。
         *
         * ! 这两个量由 DMMotorTask/RSMotorTask(1kHz)在另一条任务里写, 本任务 100Hz 读,
         *   是跨任务的无锁读 —— 32 位对齐浮点在 Cortex-M4 上单指令完成, 不会读到半个数,
         *   与既有 angle_ref/speed_ref 的读法一致。值可能是"上一毫秒"的, 但控制周期
         *   与采样周期本来就不同步, 这点陈旧性不影响判读(本来也不是逐拍对齐的日志) */
        s.tau2_ff = arm_4310_test->smc.ff_torque;
        s.tau3_ff = arm_04_test->smc.ff_torque;
        s.i2_term = arm_4310_test->smc.i_term;
        s.i3_term = arm_04_test->smc.i_term;

        s.stable = 0; /* 第一阶段不做静止判定 */

        DataLogger_Push(&s);
    }

    /* ! 这一句必须在 if 外面, 不要挪回去. 掉线期间任务走的是"不采样"那条路,
     *   但 Drain 仍要执行 —— 它是把卡在 1 的 tx_busy 放掉的唯一机会
     *   (见 data_logger.c 里 Drain 开头的自愈分支). 掉线时不执行, tx_busy
     *   就永远清不掉, 重插后 Drain 会永久提前返回, 一行数据都发不出去 */
    DataLogger_Drain();
}
