#include "rsmotor.h"
#include "cmsis_os.h"
#include <stdarg.h>

static uint8_t idx;
static RSMotorInstance *rs_motor_instance[RS_MOTOR_CNT];
static osThreadId rs_task_handle[RS_MOTOR_CNT];

static uint16_t cmd_delay_time[RS_MOTOR_CNT] = {0};  // 电机上线后,延迟计时一段时间后再使能


static uint16_t float_to_uint(float x, float x_min, float x_max, int bits)
{
    float span = x_max - x_min;
    float offset = x_min;
    if(x > x_max) x = x_max;
    else if(x < x_min) x = x_min;
    return (uint16_t)((x - offset) * ((float)((1 << bits) - 1)) / span);
}
static float uint_to_float(int x_int, float x_min, float x_max, int bits)
{
    float span = x_max - x_min;
    float offset = x_min;
    return ((float)x_int) * span / ((float)((1 << bits) - 1)) + offset;
}

/**
 * @brief 写入单个参数
 * @param index: 参数编号索引
 * @param ref: 参数值
 */
static void RSMotorWriteParam(RSMotorInstance* motor, uint16_t index, float ref)
{
    motor->send_mailbox.txCanIdEx.mode = 0x12;
    motor->send_mailbox.txCanIdEx.data = motor->can_instace->rx_id;
    motor->can_instace->txconf.ExtId = *(uint32_t*)&motor->send_mailbox.txCanIdEx;
    memset(motor->can_instace->tx_buff, 0, 8);
    memcpy(motor->can_instace->tx_buff, (uint8_t*)&index, 2);
    switch (index)
    {
        case RS_RUN_MODE:
            uint8_t val = (uint8_t)ref;
            memcpy(motor->can_instace->tx_buff + 4, (uint8_t*)&val, 1);
            break;
        default:
            memcpy(motor->can_instace->tx_buff + 4, (uint8_t*)&ref, 4);
            break;
    }
    CANTransmit(motor->can_instace, 1);
    // DWT_Delay(0.0003f);
}

/**
 * @brief 运控模式电机控制,即MIT控制
 */
static void RSMotorControlMIT(RSMotorInstance* motor)
{
    uint16_t pos_tmp, vel_tmp, Kp_tmp, Kd_tmp, torque_tmp;

    LIMIT_MIN_MAX(motor->send_mailbox.angle_des, RS_P_MIN, RS_P_MAX);
    LIMIT_MIN_MAX(motor->send_mailbox.speed_des, RS_V_MIN, RS_V_MAX);
    LIMIT_MIN_MAX(motor->send_mailbox.torque_des, RS_T_MIN, RS_T_MAX);
    LIMIT_MIN_MAX(motor->send_mailbox.Kp, RS_KP_MIN, RS_KP_MAX);
    LIMIT_MIN_MAX(motor->send_mailbox.Kd, RS_KD_MIN, RS_KD_MAX);

    motor->send_mailbox.txCanIdEx.mode = 0x1;
    motor->send_mailbox.txCanIdEx.data = float_to_uint(motor->send_mailbox.torque_des, RS_T_MIN, RS_T_MAX, 16);
    motor->can_instace->txconf.ExtId = *(uint32_t*)&motor->send_mailbox.txCanIdEx;
   
    pos_tmp = float_to_uint(motor->send_mailbox.angle_des, RS_P_MIN, RS_P_MAX, 16);
    vel_tmp = float_to_uint(motor->send_mailbox.speed_des, RS_V_MIN, RS_V_MAX, 16);
    torque_tmp = float_to_uint(motor->send_mailbox.torque_des, RS_T_MIN, RS_T_MAX, 16);
    Kp_tmp = float_to_uint(motor->send_mailbox.Kp, RS_KP_MIN, RS_KP_MAX, 16);
    Kd_tmp = float_to_uint(motor->send_mailbox.Kd, RS_KD_MIN, RS_KD_MAX, 16);

    motor->can_instace->tx_buff[0] = (uint8_t)(pos_tmp >> 8);
    motor->can_instace->tx_buff[1] = (uint8_t)(pos_tmp);
    motor->can_instace->tx_buff[2] = (uint8_t)(vel_tmp >> 8);
    motor->can_instace->tx_buff[3] = (uint8_t)(vel_tmp);
    motor->can_instace->tx_buff[4] = (uint8_t)(Kp_tmp >> 8);
    motor->can_instace->tx_buff[5] = (uint8_t)(Kp_tmp);
    motor->can_instace->tx_buff[6] = (uint8_t)(Kd_tmp >> 8);
    motor->can_instace->tx_buff[7] = (uint8_t)(Kd_tmp);

    CANTransmit(motor->can_instace, 1);
    DWT_Delay(0.001f);
}

// /**
//  * @brief 调试使用，设置电机CAN_ID
//  * @param uint8_t _id: 新ID
//  */
// void RSMotorSetID(RSMotorInstance* motor, uint8_t _id)
// {
//     motor->send_mailbox.txCanIdEx.mode = 0x7;
//     motor->send_mailbox.txCanIdEx.data = (uint16_t)(motor->can_instace->rx_id | (_id << 8));
//     memset(motor->can_instace->tx_buff, 0, 8);
//     motor->can_instace->txconf.ExtId = *(uint32_t*)&motor->send_mailbox.txCanIdEx;
//     CANTransmit(motor->can_instace, 1);
//     DWT_Delay(0.1);
// }

/**
 * @brief 电机配置函数，包括：使能失能，设置零位，设置CANID
 */
void RSMotorConfig(RSMotorInstance* motor, RSMotor_ConfigType_e _type, ...)
{
    motor->send_mailbox.txCanIdEx.mode = _type;
    motor->send_mailbox.txCanIdEx.data = motor->can_instace->rx_id;
    memset(motor->can_instace->tx_buff, 0, 8);

    switch (_type)
    {
        case RS_SET_ZERO_POSITION:
            motor->can_instace->tx_buff[0] = 1;
            break;
        case RS_SET_CANID:
            va_list args;
            va_start(args, _type);
            uint8_t new_id = (uint8_t)va_arg(args, int);
            motor->send_mailbox.txCanIdEx.data = (uint16_t)(motor->can_instace->rx_id | (new_id << 8));
            va_end(args);
            break;
        default:
            break;
    }

    motor->can_instace->txconf.ExtId = *(uint32_t*)&motor->send_mailbox.txCanIdEx;
    CANTransmit(motor->can_instace, 1);
    DWT_Delay(0.0003f);
}

/**
 * @brief 接口函数,设置电机参数
 */
void RSMotorSetAngle(RSMotorInstance *motor, float _angle)
{   // 角度
    motor->send_mailbox.angle_des = _angle;
}
void RSMotorSetSpeed(RSMotorInstance *motor, float _speed)
{   // 速度
    motor->send_mailbox.speed_des = _speed;
}
void RSMotorSetTorque(RSMotorInstance *motor, float _torque)
{   // 力矩
    motor->send_mailbox.torque_des = _torque;
}
void RSMotorSetCoefficient(RSMotorInstance *motor, float _Kp, float _Kd)
{   // 比例系数和微分系数
    motor->send_mailbox.Kp = _Kp;
    motor->send_mailbox.Kd = _Kd;
}
void RSMotorSetRef(RSMotorInstance *motor, float ref)
{   // 设置电机期望值
     motor->motor_controller.pid_ref = ref;
}
void RSMotorSetCtrlType(RSMotorInstance *motor, RS_Motor_Ctrl_Type_e _type)
{   // 力矩来源:PID串级 / 滑模
    motor->motor_ctrl_type = _type;
}
void RSMotorEnable(RSMotorInstance *motor)
{
    motor->stop_flag = MOTOR_ENALBED;
}
void RSMotorStop(RSMotorInstance *motor)
{
    motor->stop_flag = MOTOR_STOP;
}


static void RSMotorLostCallback(void *motor_ptr)
{
    LOGWARNING("[RSMotor] motor lost");
}

static void RSMotorDecode(CANInstance *motor_can)
{    
    uint16_t tmp; // 用于暂存解析值,稍后转换成float数据,避免多次创建临时变量
    uint8_t *rxbuff = motor_can->rx_buff;                       // 8字节数据
    RSMotorInstance *motor = (RSMotorInstance *)motor_can->id;  // 将can实例中保存的id转换成电机实例的指针
    RSMotor_Measure_s *measure = &(motor->measure);
    measure->rxCanIdEx = *(RSMotor_ExCanIdInfo_t*)&motor_can->rx_extid; // 将29位扩展帧ID解包为结构体

    DaemonReload(motor->daemon); // 喂狗

    if (measure->rxCanIdEx.mode != 0x2)
        return;

    measure->last_angle = measure->angle;
    tmp = (uint16_t)((rxbuff[0] << 8) | rxbuff[1]);
    measure->angle = uint_to_float(tmp, RS_P_MIN, RS_P_MAX, 16);

    tmp = (uint16_t)((rxbuff[2] << 8) | rxbuff[3]);
    measure->speed = uint_to_float(tmp, RS_V_MIN, RS_V_MAX, 16);

    tmp = (uint16_t)((rxbuff[4] << 8) | rxbuff[5]);
    measure->torque = uint_to_float(tmp, RS_T_MIN, RS_T_MAX, 16);

    tmp = (uint16_t)((rxbuff[6] << 8) | rxbuff[7]);
    measure->temperature = (float)(tmp / 10.0f);

    memcpy(measure, (uint8_t*)&measure->rxCanIdEx + 1, 2);

    // 若配置了参数表的zero_stat为1,即编码器初始化范围为(-pi, pi),则无需使用total_angle
    // 若未配置,则建议使用total_angle
    // if (measure->angle - measure->last_angle > 3.1416f)
    //     measure->total_round--;
    // else if (measure->angle - measure->last_angle < -3.1416f)
    //     measure->total_round++;
    // measure->total_angle = measure->total_round * 6.2832f + measure->angle;
}

RSMotorInstance* RSMotorInit(Motor_Init_Config_s *config)
{
    RSMotorInstance *motor = (RSMotorInstance *)malloc(sizeof(RSMotorInstance));
    memset(motor, 0, sizeof(RSMotorInstance));
    
    motor->motor_settings = config->controller_setting_init_config;
    PIDInit(&motor->motor_controller.current_PID, &config->controller_param_init_config.current_PID);
    PIDInit(&motor->motor_controller.speed_PID, &config->controller_param_init_config.speed_PID);
    PIDInit(&motor->motor_controller.angle_PID, &config->controller_param_init_config.angle_PID);
    motor->motor_controller.other_angle_feedback_ptr = config->controller_param_init_config.other_angle_feedback_ptr;
    motor->motor_controller.other_speed_feedback_ptr = config->controller_param_init_config.other_speed_feedback_ptr;
    motor->motor_controller.Kp = config->controller_param_init_config.Kp;
    motor->motor_controller.Kd = config->controller_param_init_config.Kd;

    config->can_init_config.can_module_callback = RSMotorDecode;
    config->can_init_config.id = motor;
    config->can_init_config.rx_id = 0x10 + config->can_init_config.tx_id; // 协议中的Master_ID
    motor->can_instace = CANRegister(&config->can_init_config);

    // 根据协议，扩展ID中不变的部分直接赋值
    motor->send_mailbox.txCanIdEx.id = config->can_init_config.tx_id;
    motor->send_mailbox.txCanIdEx.reserved = 0;

    Daemon_Init_Config_s conf = {
        .callback = RSMotorLostCallback,
        .owner_id = motor,
        .reload_count = 30,
    };
    motor->daemon = DaemonRegister(&conf);

    rs_motor_instance[idx++] = motor;
    return motor;
}

/***********************************************************************************************************************
 * @brief 初始化滑模控制参数
 * @note  这里不再去读motor->measure.angle当目标:初始化时一帧反馈都还没收到,读到的必然是0,
 *        会让电机一使能就朝编码器零位甩过去.目标角由RSMotorSMCControl在停止状态下自动
 *        锁定为当前角度(即"就地保持"),需要动的时候再由应用层调RSMotorSMCSetRef.
 **********************************************************************************************************************/
void RSMotorSMCInit(RSMotorInstance *motor,
                    float lambda,
                    float Ks,
                    float phi, // φ
                    float torque_limit)
{
    SMC_Init_Config_s config;

    if (motor == NULL)
        return;

    motor->motor_ctrl_type = RS_CTRL_TYPE_SMC;

    /* 力矩走MIT帧的力矩字段,超过RS_T_MAX的值打包时会被夹住,这里先夹一次 */
    if (torque_limit > RS_T_MAX)
        torque_limit = RS_T_MAX;

    if (torque_limit < 0.0f)
        torque_limit = 0.0f;

    config.lambda = lambda;
    config.Ks = Ks;
    config.phi = phi;
    config.torque_limit = torque_limit;
    config.Ki = 0.0f; /* 积分默认关闭,由RSMotorSMCSetIntegral打开 */
    config.i_limit = 0.0f;
    config.d_lpf_rc = RS_SMC_DERIV_LPF_RC;

    SMCInit(&motor->smc, &config);
}

/***********************************************************************************************************************
 * @brief 设置滑模控制的积分项
 * @param Ki 积分增益,置0即关闭积分(回到纯滑模)
 * @param i_limit 积分项限幅,建议取Ks量级(积分项单独不应该顶满切换增益)
 * @note  纯滑模的边界层内是PD,常值扰动(重力/摩擦)必然留下静差 G/Kp_eq,
 *        这一项就是为了消掉它. 在线改参数可以直接在调试器里改motor->smc的字段
 **********************************************************************************************************************/
void RSMotorSMCSetIntegral(RSMotorInstance *motor,
                           float Ki,
                           float i_limit)
{
    if (motor == NULL)
        return;

    SMCSetIntegral(&motor->smc, Ki, i_limit);
}

/***********************************************************************************************************************
 * @brief 设置滑模切换增益 Ks (台架调试用: Ks=Ki=0 即"纯重力补偿/自由拖动")
 * @note  常规整定不要用这个, 一次给全的入口是 RSMotorSMCInit
 **********************************************************************************************************************/
void RSMotorSMCSetSwitchingGain(RSMotorInstance *motor,
                                float Ks)
{
    if (motor == NULL)
        return;

    SMCSetSwitchingGain(&motor->smc, Ks);
}

/***********************************************************************************************************************
 * @brief 设置前馈力矩(机械臂重力补偿等),单位N*m
 * @note  只写进SMC实例,加法和限幅都在SMCCalculate里做(见smc.c).
 *        这里不做RS_T_MAX夹取: 前馈是"加在滑模输出之外"的一项,
 *        总输出的上限由打包时的LIMIT_MIN_MAX(torque_des, RS_T_MIN, RS_T_MAX)兜底
 **********************************************************************************************************************/
void RSMotorSMCSetFeedforward(RSMotorInstance *motor,
                              float ff_torque)
{
    if (motor == NULL)
        return;

    SMCSetFeedforward(&motor->smc, ff_torque);
}

/***********************************************************************************************************************
 * @brief 设置滑模控制目标
 * @param angle_ref 目标角度，单位 rad
 * @param speed_ref 目标速度，单位 rad/s
 * @note  与PID分支一样尊重 motor_reverse_flag: PID分支每周期做 pid_ref *= -1,
 *        这里在写入时就把符号翻好,存进smc.angle_ref的是"电机坐标系下的目标".
 *        这样同一个电机在PID/SMC之间切换时转向不会反过来.
 *        代价: 运行中才改 motor_reverse_flag 的话, 需要重新调一次本函数.
 **********************************************************************************************************************/
void RSMotorSMCSetRef(RSMotorInstance *motor,
                      float angle_ref,
                      float speed_ref)
{
    if (motor == NULL)
        return;

    /* 超出MIT帧编码范围的值在打包时会被截断,这里先夹住,免得调试时看不出问题 */
    LIMIT_MIN_MAX(angle_ref, RS_P_MIN, RS_P_MAX);
    LIMIT_MIN_MAX(speed_ref, RS_V_MIN, RS_V_MAX);

    if (motor->motor_settings.motor_reverse_flag == MOTOR_DIRECTION_REVERSE)
    {
        angle_ref = -angle_ref;
        speed_ref = -speed_ref;
    }

    SMCSetRef(&motor->smc, angle_ref, speed_ref);
}

/***********************************************************************************************************************
 * @brief 灵足电机位置滑模控制(接线层)
 *
 * 算法本体在 SMCCalculate(): e/edot -> 低通 -> s -> sat -> 条件积分 -> 限幅。
 * 这里只负责把电机反馈接进去、把结果填进MIT帧,以及停止状态的处理。
 *
 * 说明：
 * 1. 只用电机自身的力矩接口,不依赖电机内部MIT刚度阻尼(Kp=Kd=0)
 * 2. 停止状态下不控制:目标角锁定为当前角度并清掉积分,重新使能时是"就地保持"
 *
 * ! 注意这里的 SMCSetRef 用的是算法层接口, 故意绕开 RSMotorSMCSetRef 的符号翻转:
 *   停止时锁的是 measure.angle, 它本来就在电机坐标系里, 再翻一次符号就锁反了.
 **********************************************************************************************************************/
static void RSMotorSMCControl(RSMotorInstance *motor)
{
    if (motor == NULL)
        return;

    /* 停止状态:不输出力矩,把目标锁在当前角度,并清掉控制器内部状态.
     * 注意初始化时一帧反馈都还没收到,只要应用层没使能过,就会停在这条分支上,
     * 所以不会出现"一使能就朝0位甩"的情况 */
    if (motor->stop_flag == MOTOR_STOP)
    {
        SMCReset(&motor->smc);
        SMCSetRef(&motor->smc, motor->measure.angle, 0.0f);

        RSMotorSetCoefficient(motor, 0.0f, 0.0f);
        RSMotorSetTorque(motor, 0.0f);
        return;
    }

    /* MIT模式：
     *
     * P  = 0
     * V  = 0
     * Kp = 0
     * Kd = 0
     * T  = 滑模控制器输出
     */

    RSMotorSetAngle(motor, 0.0f);
    RSMotorSetSpeed(motor, 0.0f);
    RSMotorSetCoefficient(motor, 0.0f, 0.0f);
    RSMotorSetTorque(motor, SMCCalculate(&motor->smc,
                                         motor->measure.angle,
                                         motor->measure.speed));
}


void RSMotorControl()
{
    RSMotorInstance* motor;
    Motor_Control_Setting_s *motor_setting;
    Motor_Controller_s *motor_controller;
    RSMotor_Measure_s *measure;
    float pid_measure, pid_ref;                             // 电机PID测量值和设定值

    for(size_t i = 0; i < idx; ++i)
    {
        motor = rs_motor_instance[i];
        motor_setting = &motor->motor_settings;
        motor_controller = &motor->motor_controller;
        measure = &motor->measure;

        /* SMC 与 PID 必须互斥: 两条路都要往 send_mailbox 里写力矩, 而且PID串级下来的
         * pid_ref 和滑模输出完全是两回事. 所以整段用 if/else 分开, 不能只在末尾加个判断
         * (与DMMotorTask里处理 DM_CTRL_TYPE_SMC 的方式一致) */
        if (motor->motor_ctrl_type == RS_CTRL_TYPE_SMC)
        {
            /* 滑模控制: 力矩由SMCCalculate直接给出, 不走PID串级 */
            RSMotorSMCControl(motor);
        }
        else
        {
            // 若使用的是total_angle, 则取消注释后半段内容
            pid_ref = motor_controller->pid_ref;// - measure->total_round * 6.2832f; // 保存设定值,防止motor_controller->pid_ref在计算过程中被修改

            if (motor_setting->motor_reverse_flag == MOTOR_DIRECTION_REVERSE)
                pid_ref *= -1; // 设置反转

            // RSMotorSetAngle(motor, pid_ref); // 设置角度

            // pid_ref会顺次通过被启用的闭环充当数据的载体
            // 计算位置环,只有启用位置环且外层闭环为位置时会计算速度环输出
            if ((motor_setting->close_loop_type & ANGLE_LOOP) && motor_setting->outer_loop_type == ANGLE_LOOP)
            {
                if (motor_setting->angle_feedback_source == OTHER_FEED)
                    pid_measure = *motor_controller->other_angle_feedback_ptr;
                else
                    pid_measure = measure->angle; // MOTOR_FEED,对total angle闭环,防止在边界处出现突跃
                // 更新pid_ref进入下一个环
                pid_ref = PIDCalculate(&motor_controller->angle_PID, pid_measure, pid_ref);
            }

            // 计算速度环,(外层闭环为速度或位置)且(启用速度环)时会计算速度环
            if ((motor_setting->close_loop_type & SPEED_LOOP) && (motor_setting->outer_loop_type & (ANGLE_LOOP | SPEED_LOOP)))
            {
                if (motor_setting->feedforward_flag & SPEED_FEEDFORWARD)
                    pid_ref += *motor_controller->speed_feedforward_ptr;

                if (motor_setting->speed_feedback_source == OTHER_FEED)
                    pid_measure = *motor_controller->other_speed_feedback_ptr;
                else // MOTOR_FEED
                    pid_measure = measure->speed;
                // 更新pid_ref进入下一个环
                pid_ref = PIDCalculate(&motor_controller->speed_PID, pid_measure, pid_ref);
            }

            RSMotorSetTorque(motor, pid_ref); // 设置转矩
            RSMotorSetCoefficient(motor, motor->motor_controller.Kp, motor->motor_controller.Kd); // 设置电机系数


            // STOP状态下，把速度值设为0
            if(motor->stop_flag == MOTOR_STOP)
            {
                RSMotorSetCoefficient(motor, 0, 0); // 设置电机系数
                RSMotorSetTorque(motor, 0); // 设置转矩为0
                motor->motor_controller.angle_PID.Iout = 0;     // STOP状态下，清除积分值
            }
        }
        
        if (DaemonIsOnline(motor->daemon) == 0)
        {
            RSMotorWriteParam(motor, RS_RUN_MODE, 0);   // 运控模式
            // RSMotorConfig(motor, RS_ENABLE); // 使能电机
            motor->if_cmd = 0;
            cmd_delay_time[i] = 0;
            continue;
        }
        else if (motor->if_cmd == 0) // 电机在线后,如果没有命令,需要延时发送使能命令
        {
            RSMotorWriteParam(motor, RS_RUN_MODE, 0);   // 运控模式
            if(cmd_delay_time[i] ++ > 500)
            {
                // RSMotorWriteParam(motor, RS_RUN_MODE, 0); // 运控模式
                RSMotorConfig(motor, RS_ENABLE); // 使能电机
                motor->if_cmd = 1; // 设置标志位,防止重复发送
            }
            continue;
        }

        
        // RSMotorConfig(motor, RS_SET_ZERO_POSITION); // 设置零位
        // RSMotorWriteParam(motor, RS_RUN_MODE, 5);
        // RSMotorConfig(motor, RS_ENABLE);
        // RSMotorWriteParam(motor, RS_SPEED_LIMIT, 3.0f);//motor->send_mailbox.speed_des);
        // RSMotorWriteParam(motor, RS_ANGLE_SET, motor->send_mailbox.angle_des);
        if (motor->if_cmd)
            RSMotorControlMIT(motor);
    }
}

