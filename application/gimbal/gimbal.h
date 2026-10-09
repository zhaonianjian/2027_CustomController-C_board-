#ifndef GIMBAL_H
#define GIMBAL_H

/**
 * @brief 初始化云台,会被RobotInit()调用
 * 
 */
void GimbalInit();

/**
 * @brief 云台任务
 * 
 */
void GimbalTask();

/**
 * @brief 数据采集采样一次(100Hz, 由 robot_task.h 里的最低优先级任务调用).
 * @note  取数在这里而不是在 data_logger 模块里, 因为电机实例是本文件的 static 变量;
 *        实际发送是非阻塞的, 队列满了只丢数据, 不会拖慢调用者.
 */
void GimbalDataLogTask(void);

extern int a;


#endif // GIMBAL_H