/**
 ******************************************************************************
 * @file	 gravity_comp.h
 * @brief	机械臂 J2/J3 静态重力矩前馈模型 —— 由台架静态姿态数据辨识得到
 *
 * 模型形式(角度 rad, 输出 N*m):
 *   tau2 = c20 + c21*sin(q2+q3) + c22*cos(q2+q3)
 *   tau3 = c30 + c31*sin(q2) + c32*cos(q2) + c33*sin(q3) + c34*cos(q3)
 *
 * ! 坐标约定: q2/q3 取 motor->measure.angle, 即"电机原始坐标系"下的角度,
 *   未经 motor_reverse_flag 翻转. 这与 SMCCalculate 收到的量、以及辨识数据
 *   的来源完全一致, 所以系数不需要额外翻符号.
 *   换零位、重装机械臂、换电机 ID 方向之后必须重新辨识, 否则前馈会推错方向.
 *
 * ! 两个关节的基函数刻意不同, 这是数据选的, 不是笔误:
 *   J2 的 sin q2 / cos q2 单项系数实测 ≈0 (0.003 / -0.022, 而 cos(q2+q3) 是 1.355),
 *   说明 J2 的重力矩几乎全部来自远端连杆, 加 q2 单项只会引入方差;
 *   J3 反倒必须同时有 q2 项和 q3 项 —— 用 (q2+q3) 代替会把拟合残差从 0.14
 *   抬到 1.18 N*m, 说明 J3 轴相对 J2 轴有倾角, 不是理想平面二连杆.
 *
 * 与 SMC 的关系: 本模块只负责算出重力矩, 由应用层每周期写进
 * DMMotorSMCSetFeedforward()/RSMotorSMCSetFeedforward(). 前馈把重力接走之后,
 * Ks 就只需要盖"摩擦 + 模型误差", 积分项也从"顶满 2.5N*m 限幅"回到线性区
 * ——这正是加前馈的全部意义(见 spec §9.3 的下沉警告).
 ******************************************************************************
 */
#ifndef GRAVITY_COMP_H
#define GRAVITY_COMP_H

#include "stdint.h"

/**
 * @brief 初始化: 清空爬升状态, 使能位恢复到编译期默认值.
 * @note  不初始化 DWT —— 那由系统启动流程负责.
 */
void GravityCompInit(void);

/**
 * @brief 开关重力前馈. 关闭时 Calculate 恒输出 0, 行为等同于没有本模块.
 *
 * @note  这是给台架 A/B 对比用的: 关掉即可回到"纯 SMC + 积分顶重力"的原始行为,
 *        不需要重新烧录. 关闭的同时会把爬升状态清零.
 * @param on 0=关闭, 非0=开启
 */
void GravityCompSetEnable(uint8_t on);

/**
 * @brief 读当前使能位
 * @return uint8_t 1=开启, 0=关闭
 */
uint8_t GravityCompIsEnabled(void);

/**
 * @brief 清空前馈的爬升状态(把内部输出拉回 0), 不动使能位.
 * @note  停止/失能时应当调用. 否则重新使能的第一拍会从"上一次的输出"开始爬,
 *        而电机侧的 ff_torque 已被 SMCReset 清零, 两边对不上.
 */
void GravityCompReset(void);

/**
 * @brief 按当前姿态算出两关节的重力前馈力矩.
 *
 * @note  内部用 DWT 实测调用周期做爬升限速, 所以必须在固定周期的任务里调用
 *        (当前是 GimbalTask, 200Hz).
 *        爬升限速的存在是为了"运行中开关前馈"这个动作: 若不做限速, 在保持
 *        姿态时打开前馈会瞬间叠加一份力矩, 而积分项此时还没退掉, 手臂会弹一下.
 *        正常"从停止态使能"的路径上积分项本来就从 0 开始, 限速几乎看不出来.
 *
 * @param q2     J2 角度 rad (motor->measure.angle, 电机原始坐标系)
 * @param q3     J3 角度 rad (同上)
 * @param tau2   输出 J2 前馈力矩 N*m, 传 NULL 表示不需要
 * @param tau3   输出 J3 前馈力矩 N*m, 传 NULL 表示不需要
 */
void GravityCompCalculate(float q2, float q3, float *tau2, float *tau3);

#endif /* GRAVITY_COMP_H */
