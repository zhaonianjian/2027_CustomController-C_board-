#include "gravity_comp.h"
#include "bsp_dwt.h"

#include <math.h>

/* ==========================================================================
 * 辨识结果 —— 数据来源: gravity_data/ 下 92 份 100Hz 记录 (2026-10-13 一次连续
 * 上电, 19:53:47~20:16:31, 时间戳 107.6s~1482.5s 无复位, 共 92102 行).
 * 采集时烧的是 ARM_MODE_SMC_ONLY(前馈关闭), 静态重力全部由积分项承担 ——
 * 此时 measure.torque 就是重力载荷, 这正是辨识要的观测值.
 *
 * 处理链: 位置滑窗判静止(30 样本 / 0.01rad) 切出 851 段; 剔除积分饱和段
 * (|i_term| >= 2.3, 此时输出已被 i_limit=2.5 限幅, 不反映真实重力) 后得
 * 689 个观测; 每段取力矩中位数; 对基函数做线性最小二乘.
 *
 * 基函数是按"留一整个文件"(leave-one-FILE-out)交叉验证选的, 不是按拟合残差 ——
 * 同一份记录内的姿态强相关, 按段留一会把误差估小. 候选基的 LOO-file RMS:
 *   J2  1+s23+c23 0.136 | 1+s2+c2+s23+c23 0.131 <-选中 | 七项 0.131
 *   J3  1+s2+c2+s3+c3 0.246 | 1+s3+c3+s23+c23 0.123 <-选中 | 七项 0.123
 * ! J3 的旧基(1+s2+c2+s3+c3)在这批数据上是错的: 它把 q3 的重力写成 q2 与 q3
 *   的分离函数, 而实际是 (q2+q3) 的旋转. 换新基后 LOO 直接减半.
 *
 * 质量指标: J2 拟合RMS 0.127 / LOO-file 0.131 / 最大残差 0.35 N*m
 *           J3 拟合RMS 0.120 / LOO-file 0.123 / 最大残差 0.35 N*m
 * 噪声地板(残差已到这一量级, 再改基也不会更好):
 *   同姿态(±0.05rad)重复测量的极差中位数 J2 0.29 / J3 0.18 N*m (摩擦滞回);
 *   逐次采集的均值残差 std J2 0.085 / J3 0.072 N*m (每次上电的固有偏移).
 *   残差分解: J2 0.127^2 = 0.085^2(采集间) + 0.095^2(采集内).
 *
 * 主项系数的按文件自助法 95% 区间(2000 次, 自动包含上面那个采集间偏移):
 *   J2 cos(q2+q3) = +1.524  [1.465, 1.575]
 *   J3 cos(q3)    = -2.160  [-2.194, -2.130]
 *
 * ! 与上一版(2026-10-12, 已失)的差异, 换机构/换零位前必读:
 *   J2 的 cos(q2+q3) 系数由 1.355 变为 1.524, 老值落在新数据的 95% 区间之外;
 *   只取老数据覆盖的 q2∈[0,1.5] 重拟合得 1.464(条件数由 6.7 恶化到 29.7) ——
 *   说明这个偏移主要是老数据 q2 覆盖太差导致的有偏估计, 不是机械改动.
 *   J3 则是基函数本身错了, 见上.
 * ! 编码器零位一改, 这 10 个系数全部作废, 必须重新辨识。
 * ========================================================================== */

/* J2: tau2 = c0 + c1*sin q2 + c2*cos q2 + c3*sin(q2+q3) + c4*cos(q2+q3) */
static const float gc_coef_j2[5] = {
    -0.012510f,
    -0.104820f,
    -0.048061f,
    -0.106208f,
    +1.523663f,
};

/* J3: tau3 = c0 + c1*sin q3 + c2*cos q3 + c3*sin(q2+q3) + c4*cos(q2+q3) */
static const float gc_coef_j3[5] = {
    -0.107597f,
    -0.557359f,
    -2.160004f,
    -0.061594f,
    +0.773144f,
};

/* 编译期默认使能位. 改成 0 则本模块整体失效(前馈恒 0), 用于怀疑前馈有问题时
 * 一次性回退到原始行为 */
#define GC_ENABLE_DEFAULT 1U

/* 前馈爬升速率 N*m/s. 取 10 意味着最坏情况(观测范围内 J3 的 2.5N*m)约 0.25s
 * 爬到位(全角度上界 3.66N*m 则约 0.37s). 再快就失去了限速的意义, 再慢则在
 * "从停止使能"时手臂会有一小段下沉 */
#define GC_SLEW_RATE 10.0f

static uint8_t gc_enabled;
static float gc_ff2; /* 爬升状态: 上一次实际输出的前馈 */
static float gc_ff3;
static uint32_t gc_dwt_cnt;

static float GCClamp(float v, float lo, float hi)
{
    if (v < lo)
        return lo;
    if (v > hi)
        return hi;
    return v;
}

/**
 * @brief 一阶限速: 让 cur 朝 target 走, 单次位移不超过 rate*dt
 * @note  dt<=0 时(首次调用/计时器尚未起跳)直接跳到 target 会形成无限速率,
 *        所以这里退化为"不动" —— 宁可晚一拍到位, 不要瞬变
 */
static float GCSlew(float cur, float target, float dt)
{
    float max_step;
    float d;

    if (!(dt > 0.0f))
        return cur;

    max_step = GC_SLEW_RATE * dt;
    d = target - cur;
    d = GCClamp(d, -max_step, max_step);
    return cur + d;
}

void GravityCompInit(void)
{
    gc_enabled = GC_ENABLE_DEFAULT;
    gc_ff2 = 0.0f;
    gc_ff3 = 0.0f;
    gc_dwt_cnt = 0U;
}

void GravityCompSetEnable(uint8_t on)
{
    gc_enabled = (on != 0U) ? 1U : 0U;
    if (gc_enabled == 0U)
    {
        GravityCompReset();
    }
}

uint8_t GravityCompIsEnabled(void)
{
    return gc_enabled;
}

void GravityCompReset(void)
{
    gc_ff2 = 0.0f;
    gc_ff3 = 0.0f;
}

void GravityCompCalculate(float q2, float q3, float *tau2, float *tau3)
{
    float ff2 = 0.0f;
    float ff3 = 0.0f;

    if (gc_enabled != 0U)
    {
        float s2 = sinf(q2);
        float c2 = cosf(q2);
        float s3 = sinf(q3);
        float c3 = cosf(q3);
        float s23 = sinf(q2 + q3);
        float c23 = cosf(q2 + q3);
        float dt = DWT_GetDeltaT(&gc_dwt_cnt);

        ff2 = gc_coef_j2[0] + gc_coef_j2[1] * s2 + gc_coef_j2[2] * c2 +
              gc_coef_j2[3] * s23 + gc_coef_j2[4] * c23;
        ff3 = gc_coef_j3[0] + gc_coef_j3[1] * s3 + gc_coef_j3[2] * c3 +
              gc_coef_j3[3] * s23 + gc_coef_j3[4] * c23;

        gc_ff2 = GCSlew(gc_ff2, ff2, dt);
        gc_ff3 = GCSlew(gc_ff3, ff3, dt);

        ff2 = gc_ff2;
        ff3 = gc_ff3;
    }
    else
    {
        /* 关闭期间把状态压在 0: 重新打开时会从 0 平滑爬起, 而不是从旧值突跳 */
        gc_ff2 = 0.0f;
        gc_ff3 = 0.0f;
    }

    if (tau2 != NULL)
        *tau2 = ff2;
    if (tau3 != NULL)
        *tau3 = ff3;
}
