#include "leso.h"
#include "general_def.h"
#include "motor_def.h"

/* leso_reset: 观测器初始化(或作废后重新对齐)。
 * st  = 观测器状态体
 * y   = 本拍实测的 10 维状态
 * 做法: 状态估计直接拍成实测值(x̂ = y), 扰动估计清零(d̂ = 0)。
 * 这样上一段账目(比如起立期间)不会带到下一段。 */
void leso_reset(leso_t *st, const float y[LESO_N])
{
    for (unsigned i = 0; i < LESO_N; i++)
        st->xe[i] = y[i];          /* xe[0..9] = 状态估计, 直接对齐实测 */
    for (unsigned i = LESO_N; i < LESO_E; i++)
        st->xe[i] = 0.0f;          /* xe[10..13] = 扰动估计 d̂, 清零 */
    st->inited = 1u;               /* 标记已初始化, 后续直接跑更新 */
}

/* leso_update: 跑一拍 14 维扩张观测器。
 * st    = 观测器状态体(输入输出), st->xe 存 [x̂(10) | d̂(4)]
 * y     = 本拍实测 10 维状态
 * u     = 上一拍实际作用的 4 路力矩
 * Ae    = 扩张后的状态转移矩阵 [14][14] (模型离散化, 含 Bd 耦合)
 * Be    = 输入矩阵 [14][4] (后 4 行为 0, 力矩不直接影响 d̂)
 * L     = 观测器增益 [14][10] (离线极点配置算出来的修正权重)
 * d_max = d̂ 限幅 N·m, 安全护栏
 * 公式: x̂⁺ = Ae·x̂ + Be·u + L·(y − x̂[0:10])
 */
void leso_update(leso_t *st, const float y[LESO_N], const float u[LESO_M],
                 const float Ae[LESO_E][LESO_E], const float Be[LESO_E][LESO_M],
                 const float L[LESO_E][LESO_N], float d_max)
{
    if (!st->inited)
        leso_reset(st, y);        /* 首次调用: 直接拿实测对齐 */

    float *xe = st->xe;           /* xe = 当前估计 [x̂(10) | d̂(4)] */
    float e[LESO_N];              /* e  = 预测残差 = 实测 − 估计 */
    for (unsigned j = 0; j < LESO_N; j++)
        e[j] = y[j] - xe[j];

    float xn[LESO_E];             /* xn = 本拍算出的新估计(先写临时, 最后一次性覆盖) */
    for (unsigned i = 0; i < LESO_E; i++)   /* xn = Ae·xe */
    {
        float acc = 0.0f;         /* acc = 累加器(单行矩阵乘的结果) */
        const float *row = Ae[i]; /* row = Ae 的第 i 行 */
        for (unsigned j = 0; j < LESO_E; j++)
            acc += row[j] * xe[j];
        xn[i] = acc;
    }
    for (unsigned i = 0; i < LESO_E; i++)   /* += Be·u (u 必须是实际作用力矩) */
    {
        float acc = 0.0f;
        const float *row = Be[i]; /* row = Be 的第 i 行 */
        for (unsigned j = 0; j < LESO_M; j++)
            acc += row[j] * u[j];
        xn[i] += acc;
    }
    for (unsigned i = 0; i < LESO_E; i++)   /* += L·e */
    {
        float acc = 0.0f;
        const float *row = L[i];  /* row = L 的第 i 行 */
        for (unsigned j = 0; j < LESO_N; j++)
            acc += row[j] * e[j];
        xn[i] += acc;
    }

    for (unsigned i = 0; i < LESO_E; i++)
        xe[i] = xn[i];            /* 本拍估计覆盖上一拍 */
    for (unsigned i = LESO_N; i < LESO_E; i++)  /* d̂ 限幅: 安全护栏 */
        LIMIT_MIN_MAX(xe[i], -d_max, d_max);
}
