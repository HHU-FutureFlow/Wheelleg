#ifndef _LESO_H
#define _LESO_H

#include <stdint.h>

/* 14 维线性扩张状态观测器（扩张扰动 LESO）
 * x_e = [x̂(10) | d̂(4)]，扰动与输入同维（lTw/rTw/lTp/rTp 各一条坏账）。
 * 离线设计: lqr_v2/leso14_calc.py（读 run_all.py 模型, c2d, place:
 * 状态极点 0.4×eig(Ad) 保留相角, 扰动极点 0.985≈15 rad/s 慢变假设）。
 * 运行时仅矩阵乘: x_e⁺ = Ae·x_e + Be·u + L·(y − x_e[0:10])。
 * 量测 y 全状态可测, 观测器唯一增量信息在 d̂ 侧。 */
#define LESO_N 10u
#define LESO_M 4u
#define LESO_E 14u

typedef struct
{
    float xe[LESO_E];   /* [0..9]=状态估计, [10..13]=扰动估计 d̂ */
    uint8_t inited;
} leso_t;

void leso_update(leso_t *st, const float y[LESO_N], const float u[LESO_M],
                 const float Ae[LESO_E][LESO_E], const float Be[LESO_E][LESO_M],
                 const float L[LESO_E][LESO_N], float d_max);
void leso_reset(leso_t *st, const float y[LESO_N]);

#endif
