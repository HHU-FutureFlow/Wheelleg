#ifndef CHASSIS_STEP_LEG_H
#define CHASSIS_STEP_LEG_H

#include <stdint.h>
#include "chassis_friction.h" /* LegFrictionPlan_s */

/* ===== 常量宏 ===== */
#define STEP_LEG_LENGTH_TOL 0.01f /* m，先确认实测收短再回摆（UNTESTED） */
#define STEP_LEG_REAR_ALIGN_EPS 0.19f /* rad，2026-11-20 右侧停在距正后方 0.183 rad，原 0.10；新值 UNTESTED */
#define STEP_LEG_READY_ANGLE_TOL 0.12f /* rad，2026-11-20 右回摆误差 0.102，原 0.10；新值 UNTESTED */
#define STEP_LEG_READY_LEN_MIN 0.10f /* m，2026-11-20 回摆末端最低约 0.107；新值 UNTESTED */
#define STEP_LEG_ARC_READY_LEN_TOL 0.011f /* m，高档到位上余量。2026-11-25 悬空右腿稳在 0.14026 m */
#define STEP_LEG_ARC_DEFAULT_LIFT_TICKS 400u
#define STEP_LEG_ARC_HIP_HOLD_TICKS 200u   /* 轮心与髋轴等高时的固定停留 */
#define STEP_LEG_ARC_DEFAULT_RETURN_TICKS 650u

/* EP 可调，两段分别用时。每拍 1 ms，首侧触阶时锁存给左右腿。 */
extern volatile uint32_t step_arc_lift_ticks;
extern volatile uint32_t step_arc_return_ticks;

/* ===== 类型定义 ===== */
typedef enum
{
    STEP_LEG_IDLE,
    STEP_LEG_BACKSWING,
    STEP_LEG_TUCK,
    STEP_LEG_RETURN,
    STEP_LEG_READY,
    STEP_LEG_ARC,
    STEP_LEG_ARC_HOLD
} StepLegPhase_e;

typedef struct
{
    float length_target;     /* m */
    float theta_body_target; /* rad，机体系 */
    uint8_t phase;
    uint16_t arc_tick;       /* 上次发出的弧线采样点 */
    float arc_x0;            /* m，触阶时轮心相对髋向前为正 */
    float arc_z0;            /* m，触阶时轮心相对髋向下为正 */
} StepLegMotion_s;

/* ===== 状态量（ep 可读） ===== */
/* EP 顺序 [0] 左、[1] 右。READY 保持短腿和准备摆角，等待双侧同拍接管。 */
extern volatile StepLegMotion_s step_leg_motion[2];

/* ===== 对外接口 ===== */
void StepLegMotion_Reset(void);

/* 当前处于非空闲动作期的腿（GRF_AIR_LEFT/RIGHT 位或） */
uint8_t StepLegMotion_ActiveMask(void);

/* 当前锁存的曲线总拍数，含固定的髋平停留。 */
uint16_t StepLegArcDurationTicks(void);

/* 台阶单腿动作状态机：高档沿弧收腿，其余档位后摆、收腿、回摆。
 * 返回本拍腿长增量与参考摆速计划（供摩擦前馈与腿长环使用）。 */
LegFrictionPlan_s StepLegMotion_Update(volatile StepLegMotion_s *leg, uint8_t hit,
                                      float theta_body, float measured_length, uint8_t use_arc);

#endif // CHASSIS_STEP_LEG_H
