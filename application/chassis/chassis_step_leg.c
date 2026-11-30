#include "chassis_step_leg.h"
#include "chassis_utils.h" /* rec_wrap_pi, ChaseReferenceSpeed */
#include "grf_observer.h"  /* GRF_AIR_LEFT/RIGHT */
#include "motor_def.h"     /* LIMIT_MIN_MAX */
#include <math.h>
#include <string.h>

/* ===== 恢复模块参数引用 =====
 * 台阶动作与自起共用摆角追赶/收腿参数；拆文件后经 extern 引用,
 * 定义当前在 chassis.c（后续归入 chassis_recovery.c），符号名不变。 */
extern volatile float rec_theta_end;
extern volatile float rec_l_low;
extern volatile float rec_retract_rate;
extern volatile float rec_chase_push;
extern volatile float rec_done_zero_rate;

volatile uint32_t step_arc_lift_ticks = STEP_LEG_ARC_DEFAULT_LIFT_TICKS;
volatile uint32_t step_arc_return_ticks = STEP_LEG_ARC_DEFAULT_RETURN_TICKS;

typedef struct
{
    float x; /* m，向前为正 */
    float z; /* m，向下为正 */
} StepArcPoint_s;

typedef struct
{
    uint16_t lift_ticks;
    uint16_t return_ticks;
} StepArcTiming_s;

/* ===== 状态量定义 ===== */
volatile StepLegMotion_s step_leg_motion[2];
static StepArcTiming_s arc_timing = {
    STEP_LEG_ARC_DEFAULT_LIFT_TICKS, STEP_LEG_ARC_DEFAULT_RETURN_TICKS,
};

/* ===== 内部工具 ===== */

/* 发布构建使用 -Ofast，直接检查 binary32 指数以保留反馈异常判定。 */
static uint8_t StepLegFinite(float value)
{
    uint32_t bits;
    memcpy(&bits, &value, sizeof(bits));
    return (bits & 0x7f800000u) != 0x7f800000u;
}

static uint8_t StepLegPoseReady(float measured_length, float low_error, float upper_length)
{
    return measured_length >= STEP_LEG_READY_LEN_MIN &&
           measured_length <= upper_length &&
           fabsf(low_error) <= STEP_LEG_READY_ANGLE_TOL;
}

static void StepLegArcLatchTiming(void)
{
    const uint32_t lift_ticks = step_arc_lift_ticks;
    const uint32_t return_ticks = step_arc_return_ticks;
    const uint32_t max_moving_ticks = UINT16_MAX - STEP_LEG_ARC_HIP_HOLD_TICKS;
    if (lift_ticks > 0u && lift_ticks <= max_moving_ticks &&
        return_ticks > 0u && return_ticks <= max_moving_ticks - lift_ticks)
    {
        arc_timing = (StepArcTiming_s){(uint16_t)lift_ticks, (uint16_t)return_ticks};
    }
    else
    {
        arc_timing = (StepArcTiming_s){STEP_LEG_ARC_DEFAULT_LIFT_TICKS, STEP_LEG_ARC_DEFAULT_RETURN_TICKS};
    }
}

static StepArcPoint_s StepArcBezier(float u, StepArcPoint_s p0, StepArcPoint_s p1,
                                    StepArcPoint_s p2, StepArcPoint_s p3)
{
    const float v = 1.0f - u;
    const float w0 = v * v * v;
    const float w1 = 3.0f * v * v * u;
    const float w2 = 3.0f * v * u * u;
    const float w3 = u * u * u;
    return (StepArcPoint_s){
        .x = w0 * p0.x + w1 * p1.x + w2 * p2.x + w3 * p3.x,
        .z = w0 * p0.z + w1 * p1.z + w2 * p2.z + w3 * p3.z,
    };
}

static StepArcPoint_s StepLegArcSample(const volatile StepLegMotion_s *leg,
                                      float end_length, float end_theta)
{
    /* 悬空复测中轮子抬得过高。起步多向后让路，抬到髋平后停留，再平滑回收。 */
    const StepArcPoint_s rear_top = {-0.325f, 0.0f};
    const uint16_t tick = leg->arc_tick;
    const uint32_t hold_end = (uint32_t)arc_timing.lift_ticks + STEP_LEG_ARC_HIP_HOLD_TICKS;

    if (tick <= arc_timing.lift_ticks)
    {
        const float t = (float)tick / arc_timing.lift_ticks;
        const float u = t + t * t * (1.0f - t); /* 触阶即后让，抵达髋平时减到零 */
        return StepArcBezier(u,
                             (StepArcPoint_s){leg->arc_x0, leg->arc_z0},
                             (StepArcPoint_s){leg->arc_x0 - 0.225f, leg->arc_z0 - 0.025f},
                             (StepArcPoint_s){-0.355f, 0.0f},
                             rear_top);
    }
    if (tick <= hold_end)
        return rear_top;

    const float t = (float)(tick - hold_end) / arc_timing.return_ticks;
    const float u = t * t * (3.0f - 2.0f * t); /* 固定停留后从零速回收，末端也减到零 */
    return StepArcBezier(u, rear_top,
                         (StepArcPoint_s){-0.210f, 0.020f},
                         (StepArcPoint_s){-0.155f, 0.123f},
                         (StepArcPoint_s){end_length * sinf(end_theta), end_length * cosf(end_theta)});
}

static LegFrictionPlan_s StepLegArcUpdate(volatile StepLegMotion_s *leg,
                                         float measured_length, float low_error)
{
    LegFrictionPlan_s plan = {0};
    const float previous_length = leg->length_target;
    const float previous_theta = leg->theta_body_target;
    const float end_length = rec_l_low;
    const float end_theta = rec_theta_end;

    if (leg->phase == STEP_LEG_ARC && ++leg->arc_tick < StepLegArcDurationTicks())
    {
        const StepArcPoint_s point = StepLegArcSample(leg, end_length, end_theta);
        leg->length_target = hypotf(point.x, point.z);
        leg->theta_body_target = atan2f(point.x, point.z);
    }
    else
    {
        /* 先完整下发弧线，再由实测位形决定同拍交接。 */
        leg->length_target = end_length;
        leg->theta_body_target = end_theta;
        const float upper_length = end_length + STEP_LEG_ARC_READY_LEN_TOL;
        leg->phase = StepLegPoseReady(measured_length, low_error, upper_length) ? STEP_LEG_READY : STEP_LEG_ARC_HOLD;
    }
    plan.length_step = leg->length_target - previous_length;
    plan.theta_speed = rec_wrap_pi(leg->theta_body_target - previous_theta) / CHASSIS_TICK_S;
    return plan;
}

/* ===== 对外接口 ===== */

void StepLegMotion_Reset(void)
{
    step_leg_motion[0] = (StepLegMotion_s){0};
    step_leg_motion[1] = (StepLegMotion_s){0};
}

uint8_t StepLegMotion_ActiveMask(void)
{
    return ((step_leg_motion[0].phase != STEP_LEG_IDLE) ? GRF_AIR_LEFT : 0) |
           ((step_leg_motion[1].phase != STEP_LEG_IDLE) ? GRF_AIR_RIGHT : 0);
}

uint16_t StepLegArcDurationTicks(void)
{
    return (uint16_t)((uint32_t)arc_timing.lift_ticks + STEP_LEG_ARC_HIP_HOLD_TICKS + arc_timing.return_ticks);
}

LegFrictionPlan_s StepLegMotion_Update(volatile StepLegMotion_s *leg, uint8_t hit,
                                      float theta_body, float measured_length, uint8_t use_arc)
{
    LegFrictionPlan_s plan = {0};
    const float rear_angle = -0.5f * PI;
    if (leg->phase == STEP_LEG_IDLE)
    {
        if (!hit)
            return plan;
        if (use_arc && !StepLegMotion_ActiveMask())
            StepLegArcLatchTiming();
        leg->phase = use_arc ? STEP_LEG_ARC : STEP_LEG_BACKSWING;
    }
    /* 命中后先锁轮；等反馈有效才从实际腿长开始生成动作参考。 */
    if (!StepLegFinite(theta_body) || !StepLegFinite(measured_length) || measured_length <= 0.0f)
    {
        if (leg->phase == STEP_LEG_READY)
            leg->phase = use_arc ? STEP_LEG_ARC_HOLD : STEP_LEG_RETURN;
        return plan;
    }
    if (leg->length_target <= 0.0f)
    {
        leg->length_target = measured_length;
        if (use_arc)
        {
            leg->theta_body_target = theta_body;
            leg->arc_x0 = measured_length * sinf(theta_body);
            leg->arc_z0 = measured_length * cosf(theta_body);
            return plan; /* 起点当拍等于实测，避免初次输出位置跳变。 */
        }
    }

    const float low_error = rec_wrap_pi(rec_theta_end - theta_body);
    if (use_arc)
        return StepLegArcUpdate(leg, measured_length, low_error);

    const float previous_length = leg->length_target;
    const float rear_error = rec_wrap_pi(rear_angle - theta_body);
    const uint8_t rear_reached = fabsf(rear_error) <= STEP_LEG_REAR_ALIGN_EPS;
    const uint8_t length_reached = fabsf(measured_length - rec_l_low) <= STEP_LEG_LENGTH_TOL;

    if (leg->phase == STEP_LEG_BACKSWING && rear_reached)
        leg->phase = STEP_LEG_TUCK;

    if (leg->phase == STEP_LEG_TUCK)
    {
        /* 锁住后摆角先收腿，长度目标到位且实际收短后才让轮胎向下回摆。 */
        const float length = leg->length_target;
        if (length > rec_l_low)
            leg->length_target = fmaxf(rec_l_low, length - rec_retract_rate);
        else
            leg->length_target = fminf(rec_l_low, length + rec_retract_rate);

        if (rear_reached && length_reached && leg->length_target == rec_l_low)
            leg->phase = STEP_LEG_RETURN;
    }

    /* 先到的一侧保持准备姿态，每拍复核，双侧交接只用同一拍的到位结果。 */
    if (leg->phase == STEP_LEG_RETURN || leg->phase == STEP_LEG_READY)
    {
        const float upper_length = rec_l_low + STEP_LEG_LENGTH_TOL;
        leg->phase = StepLegPoseReady(measured_length, low_error, upper_length) ? STEP_LEG_READY : STEP_LEG_RETURN;
    }

    /* 复用自起的摆角超前量，限定大角度摆动的误差。回摆段腿长保持收短。 */
    float error = leg->phase <= STEP_LEG_TUCK ? rear_error : low_error;
    LIMIT_MIN_MAX(error, -rec_chase_push, rec_chase_push);
    leg->theta_body_target = theta_body + error;
    plan.length_step = leg->length_target - previous_length;
    if (leg->phase == STEP_LEG_BACKSWING)
        plan.theta_speed = ChaseReferenceSpeed(rear_error, STEP_LEG_REAR_ALIGN_EPS, rec_chase_push, rec_done_zero_rate);
    else if (leg->phase == STEP_LEG_RETURN)
        plan.theta_speed = ChaseReferenceSpeed(low_error, STEP_LEG_READY_ANGLE_TOL, rec_chase_push, rec_done_zero_rate);
    return plan;
}
