#include "step_arc_demo.h"
#include "controller.h"

#include <math.h>
#include "chassis.h"
#include "chassis_recovery.h"
#include "chassis_step_leg.h"
#include "chassis_utils.h"
#include "dmmotor.h"
#include "grf_observer.h"
#include "LQR.h"
#include "VMC.h"

#define STEP_ARC_DEMO_SETTLE_MS 800u /* 按本次轨迹时长计时，留出到位等待 */

static LegVelState_s leg_speed[2];
volatile StepArcDemoDebug_s step_arc_demo_dbg;

/* 与普通版登阶侧采用相同的腿长增益、速度误差及轴向力限幅。 */
static float StepArcDemoLegForce(unsigned side, float length, LegFrictionPlan_s plan)
{
    const float error = step_leg_motion[side].length_target - length;
    const float limit = fabsf(error) > rec_push_band ? rec_push_max : LEG_PID_OUT_MAX;
    const float speed = LegVelEst(length, &leg_speed[side], 0);
    const float speed_ref = plan.length_step / CHASSIS_TICK_S;
    static PIDInstance leg[2];
    leg[side].Kp = leg_kp_pos;
    leg[side].Kd = leg_kv_vel;
    leg[side].MaxOut = limit;
    return PIDCalculateWithRate(&leg[side], length, step_leg_motion[side].length_target, speed, speed_ref);
}

void StepArcDemo_Reset(void)
{
    StepLegMotion_Reset();
    leg_speed[0] = leg_speed[1] = (LegVelState_s){0};
    step_arc_demo_dbg = (StepArcDemoDebug_s){0};
}

uint32_t StepArcDemo_TimeoutMs(void)
{
    return (uint32_t)StepLegArcDurationTicks() + STEP_ARC_DEMO_SETTLE_MS;
}

StepArcDemoResult_e StepArcDemo_Update(const float length[2], const float theta[2], uint8_t start)
{
    LegFrictionPlan_s plan[2];
    for (unsigned side = 0; side < 2; ++side)
    {
        if (!isfinite(length[side]) || length[side] <= 0.0f || !isfinite(theta[side]))
            return STEP_ARC_DEMO_INVALID;
        plan[side] = StepLegMotion_Update(&step_leg_motion[side], start, theta[side], length[side], 1);
    }
    if (step_leg_motion[0].phase == STEP_LEG_READY && step_leg_motion[1].phase == STEP_LEG_READY)
        return STEP_ARC_DEMO_DONE;

    /* 台架以机体系构造摆角误差，双侧受阻确保这里只计算单腿摆矩。 */
    const ten_balance_observation observe = {
        .l_theta = theta[0], .r_theta = theta[1],
        .l_dtheta = l_leg_theta_rate_calculate(&l_leg),
        .r_dtheta = r_leg_theta_rate_calculate(&r_leg),
        .l_leg_length = length[0], .r_leg_length = length[1],
    };
    const ten_balance_target targets = {
        .l_theta_target = step_leg_motion[0].theta_body_target,
        .r_theta_target = step_leg_motion[1].theta_body_target,
        .l_dtheta_target = plan[0].theta_speed, .r_dtheta_target = plan[1].theta_speed,
    };
    const LQR_FeedbackOptions_s feedback = {0};
    four_control_data effort = {0};
    LQR_calc(&observe, &targets, &targets, GRF_AIR_BOTH, GRF_AIR_BOTH, &feedback, &effort);
    effort.l_Tleg = StepArcDemoLegForce(0, length[0], plan[0]);
    effort.r_Tleg = StepArcDemoLegForce(1, length[1], plan[1]);

    l_leg_motor_torque left;
    r_leg_motor_torque right;
    l_VMC_Calc(&effort, &left, &l_leg);
    VMC_Calc(&effort, &right, &r_leg);
    const float base[2][2] = {{left.l_Tf, left.l_Tb}, {right.r_Tf, right.r_Tb}};
    float speed[2][2] = {{0}};
    JointReferenceSpeed(plan[0], step_leg_motion[0].length_target, L_LEG_A, L_LEG_B, -1.0f, speed[0]);
    JointReferenceSpeed(plan[1], step_leg_motion[1].length_target, R_LEG_A, R_LEG_B, 1.0f, speed[1]);
    for (unsigned side = 0; side < 2; ++side)
    {
        for (unsigned joint = 0; joint < 2; ++joint)
        {
            if (!isfinite(base[side][joint]) || !isfinite(speed[side][joint]))
                return STEP_ARC_DEMO_INVALID;
            float base_dbg, ff_dbg;
            step_arc_demo_dbg.command_nm[side][joint] =
                MotorTorqueWithFriction(base[side][joint], speed[side][joint],
                                        JointFrictionNm(side, joint), FRICTION_TANH_W0,
                                        DM_T_MAX, 0, &base_dbg, &ff_dbg);
            step_arc_demo_dbg.reference_speed_rad_s[side][joint] = speed[side][joint];
        }
    }
    return STEP_ARC_DEMO_RUNNING;
}
