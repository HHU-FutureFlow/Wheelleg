/* 在仓库根目录运行 python tests/run_control_tests.py。 */
#include <assert.h>
#include <math.h>
#include "controller.h"
#include "user_lib.h"
#include "balance.h"
#include "VMC.h"
#include "motor_def.h"

float DWT_GetDeltaT(uint32_t *last)
{
    ++*last;
    return 0.001f;
}

static void TestFeedback(void)
{
    PIDInstance pid;
    PID_Init_Config_s config = {.Kp = 1600, .Kd = 200, .MaxOut = 150};
    PIDInit(&pid, &config);
    assert(PIDCalculateWithRate(&pid, 0.25f, 0.25f, 0.25f, 0) == -50);
    assert(PIDCalculateWithRate(&pid, 0, 0, 0.25f, 0.25f) == 0);
    pid.DeadBand = 0.01f;
    assert(PIDCalculateWithRate(&pid, 0, 0.005f, 0.25f, 0) == -50);
    pid.MaxOut = 60;
    assert(PIDCalculateWithRate(&pid, 0, 1, 0, 0) == 60);
    assert(PIDCalculateWithRate(&pid, 1, 0, 0, 0) == -60);

    pid = (PIDInstance){.Ki = 400, .dt = 0.001f, .IntegralLimit = 25, .MaxOut = 150};
    PIDSetIntegral(&pid, 24.9f);
    assert(PIDCalculateWithRate(&pid, 0, 1, 0, 0) == 25);
    PIDSetIntegral(&pid, -24.9f);
    assert(PIDCalculateWithRate(&pid, 1, 0, 0, 0) == -25);
    pid.IntegralFrozen = 1;
    assert(PIDCalculateWithRate(&pid, 0, 1, 0, 0) == -25);
    pid.Bias = 3;
    PIDReset(&pid);
    assert(pid.Bias == 0 && pid.Output == 0 && pid.Last_Err == 0);
    assert(!pid.IntegralFrozen && !pid.Iout && pid.dt == 0.001f && pid.Ki == 400);

    pid = (PIDInstance){.Kp = 6, .Ki = 3, .Kd = 0.6f, .MaxOut = FLT_MAX,
                        .IntegralLimit = 1.2f, .dt = 0.001f};
    for (int i = -100; i <= 100; ++i) {
        float error = i * 0.01f, speed = i * -0.13f;
        float integral = 0.3f + 3 * error * 0.001f;
        for (int sign = -1; sign <= 1; sign += 2) {
            PIDSetIntegral(&pid, 0.3f);
            float expected = sign * (6 * error + integral) - 0.6f * speed;
            float actual = sign * PIDCalculateWithRate(&pid, 0, error, sign * speed, 0);
            assert(fabsf(expected - actual) < 2e-6f);
        }
        PIDSetIntegral(&pid, 0.3f);
        pid.Bias = i * 0.003f;
        float expected = 6 * error + pid.Bias + integral + 0.6f * (2 - speed);
        assert(fabsf(PIDCalculateWithRate(&pid, 0, error, speed, 2) - expected) < 2e-6f);
        pid.Bias = 0;
    }
    PIDInit(&pid, &config);
    assert(PIDCalculate(&pid, 0, 1) == 150);
    assert(PIDCalculate(&pid, 0, 0) == 0);
}

static void TestGeometry(void)
{
    assert(WrapPi(PI) == -PI && WrapPi(-PI) == PI);
    assert(fabsf(WrapPi(PI2 + 0.25f) - 0.25f) < 1e-6f);
    assert(WrapAngleFrom(PI, -PI) == -PI);
    assert(!FloatIsFinite(LegForwardKinematics(0, 0, 0.21f, 0.25f).length));
    for (int i = 1; i < 300; ++i) {
        float beta = i * 0.01f;
        LegPose p = LegForwardKinematics(-beta / 2, beta, 0.21f, 0.25f);
        assert(fabsf(p.theta) < 1e-5f);
        float height = 0.21f * cosf(beta / 2) +
                       sqrtf(0.25f * 0.25f - powf(0.21f * sinf(beta / 2), 2));
        assert(fabsf(p.length - height) < 1e-6f);
        four_control_data u = {.r_Tleg = 1};
        r_leg_motor_torque tr;
        r_leg_Resolve leg = {.r_beta = beta};
        VMC_Calc(&u, &tr, &leg);
        float deriv = tr.r_Tb;
        assert(deriv < 0 && FloatIsFinite(deriv));
    }
}

int main(void)
{
    TestFeedback();
    TestGeometry();
    assert(!FloatIsFinite(NAN) && !FloatIsFinite(INFINITY) && FloatIsFinite(-1.0f));
    assert(LowPassStep(2, 4, 0.25f) == 2.5f);
    for (unsigned bits = 12; bits <= 16; bits += 4) {
        unsigned full = (1u << bits) - 1;
        assert(MotorFloatToUint(0, -10, 10, bits) == full / 2);
        assert(MotorUintToFloat(full, -10, 10, bits) == 10);
        assert(MotorUintToFloat(0, -10, 10, bits) == -10);
    }
    return 0;
}
