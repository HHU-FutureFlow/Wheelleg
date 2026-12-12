/**
 * @file controller.c
 * @author wanghongxi
 * @author modified by neozng
 * @brief  PID控制器定义
 * @version beta
 * @date 2022-11-01
 *
 * @copyrightCopyright (c) 2022 HNU YueLu EC all rights reserved
 */
#include "controller.h"
#include "memory.h"
#include <stddef.h>

/* ----------------------------下面是pid优化环节的实现---------------------------- */

// 梯形积分
static void f_Trapezoid_Intergral(PIDInstance *pid)
{
    // 计算梯形的面积,(上底+下底)*高/2
    pid->ITerm = pid->Ki * ((pid->Err + pid->Last_Err) / 2) * pid->dt;
    
}

// 变速积分(误差小时积分作用更强)
static void f_Changing_Integration_Rate(PIDInstance *pid)
{
    if (pid->Err * pid->Iout > 0)
    {
        // 积分呈累积趋势
        if (abs(pid->Err) <= pid->CoefB)
            return; // Full integral
        if (abs(pid->Err) <= (pid->CoefA + pid->CoefB))
            pid->ITerm *= (pid->CoefA - abs(pid->Err) + pid->CoefB) / pid->CoefA;
        else // 最大阈值,不使用积分
            pid->ITerm = 0;
    }
}

static void f_Integral_Limit(PIDInstance *pid)
{
    float temp_Output, temp_Iout;
    temp_Iout = pid->Iout + pid->ITerm;
    temp_Output = pid->Pout + pid->Iout + pid->Dout;
    if (abs(temp_Output) > pid->MaxOut)
    {
        if (pid->Err * pid->Iout > 0) // 积分却还在累积
        {
            pid->ITerm = 0; // 当前积分项置零
        }
    }

    if (temp_Iout > pid->IntegralLimit)
    {
        pid->ITerm = 0;
        pid->Iout = pid->IntegralLimit;
    }
    if (temp_Iout < -pid->IntegralLimit)
    {
        pid->ITerm = 0;
        pid->Iout = -pid->IntegralLimit;
    }
}

// 微分先行(仅使用反馈值而不计参考输入的微分)
static void f_Derivative_On_Measurement(PIDInstance *pid)
{
    pid->Dout = pid->Kd * (pid->Last_Measure - pid->Measure) / pid->dt;
}

// 微分滤波(采集微分时,滤除高频噪声)
static void f_Derivative_Filter(PIDInstance *pid)
{
    pid->Dout = pid->Dout * pid->dt / (pid->Derivative_LPF_RC + pid->dt) +
                pid->Last_Dout * pid->Derivative_LPF_RC / (pid->Derivative_LPF_RC + pid->dt);
}

// 输出滤波
static void f_Output_Filter(PIDInstance *pid)
{
    pid->Output = pid->Output * pid->dt / (pid->Output_LPF_RC + pid->dt) +
                  pid->Last_Output * pid->Output_LPF_RC / (pid->Output_LPF_RC + pid->dt);
}

// 输出限幅
static void f_Output_Limit(PIDInstance *pid)
{
    if (pid->Output > pid->MaxOut)
    {
        pid->Output = pid->MaxOut;
    }
    if (pid->Output < -(pid->MaxOut))
    {
        pid->Output = -(pid->MaxOut);
    }
}

// 电机堵转检测
static void f_PID_ErrorHandle(PIDInstance *pid)
{
    /*Motor Blocked Handle*/
    if (fabsf(pid->Output) < pid->MaxOut * 0.001f || fabsf(pid->Ref) < 0.0001f)
        return;

    if ((fabsf(pid->Ref - pid->Measure) / fabsf(pid->Ref)) > 0.95f)
    {
        // Motor blocked counting
        pid->ERRORHandler.ERRORCount++;
    }
    else
    {
        pid->ERRORHandler.ERRORCount = 0;
    }

    if (pid->ERRORHandler.ERRORCount > 500)
    {
        // Motor blocked over 1000times
        pid->ERRORHandler.ERRORType = PID_MOTOR_BLOCKED_ERROR;
    }
}

/* ---------------------------下面是PID的外部算法接口--------------------------- */

/**
 * @brief 初始化PID,设置参数和启用的优化环节,将其他数据置零
 *
 * @param pid    PID实例
 * @param config PID初始化设置
 */
void PIDInit(PIDInstance *pid, PID_Init_Config_s *config)
{
    *pid = (PIDInstance){
        .Kp = config->Kp, .Ki = config->Ki, .Kd = config->Kd,
        .MaxOut = config->MaxOut, .DeadBand = config->DeadBand,
        .Improve = config->Improve, .IntegralLimit = config->IntegralLimit,
        .CoefA = config->CoefA, .CoefB = config->CoefB,
        .Output_LPF_RC = config->Output_LPF_RC,
        .Derivative_LPF_RC = config->Derivative_LPF_RC,
    };
    DWT_GetDeltaT(&pid->DWT_CNT);
}

void PIDReset(PIDInstance *pid)
{
    float dt = pid->dt;
    memset((unsigned char *)pid + offsetof(PIDInstance, Measure), 0,
           sizeof *pid - offsetof(PIDInstance, Measure));
    pid->dt = dt;
    DWT_GetDeltaT(&pid->DWT_CNT);
}

void PIDSetIntegral(PIDInstance *pid, float value)
{
    float limit = pid->IntegralLimit;
    pid->Iout = limit > 0.0f ? fminf(limit, fmaxf(-limit, value)) : value;
    pid->ITerm = pid->Last_ITerm = 0.0f;
}

static float PIDStep(PIDInstance *pid, float measure, float ref, uint8_t external_rate, float rate_error)
{
    // 堵转检测
    if (pid->Improve & PID_ErrorHandle)
        f_PID_ErrorHandle(pid);

    if (!external_rate) pid->dt = DWT_GetDeltaT(&pid->DWT_CNT);

    // 保存上次的测量值和误差,计算当前error
    pid->Measure = measure;
    pid->Ref = ref;
    pid->Err = pid->Ref - pid->Measure;

    // 外部速度自带阻尼，进入位置死区时仍计算 D 项。
    if (external_rate || abs(pid->Err) > pid->DeadBand)
    {
        // 基本的pid计算,使用位置式
        if (external_rate && pid->DeadBand > 0 && fabsf(pid->Err) <= pid->DeadBand)
            pid->Err = 0.0f;
        pid->Pout = pid->Kp * pid->Err;
        pid->ITerm = pid->Ki * pid->Err * pid->dt;
        pid->Dout = external_rate ? pid->Kd * rate_error :
                    pid->Kd * (pid->Err - pid->Last_Err) / pid->dt;

        // 梯形积分
        if (pid->Improve & PID_Trapezoid_Intergral)
            f_Trapezoid_Intergral(pid);
        // 变速积分
        if (pid->Improve & PID_ChangingIntegrationRate)
            f_Changing_Integration_Rate(pid);
        // 微分先行
        if (!external_rate && (pid->Improve & PID_Derivative_On_Measurement))
            f_Derivative_On_Measurement(pid);
        // 微分滤波器
        if ((pid->Improve & PID_DerivativeFilter) && (!external_rate || pid->dt > 0.0f))
            f_Derivative_Filter(pid);
        if (pid->IntegralFrozen)
            pid->ITerm = 0.0f;
        else if (external_rate && pid->IntegralLimit > 0.0f)
        {
            // 跳跃与台架原先独立限制积分，输出限幅在合成后执行。
            float next = pid->Iout + pid->ITerm;
            pid->Iout = fminf(pid->IntegralLimit, fmaxf(-pid->IntegralLimit, next));
        }
        else
        {
            if (pid->Improve & PID_Integral_Limit)
                f_Integral_Limit(pid);
            pid->Iout += pid->ITerm;
        }
        pid->Output = pid->Pout + pid->Bias + pid->Iout + pid->Dout;

        // 输出滤波
        if ((pid->Improve & PID_OutputFilter) && (!external_rate || pid->dt > 0.0f))
            f_Output_Filter(pid);

        // 输出限幅
        f_Output_Limit(pid);
    }
    else // 死区内不累加，保留既有 Iout，当前输出清零
    {
        pid->Output = 0;
        pid->ITerm = 0;
    }

    // 保存当前数据,用于下次计算
    pid->Last_Measure = pid->Measure;
    pid->Last_Output = pid->Output;
    pid->Last_Dout = pid->Dout;
    pid->Last_Err = pid->Err;
    pid->Last_ITerm = pid->ITerm;

    return pid->Output;
}
float PIDCalculate(PIDInstance *pid, float measure, float ref)
{
    return PIDStep(pid, measure, ref, 0, 0.0f);
}

float PIDCalculateWithRate(PIDInstance *pid, float measure, float ref,
                           float measure_rate, float ref_rate)
{
    return PIDStep(pid, measure, ref, 1, ref_rate - measure_rate);
}
