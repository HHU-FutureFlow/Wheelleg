#include "chassis_slip.h"
#include "user_lib.h"
#include <math.h>

/* ===== 轮地打滑检测实现（2026-11-24）=====
 * 只做检测, 不修改任何控制量。上层读 slip_dbg.slip 决定是否削力矩。 */

volatile Slip_Dbg_s slip_dbg;

/* ---- 机械参数 ---- */
volatile float slip_half_track = 0.24f; /* 半轮距 m */
volatile float slip_wheel_r    = 0.06f; /* 轮半径 m */
volatile float slip_gear       = 15.8f; /* 电机到轮子的减速比 */

/* ---- 判据参数 ---- */
volatile float slip_w_soft   = 0.35f; /* 进入阈值 rad/s, 越小越灵敏 */
volatile float slip_w_exit   = 0.15f; /* 退出阈值 rad/s, 必须小于进入阈值 */
volatile float slip_deadband = 0.05f; /* 死区 rad/s, 挡陀螺仪残余零偏与噪声 */
volatile float slip_acc_th   = 20.0f; /* 加速度残差阈值 m/s^2, 只做提前触发 */
volatile float slip_acc_lpf  = 0.15f; /* 加速度残差低通系数 */
volatile float slip_vel_lpf  = 0.30f; /* 轮速低通系数 */

/* 加速度辅助判据总开关, 默认关: 见 chassis_slip.h 说明 */
volatile uint8_t slip_acc_en = 0;

/* ---- 时序参数 ---- */
volatile uint16_t slip_on_ticks  = 2;  /* 进入需连续满足拍数（快进） */
volatile uint16_t slip_off_ticks = 10; /* 退出需连续满足拍数（慢出） */

/* ---- 内部状态 ---- */
static float v_l_f;    /* 左轮缘速度低通值 */
static float v_r_f;    /* 右轮缘速度低通值 */
static float a_l_f;    /* 左轮加速度低通值 */
static float a_r_f;    /* 右轮加速度低通值 */
static float e_a_f;    /* 加速度残差低通值 */
static float v_l_prev; /* 上一拍左轮缘速度（用于差分） */
static float v_r_prev; /* 上一拍右轮缘速度 */
static uint8_t inited; /* 首拍标志: 低通器需要用实测值初始化, 否则从 0 爬升会产生假加速度 */

void Slip_Init(void)
{
    v_l_f = 0.0f;
    v_r_f = 0.0f;
    a_l_f = 0.0f;
    a_r_f = 0.0f;
    e_a_f = 0.0f;
    v_l_prev = 0.0f;
    v_r_prev = 0.0f;
    inited = 0;

    slip_dbg.v_l = 0.0f;
    slip_dbg.v_r = 0.0f;
    slip_dbg.w_wheel = 0.0f;
    slip_dbg.w_imu = 0.0f;
    slip_dbg.e_w = 0.0f;
    slip_dbg.e_a = 0.0f;
    slip_dbg.a_l = 0.0f;
    slip_dbg.a_r = 0.0f;
    slip_dbg.slip = 0;
    slip_dbg.on_cnt = 0;
    slip_dbg.off_cnt = 0;
}

void Slip_Update(float wheel_vel_l, float wheel_vel_r,
                 float gyro_z, float accel_x, float dt)
{
    if (dt <= 0.0f)
    {
        return;
    }

    /* ---------- ① 电机轴角速度 → 轮缘线速度 ---------- */
    float k = slip_wheel_r / slip_gear;
    float v_l = wheel_vel_l * k;
    float v_r = wheel_vel_r * k;

    if (!inited)
    {
        v_l_f = v_l;
        v_r_f = v_r;
        v_l_prev = v_l;
        v_r_prev = v_r;
        inited = 1;
    }

    /* ② 轮缘速度低通: 压编码器量化噪声, 否则差分后噪声被放大 */
    v_l_f = LowPassStep(v_l_f, v_l, slip_vel_lpf);
    v_r_f = LowPassStep(v_r_f, v_r, slip_vel_lpf);

    /* ---------- ③ 转向一致性残差（主判据） ---------- */
    /* 轮子说"车在这样转", IMU 说"实际这样转", 差就是打滑证据 */
    float w_wheel = (v_r_f - v_l_f) / (2.0f * slip_half_track);
    float e_w_raw = fabsf(w_wheel - gyro_z);
    /* 死区: 低于底噪直接当 0, 避免零偏导致长期误报 */
    float e_w = (e_w_raw > slip_deadband) ? (e_w_raw - slip_deadband) : 0.0f;

    /* ---------- ④ 加速度一致性残差（辅助判据） ---------- */
    /* 打滑时轮子负载消失, 同样的力矩会让它加速更快 → 轮加速度远超车体加速度 */
    float a_l_raw = (v_l_f - v_l_prev) / dt;
    float a_r_raw = (v_r_f - v_r_prev) / dt;
    v_l_prev = v_l_f;
    v_r_prev = v_r_f;

    a_l_f = LowPassStep(a_l_f, a_l_raw, slip_acc_lpf);
    a_r_f = LowPassStep(a_r_f, a_r_raw, slip_acc_lpf);

    float e_a_raw = fmaxf(fabsf(a_l_f - accel_x), fabsf(a_r_f - accel_x));
    e_a_f = LowPassStep(e_a_f, e_a_raw, slip_acc_lpf);

    /* ---------- ⑤ 进入判定 ---------- */
    /* 主判据超阈值 → 直接计数;
     * 加速度只在"主判据已过半"时才允许助推, 否则噪声会让它抢占主判据 */
    uint8_t soft_hit = (e_w > slip_w_soft);
    uint8_t near_hit = (e_w > (slip_w_soft * 0.5f));
    uint8_t acc_hint = (slip_acc_en != 0u) && (e_a_f > slip_acc_th);

    if (soft_hit || (near_hit && acc_hint))
    {
        if (slip_dbg.on_cnt < 0xFFFFu)
        {
            slip_dbg.on_cnt++;
        }
    }
    else
    {
        slip_dbg.on_cnt = 0;
    }

    /* ---------- ⑥ 退出判定 ---------- */
    /* 只看主判据: 不可靠的量（加速度）一律不参与退出, 否则会卡在打滑态出不来 */
    if (e_w < slip_w_exit)
    {
        if (slip_dbg.off_cnt < 0xFFFFu)
        {
            slip_dbg.off_cnt++;
        }
    }
    else
    {
        slip_dbg.off_cnt = 0;
    }

    /* ---------- ⑦ 状态机: 快进慢出 ---------- */
    /* 进入要快（宁可误报, 少空转）; 退出要慢（防止阈值附近反复横跳） */
    if (!slip_dbg.slip && slip_dbg.on_cnt >= slip_on_ticks)
    {
        slip_dbg.slip = 1;
        slip_dbg.off_cnt = 0;
    }
    else if (slip_dbg.slip && slip_dbg.off_cnt >= slip_off_ticks)
    {
        slip_dbg.slip = 0;
        slip_dbg.on_cnt = 0;
    }

    /* ---------- ⑧ 输出调试量 ---------- */
    slip_dbg.v_l = v_l_f;
    slip_dbg.v_r = v_r_f;
    slip_dbg.w_wheel = w_wheel;
    slip_dbg.w_imu = gyro_z;
    slip_dbg.e_w = e_w;
    slip_dbg.e_a = e_a_f;
    slip_dbg.a_l = a_l_f;
    slip_dbg.a_r = a_r_f;
}
