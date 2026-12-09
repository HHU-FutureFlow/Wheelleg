#ifndef CHASSIS_SLIP_H
#define CHASSIS_SLIP_H

#include <stdint.h>

/* ===== 轮地打滑检测（2026-11-24）=====
 * 原理: 打滑时轮子转得比车实际运动快, 轮缘速度与"独立推算的轮速"脱钩。
 *
 * 判据:
 *   e_w = |(v_r - v_l)/(2*R_l) - w_z_imu|   转向一致性（主判据, 不依赖速度估计）
 *   e_a = max(|a_l - a_x|, |a_r - a_x|)     加速度一致性（辅助, 只做"提前", 噪声大）
 *   e_v                                     单侧残差（待 vx 估计器就绪后启用, 本版未实现）
 *
 * 局限: 直线行驶时两轮同时同倍打滑, e_w 恒为 0, 只能靠 e_v 兜底。
 * 本模块只做检测, 不修改任何控制量。 */

typedef struct
{
    float v_l;        /* 左轮缘线速度 m/s（低通后） */
    float v_r;        /* 右轮缘线速度 m/s（低通后） */
    float w_wheel;    /* 轮子推算的转向角速度 rad/s */
    float w_imu;      /* IMU 实测转向角速度 rad/s */
    float e_w;        /* 转向一致性残差（去死区后）rad/s */
    float e_a;        /* 加速度一致性残差（低通后）m/s^2 */
    float a_l;        /* 左轮加速度（微分+低通）m/s^2 */
    float a_r;        /* 右轮加速度（微分+低通）m/s^2 */
    uint8_t slip;     /* 1 = 判定打滑 */
    uint16_t on_cnt;  /* 进入打滑的连续计数 */
    uint16_t off_cnt; /* 退出打滑的连续计数 */
} Slip_Dbg_s;

extern volatile Slip_Dbg_s slip_dbg;

/* 可调参数（volatile, 供 ep 在线整定） */
extern volatile float slip_half_track;   /* 半轮距 m, 默认 0.24 */
extern volatile float slip_wheel_r;      /* 轮半径 m, 默认 0.06 */
extern volatile float slip_gear;         /* 减速比, 默认 15.8 */
extern volatile float slip_w_soft;       /* 转向残差进入阈值 rad/s */
extern volatile float slip_w_exit;       /* 转向残差退出阈值 rad/s */
extern volatile float slip_deadband;     /* 死区 rad/s, 挡零偏底噪 */
extern volatile float slip_acc_th;       /* 加速度残差阈值 m/s^2 */
extern volatile float slip_acc_lpf;      /* 加速度低通系数 0~1 */
extern volatile float slip_vel_lpf;      /* 轮速低通系数 0~1 */
extern volatile uint16_t slip_on_ticks;  /* 进入需连续拍数 */
extern volatile uint16_t slip_off_ticks; /* 退出需连续拍数 */

/* 加速度辅助判据总开关。
 * 0 = 关（默认）: 车体前进加速度 accel_x 目前只能传 0（INS_t 未对外暴露
 *     MotionAccel_n），传入的 accel_x 无意义, 此时加速度残差恒等于轮加速度
 *     本身, 上电起步就会误触发。关闭后只跑 e_w 主判据。
 * 1 = 开: 需先给 ins_task 加 MotionAccel_n 访问接口并把真实加速度传进来。 */
extern volatile uint8_t slip_acc_en;

void Slip_Init(void);

/* @param wheel_vel_l 左电机轴角速度 rad/s（chassis_dbg.wheel_vel[0]）
 * @param wheel_vel_r 右电机轴角速度 rad/s（chassis_dbg.wheel_vel[1]）
 * @param gyro_z      IMU 绕竖直轴角速度 rad/s（Gyro[2]）
 * @param accel_x     车体导航系前进加速度 m/s^2（MotionAccel_n[0]）
 * @param dt          调用周期 s */
void Slip_Update(float wheel_vel_l, float wheel_vel_r,
                 float gyro_z, float accel_x, float dt);

#endif /* CHASSIS_SLIP_H */
