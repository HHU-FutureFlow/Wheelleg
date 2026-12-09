#ifndef CHASSIS_JUMP_H
#define CHASSIS_JUMP_H

#include "robot_def.h"
#include "balance.h"

#define JUMP_LEG_KV_VEL 100.0f /* 和 5 ms 腿速保持配套整定，N/(m/s)。 */

/* 【2026-11-23】起跳只允许在这个站高挡位(SW2 中位 = 0.25m)。
 * 理由: 蹲伏下限 jump_squat_len 0.15、蹬伸上限 jump_push_max_len 0.43 都是按
 *   0.25m 站高标定的行程 —— 0.15 挡起跳立刻顶到蹲伏下限(蹲不下去), 0.35 挡起跳
 *   蹬伸只剩 8cm 行程(跳不高)。chassis.c 用 chassis_cmd_recv.leg_length_target
 *   判定后写入 ChassisJumpInput_s.start_allowed, 状态机只在它为 1 时允许进蹲伏。 */
#define JUMP_START_LENGTH 0.25f
#define JUMP_START_TOL    0.005f

/* 【2026-11-23】跳跃相位对外可见，供 chassis.c 做互锁:
 *   0=空闲 1=蹲伏 2=蹬伸 3=收腿 4=落地
 * 用途: 跳跃期间必须禁掉台阶模块(step_leg_mask), 否则它会抢走单腿的腿力输出
 *   (chassis.c 里 `if (!(step_leg_mask & GRF_AIR_LEFT)) four_control_datas.l_Tleg = ...`)。 */
extern volatile uint8_t jump_ph;

typedef struct
{
    float length[2];
    float velocity[2];
    float stand_length;
    float return_length;
    uint8_t airborne;
    uint8_t can_start;
    uint8_t start_allowed; /* 1 = 站高挡位在 JUMP_START_LENGTH(0.25m), 允许起跳 */
} ChassisJumpInput_s;

typedef struct
{
    /* 【v16 2026-11-20】收腿段左右各自斜坡, 所以目标是双值。
     * 其余相位(蹲伏/蹬伸/落地/回站立)两个值相相等。 */
    float length_target[2];
    float length_step; /* 1 ms 内主动规划的腿长增量，m */
    float wheel_theta_scale;
    float hip_pitch_scale;
    uint8_t active;
    uint8_t level_legs;
    uint8_t suppress_roll_comp; /* 跳跃三相位(蹲伏/蹬伸/收腿)置 1 → 禁用侧倾差模力 */
    uint8_t restart_lift;
} ChassisJumpReference_s;

void ChassisJump_Reset(void);
void ChassisJump_Update(chassis_jump_cmd_e command, const ChassisJumpInput_s *input,
                        ChassisJumpReference_s *ref);
void ChassisJump_Reanchor(const ten_balance_observation *observe, ten_balance_target *target);
void ChassisJump_LegForce(const ChassisJumpInput_s *input, const float length_target[2],
                          const float normal_limits[2], float force[2]);

#endif
