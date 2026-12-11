#include "chassis_jump.h"

#if WHEELLEG_JUMP_ENABLE
#include "chassis.h"
#include <math.h>

/* 动作沿用同事 2026-11-20 源码的速度轨迹和阶段参数。当前工程的 GRF
 * 仅给跳跃提供双侧离地状态，分侧轮电机输出仍由 ChassisTask 负责。 */
enum { JP_IDLE, JP_SQUAT, JP_PUSH, JP_SHRINK, JP_LAND };
#define JUMP_SQUAT_MASS 5.1f

volatile uint8_t jump_dry_run = 0;
volatile float jump_squat_len = 0.15f;
volatile float jump_air_len = 0.28f;
volatile float jump_squat_rate = 0.6f;
volatile float jump_squat_acc = 5.0f;
volatile float jump_squat_vref = 0.0f;
volatile float jump_squat_vlim = 0.0f;
volatile float jump_squat_vramp = 0.0f;
volatile float jump_squat_acc_now = 0.0f;
volatile float jump_squat_v0 = 0.05f;
volatile float jump_squat_band = 0.015f;
volatile float jump_squat_ki = 400.0f;
volatile float jump_push_ramp = 0.15f;
volatile float jump_push_acc = 6.0f;
volatile float jump_push_mass = 5.875f;
/* 【2026-11-23 迁回 v17 仿真定案】0.44 -> 0.43。
 * 仿真时序: 出口 0.44 + 判据延迟 29mm + SHRINK 刹车 32mm = 0.501m > 0.46 机械上限
 *   -> 腿在 air 置位之前就撞上机械限位, 车身动量被地面吃掉。
 * 警告: 0.46 是运动学奇点(实测 202628 左腿在 0.4599 处解算翻分支到 0.0401), 不得再往上加。 */
/* 【2026-11-23 22:02 实测修正】0.43 -> 0.40。
 * 实测依据(失能 + 自重静态): 零力矩下腿停在 左 405.6mm / 右 417.6mm
 *   (β 61.9° / 54.4°), 再往外就没有"免费行程"了。
 * 取 0.40 = 低于自重平衡点 —— 自重 10N 都能到的位置, 200N 蹬地力必然可达,
 *   不再依赖"越靠近奇点雅可比越小、需力矩非线性爆炸"那一套假设。
 * 收益核算: 0.40 对应跳高 20.7cm(0.43 只有 26.2cm), 越10cm 台留 10.7cm 余量;
 *   距奇点余量 58mm(0.43 仅 28mm)。
 * 为何不再往上试: 430mm 时 |g|=0.0484, 200N 只需 9.7 N·m 关节力矩, DM8009P 额定
 *   20 N·m —— 力矩不是瓶颈。0.43 上不去是机械干涉 / protect_full_extension 窗口,
 *   调参数治不了, 靠调它只会把出口拖到 why=5(腿卡住)的 abort 路径。 */
volatile float jump_push_max_len = 0.40f;
volatile float jump_push_vramp = 0.0f;
volatile float jump_push_vref = 0.0f;
volatile float jump_push_acc_now = 0.0f;
volatile float jump_push_h = 0.30f;
volatile uint16_t jump_push_timeout = 800;
volatile float jump_push_sym_th = 0.060f;
volatile float jump_push_stuck_dl = 0.002f;
volatile uint16_t jump_push_stuck_ms = 50;
volatile uint16_t jump_push_stuck_t = 0;
volatile float jump_push_len_last = 0.0f;
volatile float jump_push_vtop = 0.0f;
volatile float jump_push_len_avg = 0.0f;
volatile float jump_push_vlaunch = 0.0f;
volatile uint8_t jump_push_abort = 0;
volatile float jump_push_eta = 0.75f;
volatile float jump_impulse_at = 0.320f;
volatile float jump_impulse_ff = 200.0f;
/* 【v18 2026-11-21】5 -> 20。旧值 150N/5ms = 30N/ms 的力阶跃, 相当于给车架一脚。
 * 实测 22:46 冲量段开启那一拍力从 100 -> 206 N/腿, 直接把 dF_roll 正反馈回路(增益 1.92)
 * 踢起来, 150ms 后 roll 到 17°, 两腿撕开 43mm。20ms = 7.5N/ms, 同样冲量但起始扰动小很多。
 * 代价: 冲量段总长 78ms, 20ms 斜坡占 26%, 理论冲量损失约 3~4%。 */
volatile uint16_t jump_impulse_ms = 20;
/* 【v17 2026-11-21 仿真定案】0.03 -> 0.015。
 * 卸力段每米吃掉的动能是恒力段的 2.6 倍(48.5 vs 17.6): 卸力越好, 跳得越矮。
 * 它是为了让离地判据能置位而付的买路钱, 只留到「刚好够」就停。
 * 15mm 在 2.7m/s 下是 5.5ms, 足以让 f_avg 掉到 15N 以下并驻留 1 拍。
 * 注意: 设 0 不只是「不卸力」, 而是 PUSH 永远退不出去 ——
 *   F=200N 时 N=2F+m_w*g=410N 恒 > th_off(20N), air_state 永不置 1。 */
volatile float jump_impulse_taper = 0.015f;
volatile float jump_push_taper_k = 1.0f;
volatile uint8_t jump_push_imp = 0;
volatile uint16_t jump_push_imp_t = 0;
volatile float jump_push_imp_k = 0.0f;
volatile float jump_push_vbase = 0.0f;
volatile float jump_push_abase = 0.0f;
volatile float jump_shrink_rate = 1.4f;
volatile float jump_shrink_acc = 15.0f;
volatile float jump_shrink_mass = 1.35f;
volatile float jump_shrink_ff_max = 60.0f;
volatile float jump_shrink_ff_max_r = 60.0f;
volatile float jump_shrink_ff_l = 0.0f;
volatile float jump_shrink_ff_r = 0.0f;
volatile float jump_shrink_ramp = 0.36f;
/* 【v16 2026-11-20】收腿段【左右腿各自】的目标与斜坡。
 * 旧版两腿共用一个 jump_shrink_ramp: 一条腿响应慢, 位置误差就一直比别人大,
 *   却永远追不上对方 —— 两腿越拉越开(实测落地时差 230mm) -> 单腿落地 -> 侧翻。
 * 现在每腿从自己的实测起点出发、各自按同样的三角速度曲线走,
 *   收益 = “各自走完同样的收缩量”, 而不是“追同一个绝对位置”。
 * jump_shrink_ramp 保留为两者均值: 仅供速度规划和出口判据观测用。 */
volatile float jump_shrink_ramp_l = 0.36f;
volatile float jump_shrink_ramp_r = 0.36f;
volatile float jump_shrink_vref = 0.0f;
volatile float jump_shrink_vref_l = 0.0f;
volatile float jump_shrink_vref_r = 0.0f;
volatile float jump_shrink_vramp = 0.0f;
volatile float jump_shrink_acc_now = 0.0f;
volatile float jump_land_rate = 0.3f;
volatile float jump_land_ramp = 0.20f;
volatile uint16_t jump_land_buffer = 200;
volatile float jump_land_v0 = 0.05f;
volatile uint8_t jump_land_buf_done = 0;
volatile uint16_t jump_land_buf_t = 0;
volatile uint16_t jump_land_settle = 0;
volatile uint8_t jump_land_touched = 0;
volatile uint16_t jump_land_gnd_t = 0;
/* 【2026-11-23 仿真定案】150 -> 250。
 * 触地速度仿真 -2.67m/s(跳高 210mm 自由落体), 腿行程只有 250->135.6 = 114mm,
 *   150N 上限吸不完动能 -> 压穿机械底(135.6mm), 落地冲击全砸在关节限位上。
 * 扫描(sim): 150/180/210 均压穿; 250 -> 落地最小腿长 138.1mm(余量 2.5mm);
 *   300 -> 141.8mm。取 250: 峰值 250N/腿(x2=500N), 与冲量段 200N 同量级, 不再往上加。 */
volatile float jump_land_ff_max = 250.0f;
volatile float jump_land_vref = 0.0f;
volatile float jump_idle_ramp = 0.25f;
volatile uint8_t jump_idle_return = 0;
volatile uint16_t jump_shrink_min = 150;
volatile float jump_shrink_done_vth = 0.15f;
volatile uint16_t jump_shrink_stuck_ms = 20;
volatile uint16_t jump_shrink_stuck_t = 0;
volatile uint16_t jump_shrink_wait = 150;
volatile uint8_t jump_shrink_airok = 0;
volatile uint8_t jump_shrink_hold = 0;
volatile uint16_t jump_squat_hold = 100;
volatile uint16_t jump_land_hold = 250;
volatile uint16_t jump_release_db = 100;
volatile uint16_t jump_squat_rel_t = 0;
volatile float jump_squat_tw_theta_scale = 1.0f;
/* 【2026-11-23 修正周一(11-16)的误判】0.30 -> 1.00。
 * 周一的逻辑: 以为 K[2][8]=-21.8 是「LQR 派给髆电机的扶机身任务」, 和「掰腿」
 *   方向相反吃掉 77% 的力, 所以砍到 30% 把力气抢回来。
 * 周五(11-20)查明真相: K[2][8] 不是独立任务, 而是「抵消 x[4]=l_theta 里混进的 φ」
 *   的解耦项。砍它 = 拆掉解耦 = 同一个 φ 被算两次（x[4] 一次 + x[8] 一次）,
 *   净 φ 增益从 -15.03 翻成 +0.24（符号翻转）, 实测蹬伸 240ms 机身前倾 3.6°。
 * 而且物理上: 髆摆力矩是共模的, 只能推 (θ−φ); 掰世界系腿角靠差模, 共模零收益。 */
volatile float jump_push_tp_phi_scale = 1.00f;
volatile uint8_t jump_ph = JP_IDLE;
volatile uint16_t jump_t = 0;
volatile float jump_squat_ramp = 0.30f;
volatile uint8_t jump_ready = 0;
/* 【2026-11-23】调试镜像：u8/u16 经 EmberProbe 采样会偏到 addr+4（summary 多次实测:
 * jump_push_abort 读成 63 等），所以关键判据量全部做 float 镜像。
 *   dbg_jump_ph_f        : 0=空闲 1=蹲伏 2=蹬伸 3=收腿 4=落地
 *   dbg_push_abort_f     : 蹬伸退出原因码 0=进行中 1=提前离地 2=蹬满 3=不对称 4=超时 5=腿卡住
 *   dbg_shrink_airok_f   : 1 = 已确认真离地，收腿正式开跑
 *   dbg_shrink_hold_f    : 1 = 正在零力滑行等离地
 *   dbg_level_legs_f     : 1 = 差模拉平使能（对应旧的 theta_lvl 相位窗口） */
volatile float dbg_jump_ph_f      = 0.0f;
volatile float dbg_push_abort_f   = 0.0f;
volatile float dbg_shrink_airok_f = 0.0f;
volatile float dbg_shrink_hold_f  = 0.0f;
volatile float dbg_level_legs_f   = 0.0f;
static uint16_t jump_land_total = 0;
volatile uint16_t s_yaw_reanchor_ramp = 0;

static float squat_integral[2];

/* 【2026-11-23】"必须松杆才能再跳"锁。
 * 场景: 落地完成/取消/翻倒被打断后杆若仍压着, IDLE 的 can_start && squat_req
 *   会立刻二次起跳; 站高挡位离开 0.25m 后拨回中位也会同样自动起跳。
 * 置位: BeginLengthReturn / Reset(仅从动作中被打断时) / start_allowed==0;
 * 解除: 见到一次 CHASSIS_JUMP_RELEASED。 */
static uint8_t jump_need_release = 0;

void ChassisJump_Reset(void)
{
    /* 只有"从动作中被打断"才上锁(翻倒/急停/退出恢复流程);
     * 上电与自起初期本就处于 IDLE, 反复 Reset 不应上锁, 否则首次拉杆没反应。 */
    if (jump_ph != JP_IDLE)
        jump_need_release = 1;
    jump_ph = JP_IDLE;
    jump_t = 0;
    jump_ready = 0;
    jump_squat_rel_t = 0;
    jump_idle_return = 0;
    jump_shrink_hold = 0;
    jump_shrink_airok = 0;
    jump_land_touched = 0;
    jump_land_buf_done = 0;
    jump_land_buf_t = 0;
    jump_land_gnd_t = 0;
    jump_land_settle = 0;
    jump_land_total = 0;
    s_yaw_reanchor_ramp = 0;
    squat_integral[0] = squat_integral[1] = 0.0f;
}

static void BeginLengthReturn(float measured_length, ChassisJumpReference_s *ref)
{
    jump_ph = JP_IDLE;
    jump_t = 0;
    jump_ready = 0;
    jump_squat_rel_t = 0;
    jump_shrink_airok = 0;
    jump_land_buf_done = 0;
    jump_land_buf_t = 0;
    jump_land_touched = 0;
    jump_land_settle = 0;
    jump_land_gnd_t = 0;
    squat_integral[0] = squat_integral[1] = 0.0f;
    jump_idle_ramp = measured_length;
    jump_idle_return = 1;
    /* 动作收尾也上锁: 回 IDLE 后杆若还压着, 不允许自动二次起跳。 */
    jump_need_release = 1;
    ref->restart_lift = 1;
}

static void BeginLanding(float measured_length)
{
    jump_ph = JP_LAND;
    jump_t = 0;
    jump_land_total = 0;
    s_yaw_reanchor_ramp = 300;
    jump_land_ramp = measured_length;
    jump_land_vref = 0.0f;
    jump_land_buf_done = 0;
    jump_land_buf_t = 0;
    jump_land_settle = 0;
    jump_land_touched = 0;
    jump_land_gnd_t = 0;
}

void ChassisJump_Update(chassis_jump_cmd_e command, const ChassisJumpInput_s *input,
                        ChassisJumpReference_s *ref)
{
    *ref = (ChassisJumpReference_s){0};
    /* 松杆 → 解除"必须松杆"锁; 站高挡位不在 0.25m → 上锁,
     * 防止把 SW2 拨回中位那一刻杆还压着就自动起跳。 */
    if (command == CHASSIS_JUMP_RELEASED)
        jump_need_release = 0;
    else if (!input->start_allowed)
        jump_need_release = 1;
    const float length_avg = 0.5f * (input->length[0] + input->length[1]);
    const float velocity_avg = 0.5f * (input->velocity[0] + input->velocity[1]);
    const uint8_t squat_req = command == CHASSIS_JUMP_HELD;
    const uint8_t start_phase = jump_ph;
    float length_step = 0.0f;

    switch (jump_ph)
    {
    case JP_IDLE:
        if (input->can_start && input->start_allowed && squat_req && !jump_need_release)
        {
            jump_idle_return = 0;
            jump_ph = JP_SQUAT;
            jump_t = 0;
            jump_ready = 0;

            jump_squat_ramp = length_avg;
            jump_squat_vref  = 0.0f;
            jump_squat_vramp = 0.0f;
            jump_squat_acc_now = 0.0f;
            jump_squat_rel_t = 0;
        }
        break;

    case JP_SQUAT:
    {
        if (command == CHASSIS_JUMP_CANCEL)
        {
            BeginLengthReturn(length_avg, ref);
            break;
        }
        /* 两腿蹲稳后才准许松杆触发，掉线取消在驻留计数之前处理。 */
        {
            float remain = jump_squat_ramp - jump_squat_len;
            float vlim   = 0.0f;
            float dvmax  = jump_squat_acc * 0.001f;
            float vold   = jump_squat_vramp;

            if (remain > 0.0f)
            {
                vlim = sqrtf(2.0f * jump_squat_acc * remain);
                if (vlim > jump_squat_rate) vlim = jump_squat_rate;
            }

            if      (jump_squat_vramp < vlim - dvmax) jump_squat_vramp += dvmax;
            else if (jump_squat_vramp > vlim + dvmax) jump_squat_vramp -= dvmax;
            else                                      jump_squat_vramp  = vlim;
            if (jump_squat_vramp < 0.0f) jump_squat_vramp = 0.0f;

            jump_squat_acc_now = (jump_squat_vramp - vold) * 1000.0f;

            const float previous_length = jump_squat_ramp;
            jump_squat_ramp -= jump_squat_vramp * 0.001f;

            if (remain > 0.0f && jump_squat_ramp < jump_squat_len)
                jump_squat_ramp = jump_squat_len;

            length_step = jump_squat_ramp - previous_length;
            jump_squat_vlim = vlim;
            jump_squat_vref = -jump_squat_vramp;
        }

        uint8_t len_ok   = (fabsf(input->length[0] - jump_squat_len) < jump_squat_band)
                        && (fabsf(input->length[1] - jump_squat_len) < jump_squat_band);
        uint8_t still_ok = (fabsf(input->velocity[0]) < jump_squat_v0)
                        && (fabsf(input->velocity[1]) < jump_squat_v0);
        if (len_ok && still_ok)
        {
            if (jump_t < 0xFFFE) jump_t++;
            if (jump_t >= jump_squat_hold) jump_ready = 1;
        }
        else
        {
            jump_t = 0;
            jump_ready = 0;
        }

        if (squat_req)
            jump_squat_rel_t = 0;
        else if (jump_squat_rel_t < 0xFFFF)
            jump_squat_rel_t++;

        if (squat_req || jump_squat_rel_t < jump_release_db)
            break;

        if (jump_ready)
        {
            jump_ph = JP_PUSH;
            jump_t = 0;
            jump_push_ramp = jump_squat_len;
            jump_push_vramp = 0.0f;
            jump_push_vref  = 0.0f;
            jump_push_acc_now = 0.0f;
            jump_push_imp   = 0;
            jump_push_imp_t = 0;
            jump_push_imp_k = 0.0f;
            jump_push_stuck_t  = 0;
            jump_push_len_last = jump_squat_len;
        }
        else
        {
            BeginLengthReturn(length_avg, ref);
        }
        break;

    }

    case JP_PUSH:
    {
        jump_push_len_avg = length_avg;
        float len_dif = fabsf(input->length[0]
                            - input->length[1]);

        float MT       = 2.0f * jump_push_mass;

        float v_total  = sqrtf(2.0f * 9.81f * jump_push_h / jump_push_eta);

        float dx_imp   = jump_push_max_len - jump_impulse_at;
        if (dx_imp < 0.005f) dx_imp = 0.005f;
        float a_imp    = (2.0f * jump_impulse_ff - MT * 9.81f) / MT;
        float dx_tap   = jump_impulse_taper;
        if (dx_tap < 0.0f)            dx_tap = 0.0f;
        if (dx_tap > dx_imp - 0.005f) dx_tap = dx_imp - 0.005f;
        float dv2_imp  = 2.0f * a_imp * (dx_imp - dx_tap)
                       + 2.0f * dx_tap * (a_imp - jump_impulse_ff / MT);

        float vb2      = v_total * v_total - dv2_imp;
        float v_base   = (vb2 > 0.0f) ? sqrtf(vb2) : 0.0f;

        float dx_base  = jump_impulse_at - jump_squat_len;
        if (dx_base < 0.01f) dx_base = 0.01f;
        float a_base   = (v_base * v_base) / (2.0f * dx_base);
        if (a_base > jump_push_acc) a_base = jump_push_acc;

        jump_push_vtop  = v_total;
        jump_push_vbase = v_base;
        jump_push_abase = a_base;

        if (!jump_push_imp)
        {
            jump_push_vramp += a_base * 0.001f;
            if (jump_push_vramp > v_base) jump_push_vramp = v_base;
            const float previous_length = jump_push_ramp;
            jump_push_ramp += jump_push_vramp * 0.001f;
            if (jump_push_ramp > jump_impulse_at) jump_push_ramp = jump_impulse_at;

            if (jump_dry_run)
            {
                jump_push_vref    = 0.0f;
                jump_push_acc_now = 0.0f;
            }
            else
            {
                jump_push_vref    = jump_push_vramp;
                jump_push_acc_now = a_base;
                length_step = jump_push_ramp - previous_length;
            }
            jump_push_imp_k   = 0.0f;

            if (jump_push_len_avg >= jump_impulse_at)
            {
                jump_push_imp   = 1;
                jump_push_imp_t = 0;
            }
        }
        else
        {
            if (jump_push_imp_t < 0xFFFF) jump_push_imp_t++;
            {
                float r = (float)jump_push_imp_t
                        / (float)((jump_impulse_ms > 0u) ? jump_impulse_ms : 1u);
                if (r > 1.0f) r = 1.0f;
                jump_push_imp_k = r;
            }

            /* 冲量段的位置目标随测量值追赶。摩擦前馈沿既有蹬地速度计划伸腿。 */
            if (!jump_dry_run)
                length_step = v_total * 0.001f;
            jump_push_ramp    = jump_push_len_avg + 0.005f;
            jump_push_vref    = velocity_avg;
            jump_push_acc_now = 0.0f;
        }

        jump_t++;

        if (jump_push_imp)
        {
            if (jump_push_len_avg - jump_push_len_last >= jump_push_stuck_dl)
            {
                jump_push_len_last = jump_push_len_avg;
                jump_push_stuck_t  = 0;
            }
            else if (jump_push_stuck_t < jump_push_stuck_ms)
                jump_push_stuck_t++;
        }
        else
        {
            jump_push_stuck_t  = 0;
            jump_push_len_last = jump_push_len_avg;
        }

        /* 用主工程的双侧离地快照判相位，轮端继续按侧门控。 */
        uint8_t why = 0;

        /* 【2026-11-23】出口改【纯腿长】判据: 去掉 && input->airborne。
         *
         * 为什么末端腿力不可信: 腿轴向力 = 关节力矩 ÷ 雅可比 g(β), 而腿伸直时 g->0。
         *   腿长 435mm |g|=0.0435 (放大 3.1x) / 455 = 0.0174 (7.8x) / 460 = 0 -> ∞
         *   实测 2026-11-20 23:22 (同一份命令, 腿长只变 2.6mm):
         *     456.5mm -> 观测 478.64 N
         *     458.0mm -> 观测 6.15  N
         *     459.0mm -> 观测 0.01  N
         *   而门限是 15 N —— 在 435mm 以上物理上不可能稳定满足。
         *   旧写法还要求 air_state=1, 结果腿一路伸到 460 机械限位(=运动学奇点,
         *   折叠方向不确定, 实测翻分支 0.4599->0.0401)之后判据才亮 —— 右腿倒转。
         *
         * 为什么腿长是充分条件: 尾部卸载已把腿力主动卸到 0, 腿长到 0.43 时
         *   N = 2·0 + m_w·g = 9.8N, 轮子已卸载, 车必在离地过程中。
         *
         * 离地确认没丢: 交给下一相位的 jump_shrink_airok 门(零力滑行等真离地,
         *   150ms 超时认输切落地), 那里的判据走 GRF 竖直力通道, 不依赖腿力反解。
         * 保留 why=1: 真离地但腿没蹬满 = 提前离地, 仍然直接进收腿。 */
        if      (jump_push_len_avg >= jump_push_max_len)             why = 2;
        else if (input->airborne)                                    why = 1;
        else if (len_dif > jump_push_sym_th)                         why = 3;
        else if (jump_push_len_avg < jump_push_max_len
                 && jump_push_stuck_t >= jump_push_stuck_ms)         why = 5;
        else if (jump_t > jump_push_timeout)                         why = 4;
        jump_push_abort = why;
        if (why)
        {
            jump_push_vlaunch = velocity_avg;
            if (why <= 2)
            {
                jump_shrink_ramp   = jump_push_len_avg;
                jump_shrink_ramp_l = input->length[0];   /* v16: 各腿从自己实测起步 */
                jump_shrink_ramp_r = input->length[1];
                jump_shrink_vref = 0.0f;
                jump_shrink_vref_l = jump_shrink_vref_r = 0.0f;
                jump_shrink_stuck_t = 0;
                jump_shrink_vramp = 0.0f;
                jump_shrink_acc_now = 0.0f;

                jump_shrink_airok = 0;
                jump_shrink_hold  = 0;
                jump_ph = JP_SHRINK;
                jump_t = 0;
            }
            else
            {
                s_yaw_reanchor_ramp = 300;
                BeginLengthReturn(length_avg, ref);
            }
        }
    }
        break;

    case JP_SHRINK:
    {
        jump_t++;

        if (input->airborne)
            jump_shrink_airok = 1;
        if (!jump_shrink_airok)
        {
            /* 未确认离地时跟随后续实测，避免在地面主动收腿。 */
            if (jump_t < jump_shrink_wait)
            {
                float lavg = velocity_avg;
                jump_shrink_hold    = 1;
                jump_shrink_ramp    = length_avg;
                jump_shrink_ramp_l  = input->length[0];   /* v16: 零力滑行期各锁各的实测 */
                jump_shrink_ramp_r  = input->length[1];
                jump_shrink_vramp   = 0.0f;
                jump_shrink_acc_now = 0.0f;
                jump_shrink_vref    = (lavg > 0.0f) ? lavg : 0.0f;
                jump_shrink_vref_l  = jump_shrink_vref;
                jump_shrink_vref_r  = jump_shrink_vref;
                break;
            }
            jump_shrink_hold = 0;
            BeginLanding(length_avg);
            break;
        }
        if (jump_shrink_hold)
        {
            jump_shrink_hold = 0;
            jump_t = 0;
        }

        /* 规划减速距离决定速度上限，左右腿各自用剩余行程计算追赶参考。 */
        float remain = jump_shrink_ramp - jump_air_len;
        float vlim   = 0.0f;
        float dvmax  = jump_shrink_acc * 0.001f;
        float vold   = jump_shrink_vramp;

        if (remain > 0.0f)
        {
            vlim = sqrtf(2.0f * jump_shrink_acc * remain);
            if (vlim > jump_shrink_rate) vlim = jump_shrink_rate;
        }

        if      (jump_shrink_vramp < vlim - dvmax) jump_shrink_vramp += dvmax;
        else if (jump_shrink_vramp > vlim + dvmax) jump_shrink_vramp -= dvmax;
        else                                       jump_shrink_vramp  = vlim;
        if (jump_shrink_vramp < 0.0f) jump_shrink_vramp = 0.0f;

        jump_shrink_acc_now = (jump_shrink_vramp - vold) * 1000.0f;

        /* v16: 两腿各自推进同一个斜坡速度, 各自钳在自己的空中目标腿长 */
        const float previous_l = jump_shrink_ramp_l;
        const float previous_r = jump_shrink_ramp_r;
        jump_shrink_ramp_l -= jump_shrink_vramp * 0.001f;
        jump_shrink_ramp_r -= jump_shrink_vramp * 0.001f;
        if (jump_shrink_ramp_l < jump_air_len) jump_shrink_ramp_l = jump_air_len;
        if (jump_shrink_ramp_r < jump_air_len) jump_shrink_ramp_r = jump_air_len;
        jump_shrink_ramp = 0.5f * (jump_shrink_ramp_l + jump_shrink_ramp_r);
        if (!jump_dry_run)
            length_step = 0.5f * ((jump_shrink_ramp_l - previous_l)
                                + (jump_shrink_ramp_r - previous_r));

        {
            float el = input->length[0] - jump_air_len;
            float er = input->length[1] - jump_air_len;
            float vcl, vcr;
            if (el < 0.0f) el = -el;
            if (er < 0.0f) er = -er;
            vcl = sqrtf(2.0f * jump_shrink_acc * el);
            if (vcl > jump_shrink_rate) vcl = jump_shrink_rate;
            vcr = sqrtf(2.0f * jump_shrink_acc * er);
            if (vcr > jump_shrink_rate) vcr = jump_shrink_rate;
            jump_shrink_vref_l = -(jump_shrink_vramp > vcl ? jump_shrink_vramp : vcl);
            jump_shrink_vref_r = -(jump_shrink_vramp > vcr ? jump_shrink_vramp : vcr);

            jump_shrink_vref = (jump_shrink_vref_l > jump_shrink_vref_r)
                             ? jump_shrink_vref_l : jump_shrink_vref_r;
        }

        if (jump_t < jump_shrink_min)
            break;

        {
            float ldot_avg  = velocity_avg;
            float len_avg_s = length_avg;
            uint8_t do_land = 0;

            if (jump_shrink_vramp > 0.30f && ldot_avg > -0.20f)
            {
                if (jump_shrink_stuck_t < 0xFFFFu) jump_shrink_stuck_t++;
            }
            else jump_shrink_stuck_t = 0;
            if (jump_shrink_stuck_t >= jump_shrink_stuck_ms)
                do_land = 1;

            if (!do_land
                && !(jump_shrink_vramp > 0.02f && jump_t < 300))
            {
                /* 【2026-11-23】触地即退: jump_shrink_airok 已确认过离地, airborne
                 * 再变 0 就是真的触地, 立即转 LAND 进缓冲。
                 * 旧写法要求 leg_done && !airborne, 但收腿速度 -2.6m/s 时
                 *   |ldot| < jump_shrink_done_vth(0.15) 永远不满足 -> 只能等 jump_t>800
                 *   超时 —— 仿真实测触地后还继续收腿 362ms, 从 279mm 一路收到
                 *   135.6mm 机械底, 落地冲击全靠腿硬扛。
                 * 安全性: 本段只有 airok=1 才进得来, 所以「离地→落地」沿可靠。 */
                const uint8_t touched = (jump_shrink_airok && !input->airborne);
                uint8_t leg_done = (len_avg_s <= jump_air_len + 0.010f)
                                && (fabsf(ldot_avg) < jump_shrink_done_vth);
                if (touched || leg_done || jump_t > 800)
                    do_land = 1;
            }

            if (do_land)
            {
                BeginLanding(length_avg);
            }
        }
    }
        break;

    case JP_LAND:
    {
        jump_t++;
        jump_land_total++;

        float ldot_avg = velocity_avg;
        float len_avg  = length_avg;

        if (!jump_land_buf_done)
        {
            if (input->airborne)
            {
                jump_land_touched = 0;
                jump_land_buf_t   = 0;
                jump_land_gnd_t   = 0;
                jump_land_ramp    = input->stand_length;
            }
            else
            {
                if (!jump_land_touched)
                {
                    jump_land_touched = 1;
                    jump_land_ramp    = len_avg;
                    jump_land_buf_t   = 0;
                    jump_land_gnd_t   = 0;
                }
                if (jump_land_gnd_t < 0xFFFF) jump_land_gnd_t++;

                if (ldot_avg > -jump_land_v0)
                {
                    if (jump_land_buf_t < 10) jump_land_buf_t++;
                }
                else jump_land_buf_t = 0;

                if (jump_land_buf_t >= 10 || jump_land_gnd_t >= jump_land_buffer)
                    jump_land_buf_done = 1;
            }
        }

        jump_land_vref = 0.0f;
        if (jump_land_buf_done)
        {
            const float previous_length = jump_land_ramp;
            float lerr = input->stand_length - jump_land_ramp;
            if (fabsf(lerr) > 0.0005f)
            {
                float lstep = jump_land_rate * 0.001f;
                if (lerr > lstep)
                {   jump_land_ramp += lstep;
                    jump_land_vref  = +jump_land_rate; }
                else if (lerr < -lstep)
                {   jump_land_ramp -= lstep;
                    jump_land_vref  = -jump_land_rate; }
                else
                    jump_land_ramp  = input->stand_length;
            }
            length_step = jump_land_ramp - previous_length;
        }

        {
            uint8_t len_ok = (fabsf(len_avg - input->stand_length) < 0.01f);
            if (!input->airborne && len_ok && jump_land_buf_done)
            {
                if (jump_land_settle < 0xFFFF) jump_land_settle++;
                if (jump_land_settle >= jump_land_hold) jump_land_total = 2000;
            }
            else jump_land_settle = 0;
        }

        if (jump_land_total >= 2000)
        {
            s_yaw_reanchor_ramp = 300;
                BeginLengthReturn(length_avg, ref);
        }
    }
        break;

    default:
        BeginLengthReturn(length_avg, ref);
        break;
    }

    /* 切相重锚的参考位置可以跳变，只有相位内的计划运动进入前馈。 */
    ref->length_step = jump_ph == start_phase ? length_step : 0.0f;
    ref->active = jump_ph != JP_IDLE;
    /* 【v18 2026-11-21】跳跃三相位禁用侧倾差模力。
     * 理由: 这三个相位腿的输出已被主任务占满(蹬地 200N / 收腿 -60N),
     * 再塞差模力必然变成腿长差/剪刀角, 而不是有用的姿态修正。
     * 实测 22:46: dF_roll 从 +7 跑到 -129N, 两腿 453/411 (差 43mm), roll +17°。 */
    /* 【2026-11-23】LAND 也禁用了。落地缓冲期腿力上限 jump_land_ff_max=150N,
     * 再叠 ± 60N 差模必然变成腿长差(旧架构实测 198/420mm 撑腿就是这类场景);
     * chassis.c 里 `if (wheel_block_mask) dF_roll = 0;` 只能靠 GRF 的
     * grf_air_hold_off=40ms 挡一下, 40ms 后 dF_roll 就复活, 而腿还在缓冲。
     * JP_IDLE 的起立回腿长段保持正常, 自起流程需要 dF_roll。 */
    ref->suppress_roll_comp = (jump_ph != JP_IDLE);
    ref->wheel_theta_scale = jump_ph == JP_SQUAT ? jump_squat_tw_theta_scale : 1.0f;
    ref->hip_pitch_scale = jump_ph == JP_PUSH ? jump_push_tp_phi_scale : 1.0f;
    /* 【2026-11-23】差模拉平 (level_legs) 已彻底停用 —— 它往 l_Tp/r_Tp 加
     * ±15N·m 差模力矩, 与 LQR 的 Tp 输出抢同一个执行器且无协调。
     * K 矩阵 sigma_th 0.12 定版后剪刀腿已由 K 解決, 该环多余。
     * 字段保留但恒 0, dbg_level_legs_f 因此永远读到 0 = 已停用。 */

    switch (jump_ph)
    {
    case JP_SQUAT:
        ref->length_target[0] = ref->length_target[1] = jump_squat_ramp;
        break;
    case JP_PUSH:
        ref->length_target[0] = ref->length_target[1] =
            jump_dry_run ? jump_squat_len : jump_push_ramp;
        break;
    case JP_SHRINK:
        /* v16: 左右各自目标 */
        ref->length_target[0] = jump_dry_run ? jump_squat_len : jump_shrink_ramp_l;
        ref->length_target[1] = jump_dry_run ? jump_squat_len : jump_shrink_ramp_r;
        break;
    case JP_LAND:
        ref->length_target[0] = ref->length_target[1] = jump_land_ramp;
        break;
    default:
        if (jump_idle_return)
        {
            const float goal = ref->restart_lift ? input->stand_length : input->return_length;
            const float error = goal - jump_idle_ramp;
            const float step = jump_land_rate * 0.001f;
            if (fabsf(error) > 0.0005f)
            {
                ref->length_step = fminf(step, fmaxf(-step, error));
                jump_idle_ramp += ref->length_step;
            }
            else
            {
                jump_idle_ramp = goal;
                jump_idle_return = 0;
            }
            ref->length_target[0] = ref->length_target[1] = jump_idle_ramp;
        }
        break;
    }

    /* 【2026-11-23】调试镜像刷新（放在相位判断全部算完之后）。 */
    dbg_jump_ph_f      = (float)jump_ph;
    dbg_push_abort_f   = (float)jump_push_abort;
    dbg_shrink_airok_f = (float)jump_shrink_airok;
    dbg_shrink_hold_f  = (float)jump_shrink_hold;
    dbg_level_legs_f   = (float)ref->level_legs;
}

void ChassisJump_Reanchor(const ten_balance_observation *observe, ten_balance_target *target)
{
    if (s_yaw_reanchor_ramp)
    {
        --s_yaw_reanchor_ramp;
        target->s_target += (observe->s - target->s_target) * 0.02f;
        target->yaw_target += (observe->yaw - target->yaw_target) * 0.02f;
    }
}

void ChassisJump_LegForce(const ChassisJumpInput_s *input, const float length_target[2],
                          const float normal_limits[2], float force[2])
{
    float vref[2] = {0.0f, 0.0f};
    float limit[2] = {normal_limits[0], normal_limits[1]};
    float extra_ff[2] = {0.0f, 0.0f};
    float feedforward = LEG_GRAVITY_FF;
    float error[2] = {length_target[0] - input->length[0],
                      length_target[1] - input->length[1]};

    switch (jump_ph)
    {
    case JP_SQUAT:
        vref[0] = vref[1] = jump_squat_vref;
        limit[0] = limit[1] = LEG_PID_OUT_MAX;
        feedforward -= JUMP_SQUAT_MASS * jump_squat_acc_now;
        break;
    case JP_PUSH:
        vref[0] = vref[1] = jump_push_vref;
        limit[0] = limit[1] = LEG_PID_OUT_MAX;
        if (!jump_dry_run)
        {
            float taper = 1.0f;
            if (jump_push_imp && jump_impulse_taper > 0.0005f)
                taper = fminf(1.0f, fmaxf(0.0f, (jump_push_max_len - jump_push_len_avg)
                                                    / jump_impulse_taper));
            jump_push_taper_k = taper;
            feedforward = (LEG_GRAVITY_FF + (jump_impulse_ff - LEG_GRAVITY_FF)
                                                * jump_push_imp_k) * taper
                          + jump_push_mass * jump_push_acc_now;
        }
        break;
    case JP_SHRINK:
        vref[0] = jump_shrink_vref_l;
        vref[1] = jump_shrink_vref_r;
        limit[0] = jump_shrink_ff_max;
        limit[1] = jump_shrink_ff_max_r;
        feedforward = 0.0f;
        if (!jump_shrink_hold)
        {
            /* 减速由位置与速度反馈处理，避免正前馈把空中的反力估计抬高。 */
            feedforward = fminf(0.0f, -jump_shrink_mass * jump_shrink_acc_now);
            extra_ff[0] = jump_shrink_ff_l;
            extra_ff[1] = jump_shrink_ff_r;
        }
        break;
    case JP_LAND:
        vref[0] = vref[1] = jump_land_vref;
        if (!jump_land_buf_done)
            limit[0] = limit[1] = jump_land_ff_max;
        if (input->airborne)
            feedforward = 0.0f;
        break;
    default:
        return;
    }

    /* 蹲底积分只在两腿都静稳且接近目标时累积，退出或掉出带立即释放。 */
    const uint8_t integrate = jump_ph == JP_SQUAT &&
        fabsf(error[0]) < 0.015f && fabsf(error[1]) < 0.015f &&
        fabsf(input->velocity[0]) < 0.05f && fabsf(input->velocity[1]) < 0.05f;
    for (uint8_t side = 0; side < 2; ++side)
    {
        if (integrate)
        {
            squat_integral[side] += jump_squat_ki * error[side] * 0.001f;
            squat_integral[side] = fminf(25.0f, fmaxf(-25.0f, squat_integral[side]));
        }
        else
        {
            squat_integral[side] = 0.0f;
        }
        float pid = leg_kp_pos * error[side] + squat_integral[side]
                    - JUMP_LEG_KV_VEL * (input->velocity[side] - vref[side]);
        pid = fminf(limit[side], fmaxf(-limit[side], pid));
        force[side] = feedforward + pid + extra_ff[side];
    }
}

#endif
