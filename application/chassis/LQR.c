#include "LQR.h"
#include "controller.h"
#include "user_lib.h"
#include "grf_observer.h"
#include "leso.h"
#include "leso_tables.h"
#include "chassis_recovery.h"
#include "chassis.h"
#include "general_def.h"
#include "motor_def.h"
#include <math.h>

/* ===== 分腿长 K 矩阵组（2026-11-22 定版：sigma_th 0.12 + 原始 s/ds；
 *        2026-12-01 治轮电机抖动：sigma_Tw 0.8 -> 0.5 重解全部六组）=====
 * 由 lqr_v2/run_all.py 在 6 个腿长工作点生成（动力学互证通过），
 * 运行时按实测腿长分带硬切（仿南航金城分模式增益组思路）。
 * 12-01 版依据: EP 实测轮电机站立/行驶高频抖动, 闭环噪声谱定位主源为
 * ds 测量噪声→Tw(RMS 2.29 N·m), 次源 dθ(1.06)。σ_Tw=0.5 重解后 ds→Tw
 * RMS 1.45(-37%)、dθ 0.75(-30%), 闭环最慢极点 -1.01~-1.14、延迟裕度
 * 17 ms 与 0.8 版持平, 被推恢复峰值 Tw 1.13→0.72(略肉可接受)。
 * 本版参数: sigma_th 0.30 -> 0.12, sigma_s 0.28 / sigma_ds 0.80 保持原值。
 * 实测站立腿摆角手掰不回正（θ 恢复力矩 3.1 N·m 推不过承重髋静摩擦死区），
 * θ 惩罚 ×5.4 后剪刀差收敛到肉眼难辨，前后移存在但幅度可接受、无明显抖动。
 *
 * 同日演进记录（实测后废弃，留档防重蹈）:
 * - v2 (sigma_s 0.16/0.45): 治前后移加大 s/ds 惩罚。实测修正机体偏移时
 *   抖动太厉害——强位置环在轮端摩擦死区上打粘滑极限环（攒力-突破-过冲）。
 * - v3 (sigma_s 0.22/0.35): v2 与本版的折中。EP 实测 s 仍以 ~8mm/s 漂移
 *   （6s 内 -0.244 -> -0.307），ds 波动 ±0.1 m/s，l_Tw 在 ±0.9 N·m 频繁换向。
 * - 根因（EP 2026-11-22 晚实读）: 两腿 θ 静差 -3°/-6.3° 被承重髋静摩擦
 *   锁死（Tp 恒定 -1.7~-3.1 N·m 推不动），Tw 行 θ 列把静差转成 -0.80 N·m
 *   轮力矩常值，吃掉 Tw 的 s 项（0.287m×2.26=+0.65 N·m）。死区是饱和
 *   非线性，K 增益路线已到头（增益 ×2.4 仅使锁死误差 14° -> 3.3°，力矩
 *   始终 2~3 N·m）。后续方向: θ 通道抗饱和积分破死区（待评审），或
 *   FRICTION_TANH_W0 0.15 -> 0.30 治抖（不治漂）。
 * 列序: s | ds | yaw | dyaw | lθ | ldθ | rθ | rdθ | φ | dφ
 * 行序: [0]=l_Tw [1]=r_Tw [2]=l_Tp [3]=r_Tp ; 控制律 T = -K(x-x_ref), rate = 1.0
 * 带宽 5cm, 中心即下标对应腿长; 切换带 1cm 迟滞防抖。 */
float K_l015[4][10] =
{
{   -1.065326f,   -1.425219f,   -0.660206f,   -0.336052f,   +3.950876f,   +0.603409f,   +2.501450f,   +0.433354f,   +1.530434f,   +0.282840f },
    {   -1.065326f,   -1.425219f,   +0.660206f,   +0.336052f,   +2.501450f,   +0.433354f,   +3.950876f,   +0.603409f,   +1.530434f,   +0.282840f },
    {   -5.043453f,   -6.031054f,   +1.982525f,   +0.922452f,  +26.751558f,   +2.520695f,   -6.199106f,   +0.300185f,  -19.367394f,   -0.857796f },
    {   -5.043453f,   -6.031054f,   -1.982525f,   -0.922452f,   -6.199106f,   +0.300185f,  +26.751558f,   +2.520695f,  -19.367394f,   -0.857796f }
};

float K_l020[4][10] =
{
{   -1.094277f,   -1.425173f,   -0.641066f,   -0.329333f,   +4.235387f,   +0.646013f,   +2.512303f,   +0.425570f,   +1.412019f,   +0.255959f },
    {   -1.094277f,   -1.425173f,   +0.641066f,   +0.329333f,   +2.512303f,   +0.425570f,   +4.235387f,   +0.646013f,   +1.412019f,   +0.255959f },
    {   -4.655826f,   -5.438944f,   +2.349769f,   +1.085496f,  +25.943458f,   +2.451845f,   -6.664007f,   +0.214978f,  -19.904710f,   -0.965357f },
    {   -4.655826f,   -5.438944f,   -2.349769f,   -1.085496f,   -6.664007f,   +0.214978f,  +25.943458f,   +2.451845f,  -19.904710f,   -0.965357f }
};

float K_l025[4][10] =
{
{   -1.120300f,   -1.429165f,   -0.619430f,   -0.321081f,   +4.503353f,   +0.691102f,   +2.521614f,   +0.421562f,   +1.293686f,   +0.231340f },
    {   -1.120300f,   -1.429165f,   +0.619430f,   +0.321081f,   +2.521614f,   +0.421562f,   +4.503353f,   +0.691102f,   +1.293686f,   +0.231340f },
    {   -4.267512f,   -4.896243f,   +2.695050f,   +1.242370f,  +25.073824f,   +2.380356f,   -7.121836f,   +0.141191f,  -20.386218f,   -1.056131f },
    {   -4.267512f,   -4.896243f,   -2.695050f,   -1.242370f,   -7.121836f,   +0.141191f,  +25.073824f,   +2.380356f,  -20.386218f,   -1.056131f }
};

float K_l030[4][10] =
{
{   -1.142827f,   -1.436486f,   -0.596063f,   -0.311682f,   +4.751456f,   +0.739356f,   +2.529963f,   +0.421870f,   +1.179711f,   +0.209620f },
    {   -1.142827f,   -1.436486f,   +0.596063f,   +0.311682f,   +2.529963f,   +0.421870f,   +4.751456f,   +0.739356f,   +1.179711f,   +0.209620f },
    {   -3.892809f,   -4.407846f,   +3.012824f,   +1.388541f,  +24.175982f,   +2.306174f,   -7.548717f,   +0.082358f,  -20.801188f,   -1.130222f },
    {   -3.892809f,   -4.407846f,   -3.012824f,   -1.388541f,   -7.548717f,   +0.082358f,  +24.175982f,   +2.306174f,  -20.801188f,   -1.130222f }
};

float K_l035[4][10] =
{
{   -1.161746f,   -1.445522f,   -0.571635f,   -0.301414f,   +4.979403f,   +0.790077f,   +2.538321f,   +0.425948f,   +1.073220f,   +0.190638f },
    {   -1.161746f,   -1.445522f,   +0.571635f,   +0.301414f,   +2.538321f,   +0.425948f,   +4.979403f,   +0.790077f,   +1.073220f,   +0.190638f },
    {   -3.542243f,   -3.973119f,   +3.301249f,   +1.521354f,  +23.284908f,   +2.227749f,   -7.929821f,   +0.039541f,  -21.148080f,   -1.189870f },
    {   -3.542243f,   -3.973119f,   -3.301249f,   -1.521354f,   -7.929821f,   +0.039541f,  +23.284908f,   +2.227749f,  -21.148080f,   -1.189870f }
};

float K_l040[4][10] =
{
{   -1.177331f,   -1.455217f,   -0.546714f,   -0.290513f,   +5.188339f,   +0.842485f,   +2.547673f,   +0.433205f,   +0.975825f,   +0.174078f },
    {   -1.177331f,   -1.455217f,   +0.546714f,   +0.290513f,   +2.547673f,   +0.433205f,   +5.188339f,   +0.842485f,   +0.975825f,   +0.174078f },
    {   -3.221305f,   -3.589050f,   +3.560459f,   +1.639070f,  +22.426450f,   +2.143787f,   -8.260364f,   +0.013090f,  -21.432425f,   -1.237638f },
    {   -3.221305f,   -3.589050f,   -3.560459f,   -1.639070f,   -8.260364f,   +0.013090f,  +22.426450f,   +2.143787f,  -21.432425f,   -1.237638f }
};

/* ===== 分带选择: 实测腿长 -> K 组, 1cm 迟滞防抖 =====
 * 带 k 中心 = 0.15 + 0.05k, 相邻带边界 = 0.175 + 0.05k。
 * 上电默认 0.30 带; 恢复流程从低腿长(折叠≈0.11)起步时, 首几次调用会逐带降到 l015。 */
static float (*const K_sets[6])[10] = { K_l015, K_l020, K_l025, K_l030, K_l035, K_l040 };
/* 【2026-12-04】提为 volatile 供 ep 直读: 起立升腿跨 0.15/0.20/0.25 三个带,
 * 换带即换 LESO 的 Ae/Be/L 表, 是 d̂ 跳变的触发点, 必须能看到它什么时候换。 */
volatile uint8_t lqr_k_band = 3;    /* ep 可读: 当前 K/LESO 表下标 0..5 */

float rate = 1.0f;

/* 悬空摆矩行仅用本侧世界系摆角、角速度。原地面 K 的角增益约 10，
 * 11-15 提车时曾推不过髋静摩擦。用原悬空 PD 的 30/2 和 8 N·m
 * 限幅作为首版状态反馈初值，保持双侧提车的回正强度（切换效果待实测）。 */
volatile float air_kp_theta = 30.0f; /* N·m/rad */
volatile float air_kd_theta = 2.0f;  /* N·m·s/rad */
volatile float air_tp_max = 8.0f;    /* N·m */

/* ===== LESO 14 维扩张观测器（2026-11-25 接入）=====
 * 离线设计 lqr_v2/leso14_calc.py: 读 run_all.py 6 腿长模型 → 扩 4 维扰动
 * (d_lTw/d_rTw/d_lTp/d_rTp) → place (状态极点 0.4×eig(Ad), 扰动极点 0.985)。
 * 生成脚本同时输出离线仿真报告。
 * 补偿仅输出端 u = u_LQR − d̂; LQR 量测不动; u_real 喂上一拍实际输出。
 * 护栏: enable=0 只观测不补偿; 非 wheel_block_mask==0 时账目作废重置。 */
/* 【2026-12-05 恢复启用】轴向问题已定位并修正（R 板装反 90°），
 * LESO 过补偿的怀疑不再成立，写回 1.0f 恢复补偿。
 * 若再次出现"越补越晃"，先降到 leso_comp_gain=0.3 再排查。 */
volatile float leso_enable = 1.0f;   /* 补偿生效开关 */
volatile float leso_d_max = 6.0f;    /* d̂ 限幅 N·m */
volatile float leso_comp_gain = 0.6f; /* 补偿增益 0~1: 0.3 试探方向, 稳定后逐步加大 */

/* ep 验证镜像: 4 路 d̂ 与关键残差 */
volatile float leso_dhat_l_tw, leso_dhat_r_tw, leso_dhat_l_tp, leso_dhat_r_tp;
volatile float leso_e_s, leso_e_lth, leso_e_rth, leso_e_phi;
/* 【2026-12-04】实际生效的补偿系数 = leso_enable 与三个门限的乘积。
 * 起立 S1~S4 恒 0, S5(PRS_DONE) 才等于 leso_enable; ep 读它可确认"这一拍到底补没补"。 */
volatile float leso_les_gain;

static leso_t leso_state;

/* 表指针: 下标与 lqr_k_band 同带同切 */
static const float (*const leso_ae_sets[6])[14] = {
    leso_Ae_l015, leso_Ae_l020, leso_Ae_l025, leso_Ae_l030, leso_Ae_l035, leso_Ae_l040};
static const float (*const leso_be_sets[6])[4] = {
    leso_Be_l015, leso_Be_l020, leso_Be_l025, leso_Be_l030, leso_Be_l035, leso_Be_l040};
static const float (*const leso_l_sets[6])[10] = {
    leso_L_l015, leso_L_l020, leso_L_l025, leso_L_l030, leso_L_l035, leso_L_l040};

float LQR_PositionError(float error, float deadband)
{
    return fabsf(error) <= deadband ? 0.0f : error - copysignf(deadband, error);
}

void LQR_calc(const ten_balance_observation *observe, const ten_balance_target *balance_targets,
              const ten_balance_target *step_targets, uint8_t wheel_block_mask,
              uint8_t step_leg_mask, const LQR_FeedbackOptions_s *options,
              four_control_data *control_datas)
{
    /* x[10] = 10 维状态误差向量, 顺序必须与 K 表列序严格一致:
     *   x[0]=s     位移误差 m         x[1]=ds    速度误差 m/s
     *   x[2]=yaw   航向误差 rad       x[3]=dyaw  航向角速度误差 rad/s
     *   x[4]=lθ    左腿与竖直夹角误差 rad   x[5]=ldθ 左腿角速度误差 rad/s
     *   x[6]=rθ    右腿与竖直夹角误差 rad   x[7]=rdθ 右腿角速度误差 rad/s
     *   x[8]=φ     机身 pitch 误差 rad x[9]=dφ    机身 pitch 角速度误差 rad/s
     * u[4] = 4 维控制量: u[0]=lTw 左轮力矩, u[1]=rTw 右轮力矩,
     *                     u[2]=lTp 左髆摆矩, u[3]=rTp 右髆摆矩。单位 N·m。
     * 注意: u 算出来是"模型正方向"力矩, 写回 control_datas 时要取负号,
     *       因为本车电机安装方向与模型正方向相反(见函数末尾赋值)。 */
    float x[10];
    float u[4] = {0.0f, 0.0f, 0.0f, 0.0f};

    /* L_avg  = 双腿实测腿长平均值 m, 用来选 K 表工作点
     * lqr_k_band = K 表下标 0~5(对应腿长 0.15/0.20/0.25/0.30/0.35/0.40 m)
     *   带间留 ±0.01 m 迟滞, 防止腿长在带上界抖动时 K 表来回切。
     * K = 当前工作点的增益矩阵指针, 形状 [4][10]: 4 路输出 × 10 维状态。 */
    /* 双腿实测平均腿长选带(双腿由恢复/平衡保持一致, 单腿卡住时取平均仍是合理工作点) */
    float L_avg = 0.5f * (observe->l_leg_length + observe->r_leg_length);
    while (lqr_k_band < 5 &&
           L_avg > (0.175f + 0.05f * lqr_k_band) + 0.01f)
        lqr_k_band++;
    while (lqr_k_band > 0 &&
           L_avg < (0.175f + 0.05f * (lqr_k_band - 1)) - 0.01f)
        lqr_k_band--;
    float (*K)[10] = K_sets[lqr_k_band];

    /* ===== 拼状态误差向量 x = 实测 − 目标 =====
     * balance_targets 是平衡/行驶目标; observe 是观测值。
     * x[0] 先过一个带状死区(deadband): 位置环对几毫米的静差不过度反应,
     *      免得轮子为了抹平零漂一直磨地。 */

    x[0] = LQR_PositionError(observe->s - balance_targets->s_target,
                             options->position_deadband);
    x[1] = observe->ds - balance_targets->ds_target;
    x[2] = observe->yaw - balance_targets->yaw_target;
    x[3] = observe->dyaw - balance_targets->dyaw_target;
    x[4] = observe->l_theta - balance_targets->l_theta_target;
    x[5] = observe->l_dtheta - balance_targets->l_dtheta_target;
    x[6] = observe->r_theta - balance_targets->r_theta_target;
    x[7] = observe->r_dtheta - balance_targets->r_dtheta_target;
    x[8] = observe->phi - balance_targets->phi_target;
    x[9] = observe->dphi - balance_targets->dphi_target;

    /* 单侧空转也会污染平均里程和差动航向，支撑侧暂只用腿与机身姿态反馈。 */
    const int first_col = wheel_block_mask ? 4 : 0;
    for (int i = 0; i < 4; i++)
    {
        const uint8_t side = (i % 2 == 0) ? GRF_AIR_LEFT : GRF_AIR_RIGHT;
        if (wheel_block_mask & side)
        {
            if (i >= 2)
            {
                /* 摆动侧走专用参考，普通空侧仍以世界系竖直为目标。 */
                float theta = (i == 2) ? observe->l_theta : observe->r_theta;
                float dtheta = (i == 2) ? observe->l_dtheta : observe->r_dtheta;
                if (step_leg_mask & side)
                {
                    theta -= (i == 2) ? step_targets->l_theta_target : step_targets->r_theta_target;
                    dtheta -= (i == 2) ? step_targets->l_dtheta_target : step_targets->r_dtheta_target;
                }
                /* 此处沿用 LQR 的实测减目标，最终输出统一取负。 */
                static PIDInstance air_pid[2];
                PIDInstance *pid = &air_pid[i - 2];
                pid->Kp = air_kp_theta;
                pid->Kd = air_kd_theta;
                pid->MaxOut = air_tp_max;
                u[i] = PIDCalculateWithRate(pid, 0, WrapPi(theta), 0, dtheta);
            }
            continue; /* 空侧 Tw 保持零，Tp 走悬空增益行 */
        }

        for (int j = first_col; j < 10; j++)
        {
            float scale = 1.0f;
            if (i < 2 && j >= 4 && j < 8)
                scale = options->wheel_theta_scale;
            else if (i >= 2 && j >= 8)
                scale = options->hip_pitch_scale;
            u[i] += rate * K[i][j] * x[j] * scale;
        }
    }

    /* ===== LESO 14 维: 仅"LQR 完整接管"时更新+补偿 =====
     * 基准 = prone_rec_state==PRS_DONE(常规控制): 起立 S0~S5/QUICK/FLIP 期间
     * 输出被状态机覆盖/钳位/斜坡, u_real 与实际作用不符, 账作废;
     * park 收腿只改腿长目标(LQR 仍完整接管)、jump 离地由 GRF mask 切 air
     * 作废账目+落地重置, 两者均不需 gate。 */
    if (wheel_block_mask == 0 && prone_rec_state == PRS_DONE)
    {
        /* y[LESO_N=10] = 观测向量, 喂给观测器的【实测状态】。
         * 顺序必须与 Ae/Be/L 表的列序一致(s|ds|yaw|dyaw|lθ|ldθ|rθ|rdθ|φ|dφ)。
         * 注意: y[0] 和 y[1] 取的是 observe->s / observe->ds,
         *       而这两个值在 balance.c 里可能已被 state_comp 腿摆补偿改写过, */
        const float y[LESO_N] = {
            observe->s, observe->ds, observe->yaw, observe->dyaw,
            observe->l_theta, observe->l_dtheta,
            observe->r_theta, observe->r_dtheta,
            observe->phi, observe->dphi};

        /* u_real[LESO_M=4] = 上一拍【实际真正作用到机器人上】的 4 路力矩。
         * 必须是实际值而不是本拍算出来的指令值 —— 观测器靠"模型预测 vs 实测"的
         * 差额来反推扰动, u 给错就等于往账本里记错账。
         * 顺序与 Be 表列序一致: lTw | rTw | lTp | rTp。 */
        const float u_real[LESO_M] = {
            chassis_dbg.Tw_cmd[0], chassis_dbg.Tw_cmd[1],       /* 轮实际指令(含摩擦前馈) */
            -(chassis_dbg.joint_T_cmd[2] + chassis_dbg.joint_T_cmd[3]), /* 左侧 VMC 输出镜像取负，取反还原模型摆矩 */
            chassis_dbg.joint_T_cmd[0] + chassis_dbg.joint_T_cmd[1]};  /* 右髋等效 Tp */

        /* leso_update = 跑一拍观测器: x̂⁺ = Ae·x̂ + Be·u + L·(y − x̂[0:10])
         * 传的是当前腿长对应的那张表(与 lqr_k_band 同带同切)。 */
        leso_update(&leso_state, y, u_real, leso_ae_sets[lqr_k_band],
                    leso_be_sets[lqr_k_band], leso_l_sets[lqr_k_band], leso_d_max);

        /* xe[10..13] = d̂ 四路扰动估计(单位 N·m), 就是 LESO 唯一的产出:
         *   xe[10] = d̂_lTw  左轮摩擦/死区等未建模阻力
         *   xe[11] = d̂_rTw  右轮
         *   xe[12] = d̂_lTp  左髋
         *   xe[13] = d̂_rTp  右髋
         * 下面 4 行只是把它们搬出来给 EP 面板看。 */
        leso_dhat_l_tw = leso_state.xe[10];
        leso_dhat_r_tw = leso_state.xe[11];
        leso_dhat_l_tp = leso_state.xe[12];
        leso_dhat_r_tp = leso_state.xe[13];

        /* leso_e_s / _lth / _rth / _phi = 一步预测残差 y − x̂(实测 − 估计)。
         * 因为 10 个状态全部实测(Ce=[I 0]), 这些残差会被 L 快速拉回 0,
         * 所以它们只能看【瞬态】, 不能用它们判断"坐标对不对"。 */
        leso_e_s   = y[0] - leso_state.xe[0];
        leso_e_lth = y[4] - leso_state.xe[4];
        leso_e_rth = y[6] - leso_state.xe[6];
        leso_e_phi = y[8] - leso_state.xe[8];
    }
    else
    {
        leso_state.inited = 0u;   /* 非完整接管期: 账目作废, 下次重新对齐 */
    }

    /* les_gain = 补偿开关系数: 1×leso_enable 生效, 0 = 只观测不补偿。
     * 三个条件同时成立才给 1: 无轮子空转 / 常规控制 / 观测器已初始化。 */
    const float les_gain = (wheel_block_mask == 0 && prone_rec_state == PRS_DONE &&
                            leso_state.inited) ? leso_enable : 0.0f;
    leso_les_gain = les_gain;   /* ep 镜像: 本拍补偿是否生效(0 = 只观测不补偿) */

    /* les_d[4] = 取扰动估计的局部副本, 顺序同上 lTw|rTw|lTp|rTp */
    const float les_d[4] = {leso_state.xe[10], leso_state.xe[11],
                            leso_state.xe[12], leso_state.xe[13]};

    /* 最终输出 = LQR 反馈(−u) 再减去扰动补偿。
     * 减号理由: d̂ 记的是"额外阻力", 要抵消它就得反向补同样大小。
     * leso_comp_gain(默认 0.6) = 只补 60%, 留 40% 余量防观测器自己震荡。
     * control_datas->*_Tw / *_Tp 是真正下发给电机的力矩。 */
    control_datas->l_Tw = -u[0] - les_d[0] * les_gain * leso_comp_gain;
    control_datas->r_Tw = -u[1] - les_d[1] * les_gain * leso_comp_gain;
    control_datas->l_Tp = -u[2] - les_d[2] * les_gain * leso_comp_gain;
    control_datas->r_Tp = -u[3] - les_d[3] * les_gain * leso_comp_gain;

}
