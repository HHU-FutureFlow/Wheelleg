#include "LQR.h"
#include "grf_observer.h"
#include "leso.h"
#include "leso_tables.h"
#include "chassis_recovery.h"
#include "chassis.h"
#include "general_def.h"
#include "motor_def.h"
#include <math.h>

/* ===== 分腿长 K 矩阵组（2026-11-22 定版：sigma_th 0.12 + 原始 s/ds）=====
 * 由 lqr_v2/run_all.py 在 6 个腿长工作点生成（动力学互证通过），
 * 运行时按实测腿长分带硬切（仿南航金城分模式增益组思路）。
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
    {   -1.770247f,   -2.289659f,   -0.982345f,   -0.432335f,   +6.286473f,   +0.865263f,   +3.057573f,   +0.571487f,   +2.152596f,   +0.373776f },
    {   -1.770247f,   -2.289659f,   +0.982345f,   +0.432335f,   +3.057573f,   +0.571487f,   +6.286473f,   +0.865263f,   +2.152596f,   +0.373776f },
    {   -4.431988f,   -5.176010f,   +2.765977f,   +1.163157f,  +24.032628f,   +2.146900f,   -6.760329f,   +0.127799f,  -20.170419f,   -1.004202f },
    {   -4.431988f,   -5.176010f,   -2.765977f,   -1.163157f,   -6.760329f,   +0.127799f,  +24.032628f,   +2.146900f,  -20.170419f,   -1.004202f },
};

float K_l020[4][10] =
{
    {   -1.807534f,   -2.274538f,   -0.929929f,   -0.415729f,   +6.710076f,   +0.923138f,   +2.978887f,   +0.556586f,   +1.971606f,   +0.336006f },
    {   -1.807534f,   -2.274538f,   +0.929929f,   +0.415729f,   +2.978887f,   +0.556586f,   +6.710076f,   +0.923138f,   +1.971606f,   +0.336006f },
    {   -4.061508f,   -4.627250f,   +3.186889f,   +1.344404f,  +22.915269f,   +2.043637f,   -6.885131f,   +0.086183f,  -20.605545f,   -1.091127f },
    {   -4.061508f,   -4.627250f,   -3.186889f,   -1.344404f,   -6.885131f,   +0.086183f,  +22.915269f,   +2.043637f,  -20.605545f,   -1.091127f },
};

float K_l025[4][10] =
{
    {   -1.840169f,   -2.266951f,   -0.874086f,   -0.397008f,   +7.096275f,   +0.983856f,   +2.916642f,   +0.548612f,   +1.795397f,   +0.302012f },
    {   -1.840169f,   -2.266951f,   +0.874086f,   +0.397008f,   +2.916642f,   +0.548612f,   +7.096275f,   +0.983856f,   +1.795397f,   +0.302012f },
    {   -3.700046f,   -4.135066f,   +3.560076f,   +1.511289f,  +21.772703f,   +1.938653f,   -6.980675f,   +0.060110f,  -20.985109f,   -1.162482f },
    {   -3.700046f,   -4.135066f,   -3.560076f,   -1.511289f,   -6.980675f,   +0.060110f,  +21.772703f,   +1.938653f,  -20.985109f,   -1.162482f },
};

float K_l030[4][10] =
{
    {   -1.867811f,   -2.266134f,   -0.817249f,   -0.377104f,   +7.443020f,   +1.048204f,   +2.871858f,   +0.548288f,   +1.629578f,   +0.272513f },
    {   -1.867811f,   -2.266134f,   +0.817249f,   +0.377104f,   +2.871858f,   +0.548288f,   +7.443020f,   +1.048204f,   +1.629578f,   +0.272513f },
    {   -3.359378f,   -3.701292f,   +3.882798f,   +1.659932f,  +20.649700f,   +1.833112f,   -7.047097f,   +0.050009f,  -21.304674f,   -1.219316f },
    {   -3.359378f,   -3.701292f,   -3.882798f,   -1.659932f,   -7.047097f,   +0.050009f,  +20.649700f,   +1.833112f,  -21.304674f,   -1.219316f },
};

float K_l035[4][10] =
{
    {   -1.890670f,   -2.269704f,   -0.761075f,   -0.356646f,   +7.752989f,   +1.115251f,   +2.843503f,   +0.554704f,   +1.477477f,   +0.247100f },
    {   -1.890670f,   -2.269704f,   +0.761075f,   +0.356646f,   +2.843503f,   +0.554704f,   +7.752989f,   +1.115251f,   +1.477477f,   +0.247100f },
    {   -3.046543f,   -3.321985f,   +4.158206f,   +1.789076f,  +19.580502f,   +1.726348f,   -7.087344f,   +0.054656f,  -21.567089f,   -1.264193f },
    {   -3.046543f,   -3.321985f,   -4.158206f,   -1.789076f,   -7.087344f,   +0.054656f,  +19.580502f,   +1.726348f,  -21.567089f,   -1.264193f },
};

float K_l040[4][10] =
{
    {   -1.909305f,   -2.275952f,   -0.706615f,   -0.336084f,   +8.030625f,   +1.184029f,   +2.829842f,   +0.566852f,   +1.340325f,   +0.225194f },
    {   -1.909305f,   -2.275952f,   +0.706615f,   +0.336084f,   +2.829842f,   +0.566852f,   +8.030625f,   +1.184029f,   +1.340325f,   +0.225194f },
    {   -2.764212f,   -2.991667f,   +4.391573f,   +1.898521f,  +18.585406f,   +1.617569f,   -7.106478f,   +0.072861f,  -21.779387f,   -1.299606f },
    {   -2.764212f,   -2.991667f,   -4.391573f,   -1.898521f,   -7.106478f,   +0.072861f,  +18.585406f,   +1.617569f,  -21.779387f,   -1.299606f },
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
    if (fabsf(error) <= deadband)
        return 0.0f;
    return error - copysignf(deadband, error);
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
                theta -= 2.0f * PI * roundf(theta / (2.0f * PI));
                u[i] = air_kp_theta * theta + air_kd_theta * dtheta;
                const float tp_max = air_tp_max;
                LIMIT_MIN_MAX(u[i], -tp_max, tp_max);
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
