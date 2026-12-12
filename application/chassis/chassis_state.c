#include "chassis_state.h"
#include "user_lib.h"
#include "math.h"

/* ============================================================================
 * 车体状态估计（腿水平分量补偿）—— 实现
 * 公式与符号约定见 chassis_state.h 文件头。
 *
 * 【为什么补偿公式不注释掉】
 *   本工程编译开了 -flto -ffunction-sections -fdata-sections -Wl,--gc-sections。
 *   一个只出现在注释里的全局量会被 LTO 整段丢掉，ELF 符号表里搜不到，EP 就没法
 *   在线写标定值。__attribute__((retain)) 在 -flto 下无效（2026-11-30 实测）。
 *   所以这里的做法是：公式常开，用 state_comp 当系数。state_comp 写 0 时累加的
 *   只有 Δs_wheel，等价于退回纯轮缘里程；默认 +1 直接补偿。系数每拍被真实读取，
 *   符号一定留在固件里。
 * ========================================================================== */

/* ---- EP 在线可调整定面 ---- */
/* 【2026-12-09】A/B 实验第二轮：重新打开。置 +1 时 balance.c 用 s_est/v_est
 * 覆盖 LQR 的 s/ds（轮缘里程 − 腿水平分量）。打滑削力矩已同时关掉。
 * 【2026-12-09 当晚关闭】A/B 第三轮：state_comp 归 0，LQR 的 s/ds 完全回到
 * 打滑/冻结块写出的纯轮速平均，与同事版 Wheelleg-main 一致。
 * 【第 2 步】总开关重新打开，配合 state_ctrl_s=1 单独验证 s 通道。
 * 【第 3 步】切换为只验证 ds 通道（state_ctrl_s=0, state_ctrl_ds=1）。
 * +1 = 按推导方向补偿；−1 = 反向；0 = 关闭 */
volatile float state_comp = 1.0f;

/* 【2026-12-09】s / ds 接管通道独立开关（仅 state_comp != 0 时生效）。
 * 目的：把"十维状态观量让车抖"拆成"s 引起的"和"ds 引起的"两种可能。
 * 【第 2 步】只启动 s：s 接管、ds 不接管。
 * 【第 3 步】切换为只启动 ds：s 不接管、ds 接管（v_est 进 LQR 阻尼项）。
 * 【第 4 步】s、ds 同时接管：两项都换成补偿后的 s_est / v_est。
 * 【2026-12-09 结论】第三轮实测 ds 接管后 p2p 中位 0.080→0.164°、hz 7→11 Hz，
 * 高频占比翻倍；s 单独接管只比噪声底高 0.015°。回退为只开 s。
 * A/B 时剩余通道可在 EP 侧边栏在线改，不必重烧。 */
volatile float state_ctrl_s  = 1.0f;   /* 非0: 用 s_est 覆盖 LQR 的 s */
volatile float state_ctrl_ds = 1.0f;   /* 【2026-12-10 打开】非0: 用 v_est 覆盖 LQR 的 ds。
                                        * 与 12-09 第三轮的区别: 那次 v_est 直接是"轮速-补偿"未滤波,
                                        * 接管后姿态 p2p 0.080->0.164°、hz 7->11 高频占比翻倍, 故回退。
                                        * 本次 v_est 已走卡尔曼(kal_enable=1), 台架实测匀速 0.30 m/s 平台段
                                        * (emberprobe-live-20261210-211416.csv, 343 拍):
                                        *   均值 0.30111(v) vs 0.29995(v_meas) —— 偏差 0.4%
                                        *   σ 0.02474 vs 0.05469 —— 噪声降 55%
                                        * K_v 全程恒定 0.0416。 */

/* ---- 速度卡尔曼参数（初值靠推算，必须上台架现场调，见 chassis_state.h 说明）---- */
volatile float kal_enable   = 1.0f;    /* 【2026-12-10 打开】v_est 改由卡尔曼输出。
                                        * 2026-12-04 曾因关节力矩爆到 -18.8 N·m 关闭，12-05 查明是
                                        * acc_fwd 用错轴(Accel[0]→Accel[1])。轴与符号已重新标定：
                                        * kal_acc_sign=-1、kal_acc_bias=0、kal_r_a=2.0、kal_r_v=0.0005，
                                        * 三次实测确认"前推 a_meas 先负后正"。
                                        * 注意：只改 v_est 来源，state_ctrl_ds 仍为 0，LQR 的 ds 不受影响。 */
volatile float kal_q        = 1000.0f; /* 目标：a 的修正时间常数 ≈ 16 ms */
volatile float kal_r_v      = 0.0005f; /* 轮速残差按 ±22 mm/s 取方差（旧 0.0025 偏软） */
volatile float kal_r_a      = 2.0f;    /* 加速度计噪声按 ±1.4 m/s^2 取方差，留起立振动余量（旧 0.25 过信）。
                                        * 2026-12-09 复核：静置 σ=0.026，但推车过零瞬间 σ=1.65、正峰 0.88。
                                        * R 必须按最恶劣工况（着地/起立振动）取，否则卡尔曼会把振动当真实加速度。
                                        * 所以 2.0 保持不变，不要按静置噪声往下调。 */
volatile float kal_r_v_slip = 100.0f;  /* 打滑时 K_v 掉到 1/100 */
volatile float kal_acc_sign = -1.0f;   /* 【2026-12-09 实测确定】往前推时 a_meas 先负（加速）后正（减速），
                                        * 三次独立复现（12-08 225626 / 12-09 222814 动作1、动作2）。
                                        * 物理：车往前加速→比力向后→Accel[1] 减小→负值；
                                        * 而卡尔曼的 v 是前进速度，dv/dt>0 要求 a_meas>0，故取 −1。 */
volatile float kal_acc_bias = 0.0f;    /* 加速度零偏 m/s^2：台架静置读 a_meas 的稳态值填这里，
                                        * 消除偏置积分成速度漂移（EP 在线可调）。
                                        * 【2026-12-09 三次实测反推原始 Accel[1]】−0.026 / −0.052 / +0.003，
                                        * 摆动 ±0.03 ≈ 0.17° 的 pitch 差。说明这一项主要不是电气零偏，
                                        * 而是“姿态重力分量”：车停的角度一变，值就变，钉固定常数只对那次姿态有效。
                                        * 曾填 −0.03（取自 222814 那次），结果 224143 那次原始值本就 ≈0，
                                        * 减去 −0.03 反而人为引入 0.03 偏差，静置从 −0.037 只变到 −0.033。
                                        * 故归 0：让轮速观测把这点小偏移自己吃掉，比钉一个错姿态的常数干净。 */

/* ---- 观测输出 ---- */
volatile State_Dbg_s state_dbg;
volatile Kal_Dbg_s   kal_dbg;

/* ---- 文件级状态 ---- */
static float   st_prev_len[2];   /* 上拍腿长，差分用；≤ 0 表示本侧还没有有效值 */
static float   st_dlen_filt[2];  /* 低通后的腿长速度 */
static float   st_ext_prev;      /* 上拍水平伸出量 Ext，累加基准 */
static float   st_wheel_prev;    /* 上拍轮缘里程，累加基准 */
static uint8_t st_accum_ready;   /* 1 = 差分基准已建立，可以开始累加 */

/* ===== 2 维常加速度卡尔曼（v, a）=====
 * 预测: v += a·dt，a 保持不变；P⁻ = F·P·Fᵀ + Q，F = [[1,dt],[0,1]]
 * 更新: 依次用加速度观测（H=[0 1]）与轮速观测（H=[1 0]）做标量更新，
 *       两个更新都是线性且 R 对角，先后顺序不影响结果，分开写是为了让
 *       K_a / K_v 能各自上 EP 观察，也方便单独给某一路放大 R。
 * Q 用连续白噪声加速度模型的解析式：Q = q·[[dt⁴/4, dt³/2],[dt³/2, dt²]]。
 * 全程无矩阵、无动态内存，1 kHz 下开销可忽略。 */
static void kal_step(float v_meas, float a_meas, float dt, uint8_t slip)
{
    if (!kal_dbg.inited)
    {
        /* 首拍直接用观测初始化，避免从 0 爬升把假加速度灌进后续积分 */
        kal_dbg.v   = v_meas;
        kal_dbg.a   = a_meas;
        kal_dbg.P00 = 0.04f;   /* (0.2 m/s)^2 */
        kal_dbg.P01 = 0.0f;
        kal_dbg.P11 = 1.0f;    /* (1 m/s^2)^2 */
        kal_dbg.v_err = 0.0f;
        kal_dbg.inited = 1u;
        return;
    }

    /* ---- ① 预测 ---- */
    const float dt2 = dt * dt;
    float v   = kal_dbg.v + kal_dbg.a * dt;
    float a   = kal_dbg.a;
    float P00 = kal_dbg.P00 + dt * (2.0f * kal_dbg.P01 + dt * kal_dbg.P11)
                + 0.25f * kal_q * dt2 * dt2;
    float P01 = kal_dbg.P01 + dt * kal_dbg.P11 + 0.5f * kal_q * dt2 * dt;
    float P11 = kal_dbg.P11 + kal_q * dt2;

    /* ---- ② 加速度观测 H=[0 1] ---- */
    {
        const float S = P11 + kal_r_a;
        if (S > 1e-9f)
        {
            const float K0 = P01 / S;
            const float K1 = P11 / S;
            const float y  = a_meas - a;
            v += K0 * y;
            a += K1 * y;
            const float o01 = P01, o11 = P11;
            P00 = P00 - K0 * o01;
            P01 = o01 - K0 * o11;
            P11 = o11 - K1 * o11;
            kal_dbg.K_a = K1;
        }
    }

    /* ---- ③ 轮速观测 H=[1 0]，打滑时放大 R 自动降权重 ---- */
    {
        const float Rv = kal_r_v * (slip ? kal_r_v_slip : 1.0f);
        const float S  = P00 + Rv;
        if (S > 1e-9f)
        {
            const float K0 = P00 / S;
            const float K1 = P01 / S;
            const float y  = v_meas - v;
            v += K0 * y;
            a += K1 * y;
            const float o00 = P00, o01 = P01;
            P00 = o00 - K0 * o00;
            P01 = o01 - K0 * o01;
            P11 = P11 - K1 * o01;
            kal_dbg.K_v = K0;
        }
    }

    kal_dbg.v   = v;
    kal_dbg.a   = a;
    kal_dbg.P00 = P00;
    kal_dbg.P01 = P01;
    kal_dbg.P11 = P11;
    kal_dbg.v_err = v - v_meas;   /* 后验残差：看 ds 估计与轮速观测差多少 */
}

void State_Init(void)
{
    for (int i = 0; i < 2; i++)
    {
        st_prev_len[i]  = 0.0f;
        st_dlen_filt[i] = 0.0f;
    }
    st_ext_prev    = 0.0f;
    st_wheel_prev  = 0.0f;
    st_accum_ready = 0u;

    state_dbg.ext_l         = 0.0f;
    state_dbg.ext_r         = 0.0f;
    state_dbg.ext_avg       = 0.0f;
    state_dbg.extdot_l      = 0.0f;
    state_dbg.extdot_r      = 0.0f;
    state_dbg.extdot_avg    = 0.0f;
    state_dbg.wheel_s       = 0.0f;
    state_dbg.wheel_ds      = 0.0f;
    state_dbg.s_est         = 0.0f;
    state_dbg.s_raw         = 0.0f;
    state_dbg.v_est         = 0.0f;
    state_dbg.comp_applied  = 0.0f;
    state_dbg.dlen_filt_l   = 0.0f;
    state_dbg.dlen_filt_r   = 0.0f;
    state_dbg.inited        = 0u;
    state_dbg.slip          = 0u;

    kal_dbg.v       = 0.0f;
    kal_dbg.a       = 0.0f;
    kal_dbg.P00     = 0.0f;
    kal_dbg.P01     = 0.0f;
    kal_dbg.P11     = 0.0f;
    kal_dbg.v_meas  = 0.0f;
    kal_dbg.a_meas  = 0.0f;
    kal_dbg.K_v     = 0.0f;
    kal_dbg.K_a     = 0.0f;
    kal_dbg.inited  = 0u;
}

void State_Update(const State_Input_s *in)
{
    if (in == 0 || in->dt <= 0.0f)
        return;

    float ext[2];
    float extdot[2];
    uint8_t ext_ok[2] = {0u, 0u};

    for (int i = 0; i < 2; i++)
    {
        float L   = in->leg_len[i];
        float th  = in->leg_theta[i];
        float dth = in->leg_dtheta[i];

        /* 上电初期 / 零力态下 BalanceObserve 不刷新，腿长可能是 0 或未初始化。
         * 此时直接差分会得到巨大的假速度，必须先判掉。 */
        if (!isfinite(L) || !isfinite(th) || !isfinite(dth) || L <= 0.0f)
        {
            st_prev_len[i]  = 0.0f;
            st_dlen_filt[i] = 0.0f;
            ext[i]          = 0.0f;
            extdot[i]       = 0.0f;
            continue;
        }

        /* 腿长速度：只有上一拍也是有效值时才差分，否则本拍从 0 起算低通 */
        if (st_prev_len[i] > 0.0f)
        {
            float dlen = (L - st_prev_len[i]) / in->dt;
            if (!isfinite(dlen))
                dlen = 0.0f;
            if (dlen > STATE_DLEN_MAX)
                dlen = STATE_DLEN_MAX;
            if (dlen < -STATE_DLEN_MAX)
                dlen = -STATE_DLEN_MAX;
            st_dlen_filt[i] = LowPassStep(st_dlen_filt[i], dlen, STATE_DLEN_LPF);
        }
        else
        {
            st_dlen_filt[i] = 0.0f;
        }
        st_prev_len[i] = L;

        /* 水平伸出量与其变化率（摆动项 + 伸缩项） */
        ext[i]    = L * sinf(th);
        extdot[i] = L * dth * cosf(th) + st_dlen_filt[i] * sinf(th);
        ext_ok[i] = 1u;
    }

    const float ext_avg    = 0.5f * (ext[0] + ext[1]);
    const float extdot_avg = 0.5f * (extdot[0] + extdot[1]);
    const float comp       = state_comp;

    /* 【2026-12-03 台架实验否证】曾以为编码器会把摆腿读成里程（R·θ 伪影），
     * 并因此加过 R·θ 与 R·f(L) 两项修正。架空实验（车轮架空、手扶轮子不动、
     * 手掰腿 28° 峰峰，6246 样本）测得编码器输出峰峰仅 0.04 mm，而按 R·Δθ
     * 应动 29 mm —— 伪影不存在，两项修正已删除。
     * 当时的误判根源：自起立数据里 Δs 与 Δθ 明显相关，但那只是“腿摆与机身翻转
     * 是同一个动作”，相关性不是因果，更不是测量误差。原公式
     * s = 轮缘里程 − Ext 本来是对的（2026-11-30 实测残差 0.3%）。 */

    /* ===== 机身位移：增量累加，不需要锚点 =====
     *   s += Δs_wheel − comp·ΔExt
     * 展开即 s = (s_wheel − s_wheel_0) − comp·(Ext − Ext_0)，望远镜求和，两个常数
     * 自动抵消 —— 所以上电时腿摆成什么角度都不影响结果，不需要标定站姿锚点。
     * 轮缘增量取"累计里程之差"而不是 wheel_ds·dt：前者精确，后者有积分漂移。
     *
     * 【打滑冻结】打滑期不做 += 即等于冻结；基准每拍照常刷新，退出那拍的 Δ 只含
     * 当拍变化，不会把整段滑移一次性灌进来。比旧版"锁存 anchor + 增量续接"少两个
     * 状态量，行为等价。
     * 【速度】打滑时直接给 0 而不是保持旧值：真实车速未知，报旧值会被 LQR 的 ds 项
     * （系数约 −2.29）放大成持续力矩。2026-11-30 实测"保持旧值"会让 ∫ds 比实测
     * Δs 多算 147 mm。
     * 【首拍】st_ext_prev 若从 0 起算，ΔExt 会等于整个 Ext（约 −17 mm），s 当场跳
     * 一下。故首拍只建立基准不累加；腿数据失效时作废基准，等下一次有效值重建。 */
    {
        const float d_ext   = ext_avg - st_ext_prev;
        const float d_wheel = in->wheel_s - st_wheel_prev;

        if (!(ext_ok[0] && ext_ok[1]))
        {
            st_accum_ready = 0u;          /* 腿数据失效：作废基准 */
        }
        else if (!st_accum_ready)
        {
            st_accum_ready = 1u;          /* 首拍 / 刚恢复：只建基准，本拍不累加 */
            st_ext_prev    = ext_avg;
            st_wheel_prev  = in->wheel_s;
        }
        else
        {
            if (!in->slip)
            {
                /* 【2026-12-04】hold 只冻结控制量 s_est，不再冻结累加本身：
                 * 冻结累加会让 s_raw（纯观测）也恒为 0，零力静置时无法核对轮里程。
                 * 基准照常刷新，退出 hold 时 s_est 从当时值续算，不会跳变。 */
                if (!in->hold)
                    state_dbg.s_est += d_wheel - comp * d_ext;  /* 控制用：轮缘里程 − 腿水平分量 */

                /* 【观测】纯原始里程累加，与 s_est 同基准。两者之差就是补偿量，
                 * 录数据时用来核对恒等式，不参与控制。 */
                state_dbg.s_raw += d_wheel;
            }
            st_ext_prev   = ext_avg;    /* 基准每拍刷新，打滑期也不例外 */
            st_wheel_prev = in->wheel_s;
        }
    }

    state_dbg.v_est = in->slip ? 0.0f : (in->wheel_ds - comp * extdot_avg);

    /* ===== 速度卡尔曼融合（2026-12-04）=====
     * 【观测恒算，滤波器才受 kal_enable 控制】——标定必须先看到 a_meas 才能判断
     * kal_acc_sign 对不对，若把观测量也塞进开关里，kal_enable=0 时全是 0，没法标。
     * 观测①：轮速 − 腿水平速度（= 旧 v_est，脏 v）；观测②：去重力前向加速度。 */
    {
        const float v_meas = in->slip ? kal_dbg.v          /* 打滑期轮速不可信，观测取上一拍 */
                                      : (in->wheel_ds - comp * extdot_avg);
        const float a_meas = kal_acc_sign * (in->acc_fwd - kal_acc_bias);

        kal_dbg.v_meas = v_meas;
        kal_dbg.a_meas = a_meas;

        /* 【2026-12-05】滤波器常跑, 只观测不接管。
         * K_v/K_a 是稳态量: 不跑就到不了稳态, EP 读到的永远是 0 或首拍值,
         * 无法判断 q/R 配比合不合适。接管仍受 kal_enable 控制,
         * 所以不开控制也能安全标定。 */
        kal_step(v_meas, a_meas, in->dt, in->slip);
        if (kal_enable != 0.0f)
            state_dbg.v_est = kal_dbg.v;
    }

    /* ---- 刷新观测 ---- */
    state_dbg.ext_l        = ext[0];
    state_dbg.ext_r        = ext[1];
    state_dbg.ext_avg      = ext_avg;
    state_dbg.extdot_l     = extdot[0];
    state_dbg.extdot_r     = extdot[1];
    state_dbg.extdot_avg   = extdot_avg;
    state_dbg.wheel_s      = in->wheel_s;
    state_dbg.wheel_ds     = in->wheel_ds;
    state_dbg.comp_applied = comp;
    state_dbg.dlen_filt_l  = st_dlen_filt[0];
    state_dbg.dlen_filt_r  = st_dlen_filt[1];
    state_dbg.slip         = in->slip;
    state_dbg.inited       = st_accum_ready;   /* 基准建立后 s_est 才可信 */
}
