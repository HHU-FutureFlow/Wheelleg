#ifndef CHASSIS_STATE_H
#define CHASSIS_STATE_H

#include <stdint.h>

/* ============================================================================
 * 车体状态估计（腿水平分量补偿）
 * ----------------------------------------------------------------------------
 * 【为什么需要】
 *   轮编码器滚出来的是"轮心"的轨迹，而 LQR 要控的是"机身"。两者差一段腿的
 *   水平伸出量 Ext = l·sinθ。腿一蹲一起、一前一后，这段就变，s 就跟着脏。
 *
 * 【几何依据】同济开源工程 4.1 / 6.1
 *       轮心位置 = 机身位置 + Ext
 *       纯滚动下  轮心位置 = 轮缘里程
 *   =>  机身位移 = 轮缘里程 − ΔExt
 *       机身速度 = 轮缘平均速度 − d(Ext)/dt
 *                 d(Ext)/dt = l·θ̇·cosθ  （摆动项）
 *                           + l̇·sinθ    （伸缩项，同济公式里漏掉的那一项）
 *
 * 【符号约定（本工程）】
 *   θ 前倾为正（balance.c 用 atan2(x, −z)，腿竖直时 z < 0）  → 减号
 *   腿长速度 l̇ 伸长为正                                        → 减号
 *   若实测发现方向相反，把 state_comp 写成 −1 即可，不必改代码。
 *
 * 【为什么用增量累加，不需要"锚点"】
 *   s 逐拍累加：  s += Δs_wheel − comp·ΔExt
 *   展开即 s = (s_wheel − s_wheel_0) − comp·(Ext − Ext_0)，望远镜求和，两个常数
 *   自动抵消 => 上电时腿摆成什么角度、左右腿静态不对称，都不影响结果，不需要
 *   标定任何"站姿锚点"。旧版 s = wheel_s − comp·(Ext − anchor) 里的 anchor 只是
 *   常数 Ext_0 的替身，且会被 s_target = s 吸收，写多少控制效果都一样。
 *   ⚠ ΔExt 单独减是不成立的：s_wheel 是累计量，里面含的是 ΣΔExt 全部历史，
 *   只减最后一项会欠着前面所有拍的和，s 会跟着腿摆发散。必须成对出现
 *   Δs_wheel 与 ΔExt —— 轮缘增量是唯一能感知真实位移的来源。
 *
 * 【接入状态：已接入控制（2026-11-30）】
 *   balance.c 在每次 BalanceObserve() 末尾用本模块的 s_est / v_est 覆盖
 *   ten_balance_observe.s / ds —— LQR 吃到的位移就是"轮缘里程 − 腿水平分量"。
 *   state_comp = +1（默认）按上面推导的方向补偿；实测方向相反时改 −1；
 *   写 0 可临时退回纯轮缘里程，仅用于 A/B 对比。
 *   公式必须保持"活"的原因见 chassis_state.c 里的说明（-flto + gc-sections）。
 *
 * 【验证状态】
 *   2026-11-30：几何公式与观测量已实车录数；Ext 稳态均值 −17 mm
 *   （静稳窗口 1006 样本，std 2.3 mm，左右差 7.2 mm）。
 *   2026-12-03：架空台架实验否证了“编码器幻影 R·θ”。车轮架空、手扶轮子不动、
 *   手掰腿 28° 峰峰（6246 样本，data/emberprobe-live-20261203-224251.csv）：
 *   编码器累加里程 ΣΔs_wheel 峰峰仅 0.042 mm，若幻影存在应按 R·Δθ ≈ 29 mm 变化。
 *   => R·θ 与 R·f(L) 两项修正已删除，公式回到 s = 轮缘里程 − Ext。
 *      12-02 的误判源于把“Δs 与 Δθ 相关”当成测量伪影：自起立时腿摆与机身翻转
 *      是同一个动作，相关性不是因果。11-30 用本公式实测残差 0.3%，本来就是对的。
 * ========================================================================== */

/* ---- EP 在线可调整定面（volatile，跨文件不改名，见 AGENTS.md 代码组织第 5 条）---- */

/* 补偿系数：+1 = 按上面推导的方向（默认，已接入控制），−1 = 反向，0 = 关闭 */
extern volatile float state_comp;

/* 【2026-12-09】接入控制的通道选择（A/B 定位抖动来源用）：
 * state_comp 仍是总开关/方向系数，下面两个单独决定 s / ds 是否被 s_est / v_est 覆盖。
 * 前提 state_comp != 0：补偿关掉时 s_est/v_est 退化为纯轮速量，接入与否无差别。
 * 用法：只开 s → 录一次 jit_*；只开 ds → 再录一次，对比哪个把抖动撑起来。 */
extern volatile float state_ctrl_s;   /* 非0: 用 s_est 覆盖 LQR 的 s（水平位移） */
extern volatile float state_ctrl_ds;  /* 非0: 用 v_est 覆盖 LQR 的 ds（水平速度） */

/* ===== 速度卡尔曼融合（2026-12-04，依据同济开源 6.1 / 6.2）=====
 * 状态 x = [v, a]（车身前向速度、前向加速度），常加速度模型。
 * 观测①轮速：z1 = wheel_ds − d(Ext)/dt，短期有噪声/滞后但长期不漂；
 * 观测②加速度计：z2 = Accel[1] − 9.81·sin(Pitch)，短期平滑但零偏会积成漂移。
 * 两者互补，用协方差自动定权重；打滑时把 R_v 乘大即自动退回信预测，
 * 取代原来"打滑就把 ds 归零"的一刀切。 */
extern volatile float kal_enable;      /* 0 = 关闭（v_est 走原硬相减），1 = 启用 */
extern volatile float kal_q;           /* 过程噪声 PSD，单位 (m/s^3)^2；决定信预测的程度 */
extern volatile float kal_r_v;         /* 轮速观测方差，单位 (m/s)^2 */
extern volatile float kal_r_a;         /* 加速度观测方差，单位 (m/s^2)^2 */
extern volatile float kal_r_v_slip;    /* 打滑时轮速方差放大倍数 */
extern volatile float kal_acc_sign;    /* 加速度观测符号 ±1（安装方向未知，实测确定） */
extern volatile float kal_acc_bias;    /* 加速度零偏 m/s^2，静置实测后填入，消除积分漂移 */

typedef struct {
    float v;          /* m/s    融合后的车身前向速度 */
    float a;          /* m/s^2  估计的车身前向加速度 */
    float P00;        /*        v 的方差 */
    float P01;        /*        v-a 协方差 */
    float P11;        /*        a 的方差 */
    float v_meas;     /* m/s    观测输入：轮速 − 腿水平速度（= 旧 v_est） */
    float a_meas;     /* m/s^2  观测输入：去重力前向加速度 */
    float K_v;        /*        轮速观测增益（EP 观察：0.02~0.1 合适） */
    float K_a;        /*        加速度观测增益（应显著小于 K_v） */
    float v_err;      /* m/s    融合速度 − 轮速观测，后验残差：
                       *        长期单向非 0 → 加速度零偏未补；
                       *        抖动大 → Q 偏大或 R_v 偏小（太信测量） */
    uint8_t inited;   /* 1 = 已用首个观测初始化 */
} Kal_Dbg_s;

extern volatile Kal_Dbg_s kal_dbg;

/* ---- 观测输出（EP 只读；全部为写入量，保证符号不会被链接器回收）---- */
typedef struct {
    float ext_l;         /* m     左腿水平伸出量 l·sinθ */
    float ext_r;         /* m     右腿水平伸出量 */
    float ext_avg;       /* m     左右平均（诊断用，已不再作为锚点） */
    float extdot_l;      /* m/s   左腿伸出量变化率 */
    float extdot_r;      /* m/s   右腿伸出量变化率 */
    float extdot_avg;    /* m/s   左右平均 */
    float wheel_s;       /* m     输入：轮缘平均里程（未补偿） */
    float wheel_ds;      /* m/s   输入：轮缘平均速度（未补偿） */
    float s_est;         /* m     补偿后机身位移（减 Ext，控制用，逐拍累加） */
    float s_raw;         /* m     【观测】纯原始里程累加 ΣΔs_wheel，与 s_est 同基准 */
    float v_est;         /* m/s   补偿后机身速度（打滑时为 0） */
    float comp_applied;  /*       本拍实际使用的 state_comp */
    float dlen_filt_l;   /* m/s   左腿长速度（低通后），诊断用 */
    float dlen_filt_r;   /* m/s   右腿长速度（低通后） */
    uint8_t inited;      /* 1 = 累加基准已建立，s_est 可信（首拍前为 0） */
    uint8_t slip;        /* 1 = 本拍打滑，s/v 已冻结 */
} State_Dbg_s;

extern volatile State_Dbg_s state_dbg;

/* 腿长速度一阶低通系数（1 kHz 下约 25 Hz 截止）。
 * 原始差分是 (编码器 1 LSB) / 1 ms，噪声可达上百 mm/s，不进滤波直接进 v_est 会把
 * LQR 的 ds 项（系数约 −2.29）喂成抖振。 */
#define STATE_DLEN_LPF 0.15f

/* 单拍腿长跳变限幅，m/s。编码器跳圈/解算越界时防止假速度打进状态量。 */
#define STATE_DLEN_MAX 50.0f

/* ---- 输入 ---- */
typedef struct {
    float leg_len[2];     /* m      腿长，索引 0 = 左，1 = 右 */
    float leg_theta[2];   /* rad    腿相对竖直倾角，前倾为正 */
    float leg_dtheta[2];  /* rad/s  腿摆角速度 */
    float wheel_s;        /* m      轮缘平均里程（未补偿） */
    float wheel_ds;       /* m/s    轮缘平均速度（未补偿） */
    float acc_fwd;        /* m/s^2  车身前向加速度（已去重力，未加符号） */
    float dt;             /* s      本拍周期，1 kHz 任务传 0.001f */
    uint8_t slip;         /* 1 = 打滑（轮缘不再代表车体运动，打滑期不累加） */
    uint8_t hold;         /* 1 = 冻结（零力/停放）：作废基准、本拍不累加，s 保持原值 */
} State_Input_s;

/* ---- API ---- */
void State_Init(void);
void State_Update(const State_Input_s *in);

#endif /* CHASSIS_STATE_H */
