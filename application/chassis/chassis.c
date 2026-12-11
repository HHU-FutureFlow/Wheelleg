#include "chassis.h"
#include "chassis_actuators.h"
#include "chassis_jump.h"
#include "robot_def.h"
#include "power_control.h"
#include "n630.h"
#include "super_cap.h"
#include "message_center.h"
#include "referee_task.h"
# include "dmmotor.h"
#include "general_def.h"
#include "bsp_dwt.h"
#include "referee_UI.h"
#include "arm_math.h"
#include "LQR.h"
#include "controller.h"
#include "VMC.h"
#include "grf_observer.h"
#include "step_collision.h"
#include "chassis_friction.h"
#include "chassis_utils.h"
#include "chassis_step_leg.h"
#include "chassis_recovery.h"
#include "chassis_park.h"
#include "chassis_slip.h"
#include "chassis_state.h"
#include "daemon.h"
#include "stm32f4xx_hal.h"
#include <math.h>


static DMMotorInstance *r_front_8009_motor,*r_behind_8009_motor;
static DMMotorInstance *l_front_8009_motor, *l_behind_8009_motor;
static DJIMotorInstance *l_wheel_motor, *r_wheel_motor;

/* 控制管线拍内计划(腿长增量/摆角参考速度): 恢复状态机(chassis_recovery.c)与主流程共享写入 */
volatile LegFrictionPlan_s plan_l = {0}, plan_r = {0};

/* cmd层指令订阅: chassis_cmd 话题,robot_cmd 200Hz发布 */
static Subscriber_t *chassis_cmd_sub;
static Chassis_Ctrl_Cmd_s chassis_cmd_recv;
#define RC_DRIVE_ACTIVE_VX 0.02f /* m/s, |vx|低于此视为松杆→定点 */
#define RC_STOP_ANCHOR_SPEED 0.02f /* m/s，2026-11-26 日志中首个位移峰 |ds| <= 0.017；新行为待实车 */
#define STEP_COLLISION_WINDOW_MS 15000u /* SW1 单次检测窗口，修改源码后重新编译 */

/* ===== 偏航观测来源（2026-11-23 回换 IMU 世界航向 + 陀螺Z零偏标定）=====
 * 历史脉络: 早期喂 IMU 世界航向,与"修剪刀腿"语义冲突——差动 Tp 扭髋回正 yaw,
 * 轮胎搓地摩擦使回正收敛不了,钉死目标=持续掰剪刀(无限剪刀循环)。
 * 2026-10-31 改里程计模型 yaw 并退役零偏补丁(2a44475 弃 27ea99e)。
 * 剪刀腿真根因=承重髋静摩擦死区+K θ 增益不足,已由 sigma_th 0.12 定版消除
 * (e9f0732) —— 语义冲突不再成立,换回 IMU。
 * 漂移对策: QEKF 强制 GyroBias[2]=0(Z 轴不可观测),静止实测 -2.5°/min 匀速漂,
 * 靠零力态两段式零偏标定扣除(见 ChassisZeroForceEdge 与本文件观测段),
 * yaw 用增量积分在增量域逐拍扣漂移,跨 ±180° wrap 不丢。
 * 慢跟随(YAW_FOLLOW_TAU)不恢复: 漂移已直接扣除,yaw_target 保持冻结/锚定
 * 语义,比赛锁世界航向直接可用;需要时另加外环。 */
#define TRACK_HALF_WIDTH  (0.24f)                 /* 半轮距 m,= params.py R_L(轮速合成用) */
#define WHEEL_RADIUS      (0.06f)                 /* 驱动轮半径 m,= params.py R_W */

/* ===== 腿长刚度 + Roll 补偿（2026-11-01 加强,原为宏 800/100/100/10）=====
 * 加强依据: 右倾1.3°的静态偏移 = 腿长下垂差(6.5N/800≈8mm→1.0°) + roll补偿过弱
 * (KP=100 时 1.3° 仅出力 2.3N)。KP 翻倍 + roll KP 4 倍后残余预计 0.2~0.3°。
 * volatile 支持 ep 在线整定; 腿抖→Kp 减回 1200 或 Kv 单独加到 250;
 * 低频晃动→roll_kp 降到 250。 */
volatile float leg_kp_pos = 1600.0f;    /* N/m, 腿长位置刚度 */
volatile float leg_kv_vel = 200.0f;     /* N/(m/s), 腿长轴向阻尼 */
volatile float leg_theta_offset_rad = -0.07f; /* rad，25 cm 基准，负值使两轮目标后摆 */
volatile float leg_theta_offset_short_delta_rad = -0.03f; /* rad，15 cm 相对基准，初值待实车 */
volatile float leg_theta_offset_long_delta_rad = +0.01f;  /* rad，35 cm 相对基准，初值待实车 */
volatile float roll_kp    = 400.0f;     /* N/rad, roll 补偿刚度 */
volatile float roll_kd    = 20.0f;      /* N/(rad/s), roll 补偿阻尼 */

/* ===== 纵向过速保护（2026-12-10）=====
 * 【问题】轮地打滑 20~40% 时轮速虚高 -> ds 虚高 -> LQR 判"跑太快"多给反向力矩
 * -> 减速加深前倾 -> 轮子更轻、打滑更多，正反馈。
 * 实测 emberprobe-live-20261210-212652.csv: ds 冲到 0.81, phi -0.02->-0.45 rad,
 * 左右腿长差 3.9 cm, yaw 转 175 度后侧翻。
 * 【为何不做打滑识别】转向残差 e_w 在直线打滑时恒约 0; 加速度残差静置底噪
 * 0.23、打滑段 0.26 m/s^2 无法区分; IMU 积分速度 sigma=0.16 m/s 与打滑量同量级。
 * 现有传感器无法可靠区分"打滑"与"真的跑这么快"。
 * 【对策】只做过速保护: 超限持续 os_ticks 就把轮力矩缩到 os_scale, 让车靠自身
 * 阻力退出打滑区, 而不是加大反向力矩与虚高速度对抗(那正是正反馈来源)。
 * 判据双路: 绝对上限 os_vmax, 或超指令 os_ratio 倍加绝对余量 os_margin
 * (余量同时防停车时 0*1.5=0 恒真导致的误触发)。相对判据还要求指令不低于
 * os_vmin —— 无指令时"超出指令 50%"没有物理意义, 见下方 os_vmin 说明。
 * 仅作用 PRS_DONE 平衡行驶, 起立各段与跳跃不参与; 削的是轮力矩不是腿
 * (腿撑车高, 削腿直接塌)。 */
volatile float    os_vmax   = 0.60f;    /* m/s, 绝对速度上限 */
volatile float    os_ratio  = 1.5f;     /* 超指令倍率 */
volatile float    os_margin = 0.10f;    /* m/s, 相对判据绝对余量兼停车防误触发 */
volatile float    os_vmin   = 0.15f;    /* m/s, 相对判据的指令下限: 指令低于此值只认
                                         * os_vmax 绝对上限。
                                         * 2026-12-10 台架实测(223402.csv): 364 个
                                         * os_active 样本中 326 个靠相对判据擦线触发,
                                         * 最小触发 v_now 仅 0.103 —— 因为 vx=0 时阈值
                                         * 退化成 os_margin=0.10。而站立平衡时轮子来回
                                         * 转 0.1~0.3 m/s 是常态, 会被自己砍到 0.40 系数
                                         * 搞失稳。加指令下限后无指令只认 0.60。 */
volatile uint16_t os_ticks  = 100u;     /* 连续超限拍数 = 0.1 s @1kHz */
volatile float    os_scale  = 0.40f;    /* 过速时轮力矩缩放系数 */
volatile uint8_t  os_active = 0;        /* ep 观测: 1=正在削力 */
volatile float    os_scale_now = 1.0f;  /* 本拍过速缩放系数(1=不削)，由 ChassisMotorOutput 与
                                         * 打滑削减取 min，两处不相乘(相乘会叠到 0.12 失去驱动力) */

/* ===== 陀螺Z零偏（2026-11-23 恢复 27ea99e 方案,IMU yaw 回归主源）=====
 * 零力态两段式自动标定(见 ChassisZeroForceEdge): 前 2s 固定窗口均值快速收敛,
 * 之后慢 EMA(τ≈10s) 跟踪温度漂移; |Gyro[2]|<0.05 rad/s 门限拒绝搬车污染。
 * 从控制用的 yaw/dyaw 中扣除(见 ChassisTask 观测段),ep 可读写。 */
volatile float gyro_z_bias = 0.0f;       /* rad/s,陀螺Z零偏,静止漂移实测 -2.5°/min≈-0.0007 */
volatile uint8_t gyro_z_calib_stage = 0; /* 0=未开始 1=快采中 2=EMA跟踪,ep 可观测 */

/* ===== 小陀螺（2026-12-01, UNTESTED）=====
 * 无云台整车恒速自旋: cmd 层右杆水平推满两端下发 ±1(左+右-), 行驶分支把
 * turn_speed 与 dyaw_target 切为 spin_wz*方向 —— LQR dyaw 通道从阻尼切成
 * 旋转速度环(x[3]=dyaw-目标, K 不变), 结构与 vx 控速同构(速度目标定转速+
 * 位置目标跟随)。转速幅值只在此处, 方向由 cmd 的 spin_command 符号乘出。
 * 轮速余量: 3rad/s→差动±0.72m/s 轮缘≈115rpm, 3508 输出轴额定~469rpm,
 * 结构上限~7rad/s; 再高瓶颈为轮胎侧滑与 φ 通道耦合。 */
volatile float spin_wz = 6.0f; /* rad/s, 陀螺转速幅值(左转正); 低值起步, 稳定后 ep 上调 */

/* ===== 恢复状态机/翻倒保护参数与实现见 chassis_recovery.c/h =====
 * 主流程引用其共享量: prone_rec_state / rec2_ramp / cur_l,r / rec_tht_l,r /
 * lift_anchor, lift_top / rec6_anchor / prot_armed / prot_enable 及 rec 前缀参数。 */

/* ===== 遥控三挡腿长(2026-11-15) =====
 * SW2 三挡由 cmd 层解析下发(leg_length_target: 0.15/0.25/0.35, 0=不使用→恒 rec_l_rise),
 * 此处斜坡跟踪(leg_switch_rate); 态5 起立斜坡顶点仍固定 rec_l_rise(起立位形只用
 * 验证过的 0.25), 双腿到顶沿重锚 ramp 防阶跃, 之后平衡/行驶/锁定的维持目标由挡位
 * 接管。态1~4/6/7 恢复流程不接。LQR K 带按实测腿长自动切换(0.15~0.40 全覆盖)。 */
volatile float leg_len_cmd_ramp = 0.25f;   /* m, 挡位腿长斜坡当前值(ep 可读) */
volatile float leg_switch_rate  = 0.0005f; /* m/tick = 5cm/s @1kHz, 挡位切换斜率 */
/* 挡位斜坡本拍增量: 挡位块每拍置 0 后按斜坡计算, 态5 到顶沿接管时读(recovery extern) */
float switch_length_step = 0.0f;
volatile float dbg_len_l = 0.25f, dbg_len_r = 0.25f; /* ep 读: 状态机当前腿长目标 */

/* 腿长速度估计状态实例（类型与估计器见 chassis_utils.h） */
static LegVelState_s l_legvel, r_legvel;
#if WHEELLEG_JUMP_ENABLE || WHEELLEG_BALANCE_LEG_VEL_HOLD
static LegVelState_s l_held_legvel, r_held_legvel;
#endif

attitude_t *chassis_IMU_data;
r_leg_Resolve r_leg;
r_Wheel_data r_wheel;
ten_balance_observation ten_balance_observe;


four_control_data four_control_datas;
r_leg_motor_torque r_leg_motor_torques;


l_leg_Resolve l_leg;
l_Wheel_data l_wheel;



l_leg_motor_torque l_leg_motor_torques;


ten_balance_target ten_targets ;



/* Set raw joint angles measured at the mirrored right calibration pose.
 * Raw reference on right: front = rear = 0.357252 rad.
 * RAM only; fill both offsets in the debugger.
 */
volatile float l_front_zero = 0.0f, l_behind_zero = 0.0f;

volatile float l_wheel_direction = -1.0f;

/* ===== 打滑力矩削减参数（阶段B 2026-11-25, ep 在线可调）=====
 * rho = 打滑程度 0~1, 只削"轮子转得比车体转向快"的那一侧, 另一侧保持原样。
 * rho_max 不取 1.0: 完全归零会让该侧彻底失去平衡能力(轮端是该侧唯一的 s/ds 执行器),
 *   保留一部分力矩让打滑缓解但平衡还在。
 * w_sat 是 e_w 的饱和点: 残差达到该值即削到 rho_max, 之后不再加深。 */
volatile float wheel_slip_rho_max = 0.70f;
volatile float wheel_slip_w_sat   = 0.85f;

/* 打滑检测总开关（ep 可调）。1 = 正常检测；0 = 不调用 Slip_Update，
 * slip 恒 0，不冻结 s/ds（架空观察最原始轮速/EKF 输出时置 0）。
 * 起立段另有门控: 只有 PRS_DONE 且 lift_top 才检测。
 * 【2026-12-10】重新打开：与新增的纵向过速保护配套使用。
 * 两者判据不重叠(本模块看左右轮差速 vs 陀螺Z，过速保护看速度绝对值)，
 * 但动作都是削轮力矩，因此在 ChassisMotorOutput 里取 min 而不相乘。
 * 注：ds 已由 state_ctrl_ds 接管为 EKF 输出，slip 冻结对其无效，不会锁死。 */
volatile float slip_enable = 1.0f;

/* 打滑/过速判据的门控旁路开关（ep 可改）。
 * 1 = 跳过 PRS_DONE / lift_top 门控，架空台架专用: 架空时状态机到不了站立态，
 *     两个判据跑不到，手拨轮子就观测不到入口。放开后起立各段也会削力。
 * 0 = 正常门控，仅完全站起来(PRS_DONE 且 lift_top)才检测 —— 生产默认值。
 * 【2026-12-10 收尾】架空验证已完成(见 data/emberprobe-live-20261210-223930.csv:
 *   过速只在 v_now>0.60 且持续>100ms 时触发, 94ms 不触发/122ms 触发;
 *   打滑 383 样本与 os_active 零重叠)，已恢复为 0。 */
volatile uint8_t slip_gate_bypass = 0u;

volatile Chassis_Dbg_s chassis_dbg; // 仅占RAM,供调试器观测

/* ===== 车体姿态抖动统计（2026-12-09）=====
 * 为什么必须在片上算: EP 实时曲线实测采样间隔 77~141 ms（约 10 Hz），
 * 1 kHz 控制环里 5 Hz 以上的抖动会被欠采样混叠成假低频，根本读不出来。
 * 这里在 1 kHz 的 ChassisDbgUpdate 里滑窗统计，EP 用 10 Hz 读结果就够了。
 * 窗口 0.5 s: 幅值=峰峰值(度)，强度=去均值 RMS(度)，
 *            频率=相对慢均值的过零次数/(2T)。
 * 放 ChassisDbgUpdate 而不是 LQR 段，是为了零力态也能统计。
 * 局限: 窗口 0.5 s 时最低可测频率约 1/T = 2 Hz，更慢的晃动要加长窗口。 */
#define JITTER_WINDOW_TICKS 500u    /* 0.5 s @ 1 kHz */

typedef struct
{
    float    vmin, vmax;
    float    sum, sum_sq;
    float    center;       /* 慢 EMA(τ≈0.5 s)，只当过零判据的基准 */
    uint16_t cnt, cross;
    uint8_t  last_sign, inited;
} JitterWin_s;

/* EP 直读结果，每 0.5 s 刷新一次 */
volatile float jit_roll_p2p,  jit_roll_rms,  jit_roll_hz;   /* 侧倾: 度 / 度 / Hz */
volatile float jit_pitch_p2p, jit_pitch_rms, jit_pitch_hz;  /* 俯仰: 度 / 度 / Hz */

static JitterWin_s jit_roll_win, jit_pitch_win;

/* 【2026-12-09 加】速度链抖动：验证 ds 通道高频噪声到底从哪来。
 * 单位换 mm / mm/s（×1000）—— m 量级太小，EP 读数不好看；hz 不受缩放影响。
 *   s_est : 补偿后位移（state_ctrl_s 接管时进 LQR 的 s）
 *   v_est : 补偿后速度（state_ctrl_ds 接管时进 LQR 的 ds）← 本次怀疑对象
 *   ds    : LQR 实际消费的 ds（关掉接管时就是纯轮速平均） */
volatile float jit_s_est_p2p, jit_s_est_rms, jit_s_est_hz;  /* mm / mm / Hz */
volatile float jit_v_est_p2p, jit_v_est_rms, jit_v_est_hz;  /* mm/s / mm/s / Hz */
volatile float jit_ds_p2p,    jit_ds_rms,    jit_ds_hz;     /* mm/s / mm/s / Hz */

/* 【2026-12-10 加】腿角速度抖动：测 DM 电机内部测速脏不脏。
 * l_dtheta / r_dtheta = 0.5*(前髋转速 + 后髋转速)，来自电机 measure.velocity，
 * 不经过差分、也没有任何滤波，直接作为 LQR 的 x[5] / x[7] 进力矩。
 * 单位 °/s（×57.29578）：rad/s 数值太小，EP 曲线上看不出量级。 */
volatile float jit_ldth_p2p, jit_ldth_rms, jit_ldth_hz;     /* °/s / °/s / Hz */
volatile float jit_rdth_p2p, jit_rdth_rms, jit_rdth_hz;     /* °/s / °/s / Hz */

static JitterWin_s jit_s_est_win, jit_v_est_win, jit_ds_win;
static JitterWin_s jit_ldth_win, jit_rdth_win;

static void JitterUpdate(JitterWin_s *w, float x,
                         volatile float *p2p, volatile float *rms, volatile float *hz)
{
    if (!w->inited)
    {
        w->inited = 1u;
        w->center = x;
        w->vmin = w->vmax = x;
        w->last_sign = (x >= w->center);
    }
    else
    {
        w->center += 0.002f * (x - w->center);      /* τ≈0.5 s */
        const uint8_t sign = (x >= w->center);
        if (sign != w->last_sign)
            w->cross++;
        w->last_sign = sign;
        if (x < w->vmin) w->vmin = x;
        if (x > w->vmax) w->vmax = x;
    }
    w->sum    += x;
    w->sum_sq += x * x;

    if (++w->cnt >= JITTER_WINDOW_TICKS)
    {
        const float inv  = 1.0f / (float)w->cnt;
        const float mean = w->sum * inv;
        const float var  = w->sum_sq * inv - mean * mean;
        *p2p = w->vmax - w->vmin;
        *rms = (var > 0.0f) ? sqrtf(var) : 0.0f;
        *hz  = 0.5f * (float)w->cross * (1000.0f * inv);
        w->cnt   = 0u;
        w->cross = 0u;
        w->sum = w->sum_sq = 0.0f;
        w->vmin = w->vmax = x;
    }
}

/* 刷新电机反馈调试量,符号与ChassisTask中的控制量保持一致 */
static void ChassisDbgUpdate()
{
    const float d2r = 0.01745329252f;

    chassis_dbg.leg_pos[0] = r_front_8009_motor->measure.total_position;
    chassis_dbg.leg_pos[1] = r_behind_8009_motor->measure.total_position;
    chassis_dbg.leg_pos[2] = -l_front_8009_motor->measure.total_position;
    chassis_dbg.leg_pos[3] = -l_behind_8009_motor->measure.total_position;

    chassis_dbg.leg_vel[0] = r_front_8009_motor->measure.velocity;
    chassis_dbg.leg_vel[1] = r_behind_8009_motor->measure.velocity;
    chassis_dbg.leg_vel[2] = -l_front_8009_motor->measure.velocity;
    chassis_dbg.leg_vel[3] = -l_behind_8009_motor->measure.velocity;

    chassis_dbg.wheel_pos[0] = -l_wheel_motor->measure.total_angle * d2r;
    chassis_dbg.wheel_pos[1] = r_wheel_motor->measure.total_angle * d2r;
    chassis_dbg.wheel_vel[0] = -l_wheel_motor->measure.speed_aps * d2r;
    chassis_dbg.wheel_vel[1] = r_wheel_motor->measure.speed_aps * d2r;
    /* 侧倾角直通：起立转向排查发现左右轮抓地可能不等，roll 是唯一未观测的
     * 姿态量（该字段曾存在，调试量瘦身时删除，2026-12-09 恢复）。仅观测。 */
    chassis_dbg.Roll = chassis_IMU_data->Roll;
    /* 姿态抖动统计：EP 曲线约 10 Hz 读不到高频抖动，改在 1 kHz 域内算好再读。
     * 放在这里(零力态提前 return 之前)是为了任何状态下都能统计。 */
    JitterUpdate(&jit_roll_win,  chassis_IMU_data->Roll,
                 &jit_roll_p2p,  &jit_roll_rms,  &jit_roll_hz);
    JitterUpdate(&jit_pitch_win, chassis_IMU_data->Pitch,
                 &jit_pitch_p2p, &jit_pitch_rms, &jit_pitch_hz);
}

void ChassisActuatorsInit(ChassisActuators_s *motors)
{
    Motor_Init_Config_s r_config = {
        .can_init_config = {
            .can_handle = &hcan1,
        },
        .controller_setting_init_config = {
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
        },
    };

    r_config.can_init_config.tx_id = 2;
    r_config.can_init_config.rx_id = 2;
    motors->r_front_8009_motor = DMMotorInit(&r_config);

    r_config.can_init_config.tx_id = 3;
    r_config.can_init_config.rx_id = 3;
    motors->r_behind_8009_motor = DMMotorInit(&r_config);

    Motor_Init_Config_s l_config =
    {
        .can_init_config = {
            .can_handle = &hcan1
        },
        .controller_setting_init_config = {
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL
        },
    };

    l_config.can_init_config.tx_id = 5;
    l_config.can_init_config.rx_id = 5;
    motors->l_front_8009_motor = DMMotorInit(&l_config);

    l_config.can_init_config.tx_id = 4;
    l_config.can_init_config.rx_id = 4;
    motors->l_behind_8009_motor = DMMotorInit(&l_config);

    Motor_Init_Config_s chassis_motor_config = {
        .can_init_config.can_handle = &hcan2,
        .controller_param_init_config = {
            .current_PID = {
                .Kp = 5.0f,
                .Ki = 1.5f,
                .Kd = 0.0f,
                .IntegralLimit = 3000,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .MaxOut = 15000,
                .Output_LPF_RC = 0.3f,
            },
        },
        .controller_setting_init_config = {

            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,

        },

        .motor_type = M3508,

    };

    chassis_motor_config.can_init_config.tx_id = 1;
    chassis_motor_config.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_NORMAL;

    motors->l_wheel_motor = PowerControlInit(&chassis_motor_config);


    chassis_motor_config.can_init_config.tx_id = 2;
    chassis_motor_config.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_NORMAL;

    motors->r_wheel_motor = PowerControlInit(&chassis_motor_config);
}

void ChassisInit()
{
    chassis_IMU_data = INS_Init();
    GRF_Init(); /* GRF 地面反作用力观测器（手册第九章 T1） */
    Slip_Init();  /* 打滑检测（阶段A: 只观测, 不修改任何控制量） */
    State_Init(); /* 车体状态估计（state_comp = 0 时不接入控制） */

    chassis_cmd_sub = SubRegister("chassis_cmd", sizeof(Chassis_Ctrl_Cmd_s));

    ChassisActuators_s motors;
    ChassisActuatorsInit(&motors);
    r_front_8009_motor = motors.r_front_8009_motor;
    r_behind_8009_motor = motors.r_behind_8009_motor;
    l_front_8009_motor = motors.l_front_8009_motor;
    l_behind_8009_motor = motors.l_behind_8009_motor;
    l_wheel_motor = motors.l_wheel_motor;
    r_wheel_motor = motors.r_wheel_motor;
}

static uint8_t ChassisProtectedAirMask(uint8_t step_leg_mask)
{
    /* 动作侧已有自己的轮控门和腿长参考，GRF 只管理仍由正常 LQR 控制的侧。 */
    const uint8_t normal_lqr_wheels = (prone_rec_state == PRS_DONE)
        ? (GRF_AIR_BOTH & ~step_leg_mask)
        : 0;
    return GRF_GetAirMask() & normal_lqr_wheels;
}

#if WHEELLEG_JUMP_ENABLE
/* 双腿受力拉开摆角差时，按支撑力和腿长增加差模纠偏刚度。
 * 常态差模入口已删(2026-11-23): 剪刀腿根因=承重髋静摩擦死区,已由
 * sigma_th 0.12 定版根治(e9f0732),旧 WHEELLEG_BALANCE_THETA_LEVEL 常态
 * 试验选项一并移除;本函数现仅由跳跃相位经 jump_ref.level_legs 启用
 * (蹲伏/蹬伸/落地)。 */
volatile float theta_lvl_k = 15.0f;  /* N·m/rad */
volatile float theta_lvl_db = 0.01f; /* rad */
volatile float theta_lvl_max = 15.0f; /* N·m */
volatile float theta_lvl_scl;
volatile float theta_lvl_dth;
volatile float theta_lvl_dbg;

static void ChassisLevelLegs(uint8_t active, four_control_data *control)
{
    theta_lvl_dbg = 0.0f;
    theta_lvl_dth = ten_balance_observe.l_theta - ten_balance_observe.r_theta;
    const float leg_force = 0.5f * (grf_dbg.F_leg_l + grf_dbg.F_leg_r);
    const float length = 0.5f * (ten_balance_observe.l_leg_length +
                                 ten_balance_observe.r_leg_length);
    /* 估计失效时回到站立增益，避免上一有效腿力放大当前摆矩。 */
    theta_lvl_scl = 1.0f;
    if (grf_dbg.valid_mask == GRF_AIR_BOTH)
        theta_lvl_scl = fminf(8.0f, fmaxf(1.0f, leg_force * length / (50.0f * 0.25f)));
    if (active)
    {
        const float error = LQR_PositionError(theta_lvl_dth, theta_lvl_db);
        const float torque = -theta_lvl_k * theta_lvl_scl * error;
        theta_lvl_dbg = fminf(theta_lvl_max, fmaxf(-theta_lvl_max, torque));
        control->l_Tp += theta_lvl_dbg;
        control->r_Tp -= theta_lvl_dbg;
    }
}
#endif

/* ===== 文件级任务状态（原 ChassisTask 内 static, 提为文件级供分区函数共用; 原名不变）===== */
static uint32_t last_step_request;
static uint32_t step_window_start_ms;
static uint8_t  step_window_active;
static uint8_t  step_arc_selected; /* 首侧命中时锁存，左右腿使用同一动作类型 */
#if WHEELLEG_JUMP_ENABLE || WHEELLEG_BALANCE_POSITION_HOLD
static float position_integral;
#endif
static uint8_t zero_force_last = 0;
static uint8_t zero_confirm_last;
static uint8_t park_flip_confirm;
static uint8_t last_wheel_block_mask = 0; /* 两侧恢复轮控前重锚里程参考 */
static uint8_t drive_last = 0; /* 行驶模式锁存,零力恢复时置0强制重新锚定 */
static uint8_t standing_last = 0; /* 站立测试模式锁存,进入沿锚定 yaw */
static uint8_t lock_last = 0;     /* 锁定模式锁存,进入沿冻结 s/yaw 目标 */
static uint8_t spin_last = 0;     /* 小陀螺锁存: 开/关沿重锚 yaw_target(防旧目标残差/回转) */
static uint8_t rc_forward_last;
static uint8_t stop_anchor_pending;
/* 陀螺Z零偏标定状态 + 去零偏 yaw 积分状态(2026-11-23 恢复 27ea99e) */
static float bias_ema = 0.0f;      /* 标定内部 EMA 值(ep 读 gyro_z_bias 即可) */
static uint16_t calib_cnt = 0;     /* 快采窗口已采拍数 */
static float calib_acc = 0.0f;     /* 快采窗口累加值 */
static float yaw_ctrl = 0.0f;      /* 去零偏后的 yaw(rad),喂给 LQR */
static float yaw_raw_prev = 0.0f;  /* 上一拍 raw yaw(rad),做增量 */

/* ===== 六电机零力输出门 =====
 * 急停及停放结束共用停机与恢复。翻身确认独立判沿，避免收腿时翻倒自动武装。
 * 返回 1 时调用方在 LQR 之前早退。 */
static uint8_t ChassisZeroForceEdge(uint8_t zero_force, uint8_t confirm_recovery)
{
    if (confirm_recovery && !zero_confirm_last)
        Recovery_NotifyZeroForceEnter();
    zero_confirm_last = confirm_recovery;
    if (zero_force != zero_force_last)
    {
        if (zero_force)
        {
            DMMotorStop(r_front_8009_motor);
            DMMotorStop(r_behind_8009_motor);
            DMMotorStop(l_front_8009_motor);
            DMMotorStop(l_behind_8009_motor);
            DJIMotorStop(l_wheel_motor);
            DJIMotorStop(r_wheel_motor);
            /* 使能前的第一帧也要从零开始，避免电机任务读取撤力前的参考。 */
            DMMotorSetRef(r_front_8009_motor, 0.0f);
            DMMotorSetRef(r_behind_8009_motor, 0.0f);
            DMMotorSetRef(l_front_8009_motor, 0.0f);
            DMMotorSetRef(l_behind_8009_motor, 0.0f);
            DJIMotorSetRef(l_wheel_motor, 0.0f);
            DJIMotorSetRef(r_wheel_motor, 0.0f);
            GRF_ResetAirDwell(); /* 急停早退，前后样本不能拼成一次连续驻留 */
            step_window_active = 0;
            StepCollision_Reset();
            StepLegMotion_Reset();
#if WHEELLEG_JUMP_ENABLE
            ChassisJump_Reset();
#endif
#if WHEELLEG_JUMP_ENABLE || WHEELLEG_BALANCE_POSITION_HOLD
            position_integral = 0.0f;
#endif
            last_wheel_block_mask = 0;
            rc_forward_last = CHASSIS_RC_FORWARD_INACTIVE;
            stop_anchor_pending = 0u;
            gyro_z_calib_stage = 0; /* 零力进入沿:重启快采窗口 */
        }
        else
        {
            DMMotorEnable(r_front_8009_motor);
            DMMotorEnable(r_behind_8009_motor);
            DMMotorEnable(l_front_8009_motor);
            DMMotorEnable(l_behind_8009_motor);
            DJIMotorEnable(l_wheel_motor);
            DJIMotorEnable(r_wheel_motor);
            /* 急停期间车体可能被挪动,强制下一拍重新锚定/冻结目标:
             * 三个模式锁存全清 —— 零力期任务早退, lock/standing 锁存被冻结在
             * 急停前的值, 不清则恢复后进入沿不触发, s/yaw 目标仍是挪车前旧值
             * (drive_last=0 只救得到行驶模式)。 */
            drive_last = 0;
            standing_last = 0;
            lock_last = 0;
            spin_last = 0; /* 与三模式锁存同理: 急停期冻结, 不清则恢复后开关沿不触发 */
            /* 使能沿:去零偏 yaw 积分对齐当前 IMU yaw(此时车刚被摆正) */
            yaw_ctrl = chassis_IMU_data->Yaw * DEGREE_2_RAD;
            yaw_raw_prev = yaw_ctrl;
            Recovery_NotifyZeroForceExit();
        }
        zero_force_last = zero_force;
    }
    if (zero_force)
    {
        /* 零力态 = 标定窗口,两段式(2026-11-23 恢复 27ea99e):
         * stage1: 前 2000 拍(2s) 固定窗口均值,快速收敛(噪声压 ~√2000 倍),
         *         恰好用掉上电后电机未使能的空窗;
         * stage2: 完成后切慢 EMA(τ≈10s) 跟踪温度漂移。
         * |Gyro[2]|<0.05 rad/s 门限拒绝搬车/晃动污染;stage1 未完成期间
         * gyro_z_bias 保持旧值,新均值算完才覆盖。 */
        const float gz = chassis_IMU_data->Gyro[2];
        if (fabsf(gz) < 0.05f)
        {
            if (gyro_z_calib_stage == 0)
            {
                gyro_z_calib_stage = 1;
                calib_cnt = 0;
                calib_acc = 0.0f;
            }
            if (gyro_z_calib_stage == 1)
            {
                calib_acc += gz;
                if (++calib_cnt >= 2000u)
                {
                    bias_ema = calib_acc / 2000.0f;
                    gyro_z_bias = bias_ema;
                    gyro_z_calib_stage = 2;
                }
            }
            else if (gyro_z_calib_stage == 2)
            {
                bias_ema += 0.0001f * (gz - bias_ema); /* τ≈10s */
                gyro_z_bias = bias_ema;
            }
        }
        for (unsigned i = 0; i < 4; ++i)
            chassis_dbg.joint_T_base[i] = chassis_dbg.fric_ff[i] =
                chassis_dbg.joint_T_cmd[i] = chassis_dbg.joint_ref_speed[i] = 0.0f;
        for (unsigned i = 0; i < 2; ++i)
            chassis_dbg.wheel_T_base[i] = chassis_dbg.wheel_ff[i] =
                chassis_dbg.Tw_cmd[i] = chassis_dbg.wheel_ref_speed[i] = 0.0f;
        return 1;
    }
    return 0;
}

static uint8_t ChassisParkFeedbackReady(void)
{
    const DMMotorInstance *const joints[] = {
        r_front_8009_motor, r_behind_8009_motor, l_front_8009_motor, l_behind_8009_motor,
    };
    for (unsigned i = 0; i < sizeof(joints) / sizeof(joints[0]); ++i)
        if (!joints[i]->measure.init_flag || !DaemonIsOnline(joints[i]->motor_daemon))
            return 0;

    return l_wheel_motor->feed_cnt && r_wheel_motor->feed_cnt &&
           DaemonIsOnline(l_wheel_motor->daemon) && DaemonIsOnline(r_wheel_motor->daemon) &&
           isfinite(chassis_IMU_data->Pitch) && isfinite(chassis_IMU_data->Roll) &&
           isfinite(chassis_IMU_data->Yaw) && isfinite(chassis_IMU_data->Gyro[0]) &&
           isfinite(chassis_IMU_data->Gyro[1]) && isfinite(chassis_IMU_data->Gyro[2]);
}

/* 随实际腿长插值，避免换挡或切 K 时共用摆角参考阶跃。 */
static float ChassisLegThetaOffset(float length)
{
    const float base = leg_theta_offset_rad;
    if (!isfinite(length))
        return base;

    LIMIT_MIN_MAX(length, 0.15f, 0.35f);
    if (length < 0.25f)
        return base + leg_theta_offset_short_delta_rad * ((0.25f - length) / (0.25f - 0.15f));

    return base + leg_theta_offset_long_delta_rad * ((length - 0.25f) / (0.35f - 0.25f));
}

/* 现有位置反馈参与减速，首次近零速时改为保持实际停车点。 */
static void ChassisUpdateStopAnchor(uint8_t allowed)
{
    const uint8_t rc_forward = allowed ? chassis_cmd_recv.rc_forward : CHASSIS_RC_FORWARD_INACTIVE;

    if (rc_forward != CHASSIS_RC_FORWARD_CENTERED)
        stop_anchor_pending = 0u;
    else if (rc_forward_last == CHASSIS_RC_FORWARD_DEFLECTED)
        stop_anchor_pending = 1u;
    rc_forward_last = rc_forward;

    /* 等指令低通尾段结束再锚定，避免下一拍行驶分支覆盖目标。 */
    if (stop_anchor_pending && ten_targets.ds_target == 0.0f &&
        fabsf(ten_balance_observe.ds) <= RC_STOP_ANCHOR_SPEED &&
        isfinite(ten_balance_observe.s))
    {
        ten_targets.s_target = ten_balance_observe.s;
        stop_anchor_pending = 0u;
    }
}

/* ===== 挡位斜坡 + 遥控目标生成 =====
 * 挡位: cmd 腿长目标斜坡跟踪(轮离地暂停换挡);
 * yaw: 观测为 IMU 世界航向(零偏已扣,见文件头部说明);
 * 目标: 站立测试全零基线 / 行驶控速+航向积分 / 锁定进入沿冻结位姿;
 * 卷绕保护: yaw_target 与实测 yaw 取同分支防 2π 跳变。 */
static void ChassisCommandTargets(uint8_t protected_air_at_start,
                                  uint8_t *drive_out, float *turn_speed_out)
{
    /* 遥控挡位腿长斜坡跟踪(2026-11-15): 目标<0.1=未配置(保持 rec_l_rise, 兼容
     * NONE 编译/未接遥控), 其余 clamp [0.15,0.40](K 带全覆盖上界, 高于机械底)。
     * 任一轮离地时暂停更换挡位目标，承载恢复后由现有腿长斜坡继续跟挡。 */
    /* 【2026-11-23】跳跃执行中(蹲/蹬/收/落)腿长与目标全归跳跃状态机:
     * 1) SW2 挡位斜坡停止跟踪, leg_len_cmd_ramp 冻结在起跳前挡位
     *    (jump_input.return_length = leg_len_cmd_ramp, 落地自然回原高度);
     * 2) 速度/转向目标清零并冻结 s_target —— 否则斜打左杆会同时产生 wz 和蹬伸。 */
#if WHEELLEG_JUMP_ENABLE
    const uint8_t jump_exec = (jump_ph != 0u);
#else
    const uint8_t jump_exec = 0u;
#endif
    const float previous_switch_length = leg_len_cmd_ramp;
    switch_length_step = 0.0f; /* 文件级(态5 到顶沿读): 每拍置 0 语义同原局部变量 */
    if (!protected_air_at_start && !jump_exec)
    {
        float leg_len_cmd = chassis_cmd_recv.leg_length_target;
        if (leg_len_cmd < 0.1f)
            leg_len_cmd_ramp = rec_l_rise;
        else
        {
            LIMIT_MIN_MAX(leg_len_cmd, 0.15f, 0.40f);
            if (leg_len_cmd_ramp < leg_len_cmd) { leg_len_cmd_ramp += leg_switch_rate; if (leg_len_cmd_ramp > leg_len_cmd) leg_len_cmd_ramp = leg_len_cmd; }
            else if (leg_len_cmd_ramp > leg_len_cmd) { leg_len_cmd_ramp -= leg_switch_rate; if (leg_len_cmd_ramp < leg_len_cmd) leg_len_cmd_ramp = leg_len_cmd; }
            switch_length_step = leg_len_cmd_ramp - previous_switch_length;
        }
    }
    /* 轮使能沿重锚定 s/yaw 已并入态5 进入沿(直接写目标, 不再走请求标志)。 */

    /* ===== 遥控目标生成(cmd层意图 → LQR目标) =====
     * 行驶(CHASSIS_WHEELLEG_DRIVE): vx>阈值→控速(s_target跟随s), 松杆→定点(s_target冻结);
     *                               wz 积分为 yaw_target,松杆冻结→航向锁定。
     * 锁定(CHASSIS_NO_FOLLOW等): 进入瞬间冻结当前 s/yaw 为目标 → 原地定住。
     * 上电首拍锁定即冻结,此时 s≈0,yaw≈0,与站立调试的硬编码基线等价。
     * 恢复流程态1~4/态6: 状态机按阶段设置目标(模式锁存照常更新); 态5 起本块
     * 生成行驶和锁定目标，状态机管理腿长和基础摆角并在起立回正后重锚。 */
    uint8_t drive = (chassis_cmd_recv.chassis_mode == CHASSIS_WHEELLEG_DRIVE);
    float turn_speed = 0.0f;
    if (chassis_cmd_recv.chassis_mode == CHASSIS_STANDING_TEST)
    {
        /* 站立调试基线: 除 yaw 外全零(腿长0.25m=rec_l_rise已在上方设置)。
         * yaw_target 进入沿锚定当前实测后冻结——硬编码 0 会对非零上电朝向
         * 产生常值 yaw 误差 → 常值差动 Tp → 单腿被压死(2026-10-31 实锤)。
         * drive_last 置0,退出本模式后按进入沿重新锚定/冻结。 */
        if (!standing_last)
            ten_targets.yaw_target = ten_balance_observe.yaw;
        ten_targets.s_target        = 0.0f;
        ten_targets.ds_target       = 0.0f;
        ten_targets.dyaw_target     = 0.0f;
        ten_targets.l_theta_target  = 0.0f;
        ten_targets.l_dtheta_target = 0.0f;
        ten_targets.r_theta_target  = 0.0f;
        ten_targets.r_dtheta_target = 0.0f;
        ten_targets.phi_target      = 0.0f;
        ten_targets.dphi_target     = 0.0f;
        drive_last = 0;
    }
    else
    {
    if (drive && !drive_last) /* 行驶进入沿(含急停恢复后): 目标锚定当前位姿 */
    {
        ten_targets.s_target   = ten_balance_observe.s;
        ten_targets.yaw_target = ten_balance_observe.yaw;
    }
    if (drive)
    {
        /* 【2026-11-23】跳跃执行中不收速度/转向: ds_target=0 且不刷新 s_target
         * → 位置环冻结在起跳点, 原地起跳不溜; yaw_target 不积分 → 航向锁在起跳朝向。 */
        if (!jump_exec && !protected_air_at_start &&
            fabsf(chassis_cmd_recv.vx) > RC_DRIVE_ACTIVE_VX)
        {
            ten_targets.ds_target = chassis_cmd_recv.vx;
            ten_targets.s_target  = ten_balance_observe.s;
        }
        else
        {
            ten_targets.ds_target = 0.0f;
        }
        if (!jump_exec && !protected_air_at_start)
        {
            const int8_t spin_cmd = chassis_cmd_recv.spin_command;
            const uint8_t spin_active = spin_cmd != 0;
            /* 小陀螺: dyaw_target 置转速指令, LQR dyaw 通道变旋转速度环;
             * yaw_target 照旧积分跟随(yaw 误差≈0, 与 dyaw 环不打架)。
             * 开沿重锚=清旧目标残差干净起步; 关沿重锚=dyaw_target 回 0 阻尼
             * 刹车后停在当前朝向, 不回转旧航向。 */
            turn_speed = spin_active ? spin_wz * (float)spin_cmd : chassis_cmd_recv.wz;
            if (spin_active != spin_last)
                ten_targets.yaw_target = ten_balance_observe.yaw;
            spin_last = spin_active;
            ten_targets.dyaw_target = spin_active ? spin_wz * (float)spin_cmd : 0.0f;
            ten_targets.yaw_target += turn_speed * CHASSIS_TICK_S;
        }
        else
        {
            ten_targets.dyaw_target = 0.0f; /* 悬空保护期阻尼照旧, 陀螺目标不带入 */
            spin_last = 0;                  /* 期间按关闭计, 恢复后重推杆走开沿 */
        }
    }
        else
        {
            ten_targets.ds_target = 0.0f;
            ten_targets.dyaw_target = 0.0f;
            /* 锁定进入沿: 冻结当前位姿为目标。
             * 注意不能用 !drive_last 判沿——锁定时 drive 恒 0,drive_last 恒 0,
             * 该条件每拍都真,目标会每拍跟随实测(位置环失效→持续后溜/缓转)。
             * 必须用独立的 lock_last 锁存,真·一次性进入沿。 */
            if (!lock_last)
            {
                ten_targets.s_target   = ten_balance_observe.s;
                ten_targets.yaw_target = ten_balance_observe.yaw;
            }
        }
        drive_last = drive;
    } /* end: 非站立测试模式 */
    standing_last = (chassis_cmd_recv.chassis_mode == CHASSIS_STANDING_TEST);
    lock_last = !drive && !standing_last;

    /* yaw_target 卷绕保护：目标始终与实测 yaw 取同一分支，LQR 的 x[2] 限在 ±π 内，
     * 防止 wz 长时间积分与分支卷绕差 2π 时 Tp 猛跳。 */
    float yaw_ref_err = ten_targets.yaw_target - ten_balance_observe.yaw;
    yaw_ref_err -= 2.0f * PI * roundf(yaw_ref_err / (2.0f * PI));
    ten_targets.yaw_target = ten_balance_observe.yaw + yaw_ref_err;

    *drive_out = drive;
    *turn_speed_out = turn_speed;
}

/* ===== 输出覆盖（2026-11-09 重做, 2026-11-14 增态6）=====
 * PD 段不经 LQR（手册第九章: 自救期强制不经 LQR/VMC 平衡通道）:
 * 态1~4/态6: Tp = rec_pd PD(cur-θ_body 连续目标), Tw 硬清零, 腿长力仍走腿长环。
 * 态7  : Tp = prot PD(追赶式目标), Tw 硬清零。
 * 态5  : LQR 正常输出乘 rec2_ramp 0->1 渐入(斜坡补 v2 缺的 Tp 钳位),
 *        腿长环/roll 补偿不乘(腿长目标经斜坡无跳变)。
 * LQR_calc 无内部状态, 覆盖安全。 */
static void ChassisApplyRecoveryOverride(float l_theta_body, float r_theta_body)
{
    if ((prone_rec_state == PRS_FLIP && prot_armed) ||
        (prone_rec_state >= PRS_EXTEND && prone_rec_state <= PRS_PUSH) ||
        prone_rec_state == PRS_QUICK)
    {
        float l_tb, r_tb, kp, kd, tp_max;
        if (prone_rec_state == PRS_FLIP)
        {   /* 翻身: 追赶式目标(态7 内已写 ten_targets), prot 组增益 */
            l_tb = ten_targets.l_theta_target;
            r_tb = ten_targets.r_theta_target;
            kp = prot_kp_theta; kd = prot_kd_theta; tp_max = prot_tp_max;
        }
        else
        {   /* 伸腿保持/对齐/蹬地/折叠快转: 连续目标角, rec 组增益 */
            l_tb = cur_l;
            r_tb = cur_r;
            kp = rec_pd_kp; kd = rec_pd_kd; tp_max = rec_pd_tp_max;
        }
        /* 阻尼项用机体系角速度(l_dtheta+Gyro[0], balance.c 里 l_dtheta 已减 Gyro[0]):
         * 位置项 θ_body 是体系量, 阻尼必须同坐标系 —— 顶升时 pitch 快速变化,
         * 世界系阻尼会引入额外力矩分量(外部审查实锤)。
         * 位置误差必须 wrap: 目标 cur/追赶目标是连续累计角(可超 ±π), θ_body 是
         * atan2 主值(±π 折返) —— 裸相减在动腿过顶(对齐翻越/折叠蹬地必经)后误差
         * 跳 2π: PD 钳位饱和 + 追逐目标在折返空间符号反转 → 腿持续飞转直到段
         * 超时(设计规范本就要求 wrap(目标−实测), 此前实现遗漏)。 */
        float lt4 = kp * rec_wrap_pi(l_tb - l_theta_body)
                    - kd * (ten_balance_observe.l_dtheta + chassis_IMU_data->Gyro[0]);
        float rt4 = kp * rec_wrap_pi(r_tb - r_theta_body)
                    - kd * (ten_balance_observe.r_dtheta + chassis_IMU_data->Gyro[0]);
        LIMIT_MIN_MAX(lt4, -tp_max, tp_max);
        LIMIT_MIN_MAX(rt4, -tp_max, tp_max);
        four_control_datas.l_Tp = lt4;
        four_control_datas.r_Tp = rt4;
        four_control_datas.l_Tw = 0.0f;
        four_control_datas.r_Tw = 0.0f;
    }
    else if (prone_rec_state == PRS_LQR_RAMP)
    {   /* 交接混合: PD 支撑力随 ramp 退出、LQR 输出随 ramp 进入 —— 力连续不塌。
         * 15:3x 实测教训: 纯 ramp(Tp*=乘子)会在交接瞬间撤掉撑住重力矩的 PD 力,
         * LQR 又从 0 起步 → 机体塌。PD 用 cur/end(停在 θ_end) 与态3 同组增益;
         * 误差同样必须 wrap —— 过顶对齐后 cur 带 2π 累计偏移, 裸相减会让
         * "PD 支撑力"变成满钳位飞转力(见上方覆盖块注释)。 */
        float lt4 = rec_pd_kp * rec_wrap_pi(cur_l - l_theta_body)
                    - rec_pd_kd * (ten_balance_observe.l_dtheta + chassis_IMU_data->Gyro[0]);
        float rt4 = rec_pd_kp * rec_wrap_pi(cur_r - r_theta_body)
                    - rec_pd_kd * (ten_balance_observe.r_dtheta + chassis_IMU_data->Gyro[0]);
        LIMIT_MIN_MAX(lt4, -rec_pd_tp_max, rec_pd_tp_max);
        LIMIT_MIN_MAX(rt4, -rec_pd_tp_max, rec_pd_tp_max);
        four_control_datas.l_Tp = lt4 * (1.0f - rec2_ramp)
                                  + four_control_datas.l_Tp * rec2_ramp;
        four_control_datas.r_Tp = rt4 * (1.0f - rec2_ramp)
                                  + four_control_datas.r_Tp * rec2_ramp;
        four_control_datas.l_Tw *= rec2_ramp;
        four_control_datas.r_Tw *= rec2_ramp;
    }
}

/* ===== 电机输出: 关节摩擦前馈叠加 + 轮速合成 ===== */
static void ChassisMotorOutput(uint8_t out_gate, const ten_balance_target *control_targets,
                               uint8_t drive, float turn_speed,
                               uint8_t wheel_block_l, uint8_t wheel_block_r)
{
    /* 基础力矩来自反馈控制，摩擦前馈在电机轴独立叠加。 */
    float joint_speed[4] = {0};
    if (!out_gate)
    {
        JointReferenceSpeed(plan_r, control_targets->r_leg_length_target,
                            R_LEG_A, R_LEG_B, 1.0f, &joint_speed[0]);
        JointReferenceSpeed(plan_l, control_targets->l_leg_length_target,
                            L_LEG_A, L_LEG_B, -1.0f, &joint_speed[2]);
    }

    DMMotorInstance *const joint_motor[4] = {
        r_front_8009_motor, r_behind_8009_motor, l_front_8009_motor, l_behind_8009_motor,
    };
    const float joint_base[4] = {
        r_leg_motor_torques.r_Tf, r_leg_motor_torques.r_Tb,
        l_leg_motor_torques.l_Tf, l_leg_motor_torques.l_Tb,
    };
    for (unsigned i = 0; i < 4; ++i)
    {
        chassis_dbg.joint_ref_speed[i] = joint_speed[i];
        const float command = MotorTorqueWithFriction(joint_base[i], joint_speed[i],
                                                      joint_friction_nm[i], FRICTION_TANH_W0,
                                                      DM_T_MAX, out_gate, &chassis_dbg.joint_T_base[i],
                                                      &chassis_dbg.fric_ff[i]);
        chassis_dbg.joint_T_cmd[i] = command;
        DMMotorSetCtrlMode(joint_motor[i], DM_CTRL_TORQUE);
        DMMotorSetRef(joint_motor[i], command);
    }

    /* 左转为正，右轮参考速度较大。左右轮同用前进为正的坐标合成后限幅。 */
    const uint8_t wheel_gate = (prone_rec_state <= PRS_PUSH ||
                                prone_rec_state == PRS_FLIP ||
                                prone_rec_state == PRS_QUICK);
    const uint8_t wheel_blocked[2] = {wheel_gate || wheel_block_l, wheel_gate || wheel_block_r};
    float wheel_speed[2] = {0};
    if (drive && !wheel_gate)
    {
        const float turn = TRACK_HALF_WIDTH * turn_speed;
        const float scale = prone_rec_state == PRS_LQR_RAMP ? rec2_ramp : 1.0f;
        wheel_speed[0] = scale * (ten_targets.ds_target - turn);
        wheel_speed[1] = scale * (ten_targets.ds_target + turn);
    }

    DJIMotorInstance *const wheel_motor[2] = {l_wheel_motor, r_wheel_motor};
    float wheel_base[2] = {four_control_datas.l_Tw, four_control_datas.r_Tw};
    const float wheel_direction[2] = {l_wheel_direction, 1.0f};

    /* ===== 轮力矩缩放: 打滑检测优先，未触发时才用过速保护 =====
     * 判据A(平均速度过大且持续 0.1s) 对两侧同时生效，只能"整体降速"；
     * 判据B(左右轮差速) 能定位到具体哪一侧在空转，更精确。
     * 一旦 B 触发就【完全信任 B】: 只削空转那一侧、另一侧不削，同时不再叠加 A
     * 的系数(两处叠加会双重削减导致失去驱动力)。B 不触发时才用 A。
     * 两侧同速空转时差速≈0, B 天然看不到, 这时正好由 A 接管。 */
    float wheel_scale[2] = {os_scale_now, os_scale_now};
    if (slip_dbg.slip)
    {
        const float span = wheel_slip_w_sat - slip_w_soft;
        float rho = (span > 0.01f) ? (slip_dbg.e_w - slip_w_soft) / span : 1.0f;
        LIMIT_MIN_MAX(rho, 0.0f, 1.0f);
        rho *= wheel_slip_rho_max;
        wheel_scale[0] = 1.0f;
        wheel_scale[1] = 1.0f;
        /* w_wheel > w_imu = 轮子比车体转得多 = 该侧在空转 → 只削这一侧 */
        wheel_scale[(slip_dbg.w_wheel >= slip_dbg.w_imu) ? 1 : 0] = 1.0f - rho;
    }
    wheel_base[0] *= wheel_scale[0];
    wheel_base[1] *= wheel_scale[1];

    for (unsigned i = 0; i < 2; ++i)
    {
        chassis_dbg.wheel_ref_speed[i] = wheel_blocked[i] || !isfinite(wheel_speed[i]) ? 0.0f : wheel_speed[i];
        const float command = MotorTorqueWithFriction(wheel_base[i], wheel_speed[i],
                                                      wheel_friction_nm[i], WHEEL_FRICTION_TANH_V0,
                                                      WHEEL_T_MAX, wheel_blocked[i], &chassis_dbg.wheel_T_base[i],
                                                      &chassis_dbg.wheel_ff[i]);
        chassis_dbg.Tw_cmd[i] = command;
        DJIMotorSetRef(wheel_motor[i], wheel_direction[i] * WHEEL_T_PER_RAW * command);
    }
}

void ChassisTask()
{
    ChassisDbgUpdate();

    /* ===== 打滑检测（阶段A: 只观测, 不修改输出）=====
     * 输入取本拍刚刷新的电机反馈与 IMU, 与后面控制计算用的是同一份数据。
     * wheel_vel[0] 已在 ChassisDbgUpdate 中按左轮方向取负, 与右轮同为"前进为正"。
     * gyro_z 必须减零力态标定的 gyro_z_bias: 与下方 dyaw 同源, 否则陀螺静态零偏
     * 会变成 e_w 的常值底噪, 吃掉 slip_w_soft 的可用余量(2026-11-25 首轮实测发现)。
     * accel_x 传 0: INS_t 未对外暴露 MotionAccel_n, 且 slip_acc_en=0 时该通道
     * 完全不参与判定（见 chassis_slip.h）。启用加速度判据前必须先补访问接口。 */
    /* 【2026-12-05 起立段禁用】判据是"左右轮差速换算的角速度 vs IMU gyro_z",
     * 只对直行/原地空转成立。起立升腿时腿在伸、车身自然前后移动、左右腿摆角
     * 不对称(实测 0.06→0.17 rad), 两者必然对不上, 会把正常起立误判成打滑。
     * 一旦触发, balance.c 的 slip 分支把 s 和 ds 一起冻结 -> LQR 丢掉唯一的
     * 速度阻尼项(系数约 −2.29) -> 0.4s 内关节力矩从 ±15 涨到 −54 N·m、
     * phi 从 +0.07 崩到 −0.6 rad 后倒地(2026-12-05 19:57 实测 CSV)。
     * 只在"完全站起来"(PRS_DONE 且 lift_top) 才检测; 卡尔曼融合接入后再恢复。
     * slip_enable 为总开关（默认 1）；需要架空观察原始速度时 ep 置 0。 */
    if (slip_enable != 0.0f &&
        (slip_gate_bypass != 0u || (prone_rec_state == PRS_DONE && lift_top)))
        Slip_Update(chassis_dbg.wheel_vel[0], chassis_dbg.wheel_vel[1],
                    chassis_IMU_data->Gyro[2] - gyro_z_bias, 0.0f, 0.001f);
    else
        Slip_Init();   /* slip_enable=0 或起立段: slip 恒 0, 不冻结 s/ds */

    /* 使能帧只在 DMMotorInit/DMMotorEnable 里发一次。原来在这里每 5ms 发两帧
     * DM_CMD_MOTOR_MODE，既占 CAN 带宽又打断 MIT 帧时序，已移除。 */
    SetPowerLimit(1000000.0f);   /* @Todo 接裁判系统后换成真实底盘功率 */

    /* ===== 接收 cmd 层指令 + 零力急停路径 =====
     * 边沿触发: Stop/Enable 只置标志,电机输出任务持续按标志发零/正常帧。 */
    SubGetMessage(chassis_cmd_sub, (void *)&chassis_cmd_recv);
    /* 停放、自起期间的触阶请求也要消费，禁止恢复正常后重放旧下拨。 */
    const uint8_t new_step_request =
        chassis_cmd_recv.step_window_request != last_step_request;
    last_step_request = chassis_cmd_recv.step_window_request;
    const chassis_park_cmd_e park_command = (chassis_park_cmd_e)chassis_cmd_recv.park_command;
    const uint8_t hard_stop = chassis_cmd_recv.chassis_mode == CHASSIS_ZERO_FORCE;
    const uint8_t was_retracting = chassis_park_state == CHASSIS_PARK_RETRACTING;
    if (park_command == CHASSIS_PARK_LINK_LOST)
        ChassisPark_Stop(CHASSIS_PARK_RESULT_LINK_LOST);
    else if (hard_stop && was_retracting)
        ChassisPark_Stop(CHASSIS_PARK_RESULT_INTERRUPTED);
    else if (!hard_stop && park_command == CHASSIS_PARK_REQUEST &&
             chassis_park_state == CHASSIS_PARK_IDLE && prone_rec_state == PRS_FLIP)
    {
        /* 翻倒后重新拨 SW0 仍是翻身确认；收腿中途翻倒需另一次拨档。 */
        park_flip_confirm = 1;
        ChassisPark_Stop(CHASSIS_PARK_RESULT_BYPASS);
    }
    else if (!hard_stop && park_command == CHASSIS_PARK_RUN &&
             chassis_park_state == CHASSIS_PARK_STOPPED && ChassisParkFeedbackReady())
    {
        ChassisPark_Resume();
        if (!park_flip_confirm)
        {
            Recovery_RestartDetect();
            GRF_ClearAirState();
            l_legvel = r_legvel = (LegVelState_s){0};
#if WHEELLEG_JUMP_ENABLE || WHEELLEG_BALANCE_LEG_VEL_HOLD
            l_held_legvel = r_held_legvel = (LegVelState_s){0};
#endif
        }
        park_flip_confirm = 0;
    }

    const uint8_t zero_now = ChassisZeroForceEdge(hard_stop || chassis_park_state == CHASSIS_PARK_STOPPED,
                                                 hard_stop || park_flip_confirm);

    /* 【2026-12-03 台架观测】零力/停放态原先在这里直接 return，BalanceObserve 不跑，
     * state_dbg 整体冻结 —— 架空编码器幻影实验（手掰腿、轮子扶住不转）拿不到数据。
     * 现改为先刷新电机测量与车体观测，再按零力态早退；控制量已在上面的
     * ChassisZeroForceEdge 里清零，零力态不出力。 */
    /* 用多圈展开后的连续位置；β 的整圈歧义在 *_Alpha_beta_calculate 里归一化 */
    float r_theta_f=r_front_8009_motor->measure.total_position;
    float r_theta_b=r_behind_8009_motor->measure.total_position;
    float r_speed_f=r_front_8009_motor->measure.velocity;
    float r_speed_b=r_behind_8009_motor->measure.velocity;
    float r_wheel_angle=r_wheel_motor->measure.total_angle;
    float r_wheel_w=r_wheel_motor->measure.speed_aps;


    float l_theta_f= -l_front_8009_motor->measure.total_position;
    float l_theta_b=-l_behind_8009_motor->measure.total_position;
    float l_speed_f=-l_front_8009_motor->measure.velocity;
    float l_speed_b=-l_behind_8009_motor->measure.velocity;
    float l_wheel_angle= -l_wheel_motor->measure.total_angle;
    float l_wheel_w= -l_wheel_motor->measure.speed_aps;

    r_Alpha_beta_calculate(r_theta_f,r_theta_b,r_speed_f,r_speed_b,&r_leg);
    l_Alpha_beta_calculate(l_theta_f,l_theta_b,l_speed_f,l_speed_b,&l_leg);
    r_wheel_control(r_wheel_angle,r_wheel_w,&r_wheel);
    l_wheel_control(l_wheel_angle,l_wheel_w,&l_wheel);
    /* 零力/停放期：观测照常刷新（state_dbg 可读），但 s/ds 冻结不出新值，
     * 与改动前“零力期 BalanceObserve 不跑”对外表现一致。 */
    balance_observe_freeze = zero_now;
    BalanceObserve(&ten_balance_observe);
    /* 速度链抖动统计：必须放在 BalanceObserve 之后 —— 那时 balance.c 末尾
     * 的接管块已执行完，s_est/v_est 和 LQR 实际消费的 ds 才是本拍最终值。
     * 仍在零力提前 return 之前，所以停放/急停期间也能测到静止噪声底。
     * ×1000 将 m、m/s 换成 mm、mm/s；hz 与缩放无关。 */
    JitterUpdate(&jit_s_est_win, 1000.0f * state_dbg.s_est,
                 &jit_s_est_p2p, &jit_s_est_rms, &jit_s_est_hz);
    JitterUpdate(&jit_v_est_win, 1000.0f * state_dbg.v_est,
                 &jit_v_est_p2p, &jit_v_est_rms, &jit_v_est_hz);
    JitterUpdate(&jit_ds_win,    1000.0f * ten_balance_observe.ds,
                 &jit_ds_p2p,    &jit_ds_rms,    &jit_ds_hz);
    /* 【2026-12-10】腿角速度：与上面三个同窗口统计，方便直接比量级。
     * 判据：若 hz 中位与 ds 同级（几 Hz）→ 干净，不必滤；
     *       若像 v_est 一样 30 Hz 起步 → 说明 extdot 的噪声确实从这里来。 */
    JitterUpdate(&jit_ldth_win, 57.29578f * ten_balance_observe.l_dtheta,
                 &jit_ldth_p2p, &jit_ldth_rms, &jit_ldth_hz);
    JitterUpdate(&jit_rdth_win, 57.29578f * ten_balance_observe.r_dtheta,
                 &jit_rdth_p2p, &jit_rdth_rms, &jit_rdth_hz);

    /* ===== 纵向过速保护（2026-12-10, 参数与依据见文件头 os_* 说明）=====
     * 【必须放在零力早退之前】台架架空时 zero_now=1, 六个电机全停使能,
     * 手拨轮子是唯一的"超速"来源。原位置在 LQR_calc 之后(早退下游),
     * 台架永远测不到判据入口 —— 2026-12-10 22:26 实测 l_dx=0.886/0.920
     * 平均 0.84 > os_vmax 0.60 且持续 200ms, os_active 却恒 0。
     * 真车行驶 zero_now=0, 提前只是让 ChassisMotorOutput 少一拍滞后。
     * 判据用【轮子本身的轮缘速度】而不是 ten_balance_observe.ds:
     *   ds 已被 state_ctrl_ds 接管为 EKF 输出, 融合加速度计且带 0.24s 时间常数,
     *   轮子空转时会被拉低, 测不出"轮子转得多快"。这里要判的是轮子超速。
     * 取左右平均而不是取 max: 单侧空转把平均拖高时, 由打滑判据优先接管只削那一侧;
     * 平均也超限说明两侧都快, 才是真的整体超速。
     * 计数一脱离超限立即清零(退出要快, 避免卡在削力态)。 */
    {
        static uint16_t os_cnt = 0;
        const float vx_cmd = fabsf(chassis_cmd_recv.vx);
        const float v_now  = 0.5f * (fabsf(l_wheel.l_dx) + fabsf(r_wheel.r_dx));
        /* 相对判据只在真有前进指令时才有意义: vx=0 时阈值退化成 os_margin
         * (0.10 m/s), 而站立平衡时轮子来回转 0.1~0.3 m/s 是常态 —— 会把自己
         * 砍到 os_scale 系数搞失稳(见文件头 os_vmin 实测数据)。
         * 无指令时只认绝对上限 os_vmax。 */
        const uint8_t over = (v_now > os_vmax) ||
                             (vx_cmd >= os_vmin &&
                              v_now > vx_cmd * os_ratio + os_margin);

        if ((slip_gate_bypass != 0u || prone_rec_state == PRS_DONE) && over)
        {
            if (os_cnt < 0xFFFFu)
            {
                os_cnt++;
            }
        }
        else
        {
            os_cnt = 0;
        }

        os_active = (os_cnt >= os_ticks) ? 1u : 0u;
        /* 只输出缩放系数：真正削力在 ChassisMotorOutput 里与打滑削减取 min。
         * 不在这里直接改 four_control_datas，否则会和阶段B 的 slip 削减串联相乘。 */
        os_scale_now = os_active ? os_scale : 1.0f;
    }

    if (zero_now)
        return;

    /* 恢复状态机共享计划量(文件级, 见文件头部): 每拍清零后各段写入 */
    plan_l = plan_r = (LegFrictionPlan_s){0};
    const float prev_len_l = ten_targets.l_leg_length_target;
    const float prev_len_r = ten_targets.r_leg_length_target;

    /* 陀螺Z零偏修正(2026-11-23 恢复 27ea99e):零力态标定的 gyro_z_bias 从
     * yaw/dyaw 中扣除。yaw 用增量积分(wrap 处理跨 ±180°),使能沿对齐;
     * dyaw 直接减。放在 BalanceObserve 后,后续所有消费者拿到去偏值。 */
    {
        const float yaw_raw = chassis_IMU_data->Yaw * DEGREE_2_RAD;
        yaw_ctrl += rec_wrap_pi(yaw_raw - yaw_raw_prev) - gyro_z_bias * CHASSIS_TICK_S;
        yaw_raw_prev = yaw_raw;
        ten_balance_observe.yaw = yaw_ctrl;
        ten_balance_observe.dyaw = chassis_IMU_data->Gyro[2] - gyro_z_bias;
    }

    /* GRF 观测器（T1）: 反馈力矩反推腿力 + IMU 竖直加速度,输出 ep 可读 grf_dbg */
    GRF_Update(r_front_8009_motor->measure.torque, r_behind_8009_motor->measure.torque,
               l_front_8009_motor->measure.torque, l_behind_8009_motor->measure.torque,
               0.001f);

    const uint8_t protected_air_at_start = ChassisProtectedAirMask(StepLegMotion_ActiveMask());

    /* ===== T3 机体系摆角 θ_body（2026-11-05, 函数级作用域）=====
     * balance.c:96 里 l_theta = θ_body − Pitch·rad, 加回来即得"腿相对机体竖直"
     * 的角 = 纯编码器运动学量, 与 IMU 姿态无关, 翻倒/欧拉角折返时依然有效
     * （数学恒等抵消, 非近似）。T3 监控、态4/5、输出闸、dbg 填充共用。 */
    float pitch_rad = chassis_IMU_data->Pitch * 0.01745329252f;
    float roll_rad  = chassis_IMU_data->Roll * 0.01745329252f;  /* S0 判定/dF_roll 共用 */
    float l_theta_body = ten_balance_observe.l_theta + pitch_rad;
    float r_theta_body = ten_balance_observe.r_theta + pitch_rad;

    /* v2 FOLD/DONE 状态机已删除(2026-11-09): 低腿长+大φ误差下 DONE 切换 Tp 无钳位猛甩,
     * 由下方 prone_rec_state 统一状态机替代(态5 LQR 斜坡接管补钳位)。
     * 腿长目标改由各态自写: 态1~4 PD 段按段目标, 态5/6 恒 rec_l_rise。 */

    /* ===== 挡位斜坡 + 遥控目标生成 =====
     * 实现(含注释依据)见上方 ChassisCommandTargets; drive/turn_speed 供
     * 台阶开窗判定与轮输出合成共用。 */
    uint8_t drive = 0;
    float turn_speed = 0.0f;
    if (!was_retracting)
        ChassisCommandTargets(protected_air_at_start, &drive, &turn_speed);

    /* ===== 统一恢复状态机（S0 判定/态7 翻身/态1~5 恢复流程/T3 监控, 实现见 chassis_recovery.c）=====
     * 覆盖上面所有目标生成; 返回 1 = 本拍状态段切换(供下方清恢复段遗留前馈)。
     * 快照语义: S0 判定当拍的切换不计入, 态7/T3 触发的切换计入(与原实现一致)。 */
    const uint8_t rec_stage_changed = Recovery_Update(pitch_rad, roll_rad,
                                                      l_theta_body, r_theta_body,
                                                      chassis_cmd_recv.chassis_mode);

    /* ===== 态1~5: 统一恢复流程与 T3 监控均已移入 chassis_recovery.c ===== */

    /* S5 还包含起立收尾，升腿与重锚完成、两侧基础摆角为零后才接收开窗请求。 */
    /* 【2026-11-23】跳跃期间禁用台阶模块。
     * 台阶模块激活时会置 step_leg_mask, 而跳跃的腿力输出在
     *   `if (!(step_leg_mask & GRF_AIR_LEFT)) four_control_datas.l_Tleg = jump_force[0] - dF_roll;`
     * 里被整条跳过 —— 跳一半被台阶模块接管单腿, 直接就是单腿落地。 */
#if WHEELLEG_JUMP_ENABLE
    const uint8_t jump_active = (jump_ph != 0u);
#else
    const uint8_t jump_active = 0u;
#endif
    const uint8_t step_window_allowed =
        !was_retracting && prone_rec_state == PRS_DONE && lift_top && rec6_anchor &&
        fabsf(rec_tht_l) <= 0.01f && fabsf(rec_tht_r) <= 0.01f &&
        chassis_cmd_recv.chassis_mode == CHASSIS_WHEELLEG_DRIVE &&
        !jump_active;
    const uint32_t now_ms = HAL_GetTick();

    if (!step_window_allowed ||
        (step_window_active &&
         now_ms - step_window_start_ms >= STEP_COLLISION_WINDOW_MS))
    {
        step_window_active = 0;
    }

    if (new_step_request && step_window_allowed && !step_window_active)
    {
        StepCollision_Reset();
        step_window_start_ms = now_ms;
        step_window_active = 1;
    }

    const StepCollisionSample_s collision_sample[2] =
    {
        {l_wheel.l_dx, ten_balance_observe.l_theta},
        {r_wheel.r_dx, ten_balance_observe.r_theta},
    };
    const uint8_t forward_drive = chassis_cmd_recv.vx > RC_DRIVE_ACTIVE_VX;
    const uint8_t previous_hits = step_collision_dbg.hit_mask;
    StepCollision_Update(step_window_active, forward_drive, GRF_GetAirMask(), collision_sample);
    const uint8_t new_hits = step_collision_dbg.hit_mask & ~previous_hits;

    /* 恢复阶段切换可能重锚控制目标，移除上一个阶段的前馈。 */
    if (rec_stage_changed)
        plan_l = plan_r = (LegFrictionPlan_s){0};

    LegFrictionPlan_s step_plan_l = {0}, step_plan_r = {0};
    /* 窗口只限制新触发。已开始的动作独立收尾，急停和恢复状态优先。 */
    if (prone_rec_state == PRS_DONE)
    {
        if (new_hits && !StepLegMotion_ActiveMask())
            step_arc_selected = (chassis_cmd_recv.leg_length_target == 0.35f);
        step_plan_l = StepLegMotion_Update(&step_leg_motion[0], new_hits & GRF_AIR_LEFT,
                                          l_theta_body, ten_balance_observe.l_leg_length, step_arc_selected);
        step_plan_r = StepLegMotion_Update(&step_leg_motion[1], new_hits & GRF_AIR_RIGHT,
                                          r_theta_body, ten_balance_observe.r_leg_length, step_arc_selected);
    }
    else
    {
        StepLegMotion_Reset();
    }

    if (Recovery_StepTakeover())
    {
        step_window_active = 0;
        StepLegMotion_Reset();
    }

    /* 按本拍最终的控制归属，避免动作开始或结束当拍沿用旧门控。 */
    const uint8_t step_leg_mask = StepLegMotion_ActiveMask();
    const uint8_t protected_air_mask = ChassisProtectedAirMask(step_leg_mask);
    if (protected_air_mask & GRF_AIR_LEFT)
    {
        ten_targets.l_leg_length_target = prev_len_l;
        plan_l.length_step = 0.0f;
    }
    if (protected_air_mask & GRF_AIR_RIGHT)
    {
        ten_targets.r_leg_length_target = prev_len_r;
        plan_r.length_step = 0.0f;
    }

    const uint8_t wheel_block_mask = step_leg_mask | protected_air_mask;
    const uint8_t optional_balance = (WHEELLEG_BALANCE_POSITION_HOLD ||
                                      WHEELLEG_BALANCE_LEG_VEL_HOLD) &&
                                      prone_rec_state == PRS_DONE && lift_top &&
                                      !wheel_block_mask;
    LQR_FeedbackOptions_s feedback = {
        .position_deadband = WHEELLEG_BALANCE_POSITION_HOLD && optional_balance ? 0.020f : 0.0f,
        .wheel_theta_scale = 1.0f,
        .hip_pitch_scale = 1.0f,
    };
#if WHEELLEG_JUMP_ENABLE
    ChassisJumpInput_s jump_input = {
        .length = {ten_balance_observe.l_leg_length, ten_balance_observe.r_leg_length},
        /* 与原跳跃状态机一致，判相位使用上一拍滤波速度。 */
        .velocity = {l_held_legvel.filt, r_held_legvel.filt},
        .stand_length = rec_l_rise,
        .return_length = lift_top ? leg_len_cmd_ramp : rec_l_rise,
        .airborne = GRF_Airborne(),
        .can_start = lift_top && rec6_anchor &&
                     fabsf(rec_tht_l) <= 0.01f && fabsf(rec_tht_r) <= 0.01f,
        /* 【2026-11-23】SW2 挡位必须在 0.25m 中位才允许起跳。
         * 蹲伏下限 0.15 / 蹬伸上限 0.43 都按 0.25 站高标定(见 chassis_jump.h)。 */
        .start_allowed = fabsf(chassis_cmd_recv.leg_length_target - JUMP_START_LENGTH)
                         < JUMP_START_TOL,
    };
    ChassisJumpReference_s jump_ref = {0};
    if (!was_retracting && prone_rec_state == PRS_DONE)
    {
        ChassisJump_Update((chassis_jump_cmd_e)chassis_cmd_recv.jump_command,
                            &jump_input, &jump_ref);
        if (jump_ref.restart_lift)
            lift_anchor = lift_top = 0;

        if (jump_ref.length_target[0] > 0.0f)
        {
            /* 跳跃的收腿与落地按相位给参考，左右离地位只决定各轮的输出。
             * v16: 收腿段左右目标各自独立，其余相位两值相同。 */
            ten_targets.l_leg_length_target = jump_ref.length_target[0];
            ten_targets.r_leg_length_target = jump_ref.length_target[1];
            plan_l.length_step = plan_r.length_step = jump_ref.length_step;
        }
        feedback.wheel_theta_scale = jump_ref.wheel_theta_scale;
        feedback.hip_pitch_scale = jump_ref.hip_pitch_scale;
        if (jump_ref.active)
            feedback.position_deadband = 0.020f;
    }
    else
    {
        ChassisJump_Reset();
    }
#endif

    const uint8_t wheel_block_l = wheel_block_mask & GRF_AIR_LEFT;
    const uint8_t wheel_block_r = wheel_block_mask & GRF_AIR_RIGHT;
    if (last_wheel_block_mask && !wheel_block_mask && prone_rec_state == PRS_DONE)
    {
        /* 恢复双轮里程反馈前重锚空转产生的位移和航向误差。 */
        ten_targets.s_target = ten_balance_observe.s;
        ten_targets.yaw_target = ten_balance_observe.yaw;
    }
    last_wheel_block_mask = wheel_block_mask;
#if WHEELLEG_JUMP_ENABLE
    ChassisJump_Reanchor(&ten_balance_observe, &ten_targets);
#endif

    /* 先看本拍动作归属，确认可由完整 LQR 托住后才开始收短两条腿。 */
    if (was_retracting || park_command == CHASSIS_PARK_REQUEST)
    {
        const ChassisParkInput_s park_input = {
            .command = park_command,
            .now_ms = now_ms,
            .length = {ten_balance_observe.l_leg_length, ten_balance_observe.r_leg_length},
            .can_balance = prone_rec_state == PRS_DONE && lift_top && rec6_anchor &&
                           !wheel_block_mask &&
                           fabsf(l_theta_body) <= REC_UPRIGHT_THETA_RAD &&
                           fabsf(r_theta_body) <= REC_UPRIGHT_THETA_RAD &&
                           fabsf(pitch_rad) <= REC_UPRIGHT_PITCH_RAD &&
                           fabsf(roll_rad) <= REC_UPRIGHT_ROLL_RAD
#if WHEELLEG_JUMP_ENABLE
                           && !jump_ref.active && jump_ref.length_target[0] <= 0.0f &&
                           jump_ref.length_target[1] <= 0.0f
#endif
                           ,
            .feedback_ready = ChassisParkFeedbackReady(),
        };
        ChassisParkReference_s park_ref;
        ChassisPark_Update(&park_input, &park_ref);
        if (chassis_park_state == CHASSIS_PARK_STOPPED)
        {
            ChassisZeroForceEdge(1, 0);
            return;
        }

        if (chassis_park_state == CHASSIS_PARK_RETRACTING)
        {
            if (!was_retracting)
            {
                ten_targets.s_target = ten_balance_observe.s;
                ten_targets.yaw_target = ten_balance_observe.yaw;
                step_window_active = 0;
                StepCollision_Reset();
            }
            ten_targets.ds_target = ten_targets.dyaw_target = 0.0f;
            ten_targets.yaw_target = ten_balance_observe.yaw +
                rec_wrap_pi(ten_targets.yaw_target - ten_balance_observe.yaw);
            ten_targets.l_leg_length_target = park_ref.length[0];
            ten_targets.r_leg_length_target = park_ref.length[1];
            plan_l.length_step = park_ref.step[0];
            plan_r.length_step = park_ref.step[1];
        }
        else
        {
            /* 上拨取消时保留本拍收腿参考，下一拍由 S5 从实测腿长接回。 */
            lift_anchor = lift_top = rec6_anchor = 0;
            ten_targets.l_leg_length_target = prev_len_l;
            ten_targets.r_leg_length_target = prev_len_r;
            plan_l = plan_r = (LegFrictionPlan_s){0};
        }
    }

    /* 动作目标仅作用于本拍，退出试验后普通平衡不会接到遗留的后摆目标。 */
    ten_balance_target step_targets;
    const ten_balance_target *control_targets = &ten_targets;
    uint8_t step_ref_mask = 0;
    if (step_leg_mask)
    {
        step_targets = ten_targets;
        if ((step_leg_mask & GRF_AIR_LEFT) && step_leg_motion[0].length_target > 0.0f)
        {
            step_ref_mask |= GRF_AIR_LEFT;
            step_targets.l_leg_length_target = step_leg_motion[0].length_target;
            step_targets.l_theta_target = step_leg_motion[0].theta_body_target - pitch_rad;
            step_targets.l_dtheta_target = (step_arc_selected ? step_plan_l.theta_speed : 0.0f)
                                         - chassis_IMU_data->Gyro[0];
            plan_l = step_plan_l;
        }
        if ((step_leg_mask & GRF_AIR_RIGHT) && step_leg_motion[1].length_target > 0.0f)
        {
            step_ref_mask |= GRF_AIR_RIGHT;
            step_targets.r_leg_length_target = step_leg_motion[1].length_target;
            step_targets.r_theta_target = step_leg_motion[1].theta_body_target - pitch_rad;
            step_targets.r_dtheta_target = (step_arc_selected ? step_plan_r.theta_speed : 0.0f)
                                         - chassis_IMU_data->Gyro[0];
            plan_r = step_plan_r;
        }
        control_targets = &step_targets;
    }
    dbg_len_l = control_targets->l_leg_length_target;
    dbg_len_r = control_targets->r_leg_length_target;

    const uint8_t normal_balance =
        prone_rec_state == PRS_DONE && lift_top && rec6_anchor &&
        fabsf(rec_tht_l) <= 0.01f && fabsf(rec_tht_r) <= 0.01f &&
        !wheel_block_mask &&
        (drive || chassis_park_state == CHASSIS_PARK_RETRACTING ||
         chassis_cmd_recv.chassis_mode == CHASSIS_NO_FOLLOW)
#if WHEELLEG_JUMP_ENABLE
        && !jump_ref.active
#endif
        ;

    ChassisUpdateStopAnchor(normal_balance && drive &&
                            chassis_park_state == CHASSIS_PARK_IDLE &&
                            chassis_cmd_recv.spin_command == 0);

    /* 两侧共用一个插值结果，避免调参时引入左右摆角差。 */
    ten_balance_target balance_ref = ten_targets;
    if (normal_balance)
    {
        const float length_avg = 0.5f * (ten_balance_observe.l_leg_length +
                                        ten_balance_observe.r_leg_length);
        const float theta_offset = ChassisLegThetaOffset(length_avg);
        balance_ref.l_theta_target += theta_offset;
        balance_ref.r_theta_target += theta_offset;
    }

    LQR_calc(&ten_balance_observe, &balance_ref, control_targets,
             wheel_block_mask, step_ref_mask, &feedback, &four_control_datas);

    /* 纵向过速保护判据已前移到零力早退之前(见 ChassisTask 上方 JitterUpdate 之后),
     * 原因与台架教训见该处注释。这里的 os_scale_now 由那段每拍算好。 */

#if WHEELLEG_JUMP_ENABLE || WHEELLEG_BALANCE_POSITION_HOLD
    if (feedback.position_deadband > 0.0f && prone_rec_state == PRS_DONE &&
        !step_leg_mask && !wheel_block_mask && !drive)
    {
        /* 和 LQR 共用死区，退出位置保持时清掉旧积分。 */
        const float error = LQR_PositionError(ten_balance_observe.s - ten_targets.s_target,
                                              feedback.position_deadband);
        position_integral += 2.0f * error * 0.001f;
        LIMIT_MIN_MAX(position_integral, -1.0f, 1.0f);
        four_control_datas.l_Tw += position_integral;
        four_control_datas.r_Tw += position_integral;
    }
    else
    {
        position_integral = 0.0f;
    }
#endif

    /* ===== 输出覆盖: PD 段不经 LQR / 态5 斜坡混合（实现见上方 ChassisApplyRecoveryOverride）===== */
    ChassisApplyRecoveryOverride(l_theta_body, r_theta_body);

    /* 虚拟腿长力 = 重力前馈 + 腿长 PID；VMC 内部再按修正后的 J^T 映射。 */
    float l_dot = LegVelEst(ten_balance_observe.l_leg_length, &l_legvel, 0);
    float r_dot = LegVelEst(ten_balance_observe.r_leg_length, &r_legvel, 0);
    const uint8_t use_held_velocity = WHEELLEG_BALANCE_LEG_VEL_HOLD && optional_balance;
#if WHEELLEG_JUMP_ENABLE || WHEELLEG_BALANCE_LEG_VEL_HOLD
    const float l_held_dot = LegVelEst(ten_balance_observe.l_leg_length, &l_held_legvel, 1);
    const float r_held_dot = LegVelEst(ten_balance_observe.r_leg_length, &r_held_legvel, 1);
    if (use_held_velocity)
    {
        l_dot = l_held_dot;
        r_dot = r_held_dot;
    }
#endif
    const float normal_kv = use_held_velocity ? JUMP_LEG_KV_VEL : leg_kv_vel;
    const float l_length_error = control_targets->l_leg_length_target - ten_balance_observe.l_leg_length;
    const float r_length_error = control_targets->r_leg_length_target - ten_balance_observe.r_leg_length;
    const float l_length_speed_ref = step_arc_selected && (step_ref_mask & GRF_AIR_LEFT)
                                   ? step_plan_l.length_step / CHASSIS_TICK_S : 0.0f;
    const float r_length_speed_ref = step_arc_selected && (step_ref_mask & GRF_AIR_RIGHT)
                                   ? step_plan_r.length_step / CHASSIS_TICK_S : 0.0f;
    float l_pid_out = leg_kp_pos * l_length_error + normal_kv * (l_length_speed_ref - l_dot);
    float r_pid_out = leg_kp_pos * r_length_error + normal_kv * (r_length_speed_ref - r_dot);
    /* 腿长误差门限幅(南航金城 stand_PID MaxOut 思路,防恢复段目标跳变弹车):
     * |目标-实测| 超 rec_push_band 期间 PID 分量钳 ±rec_push_max,
     * 误差进带(正常平衡/行驶,误差毫米级)恢复全量 ±LEG_PID_OUT_MAX。 */
    float l_pid_max = (fabsf(l_length_error) > rec_push_band) ? rec_push_max : LEG_PID_OUT_MAX;
    float r_pid_max = (fabsf(r_length_error) > rec_push_band) ? rec_push_max : LEG_PID_OUT_MAX;
    LIMIT_MIN_MAX(l_pid_out, -l_pid_max, l_pid_max);
    LIMIT_MIN_MAX(r_pid_out, -r_pid_max, r_pid_max);
    /* Roll 补偿（手册 §8.2）：右倾(roll<0)时右腿加力、左腿减力。
     * Roll 单位度 -> rad；Gyro[1] 为 roll 角速度(rad/s)。
     * PD 段(态1~4)与态7 倒地阶段 roll 无意义,补偿关闭;态5 起恢复。 */
    uint8_t rec_pd_stage = (prone_rec_state >= PRS_EXTEND && prone_rec_state <= PRS_PUSH)
                           || prone_rec_state == PRS_FLIP
                           || prone_rec_state == PRS_QUICK;
    float dF_roll = rec_pd_stage ? 0.0f
                               : ROLL_COMP_DIR * (roll_kp * (-roll_rad) - roll_kd * chassis_IMU_data->Gyro[1]);
    /* 重力前馈分阶段: S1(腿长整理)置零 —— 前腿承压/左腿摩擦位形要钳位全额出力,
     * +8N 伸腿向前馈会反向抵消收腿力(实测净拉力仅 22N);
     * S2/S3 用小前馈(倒地/顶升期腿不承全重,见 rec_gravity_ff 注释);
     * 态4 斜坡期随 rec2_ramp 从小前馈渐入 50N —— 直接跳变会在 S3->S4 切换当拍
     * 叠加 42N/腿 伸腿阶跃(外部审查抓出的交接跳变), 态5 起全量。 */
    float grav_ff;
    if (prone_rec_state == PRS_EXTEND)
        grav_ff = 0.0f;
    else if (rec_pd_stage)
        grav_ff = rec_gravity_ff;
    else if (prone_rec_state == PRS_LQR_RAMP)
        grav_ff = rec_gravity_ff + (LEG_GRAVITY_FF - rec_gravity_ff) * rec2_ramp;
    else
        grav_ff = LEG_GRAVITY_FF;
    if (prone_rec_state == PRS_LQR_RAMP)
        dF_roll *= rec2_ramp;   /* roll 补偿同随斜坡渐入 */
    /* 【2026-11-23】跳跃三相位(蹲伏/蹬伸/收腿)里 dF_roll 必须关掉:
     *   dF_roll 是【位置级】执行器(改腿长->改姿态), 比轮子的差速力矩慢一个量级。
     *   地面上只要有轮子可用, roll 就该交给轮子; 腿的差模只在自起流程(轮子未接管)
     *   才有意义。跳跃三相位里腿的输出已被主任务占满, 再塞 ±129N 差模必然变成腿长差。
     * 【空中(JP_SHRINK)必须关的硬理由】
     *   离地后没有地面反力, 腿上的差模力是纯内力 -> 对机身姿态贡献【严格为零】,
     *   只会把两条腿撕开(实测"超级剪刀脚")。禁用它损失零控制能力, 只除一个纯扰动源。 */
#if WHEELLEG_JUMP_ENABLE
    if (jump_ref.suppress_roll_comp)
        dF_roll = 0.0f;
#endif
    /* 摆动侧用现有悬空腿长控制，保留另一侧的承重前馈。 */
    if (wheel_block_mask)
        dF_roll = 0.0f;
    /* 【2026-12-08 加限幅】roll_kp=400/roll_kd=20，Roll 3°(0.052rad) 就给 21 N，
     * 再加 Gyro 项轻易到 ±40 N。2026-12-05 起立数据反算实测差模 -19.8~+29.5 N，
     * 而 l_pid_out 只钳 ±60 N，dF_roll 直接顶穿 Tleg 上下限（实测 l_Tleg 峰 76.1、
     * r_Tleg 峰 84.8，超 ±60 的时间分别占 4.0% / 7.7%），也是左右腿长分裂的主因。
     * 11-23 备份(base chassis.c.bak-20261123:2892)本有这句，迁移时丢失。
     * 上限取 rec_push_max(60 N) 与腿长 PD 同量级：超过它就是纯差模扰动，不是纠偏。 */
    LIMIT_MIN_MAX(dF_roll, -rec_push_max, rec_push_max);
    four_control_datas.l_Tleg = (wheel_block_l ? 0.0f : grav_ff) + l_pid_out - dF_roll;
    four_control_datas.r_Tleg = (wheel_block_r ? 0.0f : grav_ff) + r_pid_out + dF_roll;
#if WHEELLEG_JUMP_ENABLE
    jump_input.velocity[0] = l_held_dot;
    jump_input.velocity[1] = r_held_dot;
    if (jump_ref.active)
    {
        const float limits[2] = {l_pid_max, r_pid_max};
        float jump_force[2];
        ChassisJump_LegForce(&jump_input, jump_ref.length_target, limits, jump_force);
        /* 接触登阶摆动侧仍取该侧动作参考与轴向力。 */
        if (!(step_leg_mask & GRF_AIR_LEFT))
            four_control_datas.l_Tleg = jump_force[0] - dF_roll;
        if (!(step_leg_mask & GRF_AIR_RIGHT))
            four_control_datas.r_Tleg = jump_force[1] + dF_roll;
    }
#endif
#if WHEELLEG_JUMP_ENABLE
    chassis_dbg.Ldot[0] = jump_ref.active ? jump_input.velocity[0] : l_dot;
    chassis_dbg.Ldot[1] = jump_ref.active ? jump_input.velocity[1] : r_dot;
#else
    chassis_dbg.Ldot[0] = l_dot;
    chassis_dbg.Ldot[1] = r_dot;
#endif
    chassis_dbg.dFroll = dF_roll;
    chassis_dbg.theta_body[0] = l_theta_body;
    chassis_dbg.theta_body[1] = r_theta_body;

    /* 输出闸: ①观测无效期(上电头几拍读数全 0, 腿长环却会以 30N/腿推腿,
     * 折叠位形下该力把腿/轮推进入瞬态, 恢复锚定就锚到运动半途
     * (2026-11-03 实测教训), 判定完成(prone_rec_state 离开 0)前电机不出力,
     * 腿由机械摩擦保持;
     * ②态7 未武装期(翻倒检测触发后, 等操作手切档确认, 全零脱力无害等待)。
     * 标志供关节摩擦前馈共用 —— 脱力等待期前馈也必须零(否则关节有速度时
     * 仍输出 ~0.9N·m, 外部审查抓出的零力语义泄漏)。 */
    uint8_t out_gate = (prone_rec_state == PRS_DETECT ||
                        (prone_rec_state == PRS_FLIP && !prot_armed));
    if (out_gate)
    {
        four_control_datas.l_Tp = 0.0f;
        four_control_datas.r_Tp = 0.0f;
        four_control_datas.l_Tw = 0.0f;
        four_control_datas.r_Tw = 0.0f;
        four_control_datas.l_Tleg = 0.0f;
        four_control_datas.r_Tleg = 0.0f;
    }

#if WHEELLEG_JUMP_ENABLE
    /* 常态差模入口已删(THETA_LEVEL,2026-11-23): level_legs 常态恒 0,
     * 仅跳跃相位经 jump_ref.level_legs 置 1(蹲伏/蹬伸/落地)。 */
    uint8_t level_legs = 0;
    if (jump_ref.active)
        level_legs = jump_ref.level_legs;
    ChassisLevelLegs(!out_gate && prone_rec_state == PRS_DONE && !step_leg_mask && level_legs,
                     &four_control_datas);
#endif
    VMC_Calc(&four_control_datas, &r_leg_motor_torques, &r_leg);
    l_VMC_Calc(&four_control_datas, &l_leg_motor_torques, &l_leg);

    /* ===== 电机输出: 关节摩擦前馈叠加 + 轮速合成（实现见上方 ChassisMotorOutput）===== */
    ChassisMotorOutput(out_gate, control_targets, drive, turn_speed,
                       wheel_block_l, wheel_block_r);

}
