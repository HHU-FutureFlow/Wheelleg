#include "balance.h"
#include "chassis.h"
#include "chassis_slip.h"
#include "chassis_state.h"
#include "math.h"

/* 把角度归一化到 [lo, lo+2π)。
 * 电机读数可能和标定时差整圈（上电落在不同圈 / 越过 ±12.5），α 只进 sin/cos 不怕，
 * 但 β 会进 VMC 的 sin(β/2)，差 2π 就变号，所以必须归一化。 */
static float wrap_angle(float a, float lo)
{
    return a - 2.0f * PI * floorf((a - lo) / (2.0f * PI));
}
/* β 的物理范围：两根大腿夹角，0(并拢) ~ π(拉直)，窗口取 [-π/2, 3π/2) 两边各留 90° 余量 */
#define BETA_WRAP_LO (-0.5f * PI)
#define BETA_MIN_EXTENSION 1.0e-3f
#define BETA_EXTENSION_WINDOW 0.35f
#define LEG_LENGTH_MAX_OBSERVE 0.455f

/* 【打滑冻结 s/ds 的锚点, 2026-11-25】
 * s_anchor  : 打滑期间保持的 s 值(进入时锁存)
 * raw_anchor: 锁存时刻的轮缘累计里程
 * prev      : 上一拍 slip 状态, 用于识别进入/退出沿 */
static uint8_t slip_obs_prev;
static float slip_obs_s_anchor;
static float slip_obs_raw_anchor;

/* 【2026-12-04】零力/停放冻结：1 = 本拍不刷新 ten_observe->s/ds，且 State_Update 作废基准。
 * 由 chassis.c 在零力早退前写入。2026-12-04 起立事故（使能瞬间关节力矩
 * 单拍跳到 -12.5 N·m）后恢复“零力期间 s/ds 冻结”的旧行为。 */
volatile uint8_t balance_observe_freeze = 0u;

static float protect_full_extension(float beta)
{
    /* 满伸端越过零点会翻转五连杆解，膝间距为零还会导致除零。
     * 窗口约对应 5 mm 满伸余量。保留正常折叠侧的张角供 S6 和登阶。 */
    if (beta >= -BETA_EXTENSION_WINDOW && beta < BETA_MIN_EXTENSION)
        return BETA_MIN_EXTENSION;
    return beta;
}


void  r_Alpha_beta_calculate(float r_motor_big_leg,float r_motor_small_leg,float r_motor_big_speed,float r_motor_small_speed,r_leg_Resolve *r_leg)
{
    /* 2026-10-28 新标定（标定结果.docx 横线下方）：
     * α 零点 = "大腿居中"(=大腿竖直) 读数：左 3.49184 / 右 0.61246（10-29 第三次仅右腿重标）
     * β 偏置 = "腿最长"(轮心位于髋正下方) 姿态：对称位形 β = -2α_firmware，
     *   左 α2=-0.53445 → β2=1.06890, Δ2=5.54055 → 偏置 6.60945
     *   右 α2=-0.50698 → β2=1.01396, Δ2=0.59091 → 偏置 1.60487（10-29 重标）
     * 旧 31.17°x2 装配常数属旧编码器零点，已并入偏置。
     * 自检：左腿新偏置 6.60945 ≈ 旧 0.32781 + 2π(跨圈) = 6.61100，差 0.0016 rad。
     * 右 β 三代对比：1.64771(第2代) / 1.57548(第3代) / 1.60487(本次)，本次居中。 */
    /* 2026-11-22 落地后伸对称姿态，以左腿为基准反推右腿偏置。
     * α 零点 0.61246 → 0.6563325，β 偏置 1.60487 → 1.5423093。 */
    r_leg->r_alpha = r_motor_big_leg - 0.6563325f;
    r_leg->r_beta = -(r_motor_big_leg - r_motor_small_leg) + 1.5423093f;
    r_leg->r_alpha = wrap_angle(r_leg->r_alpha, -PI);
    r_leg->r_beta  = protect_full_extension(wrap_angle(r_leg->r_beta, BETA_WRAP_LO));
    r_leg->r_dalpha = r_motor_big_speed;
    r_leg->r_dbeta =r_motor_big_speed - r_motor_small_speed;

}

float r_leg_theta_calculate(r_leg_Resolve *r_leg,int r_L,int r_theta)
{
    r_Point2D r_c,r_b,r_p,r_d,r_pd,r_bc;
    r_c.r_x=-R_LEG_A*sin(-r_leg->r_alpha);
    r_c.r_z=-R_LEG_A*cos(-r_leg->r_alpha);
    r_b.r_x= R_LEG_A*sin(r_leg->r_beta+r_leg->r_alpha);
    r_b.r_z=-R_LEG_A*cos(r_leg->r_beta+r_leg->r_alpha);
    r_bc.r_x = r_c.r_x-r_b.r_x;
    r_bc.r_z = r_c.r_z-r_b.r_z;
    r_p.r_x=(r_b.r_x+r_c.r_x)/2;
    r_p.r_z=(r_b.r_z+r_c.r_z)/2;
    float r_BC = sqrt(pow(r_b.r_x - r_c.r_x, 2) + pow(r_b.r_z - r_c.r_z, 2));
    float r_PD = sqrt(pow(R_LEG_B, 2) - pow((r_BC/2), 2));
    float r_k = r_PD/r_BC;
    r_pd.r_x = -r_k * r_bc.r_z ;
    r_pd.r_z = r_k * r_bc.r_x;
    r_d.r_x=r_pd.r_x+r_p.r_x;
    r_d.r_z=r_pd.r_z+r_p.r_z;//�ֶ�
    float r_l =  sqrt(pow(r_d.r_x, 2) + pow(r_d.r_z, 2));//�ȳ�
    float  r_Theta = atan2(r_d.r_x,-r_d.r_z);//�ڽ�

    if((r_L==1)  &&  (r_theta==0))
    {
        return r_l;
    }
    else if((r_L==0) && (r_theta==1))
    {
       return r_Theta;
    }

}

float r_leg_theta_rate_calculate(r_leg_Resolve *r_leg)
{
    return r_leg->r_dalpha - 0.5f * r_leg->r_dbeta;
}

void r_wheel_control(float r_wheel_angle_aps,float r_wheel_w_aps,r_Wheel_data *r_wheel)
{
    float r_wheel_angle_rad=r_wheel_angle_aps* PI/ 180.0f;
    float r_wheel_w_rad=r_wheel_w_aps* PI/ 180.0f;
    float r_x=r_wheel_angle_rad/R_REDUCTION_RATIO*R_HALF_WHEEL_BASE;
    float r_dx=r_wheel_w_rad/R_REDUCTION_RATIO*R_HALF_WHEEL_BASE;

    r_wheel->r_x=r_x;
    r_wheel->r_dx=r_dx;

}

void BalanceObserve(ten_balance_observation *ten_observe)
{

    /* 【打滑阶段B 2026-11-25】打滑时轮缘里程不再代表车体位移, s/ds 不可信。
     * 继续积分会让 s 以滑移速度漂移、ds 被高估, 而 LQR 的 ds 项系数约 -2.29,
     * 会把假速度放大成轮力矩 -> 越滑越给力(正反馈)。故打滑期间冻结 s/ds。
     * 退出时用"锁存 s + (raw_s - 锁存 raw_s)"续接, 扣掉打滑期间积累的假位移:
     * 直接把 raw 累计值赋回会让 s 阶跃(LQR 看到巨大位置误差会猛给力矩)。 */
    {
        const float raw_s  = (r_wheel.r_x + l_wheel.l_x) / 2.0f;
        const float raw_ds = (r_wheel.r_dx + l_wheel.l_dx) / 2.0f;
        if (slip_dbg.slip)
        {
            if (!slip_obs_prev)   /* 进入沿: 锁存冻结起点 */
            {
                slip_obs_s_anchor   = ten_observe->s;
                slip_obs_raw_anchor = raw_s;
            }
            /* 打滑期间 s/ds 保持不更新 */
        }
        else
        {
            if (slip_obs_prev)    /* 退出沿: 以冻结值为新起点续接 */
            {
                slip_obs_s_anchor   = ten_observe->s;
                slip_obs_raw_anchor = raw_s;
            }
            /* 【2026-12-10】接管生效时本拍末尾会用 s_est/v_est 覆盖，这里就不再
             * 写 raw：否则 s/ds 在同一拍内先 raw 后估计值，EP 采样正好落在
             * BalanceObserve 中段（本块写入 ~ 末尾接管块覆盖，中间隔着腿正解的
             * atan2/sqrt）时就会读到 raw，曲线上表现为"s 在 s_est 和 raw 之间
             * 来回跳"。三轮实测(230627.csv)：state_ctrl_s/inited/freeze 全部
             * 恒定，s − s_est 却稳定分成 σ=0.0010 和 σ=0.0060 两簇，段长平均
             * 2.1 拍，即采样相位扫过该窗口 —— 是观测伪影，不是控制逻辑跳变。
             * 跳过 raw 写不影响 takeover 偏置：偏置用上一拍末值对齐（那时也是
             * raw），且被跳过的值本来就会被覆盖，进不了 LQR。 */
            const uint8_t s_from_est  = (state_comp != 0.0f) && (state_ctrl_s  != 0.0f) && state_dbg.inited;
            const uint8_t ds_from_est = (state_comp != 0.0f) && (state_ctrl_ds != 0.0f) && state_dbg.inited;
            if (!balance_observe_freeze)
            {
                if (!s_from_est)
                    ten_observe->s  = slip_obs_s_anchor + (raw_s - slip_obs_raw_anchor);
                if (!ds_from_est)
                    ten_observe->ds = raw_ds;
            }
        }
        slip_obs_prev = slip_dbg.slip;
    }

    ten_observe->yaw = chassis_IMU_data->Yaw* 0.01745329252f;//正负须规定
    ten_observe->dyaw =chassis_IMU_data->Gyro[2];
    
    ten_observe->phi = -chassis_IMU_data->Pitch* 0.01745329252f;
    ten_observe->dphi =-chassis_IMU_data->Gyro[0];

    ten_observe->l_theta =l_leg_theta_calculate(&l_leg, 0, 1)-chassis_IMU_data->Pitch* 0.01745329252f;
    ten_observe->l_dtheta =l_leg_theta_rate_calculate(&l_leg)-chassis_IMU_data->Gyro[0];

    ten_observe->r_theta =r_leg_theta_calculate(&r_leg, 0, 1)-chassis_IMU_data->Pitch* 0.01745329252f;
    ten_observe->r_dtheta =r_leg_theta_rate_calculate(&r_leg)-chassis_IMU_data->Gyro[0];


    ten_observe->l_leg_length = l_leg_theta_calculate(&l_leg, 1, 0);
    ten_observe->r_leg_length = r_leg_theta_calculate(&r_leg, 1, 0);
    /* 只给满伸边界留余量，短腿观测仍用于折叠起立和登阶就绪判定。 */
    if (ten_observe->l_leg_length > LEG_LENGTH_MAX_OBSERVE)
        ten_observe->l_leg_length = LEG_LENGTH_MAX_OBSERVE;
    if (ten_observe->r_leg_length > LEG_LENGTH_MAX_OBSERVE)
        ten_observe->r_leg_length = LEG_LENGTH_MAX_OBSERVE;

    /* ===== 车体状态估计（只观测，不接控制）=====
     * 输入取本拍刚刷新完的腿长/腿角/腿角速度，与 LQR 用的是同一份数据。
     * 轮缘里程与速度在这里就地重算：本函数已有 r_wheel/l_wheel，不额外
     * 引入跨文件依赖。state_comp 默认 +1，输出经下方接管块进入 LQR。 */
    {
        State_Input_s st_in;
        st_in.leg_len[0]    = ten_observe->l_leg_length;
        st_in.leg_len[1]    = ten_observe->r_leg_length;
        st_in.leg_theta[0]  = ten_observe->l_theta;
        st_in.leg_theta[1]  = ten_observe->r_theta;
        st_in.leg_dtheta[0] = ten_observe->l_dtheta;
        st_in.leg_dtheta[1] = ten_observe->r_dtheta;
        st_in.wheel_s       = (r_wheel.r_x  + l_wheel.l_x ) * 0.5f;
        st_in.wheel_ds      = (r_wheel.r_dx + l_wheel.l_dx) * 0.5f;
        /* 前向加速度观测：机体系比力减重力投影。
         * 【2026-12-05 轴向实测】R 板转正后抬车头 22.7°, Accel[1] −0.07→−4.04,
         * Accel[0] 仅变 −1.2°, Pitch −22.7° —— 前后轴是 Accel[1](Y), 不是 Accel[0]。
         * 旧版由 grf_observer 的 −sin(p)·ax 单项反推轴归属属误读: 那是完整三轴
         * ZYX 展开, 不能反映单轴归属。去重力验算: −4.04 − 9.81·sin(−22.7°) = −0.25 ≈ 0。 */
        {
            const float pitch_g = chassis_IMU_data->Pitch * 0.01745329252f;
            st_in.acc_fwd = chassis_IMU_data->Accel[1] - 9.81f * sinf(pitch_g);
        }
        st_in.dt            = 0.001f;   /* 1 kHz 底盘任务 */
        st_in.slip          = slip_dbg.slip;
        st_in.hold          = balance_observe_freeze;   /* 零力/停放：冻结 s，作废基准 */
        State_Update(&st_in);
    }

    /* ===== 车体状态估计 → 接入控制（2026-11-30）=====
     * LQR 用的位移就是这里覆盖后的值：s = 轮缘里程 − 腿水平分量。
     * state_comp 默认 +1（启用）；写 0 时退回上面打滑冻结块的结果（纯轮缘里程），
     * 仅用于 A/B 对比；写 −1 可反转补偿方向。
     * 接管瞬间用偏置对齐，避免 s 阶跃：s 是积分量又是 LQR 的状态量，直接换源会让
     * 位置误差突然跳一大截，轮子会猛给一下力矩。偏置只写一次，之后不再动。
     * 关闭补偿（state_comp = 0）时偏置作废，下次接管重新对齐；建议在车体静止时切换。
     * 【2026-12-09】只接管 s，ds 不再接管 —— ds 保留上面的纯轮速平均 raw_ds
     * （与同事版一致）。理由: ds 在 LQR 里是速度阻尼项(系数约 −2.29)，改动它
     * 比改动 s 风险大得多；先单独验证 s 通道，ds 的补偿留待后续单独标定。 */
    {
        static uint8_t s_takeover, ds_takeover;
        static float   s_takeover_offset, ds_takeover_offset;

        if (state_comp != 0.0f && !balance_observe_freeze && state_dbg.inited)
        {
            if (!s_takeover)
            {
                s_takeover_offset = ten_observe->s - state_dbg.s_est;
                s_takeover        = 1u;
            }
            if (!ds_takeover)
            {
                ds_takeover_offset = ten_observe->ds - state_dbg.v_est;
                ds_takeover        = 1u;
            }
            /* 【2026-12-09】s / ds 各自独立开关（state_ctrl_s / state_ctrl_ds），
             * 用于定位抖动来源。两者都用偏置对齐：s 是积分量、ds 进 LQR 的阻尼项
             * （系数约 −2.29），直接换源会各给一下力矩冲击。 */
            if (state_ctrl_s != 0.0f)
                ten_observe->s  = state_dbg.s_est + s_takeover_offset;
            if (state_ctrl_ds != 0.0f)
                ten_observe->ds = state_dbg.v_est + ds_takeover_offset;
        }
        else
        {
            s_takeover  = 0u;
            ds_takeover = 0u;
        }
    }

   
}




void  l_Alpha_beta_calculate(float l_motor_big_leg,float l_motor_small_leg,float l_motor_big_speed,float l_motor_small_speed,l_leg_Resolve *l_leg)
{
    l_leg->l_alpha = (l_motor_big_leg - 3.49184f);
    l_leg->l_beta = -(l_motor_big_leg - l_motor_small_leg) + 6.60945f;
    l_leg->l_alpha = wrap_angle(l_leg->l_alpha, -PI);
    l_leg->l_beta  = protect_full_extension(wrap_angle(l_leg->l_beta, BETA_WRAP_LO));
    l_leg->l_dalpha = l_motor_big_speed;
    l_leg->l_dbeta =l_motor_big_speed - l_motor_small_speed;

}

float l_leg_theta_calculate(l_leg_Resolve *l_leg,int l_L,int l_theta)
{
    l_Point2D l_c,l_b,l_p,l_d,l_pd,l_bc;
    l_c.l_x=-L_LEG_A*sin(-l_leg->l_alpha);
    l_c.l_z=-L_LEG_A*cos(-l_leg->l_alpha);
    l_b.l_x= L_LEG_A*sin(l_leg->l_beta+l_leg->l_alpha);
    l_b.l_z=-L_LEG_A*cos(l_leg->l_beta+l_leg->l_alpha);
    l_bc.l_x = l_c.l_x-l_b.l_x;
    l_bc.l_z = l_c.l_z-l_b.l_z;
    l_p.l_x=(l_b.l_x+l_c.l_x)/2;
    l_p.l_z=(l_b.l_z+l_c.l_z)/2;
    float l_BC = sqrt(pow(l_b.l_x - l_c.l_x, 2) + pow(l_b.l_z - l_c.l_z, 2));
    float l_PD = sqrt(pow(L_LEG_B, 2) - pow((l_BC/2), 2));
    float l_k = l_PD/l_BC;
    l_pd.l_x = -l_k * l_bc.l_z ;
    l_pd.l_z = l_k * l_bc.l_x;
    l_d.l_x=l_pd.l_x+l_p.l_x;
    l_d.l_z=l_pd.l_z+l_p.l_z;//�ֶ�
    float l_l =  sqrt(pow(l_d.l_x, 2) + pow(l_d.l_z, 2));//�ȳ�
    float  l_Theta = atan2(l_d.l_x,-l_d.l_z);//�ڽ�

    if((l_L==1)  &&  (l_theta==0))
    {
        return l_l;
    }
    else if((l_L==0) && (l_theta==1))
    {
       return l_Theta;
    }

}

float l_leg_theta_rate_calculate(l_leg_Resolve *l_leg)
{
    return l_leg->l_dalpha - 0.5f * l_leg->l_dbeta;
}

void l_wheel_control(float l_wheel_angle_aps,float l_wheel_w_aps,l_Wheel_data *l_wheel)
{
    float l_wheel_angle_rad=l_wheel_angle_aps* PI/ 180.0f;
    float l_wheel_w_rad=l_wheel_w_aps* PI/ 180.0f;
    float l_x=l_wheel_angle_rad/L_REDUCTION_RATIO*L_HALF_WHEEL_BASE;
    float l_dx=l_wheel_w_rad/L_REDUCTION_RATIO*L_HALF_WHEEL_BASE;

    l_wheel->l_x=l_x;
    l_wheel->l_dx=l_dx;

}



