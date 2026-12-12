# chassis

@Todo 使用条件编译，选择麦轮(全向轮),舵轮,平衡底盘

## 模块结构（2026-11-23 分区整理）

| 文件 | 职责 |
| --- | --- |
| `chassis.c/.h` | 主任务调度骨架：cmd 接收、零力门与停放仲裁、挡位斜坡+IMU 航向修正+遥控目标生成、观测组装、台阶开窗协调、LQR 调用、恢复段输出覆盖、腿长力+roll 补偿、电机输出；`ChassisTask()` 为按序调度 |
| `chassis_park.c/.h` | SWA 停放时生成双腿收短参考，处理到位、取消、异常撤力与恢复 |
| `chassis_recovery.c/.h` | 统一恢复状态机 S0~S7（起立/折叠快转/翻身）+ T3 翻倒保护 + 全部 rec 前缀/prot 前缀可调参数；零力沿经 `Recovery_Notify*`、台阶接管经 `Recovery_StepTakeover` 接入 |
| `chassis_step_leg.c/.h` | 接触式上台阶单腿动作状态机。高档走髋系弧线，中低档走后摆、收腿、回摆，最后逐侧检查就绪 |
| `chassis_friction.c/.h` | 关节/轮摩擦前馈：候选力矩表、tanh 模型宏、`JointReferenceSpeed`（腿长增量→关节参考速度）、`MotorTorqueWithFriction`（限幅合成） |
| `chassis_utils.c/.h` | `LegVelEst`（500Hz 反馈分隔拍归一 Ldot 估计）、`ChaseReferenceSpeed`（追赶参考速度） |
| `chassis_jump.c/.h` | 跳跃状态机（默认关闭，`WHEELLEG_JUMP_ENABLE`） |
| `grf_observer.c/.h` | GRF 地面反力观测与接地/悬空判定 |
| `step_collision.c/.h` | 台阶碰撞检测（SW1 开窗） |
| `LQR/VMC/balance` | 十维状态反馈、虚拟力到关节力矩映射、腿部运动学观测 |
| `leso_tables.c/.h`、`modules/algorithm/leso.c/.h` | 本地 14 维观测器分带表及更新逻辑，估计左右轮与左右髋的等效扰动力矩 |

各文件内部统一分区顺序：includes → 常量宏 → 可调参数（volatile，ep 在线整定）→ 类型定义 → 文件级状态 → 内部工具 → 对外接口；同区内多功能以横幅注释分节。EP 观测符号名在整理中保持不变。

## 工作流程

首先进行初始化，`ChasissInit()`会被`RobotInit()`调用，进行裁判系统、底盘电机的初始化。如果为双板模式，则还会初始化IMU，并且将消息订阅者和发布者的初始化改为`CANComm`的初始化。

操作系统启动后，工作顺序为：

1. 从cmd模块获取数据（如果双板则从CANComm获取）
2. 判断当前控制数据的模式，如果为停止则停止所有电机
3. 根据控制数据，计算底盘的旋转速度
4. 根据控制数据中yaw电机的编码器值`angle_offset`，将控制数据映射到底盘坐标系下；导航数据也沿用这一套原有转换逻辑
5. 进行麦克纳姆轮的运动学解算，得到每个电机的设定值
6. 获取裁判系统的数据，并根据底盘功率限制对输出进行限幅
7. 由电机的反馈数据和IMU（如果有），计算底盘当前的真实运动速度
8. 设置底盘反馈数据，包括运动速度和裁判系统数据
9. 将反馈数据推送到消息中心（如果双板则通过CANComm发送）


### 后续支持平衡底盘

新增一个app balance_chassis

## SWA 受控停放与使能

**普通 SBUS 固件运行中上拨 SWA（SW0、CH7）请求停放。收腿期间六电机仍可出力。** 上电先在线见到上挡，再下拨才允许使能。初始上挡保持零力，不会自动起身或主动收腿。SW3 单独控制行驶许可。

[RemoteStopSwitch](../cmd/robot_cmd.c) 记录停放意图，ChassisControlSet 持续发布 CHASSIS_PARK_REQUEST。停放时不接受新的行驶、跳跃或触阶操作。底盘已完成起立且具备姿态、承载和反馈条件时，[ChassisPark_Update](chassis_park.c) 按默认 0.20 m/s 向 0.13 m 收短双腿，保留平衡。两侧实测均不高于 0.14 m 并连续保持 500 拍后撤力。判据只检查腿长与时间，不能保证机身已触地。

- 收腿中下拨且平衡、反馈仍有效，取消停放。从已撤力的停放状态下拨，需要反馈就绪才恢复。翻身等待保留原确认逻辑。
- 不具备收腿条件、反馈失效、平衡丢失、停放中遥控离线或超过 3 s，可能直接撤力。使能行驶期间遥控离线仍按原有 VT‑02 仲裁或站立锁定处理。
- EP 查看 chassis_park_state（0 空闲、1 收腿、2 停放锁存）、chassis_park_result、双腿实测与参考值、六路输出。台架调试保留独立入口。

## 反馈计算与使用范围

| 配置 | 使用的反馈计算 |
| --- | --- |
| 普通固件 | 恢复段角度 PD 与交接混合、正常腿长 PD、横滚差动轴向力、悬空及登阶摆矩 PD |
| 可选分支 | 跳跃各阶段使用速度参考和条件积分。常态位置保持和腿速保持有各自的编译开关 |
| 台架调试 | 伴随关节保持、大腿预定位与保持、虚拟腿定位、小腿摆位和悬空登阶演示。调试任务不执行普通底盘任务 |

### 选择控制器入口

[controller.h](../../modules/algorithm/controller.h) 的两个入口使用相同的 PIDInstance。已有电机闭环继续调用 PIDCalculate，由 DWT 计时和差分。已有腿速或陀螺速度反馈时用 PIDCalculateWithRate，速度误差按目标减实测计算，位置误差为零时仍有阻尼。

```c
// 在初始化时执行一次。每个独立反馈环各用一个实例。
static PIDInstance leg;
PID_Init_Config_s config = {.Kp = leg_kp_pos, .Kd = leg_kv_vel, .MaxOut = LEG_PID_OUT_MAX};
PIDInit(&leg, &config);
leg.dt = CHASSIS_TICK_S;

// 周期调用。需要在线整定的增益继续从原 EP 变量读取。
leg.Kp = leg_kp_pos;
leg.Kd = leg_kv_vel;
leg.MaxOut = limit;
float force = PIDCalculateWithRate(&leg, length, target_length, speed, target_speed);
```

- 额外的积分或滤波需要提供以秒为单位的 dt。外部速度入口的 IntegralLimit 大于零时单独限制积分，MaxOut 限制合成值。IntegralFrozen 只暂停累加，PIDSetIntegral 可预置或清零积分。PIDReset 保留配置和周期，清空历史、冻结标志与 Bias。
- 回绕角误差由应用按坐标系处理。方向、重力前馈、模式切换和交接混合仍在应用层。横滚在恢复比例缩放后限幅。跳跃与台架保持各自的积分状态。
- [user_lib.h](../../modules/algorithm/user_lib.h) 提供 LowPassStep、WrapPi、WrapAngleFrom 和 FloatIsFinite。位置软死区保留在 LQR_PositionError。
- [balance.c](balance.c) 的 LegForwardKinematics 一次返回腿长与摆角。[VMC.c](VMC.c) 内部复用 LegLengthJacobian。GRF 的估算式仍独立，原因见[已知问题](../../.Doc/KNOWN-ISSUES.md)。
- [motor_def.h](../../modules/motor/motor_def.h) 集中电机编解码与三环初始化。C 板实例直接用 calloc，并沿用各注册入口的失败处理。

在仓库根目录运行 `python tests/run_control_tests.py`，使用主机 GCC 验证控制算法，测试替代了硬件和时钟输入。

2026-12-12 清理了已停用的摆角拉平环。原额外摆矩与 LQR 作用在同一通道，2026-11-23 已取消使能。此次保留横滚轴向力、腿长共用摆角偏置、主动摆腿参考和跳跃阶段门控。

## 正常平衡与 LESO

2026-11-26 停点基于 KazeYamu 的 9033f77 加本地工作区。用户认可当前平地定点表现，位置积分与松杆制动的进一步整定暂缓。

- `LQR_calc()` 在恢复完成且双轮未受阻时更新 LESO。输入为上一拍的轮与关节力矩指令。左髋两路关节指令求和后取反，还原 VMC 镜像前的虚拟摆矩。估计的扰动力矩乘补偿增益后从 LQR 输出扣除。左髋修正通过普通固件构建和 9 组主机符号检查，工程地图同步至 revision 119。
- 当前本地初值为 `leso_enable=1`、`leso_comp_gain=0.6`、`leso_d_max=6 N·m`。`chassis.c` 的 `leg_theta_offset_rad=-0.07 rad`（约 −4°）是 25 cm 挡的共用摆角基准。实际共用偏置见下节，`ten_targets` 中的左右腿目标是叠加前的基础值。
- 修正前两份记录中，1.0 档的直行偏航和腿差大于 0.3 档，松杆位置绝对误差 P95 均约 53 cm。左髋修正后，用户反馈直行偏向消失。`emberprobe-live-20261126-211406.csv` 的 0.6 / 6 N·m 平地近直行样本中，航向误差 P95 约 3.6°，摆角差 P95 约 1.9°，当时代表性停稳静差仍约 38 cm。
- 最新 `emberprobe-live-20261126-215500.csv` 的末行 `s=-0.519 m`、`s_target=-0.512 m`，位置误差约 −6 mm。截图时段 15 次松杆首峰在 0.44–0.51 s 出现。约 0.44 / 0.75 / 1.44 m/s 的松杆实测速度分别对应 8 / 15 / 29 cm 的首次制动位移。`s` 是轮编码器里程。该 CSV 未采集在线偏置、LESO 参数和轮矩。

恢复整定时，固定腿长、负载、偏置与 LESO 参数，用相同实测松杆速度比较首峰、回位时间、末段静差及俯仰。EP 同步采集 `s/ds`、`s_target/ds_target`、两腿摆角、两个 `Tw_cmd` 与 LQR 分带。

## 换腿长时的共用摆角偏置

2026-12-02 实车日志中，双轮接地、无前进和自旋指令且低速到档时，15 / 25 / 35 cm 档的 `s - s_target` 中位数分别约 −20.5 / −2.9 / +8.9 cm。正常平衡现在按左右实测平均腿长在三点间线性插值，范围外取最近端点，无效长度采用 25 cm 基准。同一偏置叠加到两侧世界系摆角参考。

EP 中 `leg_theta_offset_rad` 是 25 cm 基准，默认 −0.07 rad。`leg_theta_offset_short_delta_rad` 和 `leg_theta_offset_long_delta_rad` 是相对基准的端点增量，默认 −0.03 和 +0.01 rad，对应 15 和 35 cm 端点。普通固件编译通过，首轮标定值待实车。固定平地、负载和 `s_target`，松杆切换 25→15→25→35→25 cm，对比各档到稳后的里程误差和地面位移。

## 遥控松杆后锁定停车点

正常遥控行驶中，命令层发布纵向摇杆在低通前的死区状态。底盘在出死区转为回中时登记一次停车请求，沿用原有速度低通及位置反馈减速。当速度目标为零且实测 `|ds| <= 0.02 m/s` 时，以当拍轮式里程 `s` 重锚 `s_target`，随后保持该停车点。重新推杆、遥控无效、退出正常平衡行驶和动作接管都会取消待重锚状态。

普通固件已编译，主机验证覆盖前进、后退、低通尾段、单次锚定及取消。实车在 25 cm 平地直行前后向松杆，检查 `s_target` 在首次近零速时只更新一次，再测减速中重新推杆。EP 可读 `chassis_cmd_recv.rc_forward`、`stop_anchor_pending`、`ten_targets.s_target/ds_target` 与 `ten_balance_observe.s/ds`。

## 小陀螺

SBUS 行驶态下，右杆水平推到左、右满端触发对应方向，回到死区即退出。普通前进死区为 20，自旋时为 250，超过死区仍给车身前向速度指令。自旋默认 6 rad/s，约 1.05 s 一圈。偏航角参考积分跟踪，开关边沿锚定实测航向。

2026-12-02 修正版在约 25 cm 腿长完成实车左右自旋，用户反馈观感明显改善。EP 主对照窗口的整圈俯仰一致性误差中位数由左转 6.08°、右转 4.53° 降到 0.72°、0.54°。个别稳态右转段尚有较大轮式净位移。代码提交 `087cc06`。实现原理、各段结果和验收口径见 [小陀螺控制总结](../../.Doc/小陀螺控制总结.md)。

## 逐侧触阶试验

SBUS 遥控下，机体完成自起并站稳后将 SW3 置为行驶。SW1 从上拨到下开启一次检测窗口，时长由 `chassis.c` 的 `STEP_COLLISION_WINDOW_MS` 设置，默认 15000 ms。窗口内可松杆，只有正向进给才参与碰撞确认。到时、退出行驶、急停或进入恢复时关窗。

首侧确认触阶时按遥控腿长锁存本次动作，两侧用同一种动作类型。每侧独立触发，该侧轮力矩归零。35 cm 高档从首拍有效实测腿长和摆角确定起点，先以后撤为主、沿宽弧抬到髋轴高度，固定停留 200 拍，再向前下方回收。髋系向前、向下为正，停留点为 `(-0.325, 0)` m，终点对应 0.13 m、−0.17 rad。停留和终点的参考速度为零。每拍由轮心位置生成腿长、摆角和两轴速度参考。中低档先后摆至近 −π/2，再保持摆角收腿，实测入带后以短腿回摆。新版高档曲线的悬空跟踪和 20 cm 负载越阶待检验。

EP 用 `step_arc_lift_ticks` 和 `step_arc_return_ticks` 独立调整后撤抬升和回收的时长，类型均为 u32，1 拍 = 1 ms，默认 400 和 650 拍。写小某一项会加快对应段。首侧命中时锁存两项，动作期间写入从下一次触阶生效。两项须大于 0，含停留总拍数须在 16 位计数范围，超出则本次用默认时序。

弧线完成或进入旧动作回摆后，每拍用机体系角 −0.17 ± 0.12 rad 和实测腿长判定准备位。默认腿长到位范围为高档 0.100–0.141 m，中低档 0.100–0.140 m。先到的一侧保持准备姿态并继续切轮，姿态出范围或反馈无效就退出就绪。两侧同拍到位时清除旧 GRF 离地标记、关闭检测窗并同时交给平衡 LQR，重锚行驶位移和航向目标，下一拍按现有 S5 起立流程恢复腿长。托稳后切入零力可清除动作状态。2026-11-20 旧流程实车已记录到双轮恢复与 S5 起立。

GRF 继续观测并为碰撞检测筛选样本。离地门控只作用于由正常平衡 LQR 控制的侧，已开始动作的侧由登阶状态机控制。清除旧离地标记后沿用正常检测节拍。姿态到位时的踏面接触位置和接管位移由现场确认。

EP 记录 `step_collision_dbg.hit_mask`、`last_hit_tick`、`step_leg_motion[0/1].phase`、`arc_tick`、`theta_body_target`、`dbg_len_l/r`、左右实测腿长、`chassis_dbg.theta_body`、`Tw_cmd` 和 `grf_dbg` 的 `F_n_l`、`F_n_r`、`valid_mask`、`air_mask`。碰撞掩码 1 为左、2 为右、3 为双侧，动作相位 0/1/2/3/4 分别为待机、后摆、收短、回摆、准备位，5 为沿曲线动作（含髋平停留），6 为曲线末端保持。高档默认 `arc_tick` 到 400、600、1250 分别对应抬升、停留、回收的终点。双侧接管时清动作相位，EP 可能同一帧看到两相位回 0、轮控恢复。轮端净空和实际踏面接触位置由现场确认。悬空对照见 [EP 台架固件说明](../debug_mode/README.md#登阶弧线悬空演示)。

## SBUS 跳跃试验

在 robot_def.h 将 WHEELLEG_JUMP_ENABLE 设为 1 后重新构建。默认构建关闭跳跃。
上电、遥控重连或解除急停后，先让左杆竖直通道退出拉杆区，再拉杆蹲伏。
在自起收尾完成后，拉杆使两腿蹲伏。两腿长度和速度连续达标 100 ms 后，
有效松杆持续 100 ms 才转入蹬伸。蹲伏时失去输入授权会取消蹬伸并回站立。
急停清动作状态和回位参考。接触式登阶仍使用 SW1 开窗和每侧碰撞检测。

跳跃相位读取 GRF_Airborne 的双侧离地确认。左右轮仍各用自己的离地位
门控，并各自恢复轮力矩。收腿以原同事相位条件运行；从原快速判据换到主工程
GRF 后的蹬伸到收腿时序、单侧先接地与回位效果均待实车复核。

ChassisJump_Update 生成相位、腿长及 LQR 参考。ChassisJump_LegForce
使用原跳跃阶段的阻尼参考、积分、限幅和前馈。常态可选项为
`WHEELLEG_BALANCE_POSITION_HOLD`（位置保持）和
`WHEELLEG_BALANCE_LEG_VEL_HOLD`（腿速保持和阻尼），默认均关闭。
EP 可观测 jump_ph、jump_push_abort、
jump_shrink_airok、jump_land_touched、four_control_datas.l_Tleg/r_Tleg 和 grf_dbg.air_mask。

## SBUS 使能、旋转与纵向保护（2026-12-11）
SWA 的停放和使能见上文。正常遥控行驶时，右杆 X 轴两端继续请求左右自旋。悬空保护与跳跃执行期间不接收旋转请求。纵向过速保护依据平移速度执行，两侧轮输出均受缩放约束。状态观测见 chassis_state.c、打滑检测见 chassis_slip.c。

