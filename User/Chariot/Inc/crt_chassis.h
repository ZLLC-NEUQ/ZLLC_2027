/**
 * @file crt_chassis.h
 * @author cjw by wanghongxi
 * @brief 底盘
 * @version 0.1
 * @date 2025-07-1 0.1 26赛季定稿
 *
 * @copyright ZLLC 2026
 *
 */

/**
 * @brief 建系原则
 *  ↑y
 *  │
 *  └————→x
 */

/**
 * @brief 轮组编号（等腰三角形三舵轮，俯视，图中上方为车头）
 *        [0]          前轮，居中
 *   [1]     [2]       [1]左后轮  [2]右后轮
 */

#ifndef CRT_CHASSIS_H
#define CRT_CHASSIS_H

/* Module switches ---------------------------------------------------------*/
// 宏开关统一：1=启用，0=关闭（集中在此，保证头文件与源文件看到同一套配置）
// >>> 新底盘阶段：所有依赖 IMU 的闭环/观测项一律关闭，待 IMU 标定后逐个打开 <<<
// 行进轮指令屏蔽：1=三路3508行进轮输出恒为0（只调舵向阶段用），舵向C620不受影响
#define CHASSIS_WHEEL_CMD_MUTE 0
// 无遥控器DEBUG直连测试
#define CHASSIS_DEBUG_DIRECT 0
// 速度反馈旁路卡尔曼：1=仅用轮速里程计(不依赖IMU)，0=卡尔曼融合(需IMU已标定)
#define CHASSIS_BYPASS_KALMAN 1
// 重力前馈：IMU姿态角前馈抵消坡度/侧倾重力分量；启用前须用OZONE确认dbg_imu_*符号
// 2026-12-17 实测方向：车头抬→ROLL<0→ff_y>0(向前)；左侧抬→PITCH>0→ff_x<0(向右)。
// 两者都指向"坡上侧"，即抵消重力沿坡面分量，方向正确；零偏已按平地实测更新
#define CHASSIS_GRAVITY_FF 1
// 坡道法向载荷修正：用IMU俯仰角把静载按坡度重新分配(前轮减载/后轮加载)，需IMU零偏已标定
#define CHASSIS_SLOPE_LOAD_SHIFT 0
// 功率测试插桩：触发式记录jt_pow_buf，经J-Link/OZONE导出后离线分析
#define CHASSIS_POWER_TRACE 0
// VOFA+ JustFloat串口流：UART7(PE7/PE8, 921600)，每2ms一帧，通道表见发送处注释
#define CHASSIS_VOFA_TEST 1
// 扩展调试通道：仅写入 RAM 供 OpenOCD/SWD 导出（不占 UART 带宽），通道表见 crt_chassis.cpp
#define CHASSIS_DBG_EXPORT 1
// 坡道堵转破锚摆振：检测堵转后注入X向方波强制舵向转位；参数与机理见本文件及
// docs/chassis-uphill-deadlock.md §6。当前定位为缓坡起步辅助，陡坡起步改用换挡纯力推
#define CHASSIS_WIGGLE_BREAKAWAY 0
// IMU锚死打滑守卫：用IMU加速度去重力+漏极积分独立估计车速，识别"轮在转但车没动"的纯打滑，
// 对空转轮收缩摩擦圆并清速度环积分，补TC在舵向误差接近0时的门控漏洞
#define CHASSIS_IMU_STALL_GUARD 0
// 静止自锁(Y形刹车)状态机：松杆→冻结刹停→停稳计时→Y形锁，详见本文件
#define CHASSIS_LOCK_BRAKE_FSM 1
// 轮向进阶补偿：1=禁用(纯力分配扭矩)，0=启用(防超速阻尼+滚阻前馈)
// 新底盘阶段先禁用：滚阻前馈系数 Dynamic_Resistance_Wheel_Current 是旧车实测值
#define CHASSIS_DISABLE_FEEDFORWARD 1
// 轮速29Hz陷波滤波：旧车C620霍尔估速抖动整定，换车后传动谐振频率必变，先关
#define CHASSIS_WHEEL_NOTCH 0
// 牵引力控制(打滑反馈收缩摩擦圆)：阈值与μN模型均为旧车整定，新底盘先关
// 2026-12-17 开启试运行：当前轮速噪声0.23m/s，判据(v_roll−v_plane)经0.05系数低通(≈0.33s)
// 压噪；若出现"力被误砍、加速更肉"则回退并调大 CHASSIS_TC_SLIP_V
#define CHASSIS_TC 1
// 运动中转位摩擦圆侧向预算：切向额度=μN·sqrt(1-(δ/δ_sat)²)，仅轮速>0.2m/s启用；
// δ_sat待90°转弯测试标定
#define CHASSIS_FRICTION_CIRCLE_LAT 0
// 三环(X/Y/WZ)控制器统一开关：1=全部一阶LADRC，0=全部回退原PID
// 三环参数集中在 Class_Steering_Wheel_Chassis::Init()，b0 分别取 1/m、1/m、1/J
// 验证期开启时 VOFA 同步追加 [33]输出力 [34]z1观测速度 [35]z2总扰动 三通道
#define CHASSIS_LOOP_LADRC 1
// 偏航(wz)反馈源：1=IMU陀螺yaw，0=三轮里程计正解算
// 里程计在三轮原地搓地时因轮胎滑移低估约20%(实测指令3.0时陀螺3.6/里程计3.0~3.3)，
// 且29Hz噪声会被偏航环wc放大成扭矩抖动；陀螺刻度已用"手转一整圈"标定(积分368.2°/360°)
// IMU掉线时自动回退里程计，不受该开关影响
#define CHASSIS_WZ_GYRO 1
// 陀螺yaw刻度系数：实测积分368.2°对应真实360° → 360/368.2=0.9778
#define CHASSIS_GYRO_YAW_SCALE 0.9778f
// b0标定模式：开环恒定力注入，OZONE触发
// 走B路线(不标定)：b0 直接取 1/m，靠地面匀速 ch[33]稳态≈11N / z2≈-0.3 反验传动增益k，
// 该路径自带约37%滚阻偏差，收益不抵操作成本，故关闭；需要时改回1即可
#define CHASSIS_B0_CALIB 0

/* Includes ----------------------------------------------------------------*/

#include "alg_slope.h"
#include "alg_fsm.h"
#include "dvc_referee.h"
#include "dvc_djimotor.h"
#include "dvc_dmmotor.h"
#include "dvc_lkmotor.h"
// #include "alg_power_limit.h"
#include "alg_new_power_limit.h"
#include "dvc_supercap.h"
#include "config.h"
#include "dvc_minipc.h"
#include "drv_math.h"
#include "kalman_filter.h"
#include "alg_ladrc.h"

/* Exported macros ---------------------------------------------------------*/

// ==================== 三舵轮几何参数（等腰三角：底边532mm、高449mm）====================
#define STEERING_WHEEL_NUM 3        // 舵轮数量：三个

// 阻尼最小二乘阻尼系数λ：防止矩阵奇异。λ过大→力分配精度下降，过小→Fx与Wz耦合自激。
// 2027新车几何(底边532/高449)按同一耦合指标重新折算：λ=0.39时 G⁻¹ 归一化非对角
// |Fx↔Wz| 最大约18%，与原车(底边470, λ=0.30)一致；底边增大使力臂从0.235→0.266。
#define FORCE_ALLOC_DAMP_LAMBDA 0.39f
// 速度估计ω列归一化特征长度(m)：ω项系数是长度量级(≈0.27m)，不归一化会被λ过度压制，
// 实测架空旋转时轮速等效6.1rad/s而估计只有2.5rad/s，导致旋转环提前收力、轮子超速
#define SPEED_EST_OMEGA_LEN 0.30f
// 整车静止判据(m/s)：三轮滚动线速都低于此值且连续保持100ms才认为车体静止。
// 陀螺零偏学习与偏航环静止冻结统一用它做门控，禁止再用"里程计wz小"判静止：
// 直行时真实慢偏航只有0.02~0.05rad/s，里程计同样落在这个区间，零偏学习(τ≈2s)
// 会在几秒内把真实偏航学成零偏，偏航环再也看不到航向漂移
#define CHASSIS_STILL_WHEEL_V   0.03f

// ===== 直行航向保持状态机参数(实现见文件下方 Class_FSM_Chassis_Yaw_Hold) =====
// wz环只能把角速度压回0，压不回"已经歪掉的航向"：实测直行仍有0.03rad/s的持续偏航，
// 该状态机在"有平移指令且无转向指令"时冻结航向基准，用角度误差生成wz目标，
// 靠wz环的力矩把车头扳回——角度误差是持续的，指令会一直加码直到车真的转回来。
#define YAW_HOLD_KP        7.0f    // 航向误差→wz目标比例(1/s)：0.1rad偏差给0.7rad/s
                                   // 3.0/5.0实测每米偏 -0.84/+0.55、-0.40/+4.16°，提到7.0继续压残差；
                                   // 目标幅值实测最大0.115rad/s(限幅0.8)，余量充足，加大不碰限幅
#define YAW_HOLD_WZ_MAX    0.8f    // 外环输出的wz目标限幅(rad/s)
#define YAW_HOLD_CMD_W     0.05f   // 原始转向指令低于此值视为"不想转"
#define YAW_HOLD_CMD_V     0.20f   // 平移指令模低于此值视为"没在走"，退出保持
#define YAW_HOLD_WZ_SLEW   0.03f   // wz目标每2ms最大变化(rad/s)：退出瞬间不跳变
#define YAW_HOLD_DB        0.008f  // 航向误差死区(rad≈0.46°)：原1.1°实测把0.5~0.9°的漂移全挡住，
                                   // 外环几乎不介入(wz目标恒为-0.000/-0.017)；陀螺积分静止4.3s只漂
                                   // 0.007°、噪声0.004rad/s，压到0.46°无噪声抖振风险
// 转位期间出力门控：舵向还没转正就满力会把车顶歪。实测从Y形自锁(后轮±62°)大杆量起步时，
// 原SMIN=0.6仍给60%的力，1s内把航向甩偏12°(只走0.85m)，此后wz环压得回角速度也拉不回航向。
// 舵向由独立电机驱动、不受该系数影响，压到0.10只是"先转正再出力"，代价约0.3s起步延迟。
#define STEER_TURN_E0    0.25f   // 舵向误差下限(rad)：低于此值输出全部力
// 注意：曾把 E1 放到 0.80、SMIN 提到 0.30 想让大角度转位时不断力，实测舵向0组稳态抖动
// 由 std 0.003rad 恶化到 0.150rad(8.6°)、力纹波 1.7→3.4N——转位期间保留的力会通过地面
// 反扭矩拖拽舵轴，与角度环互激成持续抖动。已回退：转位瞬间断力换稳态干净，是划算的取舍。
#define STEER_TURN_E1    0.60f   // 舵向误差上限(rad)：高于此值输出最小力
#define STEER_TURN_SMIN  0.10f   // 转位期间最小力比例
#define STEER_TURN_RATE_DOWN  30.0f  // 力比例每秒最大下降速率
#define STEER_TURN_RATE_UP    50.0f  // 力比例每秒最大上升速率（转位完成后快速恢复满扭矩）
#define STEER_OUT_SLEW     3000.0f   // 舵向PID输出每2ms周期最大变化量（防抖动）
// 舵向180°翻转滞回(rad)：另一侧比当前侧近出该裕度才翻转，避免小转速指令下
// 目标在±90°边界来回翻转、导致行进轮目标轮速正负跳变（表现为忽快忽慢）
#define STEER_FLIP_HYST    0.20f
// 前舵静摩擦前馈(N·m)：角度误差>ON时沿误差方向叠加固定扭矩，顶过静摩擦消静差；
// 误差<OFF或方向反转时撤除（滞回防抖）
// 幅值标定：实测自锁残差0.108rad(6.2°)时 P项0.54+积分限幅0.6+前馈0.8=1.94N·m，
// 恰好推不动地面搓胎阻力(扭矩纹波仅0.03N·m却不移动)。保守档：前馈1.5N·m、
// 积分限幅1.5N·m，叠加上限约3.5N·m；并加"仅在舵轴静止时施加前馈"的门控防过冲。
#define STEER_FF_TORQUE    1.5f
#define STEER_FF_ON        0.05f
#define STEER_FF_OFF       0.01f
// 堵转保护：落地静止时舵轴要克服搓胎阻力(实测>1.9N·m)，推力不够时轴不动但电流一直满。
// 判据 |误差|>0.06rad 且 |测速|<0.30rad/s(速度反馈噪声σ≈0.3，门限取0.15会被噪声反复复位)，
// 漏积分累计满 STEER_STALL_CYCLES(500×2ms=1s)后扭矩乘 0.25 只保留保持量，
// 避免DM长时间堵转发热；轴一动按2倍速率退计时，误差收敛或轴转动即解除。
#define STEER_STALL_ERR          0.06f
#define STEER_STALL_OMEGA        0.30f
#define STEER_STALL_CYCLES       500u
#define STEER_STALL_TORQUE_RATIO 0.25f
// 0组DM舵向扭矩变化率限制(N·m/2ms)：与行进轮TORQUE_SLEW同思路，舵向取更小值抑制回差极限环
#define STEER_DM_TORQUE_SLEW  0.5f
// 0组DM舵向目标速度斜率限制(rad/s per 2ms)：0.10 => 50rad/s²，0→6rad/s约120ms。
// 用于削弱大误差/180°翻转时的满扭矩冲击与过冲
#define STEER_DM_OMEGA_SLEW   0.10f
// 注：原 STEER_DM_COULOMB_TORQUE(1.2N·m，误差>0.02rad硬开关)已删除。
// 它与 STEER_FF_TORQUE 是同一种补偿，两套叠加会互相打架；且开关点0.02恰好压在
// 实测残差0.018上，MA600的1LSB量化跳变使其以39Hz反复通断，是舵轴高速抖振的
// 直接来源(实测313次/8s)。现在只保留前馈一套，阈值已做滞回。
#define WHEEL_RADIUS_M     0.06f    // 驱动轮半径(m)

// 摩擦圆侧向预算参数（CHASSIS_FRICTION_CIRCLE_LAT=1启用）：
// δ_sat=侧偏饱和角，轮面与地面速度方向夹角达到此值时侧向吃满摩擦圆；硬橡胶小轮约5~9°
#define CHASSIS_SLIP_ANGLE_SAT   0.12f
// 侧向预算启用轮速下限(m/s)：低于此值不预留侧向预算，保护静止转位/起步SMIN逻辑
#define CHASSIS_LAT_BUDGET_V_MIN 0.20f

// 牵引力控制(打滑反馈)：模型摩擦圆钳位零裕度，贴满μN易打滑；轮向贴地(δ小)时
// 用滚动-平移速度差判纵向打滑，按比例收缩该轮摩擦圆，缺额由重分配转给有裕度轮
#define CHASSIS_TC_SLIP_V    0.20f   // 打滑判定基准阈值(m/s)，零速时生效
                                     // 2026-12-17: 原0.10在轮速噪声0.23m/s下常态触发，
                                     // 开启后滞后57→118ms、跟随+14%，故抬到噪声之上
#define CHASSIS_TC_VK        0.35f   // 速度缩放系数：判据=SLIP_V+VK×|轮面平移速度|
#define CHASSIS_TC_GAIN      8.0f    // 削减增益(1/(m/s))：原15过于激进，减半使收缩更温和
#define CHASSIS_TC_DELTA_MAX 0.20f   // 舵向误差小于此(rad)才判纵向打滑，大δ侧偏不介入
#define CHASSIS_TC_CMD_V_MIN 0.15f   // 平移指令模低于此TC退出，防止转位时砍力自锁

// IMU锚死打滑守卫参数(CHASSIS_IMU_STALL_GUARD=1启用，状态机见Class_FSM_Chassis_Stall_Guard)：
// TC的δ门控在堵死态(舵向误差≈0)失效，且v_plane来自轮速正解算会被空转轮污染；
// 本守卫用IMU加速度去重力+漏极积分独立估计车速，"轮在转+车没动"即纯打滑
#define STALL_GUARD_V_BODY      (0.10f)  // 进入阈值：IMU积分速度模低于此视为车没动
#define STALL_GUARD_EXIT_V      (0.15f)  // 退出阈值：车动超过此值=破锚成功(与进入构成滞回)
#define STALL_GUARD_V_SPIN      (0.30f)  // 空转判据：轮滚动速度|ω|r超过此值而车没动
#define STALL_GUARD_OMEGA_MAX   (0.5f)   // 陀螺偏航上限(rad/s)：排除自转/转向工况
#define STALL_GUARD_CMD_V_MIN   (0.15f)  // 驱动意图下限(m/s)：低于此=松杆，守卫退出
#define STALL_GUARD_CONFIRM_T   (300.0f) // 判据确认时间(ms)
#define STALL_GUARD_ACTIVE_T    (2000.0f)// 最长守卫时间(ms)，防零偏漂移误锁死
#define STALL_GUARD_COOLDOWN_T  (500.0f)// 冷却时间(ms)
#define STALL_GUARD_F_LIM_KEEP  (0.15f) // 空转轮摩擦圆保留比例：保留15%维持蠕滑咬合
#define STALL_GUARD_VEL_LEAK    (3.0f)  // 漏积分泄漏系数(1/s)，v+=(a−λv)dt，使漂移有界

// 驱动轮功率限制（W）：仅行进轮计入总功率，舵向轮不参与
// 当前阶段固定 50W 调试，同时作为超电离线时的回退值；确认功率模型后再上调
#define CHASSIS_DRIVE_POWER_LIMIT 50.0f // 行进轮功率上限(W)，与Max_Power_test同步
// ===== 平移目标速度上限随功率预算缩放 =====
// 目的：目标速度长期高于可达速度时，速度环一直贴限幅，巡航就把功率预算吃满，换向时没有余量。
// 实测 50W 下平移平衡速度 1.24m/s；3508 空载转速对应的平移极速约 3.0m/s（再加大功率也不提速）。
// 由 Power_Management.Max_Power 线性插值，超电放开到 200W 时上限自动放宽到 3.0m/s。
#define CHASSIS_TARGET_V_50W     1.3f    // 50W 预算下的平移目标上限(m/s)
#define CHASSIS_TARGET_V_P_FULL  200.0f  // 达到平移极速所需的功率预算(W)
#define CHASSIS_TARGET_V_MAX     3.0f    // 平移极速上限(m/s)，受电机空载转速限制

// b0标定参数：开环恒定力(N)、采样窗速度上下限(m/s)、最长施力时间(s)
#define B0_CALIB_FORCE    30.0f
#define B0_CALIB_V_START  0.10f
#define B0_CALIB_V_END    0.80f
#define B0_CALIB_T_MAX    1.50f

// 等腰三角形尺寸（单位 m）
#define TRI_BASE_M    0.532f        // 底边长度：左右两个后轮的间距 532mm
#define TRI_HEIGHT_M  0.449f        // 三角形高：后轮轴到前轮的距离 449mm

// 轮心相对"三角形质心"的安装坐标（单位 m），x 向左为正、y 向前为正
// 质心位于后轮轴前方 高/3 = 0.150m
#define POS_FRONT_FWD  ( TRI_HEIGHT_M * 2.0f / 3.0f)  // 前轮纵向位置 +0.299
#define POS_REAR_FWD   (-TRI_HEIGHT_M / 3.0f)         // 后轮纵向位置 -0.150
#define POS_REAR_LAT   ( TRI_BASE_M / 2.0f)           // 后轮横向偏移量 ±0.266

// ==================== 实测重心标定（三秤支持力反算；未标定时保持0）====================
// 秤读数(kg)：M0=前轮 M1=左后 M2=右后
// 2026-12-17 实测：前16.003 左后6.167 右后4.630，合计26.8kg
// 注意右后轮仅4.63kg(17%)，其摩擦圆只有约25N，力分配时极易饱和；
// 左右后差1.54kg(33%)导致重心左偏15mm，是原地旋转正反转不对称的主因
#define COM_CALIB_M0    16.003f
#define COM_CALIB_M1    6.167f
#define COM_CALIB_M2    4.630f
// 反算：X=POS_REAR_LAT*(M1-M2)/M(正=偏左)，Y=(POS_FRONT_FWD*M0+POS_REAR_FWD*(M1+M2))/M(正=偏前)
// 注意：重心只用于逐轮静载分配(N)，解算原点由下方 ROT_CENTER_* 决定，二者已解耦
#define COM_MASS_SUM    (COM_CALIB_M0 + COM_CALIB_M1 + COM_CALIB_M2)

// ==================== 解算旋转中心（云台基准）====================
// 逆解/正解/力分配的力矩都以这里定义的原点为准：取前舵轮舵轴线正后方 214mm（云台处）、
// 横向居中，使云台成为旋转中心。原实现把原点放在实测质心(COM_OFFSET_*)，重心标定只保留
// 静载分配用途，不再决定解算中心。
#define ROT_CENTER_BEHIND_FRONT_M  0.214f    // 旋转中心到前舵轮舵轴线的纵向距离(m)，在其正后方
#define ROT_CENTER_X   0.0f                  // 旋转中心横向位置(m)，相对三角形质心，正=偏左
#define ROT_CENTER_Y   (POS_FRONT_FWD - ROT_CENTER_BEHIND_FRONT_M)   // 相对三角形质心 +0.085m(后轴前235mm)

// 牵引约束：轮面切向力限幅 = Wheel_Traction_MU[i] × 该轮静载
#define CHASSIS_TOTAL_MASS  26.8f     // 整车质量(kg)，2026-12-17 三秤实测(16.003+6.167+4.630)
// IMU姿态零偏(度)：平地静止时读 INS.Roll/Pitch 填入，重力前馈会扣除
// 2026-12-17 平地静止复标(IMU换位置后旧值已失效)：Roll -1.27°、Pitch -3.19°；
// 同时实测抬车头 ΔRoll=-14.2°(负)、抬左侧 ΔPitch=+24.8°(正)，与 ff 公式方向一致
#define IMU_ROLL_OFFSET_DEG   ( -1.27f)   // 前后俯仰零偏(上坡通道)，车头抬起时 ROLL 减小
#define IMU_PITCH_OFFSET_DEG  ( -3.19f)   // 左右侧倾零偏，注意实测"左倾为正"(原注释右倾为正有误)
// 质心高度(m)：垫秤标定，用于坡道法向载荷转移修正
#define CHASSIS_COM_HEIGHT_M  0.139f

// 逐轮静摩擦系数(含安全裕度)，按各轮实测打滑阈值整定
#define TRACTION_MU_0    0.50f    // 前轮，留0.05瞬态裕度防止贴圆时破圆
#define TRACTION_MU_1    0.55f    // 左后轮
#define TRACTION_MU_2    0.55f    // 右后轮
// 静止自锁（Y形刹车）各轮舵向角 α（rad），0=朝前、向左为正，三个方向互成120°
#define LOCK_ANGLE_0   0.0f
#define LOCK_ANGLE_1   ( 2.0f * PI / 3.0f)
#define LOCK_ANGLE_2   (-2.0f * PI / 3.0f)
// 自锁停稳阈值：实际速度低于此值才允许转Y形锁(目标清零≠停稳)
#define LOCK_SETTLE_V   0.15f   // m/s, 平动停稳阈值
#define LOCK_SETTLE_W   0.30f   // rad/s, 旋转停稳阈值


#define PI 3.141593f
#define PI2 (2 * PI)
#define RPM_TO_RAD (PI2 / 60)                // 将转速(RPM)转换为角速度(rad/s)  1 rpm = 2pi/60 rad/s
#define M2006_REDUCTION_RATIO 36.000000f     // 定义M2006电机的减速比
#define M3508_REDUCTION_RATIO 15.76f     // 定义M3508电机的减速比

/* ==================== 0 组（前轮）硬件替换 ==================== */
// 前轮行进电机仍是 3508，实测减速比 17.203
#define FRONT_WHEEL_REDUCTION_RATIO 17.203f
// 前轮轮径实测 140mm(直径)，即半径 0.07m
#define FRONT_WHEEL_RADIUS_M 0.07f
// DM2325：电机 CAN ID = 0x04，Master ID = 0x204（旧前轮 C620 已移除）
// DM2325 协议量程，按达妙上位机 PMAX/VMAX/TMAX 配置填写
#define FRONT_DM2325_OMEGA_MAX 30.0f
#define FRONT_DM2325_TORQUE_MAX 10.0f
#define FRONT_DM2325_ANGLE_MAX PI

#define MF7025_ENCODER_ANGLE 4096.0f         // 定义MF7025电机编码器每圈脉冲数

#define RAD_TO_4096 (4096.0f / PI / 2.0f)      // 将弧度值转换为编码器计数值

/* Exported types ----------------------------------------------------------*/
extern float wwx,wwy;
extern float H7_Offset_X, H7_Offset_Y;

/**
 * @brief 底盘冲刺状态枚举
 *
 */
enum Enum_Sprint_Status : uint8_t
{
    Sprint_Status_DISABLE = 0,
    Sprint_Status_ENABLE,
};


/**
 * @brief 底盘控制类型
 *
 */
enum Enum_Chassis_Control_Type :uint8_t
{
    Chassis_Control_Type_DISABLE = 0,
    Chassis_Control_Type_FLLOW,
    Chassis_Control_Type_SPIN_Positive,
    Chassis_Control_Type_SPIN_NePositive,  // 反小陀螺
    Chassis_Control_Type_Drive  //底盘直驱
};

// ===== 坡道堵转自动破锚摆振参数(分析见 docs/chassis-uphill-deadlock.md) =====

// 需求贴圆判据比例：|力分配钳位后需求合力| ≥ 比例×Σ摩擦圆上限 即认为力分配已饱和；
// 用fcmd是否钳在摩擦圆上限判断，避免功率限制器的收缩效应干扰
#define WIGGLE_FLIM_RATIO       (0.95f)
// 三轮角速度绝对值之和上限(rad/s)：静锚时三轮近似停转
#define WIGGLE_OMEGA_SUM_MAX    (6.0f)
// 车体速度模上限(m/s)：锚死即车体不动
#define WIGGLE_V_BODY_MAX       (0.05f)
// 驱动意图下限(m/s)：斜坡后|目标Vy|低于此视为松杆
#define WIGGLE_CMD_VY_MIN       (0.10f)
// 检测持续时间(ms)：四判据须连续保持此时长才确认堵转
#define WIGGLE_DETECT_TIME_MS   (300.0f)
// X向摆振幅值(m/s)：目标方向偏角=atan(AMP/满杆4.0)，4.0≈45°进入转位区；
// 舵向转位不计入功率限制，大幅值几乎无功率代价
#define WIGGLE_AMP              (4.00f)
// 摆振频率(Hz)：0.5Hz方波每向保持500ms，给舵向转位+建立滚动留时间窗
#define WIGGLE_FREQ             (0.5f)
// 单次摆振最长持续时间(ms)：覆盖1.5个完整方波周期
#define WIGGLE_TIMEOUT_MS       (3000.0f)
// 破锚成功判据(m/s)：速度在目标方向上的投影超过此值；用带方向投影而非|V|，区分破锚与溜车
#define WIGGLE_EXIT_V           (0.10f)
// 冷却时间(ms)：输出归零恢复正常控制，计满回监测态
#define WIGGLE_COOLDOWN_MS      (1000.0f)

/**
 * @brief 摆振状态机的三个状态编号
 *
 */
enum Enum_Wiggle_Status : uint8_t
{
    Wiggle_Status_IDLE = 0,     //监测态: 力贴圆+三轮停转+车体未动+有驱动意图 四判据持续检测
    Wiggle_Status_ACTIVE,       //摆振态: X向正弦注入强制舵向转位, 破锚成功撤除 / 超时进冷却
    Wiggle_Status_COOLDOWN,     //冷却态: 输出归零恢复正常控制, 等待重新检测
};

/**
 * @brief 坡道堵转自动破锚摆振状态机
 * 堵转时模型摩擦圆钳位低于真实静摩擦，纯力推无法破锚；唯一验证过的通道是舵向转位——
 * 舵向偏转后力分配把坡需重新分解，前轮切向需求落回摩擦圆内。本状态机用X向速度方波
 * 振荡自动制造转位。
 * 用法：2ms周期内先在舵向协调入口调用 Update()，把返回值叠加到 steer_vx；
 * 再在功率限制写回后调用 Feed_Force() 喂入本周期力数据。
 *
 */
class Class_FSM_Chassis_Wiggle : public Class_FSM
{
public:
    void Init();

    // 喂入本周期力数据：功率限制后轮端力之和 / 力分配需求之和 / Σ摩擦圆上限
    inline void Feed_Force(float __Fout_Sum, float __Fcmd_Sum, float __Flim_Sum)
    {
        Fout_Sum_Last = __Fout_Sum;
        Fcmd_Sum_Last = __Fcmd_Sum;
        Flim_Sum_Last = __Flim_Sum;
    }

    // 每2ms调用: 内部推进状态机, 返回X向摆振注入量(m/s, 非摆振状态恒为0)
    float Update(float __Wheel_Omega_Sum, float __Now_Velocity_X, float __Now_Velocity_Y,
                 float __Target_Velocity_X, float __Target_Velocity_Y);

    inline float Get_Wiggle_Vx()
    {
        return (Wiggle_Vx);
    }

    // 状态机周期回调(2ms一次): 父类计时 + 本类状态转移逻辑
    void Reload_TIM_Status_PeriodElapsedCallback();

protected:
    // 初始化相关常量

    // 常量

    // 内部变量

    // 检测保持计数(2ms tick): 监测态连续满足堵转四判据的周期数, 断开即清零
    uint16_t Detect_Cnt = 0;

    // 当前X向摆振注入量(m/s)
    float Wiggle_Vx = 0.0f;

    // 力数据缓存(上一控制周期): 功率限制后轮端力之和 / 力分配钳位后需求之和
    float Fout_Sum_Last = 0.0f;
    float Fcmd_Sum_Last = 0.0f;
    float Flim_Sum_Last = 0.0f;
    // 全局节拍(跨状态累计)：方波相位基准，保证±AMP严格交替；
    // 用状态内Time会每次进ACTIVE都从sin(0)起步恒取+AMP
    uint32_t Global_Tick = 0;

    // 本周期输入缓存(Update入参, 状态转移逻辑使用)
    float Wheel_Omega_Sum = 0.0f;   //三轮角速度绝对值之和(rad/s)
    float Now_Vx = 0.0f;            //车体实际Vx(m/s)
    float Now_Vy = 0.0f;            //车体实际Vy(m/s)
    float Tgt_Vx = 0.0f;            //斜坡后目标Vx(m/s)
    float Tgt_Vy = 0.0f;            //斜坡后目标Vy(m/s)

    // 内部函数
};

// ===== 静止自锁(Y形刹车)状态机参数 =====

// 杆量回中阈值：三轴目标模均低于此视为松杆(自锁与刹停冻结共用)；
// 取0.05避免摇杆回中残差在阈值边缘抖动
#define LOCK_STICK_RELEASE_TH   (0.05f)
// 停稳后到转Y形自锁的保持时间(ms)
#define LOCK_DELAY_MS           (500.0f)
// 停稳速度阈值 LOCK_SETTLE_V / LOCK_SETTLE_W 见本文件上方定义

/**
 * @brief 静止自锁(Y形刹车)状态机的四个状态编号
 *
 */
enum Enum_Lock_Brake_Status : uint8_t
{
    Lock_Brake_Status_NORMAL = 0,     //正常遥控控制: 逆解算跟随杆量
    Lock_Brake_Status_FREEZE,         //松杆冻结刹停: 舵向锁存松杆瞬间角度, 沿当前轮面刹停滑行
    Lock_Brake_Status_SETTLE_WAIT,    //停稳计时: 实际速度已低于停稳阈值, 计满500ms转Y形
    Lock_Brake_Status_LOCKED,         //Y形自锁保持: 舵向压自锁角, 轮速指令清零
};

/**
 * @brief 静止自锁(Y形刹车)状态机
 * 状态判定(松杆/停稳/500ms计时)在此，执行动作(舵向冻结/转Y形/清轮速)留在
 * Stree_Angle_Resolution 按状态分支执行。
 * - 松杆冻结：避免斜坡衰减途中方向突变把舵向牵着乱晃
 * - 停稳门槛：目标清零不等于停稳，未停稳转Y形会被舵向转位甩偏
 *
 */
class Class_FSM_Chassis_Lock_Brake : public Class_FSM
{
public:
    void Init();

    // 每2ms调用: 缓存输入并推进状态机(输入取自底盘成员)
    void Update(float __Target_Velocity_X, float __Target_Velocity_Y, float __Target_Omega,
                float __Now_Velocity_X, float __Now_Velocity_Y, float __Now_Omega);

    inline uint8_t Get_Stick_Released()
    {
        return (Stick_Released);
    }

    inline uint8_t Get_Stick_Release_Edge()
    {
        return (Stick_Release_Edge);
    }

    // 状态机周期回调(2ms一次): 父类计时 + 本类状态转移逻辑
    void Reload_TIM_Status_PeriodElapsedCallback();

protected:
    // 初始化相关常量

    // 常量

    // 内部变量

    // 杆量回中判定与上升沿(松杆冻结舵向锁存用)
    uint8_t Stick_Released = 0;
    uint8_t Stick_Released_Last = 0;
    uint8_t Stick_Release_Edge = 0;

    // 本周期输入缓存(Update入参, 状态转移逻辑使用)
    float Tgt_Vx = 0.0f;    //斜坡前目标Vx(m/s)
    float Tgt_Vy = 0.0f;    //斜坡前目标Vy(m/s)
    float Tgt_W = 0.0f;     //斜坡前目标W(rad/s)
    float Now_Vx = 0.0f;    //实际Vx(m/s)
    float Now_Vy = 0.0f;    //实际Vy(m/s)
    float Now_W = 0.0f;     //实际W(rad/s)

    // 内部函数
};

// ===== IMU锚死打滑守卫参数 =====
// 取值依据见本文件上方 STALL_GUARD 参数宏定义处

/**
 * @brief IMU锚死打滑守卫状态机的三个状态编号
 *
 */
enum Enum_Stall_Guard_Status : uint8_t
{
    Stall_Guard_Status_IDLE = 0,     //监测态: IMU加速度去重力+漏极积分持续估计车体速度, 四判据检测纯打滑
    Stall_Guard_Status_ACTIVE,       //守卫态: 空转轮摩擦圆收缩至保留比例+每周期清速度环积分切断死锁链
    Stall_Guard_Status_COOLDOWN,     //冷却态: 摩擦圆全额恢复, 观察车动, 计满回监测态
};

/**
 * @brief IMU锚死打滑守卫状态机
 * 补TC的δ门控漏洞：堵死态舵向误差≈0，TC抓不到纯打滑；且TC的v_plane来自轮速正解算，
 * 会被空转轮污染。本守卫用IMU加速度去重力(前向a=Accel_Y_b−g·sin(climb)，
 * 侧向a=Accel_X_b+g·sin(tilt))+漏极积分独立估计车速，仅作打滑判定。
 * 检测：有驱动意图+车没动(|v_est|<0.10)+轮在转(max|v_roll|>0.30)+不旋转(|gyro|<0.5)
 *       持续300ms。
 * 动作：空转轮摩擦圆×0.15+清PID_Velocity_X/Y积分，切断打滑死锁链。
 * 退出：车动>0.15(破锚)/松杆/超时2s→冷却0.5s。
 * 用法：Force_Speed_Resolution在PID计算前调用Update；DISABLE分支调用Reset清残留。
 *
 */
class Class_FSM_Chassis_Stall_Guard : public Class_FSM
{
public:
    void Init();

    // 失能复位: 守卫回监测态并清空速度估计/收缩因子, 防再使能瞬间残留旧状态误砍力
    inline void Reset()
    {
        Set_Status(Stall_Guard_Status_IDLE);
        V_Est_Fwd = 0.0f;
        V_Est_Lat = 0.0f;
        for (uint8_t i = 0; i < STEERING_WHEEL_NUM; i++)
        {
            Shrink[i] = 1.0f;
        }
        Detect_Cnt = 0;
    }

    // 每2ms调用: 漏极积分推进速度估计+缓存输入并推进状态机(状态转移逻辑在Reload_TIM里)
    void Update(float __A_Fwd_True, float __A_Lat_True, float __Cmd_V_Body,
                const float *__V_Roll, float __Gyro_Yaw);

    inline float Get_V_Est_Fwd()
    {
        return (V_Est_Fwd);
    }

    inline float Get_V_Est_Lat()
    {
        return (V_Est_Lat);
    }

    // 逐轮摩擦圆收缩因子(1=全额, <1=守卫收缩中), 力分配钳位前乘入f_lim
    inline float Get_Shrink(uint8_t __i)
    {
        return (Shrink[__i]);
    }

    // 状态机周期回调(2ms一次): 父类计时 + 本类状态转移逻辑
    void Reload_TIM_Status_PeriodElapsedCallback();

protected:
    // 初始化相关常量

    // 常量

    // 内部变量

    // 车体速度IMU独立估计(m/s): 去重力加速度漏极积分所得, 仅作打滑判定与VOFA观测
    float V_Est_Fwd = 0.0f;         //前向估计速度(车体+Y)
    float V_Est_Lat = 0.0f;         //侧向估计速度(车体+X左)
    // 逐轮摩擦圆收缩因子
    float Shrink[STEERING_WHEEL_NUM] = {1.0f, 1.0f, 1.0f};

    // 本周期输入缓存(Update入参, 状态转移逻辑使用)
    float A_Fwd_True = 0.0f;        //去重力后前向真实加速度(m/s²)
    float A_Lat_True = 0.0f;        //去重力后侧向真实加速度(m/s²)
    float Cmd_V_Body = 0.0f;        //斜坡后平移指令模(m/s)
    float V_Roll[STEERING_WHEEL_NUM] = {0.0f, 0.0f, 0.0f}; //逐轮滚动速度(m/s, 带滚动方向符号)
    float Gyro_Yaw = 0.0f;          //陀螺偏航角速度(rad/s)

    // 检测保持计数(2ms tick): 监测态连续满足四判据的周期数, 断开即清零
    uint16_t Detect_Cnt = 0;

    // 内部函数
};

// ===== 直行航向保持状态机参数 =====
// 取值依据见本文件上方 YAW_HOLD_* 宏定义处

/**
 * @brief 直行航向保持状态机的两个状态编号
 *
 */
enum Enum_Yaw_Hold_Status : uint8_t
{
    Yaw_Hold_Status_IDLE = 0,   //非保持态: 基准跟随当前航向, wz目标直通斜坡输出
    Yaw_Hold_Status_HOLD,       //保持态: 基准冻结, wz目标=Kp×(基准−当前)，靠角度误差扳回车头
};

/**
 * @brief 直行航向保持状态机
 * 角速度环只能把ω压回0，压不回已经歪掉的航向；本状态机在"有平移指令且无转向指令"时
 * 冻结航向基准，把航向角误差转成wz目标交给偏航环。
 * 关键点：非保持态的基准是**持续跟随**当前航向，而不是进入直行那一刻锁存——起步瞬间
 * 可能已经甩掉几度，锁存等于把歪掉的角度当成目标，外环就再也纠不回来。
 * 用法：Chassis_Speed_Estimate 末尾在航向角积分之后调用 Update()，
 *       返回值写入 Omega_Target_Effective，供舵向逆解与wz环共用。
 *
 */
class Class_FSM_Chassis_Yaw_Hold : public Class_FSM
{
public:
    void Init();

    // 每2ms调用: 缓存输入、推进状态机, 返回本周期生效的wz目标(rad/s, 含变化率限幅)
    float Update(float __Now_Yaw, float __Ramp_Omega, float __Target_Omega_Command,
                 float __Cmd_Velocity, uint8_t __Enable);

    inline uint8_t Get_Is_Holding()
    {
        return (Now_Status_Serial == Yaw_Hold_Status_HOLD) ? 1 : 0;
    }

    inline float Get_Yaw_Ref()
    {
        return (Yaw_Ref);
    }

    // 状态机周期回调(2ms一次): 父类计时 + 本类状态转移逻辑
    void Reload_TIM_Status_PeriodElapsedCallback();

protected:
    // 初始化相关常量

    // 常量

    // 内部变量

    // 本周期输入缓存(Update入参, 状态转移逻辑使用)
    float Now_Yaw = 0.0f;           //当前积分航向(rad)
    float Ramp_Omega = 0.0f;        //斜坡后的wz目标(rad/s), 保持态作为输出底值
    float Target_Omega_Cmd = 0.0f;  //原始转向指令(rad/s), 判"用户想不想转"
    float Cmd_Velocity = 0.0f;      //平移指令模(m/s), 判"在不在走"
    uint8_t Enable = 0;             //底盘使能(1=允许保持)

    // 保持基准航向(rad): 非保持态持续跟随当前航向, 保持态冻结
    float Yaw_Ref = 0.0f;
    // 上一周期输出(rad/s), 用于变化率限幅
    float Omega_Out = 0.0f;

    // 内部函数
};

/**
 * @brief Specialized, 舵轮底盘类
 *
 */
// 舵轮
/**
 * @brief 0 组舵向前轮：DM2325 + 外置磁编
 *        外磁编做绝对角度环，输出目标速度给 DM2325 内部速度环。
 */
class Class_Chassis_Steer_DM2325 : public Class_DM_Motor
{
public:
    // 初始化直接复用 Class_DM_Motor::Init，不再包一层
    // 当前 DJI 控制方式，用于 TIM_PID 内部选择开环/速度/角度/双环
    Enum_DJI_Motor_Control_Method Control_Method = DJI_Motor_Control_Method_OPENLOOP;

    inline Enum_MA600_Status Get_MA600_Status() { return MA600_Status; }
    inline float Get_Now_Zero_Offset_Radian() { return Zero_Offset_Radian; }
    inline float Get_Zero_Position() { return Zero_Position; }
    // 磁编测速(α方向)，用于对比DM内置测速噪声
    inline float Get_MA600_Omega() { return (-MA600_Data.Omega); }
    void Set_Zero_Position(float __Zero_Position);

    void TIM_PID_PeriodElapsedCallback() override;
    void TIM_Alive_PeriodElapsedCallback_MA600();
    void MA600_Data_Process(Struct_CAN_Rx_Buffer *CAN_RxMessage);

protected:
    // 速度反馈一阶低通状态（DM内置编码器含约1.3rad/s噪声，fc≈20Hz@2ms, α=0.20）
    float Omega_LPF = 0.0f;
    // 扭矩斜率限制的上一周期值
    float Torque_Prev = 0.0f;
    // 堵转计时(2ms周期计数)，超时后衰减扭矩，见 STEER_STALL_CYCLES
    uint32_t Stall_Time = 0;
    // 目标速度斜率限制的上一周期值(rad/s)
    float Omega_Target_Prev = 0.0f;
    struct
    {
        float Single_Radian;
        float Multi_Radian;
        float Omega;
    } MA600_Data;

    uint32_t MA_Flag = 0;
    uint32_t MA_Pre_Flag = 0;
    float Zero_Position = 0.0f;
    float Zero_Offset_Radian = 0.0f;
    Enum_MA600_Status MA600_Status = MA600_Status_DISABLE;
};

/**
 * @brief 三舵轮底盘：0 组 DM2325，1/2 组 C620 + MA600
 */
class Class_Steering_Wheel_Chassis
{
public:

    Class_IMU *IMU;
    // 斜坡函数加减速速度X
    Class_Slope Slope_Velocity_X;
    // 斜坡函数加减速速度Y
    Class_Slope Slope_Velocity_Y;
    // 斜坡函数加减速角速度
    Class_Slope Slope_Omega;
    // 坡道堵转破锚摆振状态机（参数见上方 Class_FSM_Chassis_Wiggle）
    Class_FSM_Chassis_Wiggle Wiggle_Breakaway;
    // 静止自锁(Y形刹车)状态机
    Class_FSM_Chassis_Lock_Brake Lock_Brake;
    // IMU打滑守卫状态机：独立参照检测纯打滑，收缩空转轮摩擦圆并清速度环积分
    Class_FSM_Chassis_Stall_Guard Stall_Guard;
    // 偏航反馈滤波（是否启用视7025实际需求）
    Class_Filter_Fourier Filter_Omega;
    // 超电类
    Class_Supercap Supercap;
    // 功率限制
    Class_Power_Limit Power_Limit;
    Struct_Power_Management Power_Management;

    // 裁判系统
    Class_Referee *Referee;

    // 舵轮：[0]前(居中) [1]左后 [2]右后
    Class_DJI_Motor_C620 Motor_Wheel[STEERING_WHEEL_NUM];
    Class_DJI_Motor_C620_Steer Motor_Steer[STEERING_WHEEL_NUM];
    // 0 组前轮舵向：DM2325 + 外置磁编
    Class_Chassis_Steer_DM2325 Motor_Steer_DM;
    // 每轮独立轮径：0 组前轮替换后单独标定，1/2 组沿用旧值
    float Wheel_Radius[STEERING_WHEEL_NUM] = {FRONT_WHEEL_RADIUS_M, WHEEL_RADIUS_M, WHEEL_RADIUS_M};
    float steer_out_last[STEERING_WHEEL_NUM] = {0.0f, 0.0f, 0.0f};

    // 0 组前轮走 DM2325，1/2 组保持原 C620 + MA600；下面按索引统一入口
    inline void Steer_Set_Method(uint8_t i, Enum_DJI_Motor_Control_Method m)
    {
        if (i == 0)
        {
            // DM2325 保持使能，靠 Control_Method 在 TIM_PID 内分流；
            // 开环等同原 C620：输出 0 扭矩，绝不能发失能帧（失能会松开舵向）
            Motor_Steer_DM.Control_Method = m;
            Motor_Steer_DM.Set_DM_Control_Status(DM_Motor_Control_Status_ENABLE);
            if (m == DJI_Motor_Control_Method_OPENLOOP)
            {
                Motor_Steer_DM.Set_Target_Omega(0.0f);
                Motor_Steer_DM.Set_Target_Torque(0.0f);
            }
        }
        else { Motor_Steer[i].Set_DJI_Motor_Control_Method(m); }
    }
    inline void Steer_Clear_Integral(uint8_t i)
    {
        if (i == 0) { Motor_Steer_DM.PID_Angle.Set_Integral_Error(0.0f); Motor_Steer_DM.PID_Omega.Set_Integral_Error(0.0f); }
        else { Motor_Steer[i].PID_Omega.Set_Integral_Error(0.0f); Motor_Steer[i].PID_Angle.Set_Integral_Error(0.0f); }
    }
    inline float Steer_Get_Angle(uint8_t i) { return (i == 0) ? Motor_Steer_DM.Get_Now_Zero_Offset_Radian() : Motor_Steer[i].Get_Now_Zero_Offset_Radian(); }
    inline float Steer_Get_Target_Angle(uint8_t i) { return (i == 0) ? Motor_Steer_DM.Get_Target_Angle() : Motor_Steer[i].Get_Target_Radian(); }
    inline void Steer_Set_Target(uint8_t i, float a) { if (i == 0) Motor_Steer_DM.Set_Target_Angle(a); else Motor_Steer[i].Set_Target_Radian(a); }
    inline void Steer_Set_Transform(uint8_t i, float a) { if (i == 0) { (void)a; } else Motor_Steer[i].Set_Transform_Radian(a); }
    inline void Steer_Set_Out(uint8_t i, float o)
    {
        if (i == 0)
        {
            // DM2325 无电流输出量，开环 0 输出时保持使能并补发一帧 0 扭矩，覆盖上周期残留扭矩
            if (o == 0.0f)
            {
                Motor_Steer_DM.Set_Target_Omega(0.0f);
                Motor_Steer_DM.Set_Target_Torque(0.0f);
                Motor_Steer_DM.TIM_PID_PeriodElapsedCallback();
            }
        }
        else Motor_Steer[i].Set_Out(o);
    }
    inline float Steer_Get_Out(uint8_t i) { return (i == 0) ? 0.0f : Motor_Steer[i].Get_Out(); }
    inline void Steer_ReOutput(uint8_t i) { if (i != 0) Motor_Steer[i].ReOutput(); }
    inline void Steer_Disable(uint8_t i)
    {
        if (i == 0)
        {
            // 0 组与 C620 一致：不收使能，只回开环并补发 0 扭矩帧（DM 无抱闸，0 扭矩即空轴）
            Motor_Steer_DM.Control_Method = DJI_Motor_Control_Method_OPENLOOP;
            Motor_Steer_DM.Set_Target_Omega(0.0f);
            Motor_Steer_DM.Set_Target_Torque(0.0f);
            Motor_Steer_DM.TIM_PID_PeriodElapsedCallback();
        }
        else Motor_Steer[i].Disable();
    }
    inline Enum_MA600_Status Steer_Get_MA600(uint8_t i) { return (i == 0) ? Motor_Steer_DM.Get_MA600_Status() : Motor_Steer[i].Get_MA600_Status(); }
    inline void Steer_TIM_PID(uint8_t i) { if (i == 0) Motor_Steer_DM.TIM_PID_PeriodElapsedCallback(); else Motor_Steer[i].TIM_PID_PeriodElapsedCallback(); }
    inline void Steer_MA600_Process(uint8_t i, Struct_CAN_Rx_Buffer *r) { if (i == 0) Motor_Steer_DM.MA600_Data_Process(r); else Motor_Steer[i].MA600_Data_Process(r); }
    inline void Steer_Alive(uint8_t i) { if (i == 0) Motor_Steer_DM.TIM_Alive_PeriodElapsedCallback_MA600(); else Motor_Steer[i].TIM_Alive_PeriodElapsedCallback_MA600(); }
    inline void Steer_CAN_Rx(uint8_t i, uint8_t *d) { if (i == 0) Motor_Steer_DM.CAN_RxCpltCallback(d); else Motor_Steer[i].CAN_RxCpltCallback(d); }

    // 随动环
    // Class_PID Chassis_Follow_PID_Angle;

    // 速度单位统一为SI：平移 m/s，角速度 rad/s；默认值为新车首次上电的保守上限，可按需调大
    void Init(float __Velocity_X_Max = 1.5f, float __Velocity_Y_Max = 1.5f, float __Omega_Max = 3.0f, float __Steer_Power_Ratio = 0.5);

    inline Enum_Chassis_Control_Type Get_Chassis_Control_Type();
    inline float Get_Velocity_X_Max();
    inline float Get_Velocity_Y_Max();
    inline float Get_Omega_Max();
    inline float Get_Now_Power();
    inline float Get_Now_Steer_Power();
    inline float Get_Target_Steer_Power();
    inline float Get_Now_Wheel_Power();
    inline float Get_Target_Wheel_Power();
    inline float Get_Target_Velocity_X();
    inline float Get_Target_Velocity_Y();
    inline float Get_Target_Omega();
    inline float Get_Spin_Omega();
    inline float Get_Relative_Angle();

    inline void Set_Chassis_Control_Type(Enum_Chassis_Control_Type __Chassis_Control_Type);
    inline void Set_Target_Velocity_X(float __Target_Velocity_X);
    inline void Set_Target_Velocity_Y(float __Target_Velocity_Y);
    inline void Set_Target_Omega(float __Target_Omega);
    inline void Set_Target_Drive_Omega(float __Target_Drive_Omega);
    inline void Set_Now_Velocity_X(float __Now_Velocity_X);
    inline void Set_Now_Velocity_Y(float __Now_Velocity_Y);
    inline void Set_Now_Omega(float __Now_Omega);
    inline void Set_Relative_Angle(float __Relative_Angle);

    inline void Set_Velocity_Y_Max(float __Velocity_Y_Max);
    inline void Set_Velocity_X_Max(float __Velocity_X_Max);

    void TIM_Calculate_PeriodElapsedCallback(Enum_Sprint_Status __Sprint_Status);

protected:
    // 初始化相关常量

    // 速度X限制
    float Velocity_X_Max=4.0f;
    // 速度Y限制
    float Velocity_Y_Max=4.0f;
    // 角速度限制
    float Omega_Max = 2.0f;
    // 舵向电机功率上限比率
    float Steer_Power_Ratio = 0.5f;
    // 底盘小陀螺模式角速度
    float Spin_Omega = 10.0f;
    // 常量


    // 电机理论上最大输出
    float Steer_Max_Output = 30000.0f;
    float Wheel_Max_Output = 16384.0f;

    // 内部变量
    float Relative_Angle = 0.0f;

    // 舵向电机目标值
    float Target_Steer_Angle[STEERING_WHEEL_NUM];
    // 驱动电机目标值
    float Target_Wheel_Omega[STEERING_WHEEL_NUM];
    // 驱动电机扭矩
    float Target_Wheel_Torque[STEERING_WHEEL_NUM];

    // 解算原点相对三角形质心的偏移(m)(初始化时由ROT_CENTER_X/Y写入，历史命名沿用Com_Offset)
    float Com_Offset_X = 0.0f;
    float Com_Offset_Y = 0.0f;
    // 各轮静态垂直载荷(N)：三秤标定值或均载回退
    float Wheel_Static_Load_N[STEERING_WHEEL_NUM];
    // 逐轮摩擦系数：宏给初值，标定期可在OZONE在线修改
    float Wheel_Traction_MU[STEERING_WHEEL_NUM];
    // 三个舵轮相对质心的安装位置(m)，x左正/y前正
    float Wheel_Pos_X[STEERING_WHEEL_NUM];
    float Wheel_Pos_Y[STEERING_WHEEL_NUM];
    // 驱动轮滚动方向符号(+1/-1)，由机械安装决定，首次通电逐个核对
    float Wheel_Roll_Sign[STEERING_WHEEL_NUM];

    // 读变量

    // 当前总功率
    float Now_Power = 0.0f;
    // 当前舵向电机功率
    float Now_Steer_Power = 0.0f;
    // 可使用的舵向电机功率
    float Target_Steer_Power = 0.0f;
    // 当前轮向电机功率
    float Now_Wheel_Power = 0.0f;
    // 可使用的轮向电机功率
    float Target_Wheel_Power = 0.0f;

    // 写变量

    // 读写变量

    // 底盘控制方法
    Enum_Chassis_Control_Type Chassis_Control_Type = Chassis_Control_Type_DISABLE;
    // 目标速度X
    float Target_Velocity_X = 0.0f;
    // 目标速度Y
    float Target_Velocity_Y = 0.0f;
    // 目标角速度
    float Target_Omega = 0.0f;
    // 当前速度X
    float Now_Velocity_X = 0.0f;
    // 当前速度Y
    float Now_Velocity_Y = 0.0f;
    // 当前角速度
    float Now_Omega = 0.0f;
    // 里程计正解算的角速度(诊断与IMU掉线回退用)
    float Now_Omega_Odometry = 0.0f;
    // 整车静止标志(1=三轮线速均<CHASSIS_STILL_WHEEL_V且连续保持100ms)
    // 在Chassis_Speed_Estimate内更新，陀螺零偏学习与偏航环冻结共用
    uint8_t Chassis_Still = 0;
    // 静止判定保持计数(2ms tick)
    uint16_t Chassis_Still_Cnt = 0;
    // ===== 直行航向保持外环（参数见本文件 YAW_HOLD_* 宏）=====
    // 陀螺积分航向角(rad，连续不卷绕)，只用于航向保持
    float Chassis_Yaw_Angle = 0.0f;
    // 本周期实际生效的wz目标(斜坡输出+航向保持)，舵向逆解与wz环共用，保证两者一致
    float Omega_Target_Effective = 0.0f;
    // 直行航向保持状态机(基准跟随/冻结 + 死区 + 变化率限幅)
    Class_FSM_Chassis_Yaw_Hold Yaw_Hold;
    // 陀螺yaw零偏在线估计：仅车体真静止(Chassis_Still)时缓慢跟随，抵消温漂
    float Gyro_Yaw_Bias = 0.0f;
    // 直驱下的目标角速度
    float Target_Drive_Omega = 0.0f;

    // 内部函数
    void Speed_Resolution();

    void Set_Chassis_Kalman_Measure(float value1, float value2, float value3, float value4, float value5, float value6);
    void Chassis_Speed_Estimate();
    void Stree_Angle_Resolution();
    void Force_Speed_Resolution();

#if CHASSIS_B0_CALIB
    // b0标定开环力注入: 2ms周期调用, 激活时覆盖三通道力为标定恒力（见docs/ladrc-whitepaper.md 5.3节）
    void B0_Calib_Inject(float *fx, float *fy, float *tq);
#endif

    Class_PID PID_Omega;
    Class_LADRC LADRC_Omega;
    Class_PID PID_Velocity_X;

    // 底盘速度x LADRC, 一阶对象, 输出摩擦力（与PID_Velocity_X并列, 由CHASSIS_LOOP_LADRC二选一）
    Class_LADRC LADRC_Velocity_X;
    Class_PID PID_Velocity_Y;
    // 底盘速度y LADRC, 一阶对象, 输出摩擦力（与PID_Velocity_Y并列, 由CHASSIS_LOOP_LADRC二选一）
    Class_LADRC LADRC_Velocity_Y;

    // 轮向滚阻前馈(轮端N·m)：滚阻系数约0.031，按三秤静载分摊到三轮，
    // 用于抵消纯P速度环的稳态下垂
    float Dynamic_Resistance_Wheel_Current[STEERING_WHEEL_NUM] = {0.30f,
                                                                  0.22f,
                                                                  0.21f};
    // 轮向电机摩擦阻力连续化的角速度阈值
    float Wheel_Resistance_Omega_Threshold = 1.0f;
    // 防单轮超速系数(N·m per rad/s)：实测轮速超目标时按此系数回拉轮端扭矩，
    // 抑制打滑/架空时的单轮飞转（0=关闭）。0.02时超速30rad/s约产生0.6N·m回拉
    float Wheel_Speed_Limit_Factor = 0.02f;
    // 超速切断裕度(rad/s)：实测超目标该值以上且同向时，直接取消该轮驱动力矩
    float WHEEL_OVERSPEED_MARGIN = 3.0f;

#if CHASSIS_B0_CALIB
    // b0标定状态（OZONE观察: Trigger置1启动; State 0空闲/1预稳/2施力/3完成; Est为b0估计结果）
    volatile float B0_Calib_Trigger = 0.0f;
    volatile float B0_Calib_State = 0.0f;
    volatile float B0_Calib_Est = 0.0f;    // b0估计 = A0/B0_CALIB_FORCE
    volatile float B0_Calib_A0 = 0.0f;     // 最小二乘拟合的速度斜率 m/s^2
    volatile float B0_Calib_Samples = 0.0f; // 采样窗内有效样本数
    float calib_t = 0.0f;
    float calib_sum_t = 0.0f, calib_sum_v = 0.0f, calib_sum_tt = 0.0f, calib_sum_tv = 0.0f;
    uint32_t calib_n = 0;
#endif

    KalmanFilter_t Chassis_Speed_Kalman;
};

/**
 * @brief 获取底盘控制方法
 *
 * @return Enum_Chassis_Control_Type 底盘控制方法
 */
Enum_Chassis_Control_Type Class_Steering_Wheel_Chassis::Get_Chassis_Control_Type()
{
    return (Chassis_Control_Type);
}

/**
 * @brief 获取速度X限制
 *
 * @return float 速度X限制
 */
float Class_Steering_Wheel_Chassis::Get_Velocity_X_Max()
{
    return (Velocity_X_Max);
}

/**
 * @brief 获取速度Y限制
 *
 * @return float 速度Y限制
 */
float Class_Steering_Wheel_Chassis::Get_Velocity_Y_Max()
{
    return (Velocity_Y_Max);
}

/**
 * @brief 获取角速度限制
 *
 * @return float 角速度限制
 */
float Class_Steering_Wheel_Chassis::Get_Omega_Max()
{
    return (Omega_Max);
}

/**
 * @brief 获取目标速度X
 *
 * @return float 目标速度X
 */
float Class_Steering_Wheel_Chassis::Get_Target_Velocity_X()
{
    return (Target_Velocity_X);
}

/**
 * @brief 获取目标速度Y
 *
 * @return float 目标速度Y
 */
float Class_Steering_Wheel_Chassis::Get_Target_Velocity_Y()
{
    return (Target_Velocity_Y);
}

/**
 * @brief 获取目标角速度
 *
 * @return float 目标角速度
 */
float Class_Steering_Wheel_Chassis::Get_Target_Omega()
{
    return (Target_Omega);
}


/**
 * @brief 获取小陀螺角速度
 *
 * @return float 小陀螺角速度
 */
float Class_Steering_Wheel_Chassis::Get_Spin_Omega()
{
    return (Spin_Omega);
}

/**
 * @brief 获取当前电机功率
 *
 * @return float 当前电机功率
 */
float Class_Steering_Wheel_Chassis::Get_Now_Power()
{
    return (Now_Power);
}

/**
 * @brief 获取当前舵向电机功率
 *
 * @return float 当前舵向电机功率
 */
float Class_Steering_Wheel_Chassis::Get_Now_Steer_Power()
{
    return (Now_Steer_Power);
}

/**
 * @brief 获取可使用的舵向电机功率
 *
 * @return float 当前舵向电机功率
 */
float Class_Steering_Wheel_Chassis::Get_Target_Steer_Power()
{
    return (Target_Steer_Power);
}

/**
 * @brief 获取当前轮向电机功率
 *
 * @return float 当前轮向电机功率
 */
float Class_Steering_Wheel_Chassis::Get_Now_Wheel_Power()
{
    return (Now_Wheel_Power);
}

/**
 * @brief 获取可使用的轮向电机功率
 *
 * @return float 当前轮向电机功率
 */
float Class_Steering_Wheel_Chassis::Get_Target_Wheel_Power()
{
    return (Target_Wheel_Power);
}

float Class_Steering_Wheel_Chassis::Get_Relative_Angle()
{
    return (Relative_Angle);
}
/**
 * @brief 设定底盘控制方法
 *
 * @param __Chassis_Control_Type 底盘控制方法
 */
void Class_Steering_Wheel_Chassis::Set_Chassis_Control_Type(Enum_Chassis_Control_Type __Chassis_Control_Type)
{
    Chassis_Control_Type = __Chassis_Control_Type;
}

/**
 * @brief 设定目标速度X
 *
 * @param __Target_Velocity_X 目标速度X
 */
void Class_Steering_Wheel_Chassis::Set_Target_Velocity_X(float __Target_Velocity_X)
{
    Target_Velocity_X = __Target_Velocity_X;
}

/**
 * @brief 设定目标速度Y
 *
 * @param __Target_Velocity_Y 目标速度Y
 */
void Class_Steering_Wheel_Chassis::Set_Target_Velocity_Y(float __Target_Velocity_Y)
{
    Target_Velocity_Y = __Target_Velocity_Y;
}

/**
 * @brief 设定目标角速度
 *
 * @param __Target_Omega 目标角速度
 */
void Class_Steering_Wheel_Chassis::Set_Target_Omega(float __Target_Omega)
{
    Target_Omega = __Target_Omega;
}

/**
 * @brief 设定目标直驱角速度
 *
 * @param __Target_Drive_Omega 目标直驱角速度
 */
void Class_Steering_Wheel_Chassis::Set_Target_Drive_Omega(float __Target_Drive_Omega)
{
    Target_Drive_Omega = __Target_Drive_Omega;
}

/**
 * @brief 设定当前速度X
 *
 * @param __Now_Velocity_X 当前速度X
 */
void Class_Steering_Wheel_Chassis::Set_Now_Velocity_X(float __Now_Velocity_X)
{
    Now_Velocity_X = __Now_Velocity_X;
}

/**
 * @brief 设定当前速度Y
 *
 * @param __Now_Velocity_Y 当前速度Y
 */
void Class_Steering_Wheel_Chassis::Set_Now_Velocity_Y(float __Now_Velocity_Y)
{
    Now_Velocity_Y = __Now_Velocity_Y;
}

/**
 * @brief 设定当前角速度
 *
 * @param __Now_Omega 当前角速度
 */
void Class_Steering_Wheel_Chassis::Set_Now_Omega(float __Velocity_Y_Max)
{
    Now_Omega = __Velocity_Y_Max;
}

/**
 * @brief 设定当前最大X速度
 *
 * @param __Velocity_Y_Max 输入
 */
void Class_Steering_Wheel_Chassis::Set_Velocity_Y_Max(float __Velocity_Y_Max)
{
    Velocity_Y_Max = __Velocity_Y_Max;
}

/**
 * @brief 设定当前最大Y速度
 *
 * @param __Velocity_X_Max 输入
 */
void Class_Steering_Wheel_Chassis::Set_Velocity_X_Max(float __Velocity_X_Max)
{
    Velocity_X_Max = __Velocity_X_Max;
}

void Class_Steering_Wheel_Chassis::Set_Relative_Angle(float __Relative_Angle)
{
    Relative_Angle = __Relative_Angle;
}
#endif

/************************ COPYRIGHT(C) USTC-ROBOWALKER **************************/
