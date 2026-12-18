/**
 * @file crt_chassis.h
 * @author cjw by wanghongxi
 * @brief 底盘
 * @version 0.1
 * @date 2025-07-01 0.1 26赛季定稿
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
// 全部开关：1=启用，0=关闭
#define CHASSIS_WHEEL_CMD_MUTE 0        // 行进轮输出恒为0（只调舵向时用）
#define CHASSIS_BYPASS_KALMAN 1         // 1=轮速里程计，0=卡尔曼融合
#define CHASSIS_GRAVITY_FF 1            // IMU姿态重力前馈
#define CHASSIS_SLOPE_LOAD_SHIFT 0      // 坡道法向载荷重分配
#define CHASSIS_POWER_TRACE 0           // 功率插桩（jt_pow_buf）
#define CHASSIS_VOFA_TEST 1             // VOFA+ JustFloat，UART7
#define CHASSIS_DBG_EXPORT 1            // SWD调试快照 dbg_ext
#define CHASSIS_WIGGLE_BREAKAWAY 0      // 坡道堵转破锚摆振
#define CHASSIS_IMU_STALL_GUARD 0       // IMU打滑守卫
#define CHASSIS_LOCK_BRAKE_FSM 1        // 静止自锁（Y形刹车）
#define CHASSIS_DISABLE_FEEDFORWARD 1   // 1=禁用防超速阻尼与滚阻前馈
#define CHASSIS_WHEEL_NOTCH 0           // 轮速29Hz陷波
#define CHASSIS_TC 1                    // 牵引力控制（打滑收缩摩擦圆）
#define CHASSIS_FRICTION_CIRCLE_LAT 0   // 转位摩擦圆侧向预算
#define CHASSIS_LOOP_LADRC 1            // 1=三环LADRC，0=PID
#define CHASSIS_WZ_GYRO 1               // 1=陀螺yaw，0=里程计；IMU掉线自动回退
#define CHASSIS_GYRO_YAW_SCALE 0.9778f  // 陀螺yaw刻度系数
#define CHASSIS_B0_CALIB 0              // b0开环标定（OZONE触发）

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

// ==================== 三舵轮几何与估计参数 ====================
#define STEERING_WHEEL_NUM 3        // 舵轮数量

// 阻尼最小二乘 λ：抑制 Fx 与 Wz 的耦合自激
#define FORCE_ALLOC_DAMP_LAMBDA 0.39f
// 速度估计ω列的特征长度(m)：把力矩项归一到与力行同量级
#define SPEED_EST_OMEGA_LEN 0.30f
// 整车静止判据(m/s)：三轮线速均低于此值并持续100ms
#define CHASSIS_STILL_WHEEL_V   0.03f

// ===== 直行航向保持（Class_FSM_Chassis_Yaw_Hold）=====
#define YAW_HOLD_KP        7.0f    // 航向误差→wz目标(1/s)
#define YAW_HOLD_WZ_MAX    0.8f    // 外环wz限幅(rad/s)
#define YAW_HOLD_CMD_W     0.05f   // 低于此转向指令视为不想转
#define YAW_HOLD_CMD_V     0.20f   // 低于此平移指令视为没在走
#define YAW_HOLD_WZ_SLEW   0.03f   // wz目标每2ms最大变化(rad/s)
#define YAW_HOLD_DB        0.008f  // 航向误差死区(rad)

// ===== 转位削力：舵向未转正前按误差比例收力 =====
#define STEER_TURN_E0    0.25f       // 小于此误差输出全力(rad)
#define STEER_TURN_E1    0.60f       // 大于此误差输出最小力(rad)
#define STEER_TURN_SMIN  0.10f       // 静止时的最小力比例（防舵轴被地面反扭矩拖抖）
// 行驶中的最小力比例：轮子在滚、地面侧向拖拽小，可用更高下限缩短"没力"窗口；
// 按实际车速在 V0~V1 之间线性插值
#define STEER_TURN_SMIN_HI  0.45f
#define STEER_TURN_SMIN_V0  0.20f
#define STEER_TURN_SMIN_V1  0.60f
#define STEER_TURN_RATE_DOWN  30.0f  // 力比例下降速率(1/s)
#define STEER_TURN_RATE_UP    50.0f  // 力比例上升速率(1/s)
#define STEER_OUT_SLEW     3000.0f   // 舵向PID输出每2ms最大变化
#define STEER_FLIP_HYST    0.20f     // 180°翻转滞回(rad)

// ===== 前舵静摩擦前馈与堵转保护 =====
#define STEER_FF_TORQUE    1.5f    // 前馈扭矩(N·m)
#define STEER_FF_ON        0.05f   // 误差大于此值施加
#define STEER_FF_OFF       0.01f   // 误差小于此值撤除
#define STEER_STALL_ERR          0.06f   // 堵转判据：角度误差(rad)
#define STEER_STALL_OMEGA        0.30f   // 堵转判据：转速(rad/s)
#define STEER_STALL_CYCLES       500u   // 堵转确认周期数(2ms)
#define STEER_STALL_TORQUE_RATIO 0.25f   // 堵转后扭矩保留比例
#define STEER_DM_TORQUE_SLEW  0.5f   // DM扭矩变化率(N·m/2ms)
#define STEER_DM_OMEGA_SLEW   0.10f  // DM目标速度斜率(rad/s per 2ms)
#define WHEEL_RADIUS_M     0.06f    // 驱动轮半径(m)

// 摩擦圆侧向预算（CHASSIS_FRICTION_CIRCLE_LAT=1）
#define CHASSIS_SLIP_ANGLE_SAT   0.12f   // 侧偏饱和角(rad)
#define CHASSIS_LAT_BUDGET_V_MIN 0.20f   // 启用轮速下限(m/s)

// 牵引力控制（打滑收缩摩擦圆）
#define CHASSIS_TC_SLIP_V    0.20f   // 打滑阈值(m/s)
#define CHASSIS_TC_VK        0.35f   // 阈值随轮面速度缩放
#define CHASSIS_TC_GAIN      8.0f    // 收缩增益(1/(m/s))
#define CHASSIS_TC_DELTA_MAX 0.20f   // 仅舵向误差小于此值才判纵向打滑(rad)
#define CHASSIS_TC_CMD_V_MIN 0.15f   // 低于此平移指令TC退出

// IMU打滑守卫（CHASSIS_IMU_STALL_GUARD=1）
#define STALL_GUARD_V_BODY      (0.10f)  // 车没动阈值(m/s)
#define STALL_GUARD_EXIT_V      (0.15f)  // 破锚退出阈值(m/s)
#define STALL_GUARD_V_SPIN      (0.30f)  // 空转判据(m/s)
#define STALL_GUARD_OMEGA_MAX   (0.5f)   // 偏航上限(rad/s)
#define STALL_GUARD_CMD_V_MIN   (0.15f)  // 驱动意图下限(m/s)
#define STALL_GUARD_CONFIRM_T   (300.0f) // 确认时间(ms)
#define STALL_GUARD_ACTIVE_T    (2000.0f)// 最长守卫时间(ms)
#define STALL_GUARD_COOLDOWN_T  (500.0f) // 冷却时间(ms)
#define STALL_GUARD_F_LIM_KEEP  (0.15f)  // 空转轮摩擦圆保留比例
#define STALL_GUARD_VEL_LEAK    (3.0f)   // 漏积分泄漏系数(1/s)

// 行进轮功率与目标速度上限（仅行进轮计入功率）
#define CHASSIS_DRIVE_POWER_LIMIT 50.0f // 功率上限(W)，也是超电离线回退值
#define CHASSIS_TARGET_V_50W     1.3f   // 50W下的平移目标上限(m/s)
#define CHASSIS_TARGET_V_P_FULL  200.0f // 达到平移极速所需功率(W)
#define CHASSIS_TARGET_V_MAX     3.0f   // 平移极速(m/s)

// 力/力矩限幅与功率预算对齐：机械功率 P≈F·v，按当前车速把需求压到可落地范围，
// 避免把远超预算的需求丢给力分配（需求贴摩擦圆会扭曲合力方向）
#define CHASSIS_FORCE_CAP_MAX     170.0f // 最大力限幅(N)，与总摩擦圆匹配
#define CHASSIS_FORCE_CAP_MIN     40.0f  // 最小力限幅(N)，保低速加速与跟踪
#define CHASSIS_TORQUE_CAP_MAX    49.0f  // 最大力矩限幅(N·m)
#define CHASSIS_TORQUE_CAP_MIN    12.0f  // 最小力矩限幅(N·m)
#define CHASSIS_CAP_V_FLOOR       0.40f  // 计算力限幅时的速度下限(m/s)，避免除零
#define CHASSIS_CAP_W_FLOOR       0.50f  // 计算力矩限幅时的角速度下限(rad/s)
#define CHASSIS_CAP_LPF           0.02f  // 限幅用速度的低通系数(≈0.1s)

// b0标定参数：恒力(N)、采样窗速度(m/s)、最长施力时间(s)
#define B0_CALIB_FORCE    30.0f
#define B0_CALIB_V_START  0.10f
#define B0_CALIB_V_END    0.80f
#define B0_CALIB_T_MAX    1.50f

// 等腰三角形尺寸(m)：底边532mm、高449mm
#define TRI_BASE_M    0.532f
#define TRI_HEIGHT_M  0.449f

// 轮心相对三角形质心的坐标(m)，x向左、y向前；质心在后轮轴前方 高/3
#define POS_FRONT_FWD  ( TRI_HEIGHT_M * 2.0f / 3.0f)
#define POS_REAR_FWD   (-TRI_HEIGHT_M / 3.0f)
#define POS_REAR_LAT   ( TRI_BASE_M / 2.0f)

// 三秤实测轮载(kg)：M0前轮、M1左后、M2右后
#define COM_CALIB_M0    16.003f
#define COM_CALIB_M1    6.167f
#define COM_CALIB_M2    4.630f
#define COM_MASS_SUM    (COM_CALIB_M0 + COM_CALIB_M1 + COM_CALIB_M2)

// 解算旋转中心：前舵轴线正后方214mm（云台），逆解/正解/力分配共用
#define ROT_CENTER_BEHIND_FRONT_M  0.214f
#define ROT_CENTER_X   0.0f
#define ROT_CENTER_Y   (POS_FRONT_FWD - ROT_CENTER_BEHIND_FRONT_M)

// 整车参数：质量(kg)、IMU零偏(度)、质心高度(m)、逐轮摩擦系数
#define CHASSIS_TOTAL_MASS  26.8f
#define IMU_ROLL_OFFSET_DEG   ( -1.27f)   // 俯仰零偏
#define IMU_PITCH_OFFSET_DEG  ( -3.19f)   // 侧倾零偏，左倾为正
#define CHASSIS_COM_HEIGHT_M  0.139f
#define TRACTION_MU_0    0.50f
#define TRACTION_MU_1    0.55f
#define TRACTION_MU_2    0.55f

// Y形自锁舵向角(rad)与停稳阈值
#define LOCK_ANGLE_0   0.0f
#define LOCK_ANGLE_1   ( 2.0f * PI / 3.0f)
#define LOCK_ANGLE_2   (-2.0f * PI / 3.0f)
#define LOCK_SETTLE_V   0.15f   // 平动停稳(m/s)
#define LOCK_SETTLE_W   0.30f   // 旋转停稳(rad/s)

#define PI 3.141593f
#define M3508_REDUCTION_RATIO 15.76f     // M3508 减速比

/* ==================== 0 组（前轮）硬件替换 ==================== */
#define FRONT_WHEEL_REDUCTION_RATIO 17.203f  // 前轮3508减速比
#define FRONT_WHEEL_RADIUS_M 0.07f           // 前轮半径(m)
// DM2325（CAN ID 0x04，Master 0x204）协议量程
#define FRONT_DM2325_OMEGA_MAX 30.0f
#define FRONT_DM2325_TORQUE_MAX 10.0f
#define FRONT_DM2325_ANGLE_MAX PI

/* Exported types ----------------------------------------------------------*/
// IMU 离心补偿偏移(m)：H7_Offset = −r（r 为解算旋转中心相对 IMU 的位移），
// 由迷你主机经 CAN 在线写入（ita_chariot 回调）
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

// ===== 坡道堵转破锚摆振（CHASSIS_WIGGLE_BREAKAWAY）=====
#define WIGGLE_FLIM_RATIO       (0.95f)   // 力分配贴圆判据比例
#define WIGGLE_OMEGA_SUM_MAX    (6.0f)    // 三轮角速度之和上限(rad/s)
#define WIGGLE_V_BODY_MAX       (0.05f)   // 车体速度模上限(m/s)
#define WIGGLE_CMD_VY_MIN       (0.10f)   // 驱动意图下限(m/s)
#define WIGGLE_DETECT_TIME_MS   (300.0f)  // 堵转确认时间(ms)
#define WIGGLE_AMP              (4.00f)   // X向摆振幅值(m/s)
#define WIGGLE_FREQ             (0.5f)    // 摆振频率(Hz)
#define WIGGLE_TIMEOUT_MS       (3000.0f) // 单次摆振最长时间(ms)
#define WIGGLE_EXIT_V           (0.10f)   // 破锚判据：目标方向投影(m/s)
#define WIGGLE_COOLDOWN_MS      (1000.0f) // 冷却时间(ms)

enum Enum_Wiggle_Status : uint8_t
{
    Wiggle_Status_IDLE = 0,     //监测态：四判据持续检测
    Wiggle_Status_ACTIVE,       //摆振态：X向方波注入强制转位
    Wiggle_Status_COOLDOWN,     //冷却态：输出归零
};

/**
 * @brief 坡道堵转破锚摆振状态机
 * 堵转时模型摩擦圆低于真实静摩擦，用X向速度方波强制舵向转位来破锚。
 * 用法：每周期 Update() 取注入量叠加到 steer_vx；功率限制写回后 Feed_Force()。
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
    // 检测保持计数(2ms tick): 监测态连续满足堵转四判据的周期数, 断开即清零
    uint16_t Detect_Cnt = 0;

    // 当前X向摆振注入量(m/s)
    float Wiggle_Vx = 0.0f;

    // 力数据缓存(上一控制周期): 功率限制后轮端力之和 / 力分配钳位后需求之和
    float Fout_Sum_Last = 0.0f;
    float Fcmd_Sum_Last = 0.0f;
    float Flim_Sum_Last = 0.0f;
    // 全局节拍：方波相位基准，保证 ±AMP 严格交替
    uint32_t Global_Tick = 0;

    // 本周期输入缓存(Update入参, 状态转移逻辑使用)
    float Wheel_Omega_Sum = 0.0f;   //三轮角速度绝对值之和(rad/s)
    float Now_Vx = 0.0f;            //车体实际Vx(m/s)
    float Now_Vy = 0.0f;            //车体实际Vy(m/s)
    float Tgt_Vx = 0.0f;            //斜坡后目标Vx(m/s)
    float Tgt_Vy = 0.0f;            //斜坡后目标Vy(m/s)

};

// ===== 静止自锁（Y形刹车）=====
#define LOCK_STICK_RELEASE_TH   (0.05f)  // 三轴目标均低于此视为松杆
#define LOCK_DELAY_MS           (500.0f) // 停稳后到转Y形的等待时间(ms)

enum Enum_Lock_Brake_Status : uint8_t
{
    Lock_Brake_Status_NORMAL = 0,     //正常遥控
    Lock_Brake_Status_FREEZE,         //松杆冻结：舵向锁存，沿轮面刹停
    Lock_Brake_Status_SETTLE_WAIT,    //停稳计时
    Lock_Brake_Status_LOCKED,         //Y形自锁
};

/**
 * @brief 静止自锁状态机
 * 判定（松杆/停稳/计时）在此，执行动作（舵向冻结/转Y形/清轮速）由
 * Stree_Angle_Resolution 按状态完成。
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

};

// ===== IMU 打滑守卫（参数见上方 STALL_GUARD_*）=====

enum Enum_Stall_Guard_Status : uint8_t
{
    Stall_Guard_Status_IDLE = 0,     //监测态
    Stall_Guard_Status_ACTIVE,       //守卫态：收缩空转轮摩擦圆 + 清速度环积分
    Stall_Guard_Status_COOLDOWN,     //冷却态
};

/**
 * @brief IMU 打滑守卫状态机
 * 用IMU加速度去重力 + 漏极积分独立估计车速，识别"轮在转但车没动"的纯打滑。
 * 用法：Force_Speed_Resolution 在控制器计算前 Update；失能时 Reset。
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

    // 每2ms调用：更新速度估计并推进状态机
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
    // IMU积分速度估计(m/s)，仅作打滑判定
    float V_Est_Fwd = 0.0f;         //前向(车体+Y)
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

};

// ===== 直行航向保持（参数见上方 YAW_HOLD_*）=====

enum Enum_Yaw_Hold_Status : uint8_t
{
    Yaw_Hold_Status_IDLE = 0,   //非保持态：基准跟随当前航向
    Yaw_Hold_Status_HOLD,       //保持态：基准冻结，wz = Kp×(基准−当前)
};

/**
 * @brief 直行航向保持状态机
 * 有平移指令且无转向指令时冻结航向基准，用航向误差生成wz目标。
 * 非保持态基准持续跟随当前航向，避免起步甩尾被锁成目标。
 * 用法：Chassis_Speed_Estimate 末尾调用 Update()，返回值写入 Omega_Target_Effective。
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
    // 速度反馈一阶低通状态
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
    // 偏航反馈滤波（当前未使用）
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
    // 每轮轮径(m)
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

    // 速度单位：平移 m/s，角速度 rad/s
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

    // 解算原点相对三角形质心的偏移(m)，由 ROT_CENTER_* 写入
    float Com_Offset_X = 0.0f;
    float Com_Offset_Y = 0.0f;
    // 各轮静态垂直载荷(N)
    float Wheel_Static_Load_N[STEERING_WHEEL_NUM];
    // 逐轮摩擦系数
    float Wheel_Traction_MU[STEERING_WHEEL_NUM];
    // 舵轮安装位置(m)，x左正/y前正
    float Wheel_Pos_X[STEERING_WHEEL_NUM];
    float Wheel_Pos_Y[STEERING_WHEEL_NUM];
    // 驱动轮滚动方向符号(+1/-1)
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
    // 整车静止标志(三轮线速<CHASSIS_STILL_WHEEL_V持续100ms)
    uint8_t Chassis_Still = 0;
    // 静止判定保持计数(2ms)
    uint16_t Chassis_Still_Cnt = 0;
    // ===== 直行航向保持外环（参数见 YAW_HOLD_*）=====
    // 陀螺积分航向角(rad)
    float Chassis_Yaw_Angle = 0.0f;
    // 本周期生效的wz目标(斜坡+航向保持)，舵向逆解与wz环共用
    float Omega_Target_Effective = 0.0f;
    // 航向保持状态机
    Class_FSM_Chassis_Yaw_Hold Yaw_Hold;
    // 陀螺yaw零偏在线估计(仅静止时学习)
    float Gyro_Yaw_Bias = 0.0f;
    // 直驱下的目标角速度
    float Target_Drive_Omega = 0.0f;

    // 内部函数
    void Set_Chassis_Kalman_Measure(float value1, float value2, float value3, float value4, float value5, float value6);
    void Chassis_Speed_Estimate();
    void Stree_Angle_Resolution();
    void Force_Speed_Resolution();

#if CHASSIS_B0_CALIB
    // b0标定：开环恒力注入（覆盖三通道力）
    void B0_Calib_Inject(float *fx, float *fy, float *tq);
#endif

    Class_PID PID_Omega;
    Class_LADRC LADRC_Omega;
    Class_PID PID_Velocity_X;

    // 速度X环 LADRC（与 PID_Velocity_X 二选一）
    Class_LADRC LADRC_Velocity_X;
    Class_PID PID_Velocity_Y;
    // 速度Y环 LADRC（与 PID_Velocity_Y 二选一）
    Class_LADRC LADRC_Velocity_Y;

    // 滚阻前馈(轮端N·m)，按静载分摊
    float Dynamic_Resistance_Wheel_Current[STEERING_WHEEL_NUM] = {0.30f,
                                                                  0.22f,
                                                                  0.21f};
    // 滚阻前馈启用的轮速阈值(rad/s)
    float Wheel_Resistance_Omega_Threshold = 1.0f;
    // 速度误差回拉系数(N·m per rad/s)
    float Wheel_Speed_Limit_Factor = 0.02f;
    // 超速切断裕度(rad/s)
    float WHEEL_OVERSPEED_MARGIN = 3.0f;

#if CHASSIS_B0_CALIB
    // b0标定状态（OZONE观察：Trigger置1启动，State 0空闲/1预稳/2施力/3完成）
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
void Class_Steering_Wheel_Chassis::Set_Now_Omega(float __Now_Omega)
{
    Now_Omega = __Now_Omega;
}

/**
 * @brief 设定最大Y速度
 *
 * @param __Velocity_Y_Max 最大Y速度
 */
void Class_Steering_Wheel_Chassis::Set_Velocity_Y_Max(float __Velocity_Y_Max)
{
    Velocity_Y_Max = __Velocity_Y_Max;
}

/**
 * @brief 设定最大X速度
 *
 * @param __Velocity_X_Max 最大X速度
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
