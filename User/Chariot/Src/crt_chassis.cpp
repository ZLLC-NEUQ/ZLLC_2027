/**
 * @file crt_chassis.cpp
 * @author cjw
 * @brief 底盘
 * @version 0.1
 * @date 2025-07-1 0.1 26赛季定稿
 *
 * @copyright ZLLC 2026
 *
 */

/**
 * @brief 轮组编号（俯视，图中上方为车头）
 *        [0]          前轮，居中
 *   [1]     [2]       [1]左后轮  [2]右后轮
 */

/* Includes ----------------------------------------------------------------*/

#include "crt_chassis.h"
#include "dvc_performance.h"
#include "buzzer.h"
#include "drv_math.h"
#include "config.h"
#include "usart.h"
#include <string.h>

/* Private macros ----------------------------------------------------------*/
// 功能开关统一在 crt_chassis.h 顶部定义（1=启用，0=关闭）
/* Private types -----------------------------------------------------------*/

/* Private variables -------------------------------------------------------*/

/* Private function declarations -------------------------------------------*/

#if CHASSIS_POWER_TRACE
/* 功率测试插桩：|原始目标Vx|>0.2 触发，录满即停；8通道×JT_POW_LEN，2ms采样，默认12s
 * 内存占用 = 8×JT_POW_LEN×4 字节，链接RAM不足时调小
 * 通道：[0]斜坡后Vx [1]原始Vx [2]实际Vx [3]理论总功率W [4]前轮理论功率W
 *       [5]前轮限制前电流 [6]前轮限制后电流 [7]前轮轮轴角速度 */
#define JT_POW_LEN 6000
float jt_pow_buf[8][JT_POW_LEN];
uint32_t jt_pow_idx = 0;
uint8_t jt_pow_full = 0;
#endif

#if CHASSIS_VOFA_TEST
/* VOFA+ JustFloat流(UART7, 921600, 8N1)：每2ms一帧
 * 帧=33通道float32小端+帧尾{00,00,80,7F}，共136B；双缓冲交替，发送期间不改写
 * 通道：[0]时间s [1]目标Vx [2]实际Vx [3]目标Vy [4]实际Vy [5]目标Omega [6]实际Omega
 *       [7..9]舵向角a0..a2(rad) [10..12]轮轴角速度(rad/s) [13..15]力分配需求N
 *       [16]行进轮理论功率和W [17]功率收缩系数 [18..20]限制后轮端力N(车体系，正=沿舵向推车)
 *       [21]超电实测功率W [22..24]转子扭矩反馈N·m [25]摆振状态 [26]摆振注入量m/s
 *       [27]守卫状态 [28]守卫前向速度估计 [29]侧向速度估计 [30..32]逐轮守卫收缩因子
 *       LADRC验证期(CHASSIS_LOOP_LADRC=1)追加:
 *       [33]LADRC输出力N [34]z1观测速度m/s [35]z2总扰动m/s^2 */

// LADRC验证期多3通道: 帧长136B→148B, 921600baud下1.61ms/帧 < 2ms周期, 仍可满速发送
#if CHASSIS_LOOP_LADRC
#define VOFA_CH_NUM 36
#else
#define VOFA_CH_NUM 33
#endif
#define VOFA_FRAME_LEN (VOFA_CH_NUM * 4 + 4)
static uint8_t vofa_frame[2][VOFA_FRAME_LEN];
static float vofa_ch[VOFA_CH_NUM];
static uint8_t vofa_sel = 0;
static float vofa_t = 0.0f;
#endif

#if CHASSIS_DBG_EXPORT
/* 扩展调试通道：仅把数值写到 RAM，由 OpenOCD 经 SWD 读取（不占 UART 带宽，
 * 因此通道数不受 JustFloat 帧长限制）。采集脚本：Tools/openocd_sample.py
 * 通道：[0]Y速度环输出力N [1]横摆力矩
 *       [2..4]原始目标Vx/Vy/Wz(斜坡前，与遥控指令对应)
 *       [5..7]舵向目标角a0..a2(rad) [8..10]目标轮速rad/s [11]当前功率W
 *       [12]前舵DM2325扭矩指令N·m [13]前舵扭矩反馈N·m
 *       [14]前舵MOS温度℃ [15]前舵绕组温度℃
 *       [16..17]左后/右后舵向C620输出(电流指令)
 *       [18]前舵DM编码器原始角度(本体方向,rad,16位) [19]前舵DM裸测速(α方向,rad/s)
 *       [20]前舵MA600磁编测速(α方向,rad/s)
 *       [21]Y速度环z1观测速度(m/s) [22]Y速度环z2总扰动(m/s^2) (仅CHASSIS_LOOP_LADRC)
 *       [23..25]IMU陀螺原始X/Y/Z轴(rad/s) [26..28]IMU加速度原始X/Y/Z轴(m/s^2,含重力)
 *       [29][30]IMU解算Roll/Pitch(度)
 *       [31]里程计正解算的偏航角速度(rad/s，与vofa_ch[6]的陀螺反馈对比用)
 *       [32]整车静止标志(1=三轮线速<0.03m/s持续100ms，陀螺零偏学习/偏航环冻结的门控)；
 *       [33]陀螺积分航向角(rad) [34]叠加航向保持后的wz目标(rad/s) [35]航向保持态(0/1)；
 *       [36]固件内部陀螺yaw零偏(rad/s)：仅供离线分析扣除，航向积分对零偏极敏感，
 *           采样窗口内常常没有静止段，用固件自己按"整车真静止"学到的值最可靠；
 *       （[18]~[20]用于对比磁编角度/DM编码器角度、定位抖动来源；[21][22]用于Y环LADRC观测；
 *         [23]~[30]用于IMU轴向标定与杠杆臂标定；[31]用于偏航反馈源对比，均不参与控制） */
#define DBG_EXT_NUM 37
float dbg_ext[DBG_EXT_NUM];
#endif

/**
 * @brief 3x3矩阵求解 Ax = b（克莱姆法则），供正运动学/力分配复用
 *
 * @param A 3x3系数矩阵（行主序）
 * @param b 3维右端向量
 * @param x 输出解
 * @return uint8_t 1=成功，0=奇异（|det|过小）
 */
static uint8_t Solve3x3(const float A[3][3], const float b[3], float x[3])
{
    float det_A = A[0][0] * (A[1][1] * A[2][2] - A[1][2] * A[2][1])
                - A[0][1] * (A[1][0] * A[2][2] - A[1][2] * A[2][0])
                + A[0][2] * (A[1][0] * A[2][1] - A[1][1] * A[2][0]);

    if (fabsf(det_A) < 1e-6f)
    {
        return 0;
    }

    float det_x = b[0] * (A[1][1] * A[2][2] - A[1][2] * A[2][1])
                - A[0][1] * (b[1] * A[2][2] - A[1][2] * b[2])
                + A[0][2] * (b[1] * A[2][1] - A[1][1] * b[2]);

    float det_y = A[0][0] * (b[1] * A[2][2] - A[1][2] * b[2])
                - b[0] * (A[1][0] * A[2][2] - A[1][2] * A[2][0])
                + A[0][2] * (A[1][0] * b[2] - b[1] * A[2][0]);

    float det_z = A[0][0] * (A[1][1] * b[2] - b[1] * A[2][1])
                - A[0][1] * (A[1][0] * b[2] - b[1] * A[2][0])
                + b[0] * (A[1][0] * A[2][1] - A[1][1] * A[2][0]);

    x[0] = det_x / det_A;
    x[1] = det_y / det_A;
    x[2] = det_z / det_A;

    return 1;
}

/* Function prototypes -----------------------------------------------------*/

float Chassis_Speed_Kalman_F[36] = {1.0f, 0.0f, 0.002f, 0.0f, 0.0f, 0.0f,
                                    0.0f, 1.0f, 0.0f, 0.002f, 0.0f, 0.0f,
                                    0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f,
                                    0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f,
                                    0.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f,
                                    0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f};

float Chassis_Speed_Kalman_H[36] = {1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f,
                                    0.0f, 1.0f, 0.0f, 0.0f, 0.0f, 0.0f,
                                    0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f,
                                    0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f,
                                    0.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f,
                                    0.0f, 0.0f, 0.0f, 0.0f, 1.0f, 1.0f};

float Chassis_Speed_Kalman_P[36] = {1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f,
                                    0.0f, 1.0f, 0.0f, 0.0f, 0.0f, 0.0f,
                                    0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f,
                                    0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f,
                                    0.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f,
                                    0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f};
// 过程模型噪声
float Chassis_Speed_Kalman_Q[36] = {0.01f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f,   // Vx
                                    0.0f, 0.01f, 0.0f, 0.0f, 0.0f, 0.0f,   // Vy
                                    0.0f, 0.0f, 0.1f, 0.0f, 0.0f, 0.0f,    // ax
                                    0.0f, 0.0f, 0.0f, 0.1f, 0.0f, 0.0f,    // ay
                                    0.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f,    // w
                                    0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.001f}; // b(陀螺仪漂移)
// 观测过程噪声
float Chassis_Speed_Kalman_R[36] = {15.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, // Vx
                                    0.0f, 15.0f, 0.0f, 0.0f, 0.0f, 0.0f, // Vy
                                    0.0f, 0.0f, 15.0f, 0.0f, 0.0f, 0.0f, // ax
                                    0.0f, 0.0f, 0.0f, 15.0f, 0.0f, 0.0f, // ay
                                    0.0f, 0.0f, 0.0f, 0.0f, 5.0f, 0.0f,  // 逆解算出的角速度
                                    0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.3f}; // 陀螺仪的角速度


/**
 * @brief 0 组舵向 DM2325：外磁编角度环 + DM 内部速度环
 */
void Class_Chassis_Steer_DM2325::Set_Zero_Position(float __Zero_Position)
{
    Zero_Position = Normalize_Angle_Radian_PI_to_PI(__Zero_Position);
}

void Class_Chassis_Steer_DM2325::TIM_PID_PeriodElapsedCallback()
{
    if (DM_Motor_Control_Status != DM_Motor_Control_Status_ENABLE)
    {
        return;
    }

    switch (Control_Method)
    {
        case (DJI_Motor_Control_Method_OPENLOOP):
        {
            // 开环：与原 C620 一致，保持使能、目标速度与目标扭矩均为 0
            Set_Target_Omega(0.0f);
            Set_Target_Torque(0.0f);
        }
        break;
        case (DJI_Motor_Control_Method_TORQUE):
        {
            // 扭矩直控：目标扭矩由外部写入，此处不再覆盖
        }
        break;
        case (DJI_Motor_Control_Method_OMEGA):
        {
            // 仅速度环 -> 扭矩
            // DM本体正方向与外磁编α正方向相反，反馈取反后再进PID，输出扭矩再取反回DM方向
            // DM回传速度=转子/25（内置），输出轴速度=转子/17.75（外置），故×25/17.75=1.408 还原到输出轴系
            // 速度反馈一阶低通(α=0.20, fc≈20Hz@2ms)，抑制DM编码器约1.3rad/s噪声
            // 注：二阶Butterworth 20Hz因10Hz处相位滞后近-90°导致速度环10Hz极限环自激，已回退一阶
            Omega_LPF += 0.20f * (-Get_Now_Omega() * (25.0f / 17.75f) - Omega_LPF);
            PID_Omega.Set_Target(Target_Omega);
            PID_Omega.Set_Now(Omega_LPF);
            PID_Omega.TIM_Adjust_PeriodElapsedCallback();

            Set_Target_Torque(-PID_Omega.Get_Out());
        }
        break;
        case (DJI_Motor_Control_Method_AGV_MODE):
        case (DJI_Motor_Control_Method_ANGLE):
        default:
        {
            // 外磁编绝对角度环 -> 目标输出轴速度
            PID_Angle.Set_Target(Target_Angle);
            PID_Angle.Set_Now(Zero_Offset_Radian);
            PID_Angle.TIM_Adjust_PeriodElapsedCallback();

            // 代码内速度环 -> 扭矩，MIT 帧里 kp/kd 保持 0，只发扭矩
            // DM本体正方向与外磁编α正方向相反：速度反馈取反后再进PID，输出扭矩再取反回DM方向，
            // 否则速度环是正反馈（实测磁编微分与Get_Now_Omega相关系数-0.54），表现为舵轴持续抖动/跑飞
            float target_omega = PID_Angle.Get_Out();
            // 目标速度斜率限制：大误差(尤其180°翻转)时角度环会直接打满6rad/s，速度环随即
            // 满扭矩冲出去、冲过头再拉回，形成一次大幅来回(实测Kp=20时p90误差0.97rad)。
            // 限制爬升斜率后响应变"软"，穿过中位误差的时间代价很小，但能削掉过冲尖峰。
            {
                float d_omega = target_omega - Omega_Target_Prev;
                if (d_omega > STEER_DM_OMEGA_SLEW)
                {
                    target_omega = Omega_Target_Prev + STEER_DM_OMEGA_SLEW;
                }
                else if (d_omega < -STEER_DM_OMEGA_SLEW)
                {
                    target_omega = Omega_Target_Prev - STEER_DM_OMEGA_SLEW;
                }
                Omega_Target_Prev = target_omega;
            }
            Set_Target_Omega(target_omega);
            PID_Omega.Set_Target(target_omega);
            // 反馈先转到α方向、换算到输出轴系(×25/17.75)并做一阶低通(α=0.20, fc≈20Hz@2ms)
            Omega_LPF += 0.20f * (-Get_Now_Omega() * (25.0f / 17.75f) - Omega_LPF);
            PID_Omega.Set_Now(Omega_LPF);
            PID_Omega.TIM_Adjust_PeriodElapsedCallback();

            // 静摩擦前馈：由 Stree_Angle_Resolution 按角度误差(带滞回)算出方向，
            // 经 Set_Torque_Feedforward 写入 α 方向的固定扭矩，这里叠加到最终扭矩上。
            // 说明：原 STEER_DM_COULOMB_TORQUE(误差>0.02rad 硬开关 1.2N·m)已删除——
            // 它与这条前馈是同一件事，两套叠加互相打架；且 0.02 的开关点正好压在
            // 实测稳态残差 0.018rad 上，MA600 的 1LSB(0.01rad) 量化跳变让开关以
            // 39Hz 反复通断，是舵轴高速抖振的直接来源(实测 313 次/8s)。
            float tq_alpha = PID_Omega.Get_Out();
            // 前馈仅在舵轴基本静止时施加：轴一旦转起来，速度环已能维持，
            // 继续叠加固定扭矩会在突破静摩擦后冲过头，形成低频过冲/振荡
            if (fabsf(Omega_LPF) < 0.3f)
            {
                tq_alpha += Torque_Feedforward;
            }
            // 堵转保护：误差大但轴几乎不动，说明推力顶不过落地静止时的搓胎阻力
            // (实测恒定1.9N·m推不动0.16rad残差)。持续满推只会让DM发热，因此满推
            // 超过1秒后把扭矩衰减到保持值；一旦轴动起来或误差收敛即复位重试。
            float abs_err = fabsf(Normalize_Angle_Radian_PI_to_PI(Target_Angle - Zero_Offset_Radian));
            if (abs_err < STEER_STALL_ERR)
            {
                // 误差已收敛，彻底复位
                Stall_Time = 0;
            }
            else if (fabsf(Omega_LPF) < STEER_STALL_OMEGA)
            {
                // 轴不动且误差大：计堵转
                if (Stall_Time < 60000)
                {
                    Stall_Time++;
                }
            }
            else if (Stall_Time > 2)
            {
                // 轴在动：扣分而不是清零。测速噪声会让|Omega_LPF|断续越限(实测约10%周期)，
                // 用硬清零则计时器永远到不了阈值(0.9^500≈1e-23)，保护形同虚设
                Stall_Time -= 2;
            }
            if (Stall_Time > STEER_STALL_CYCLES)
            {
                tq_alpha *= STEER_STALL_TORQUE_RATIO;
            }
            Set_Target_Torque(-tq_alpha);
        }
        break;
    }

    // 扭矩变化率限制：与行进轮 TORQUE_SLEW 同思路，抑制传动链回差/负载引起的极限环
    // 放在分支之后统一处理，开环/速度/双环三种模式都受保护
    {
        float tq = Get_Target_Torque();
        float dtq = tq - Torque_Prev;
        if (dtq > STEER_DM_TORQUE_SLEW)
        {
            tq = Torque_Prev + STEER_DM_TORQUE_SLEW;
        }
        else if (dtq < -STEER_DM_TORQUE_SLEW)
        {
            tq = Torque_Prev - STEER_DM_TORQUE_SLEW;
        }
        Torque_Prev = tq;
        Set_Target_Torque(tq);
    }

    Class_DM_Motor::TIM_PID_PeriodElapsedCallback();
}

void Class_Chassis_Steer_DM2325::TIM_Alive_PeriodElapsedCallback_MA600()
{
    if (MA_Flag == MA_Pre_Flag)
    {
        MA600_Status = MA600_Status_DISABLE;
        PID_Angle.Set_Integral_Error(0.0f);
        PID_Omega.Set_Integral_Error(0.0f);
    }
    else
    {
        MA600_Status = MA600_Status_ENABLE;
    }
    MA_Pre_Flag = MA_Flag;

    Class_DM_Motor::TIM_Alive_PeriodElapsedCallback();
}

void Class_Chassis_Steer_DM2325::MA600_Data_Process(Struct_CAN_Rx_Buffer *CAN_RxMessage)
{
    MA_Flag++;

    int16_t temp_Single_Radian = CAN_RxMessage->Data[2] << 8 | CAN_RxMessage->Data[1];
    int16_t temp_Multi_Radian  = CAN_RxMessage->Data[4] << 8 | CAN_RxMessage->Data[3];
    int16_t temp_Omega         = CAN_RxMessage->Data[6] << 8 | CAN_RxMessage->Data[5];

    MA600_Data.Single_Radian = -temp_Single_Radian / 100.0f;
    MA600_Data.Multi_Radian  = -temp_Multi_Radian / 100.0f;
    MA600_Data.Omega         = -temp_Omega / 100.0f;

    float delta_rad = MA600_Data.Single_Radian - Zero_Position;
    Zero_Offset_Radian = Normalize_Angle_Radian_PI_to_PI(delta_rad);
}

/**
 * @brief 底盘初始化
 *
 * @param __Chassis_Control_Type 底盘控制方式, 默认舵轮方式
 * @param __Speed 底盘速度限制最大值
 */
void Class_Steering_Wheel_Chassis::Init(float __Velocity_X_Max, float __Velocity_Y_Max, float __Omega_Max, float __Steer_Power_Ratio)
{
    // Power_Limit.Init(400,3500);
    Supercap.Init(&hfdcan1, CHASSIS_DRIVE_POWER_LIMIT); // 超电与底盘同在CAN1总线
    Supercap.Set_Supercap_Usage_Stratage(Supercap_Usage_Stratage_Fixed); // 固定功率模式，上限见 CHASSIS_DRIVE_POWER_LIMIT
    Supercap.Set_Referee_MaxPower(CHASSIS_DRIVE_POWER_LIMIT);

    Velocity_X_Max = __Velocity_X_Max;
    Velocity_Y_Max = __Velocity_Y_Max;
    Omega_Max = __Omega_Max;
    Steer_Power_Ratio = __Steer_Power_Ratio;

    // 斜坡函数：控制周期2ms；X/Y 加速 0.010(≈5m/s²)，减速/反向 0.020(≈10m/s²)。
    // 反向段单独加倍：换向时必须先过零，实测平移换向"斜坡耗时"占指令延迟 0.43~0.70s 的大头；
    // 目标已限到 1.3m/s，0.020 使 +1.3→0 只需 0.13s。减速段加快不会造成冲击——
    // 50W 功率限制下车体实际加速度仅 0.2~0.7m/s²，目标跳变只是让误差更早建立。
    // 角速度 0.08（加长斜坡平滑转向瞬态）
    Slope_Velocity_X.Init(0.010f, 0.020f);
    Slope_Velocity_Y.Init(0.010f, 0.020f);
    Slope_Omega.Init(0.08f, 0.08f);
    // 状态机初始化（均在2ms控制周期内tick）
    Wiggle_Breakaway.Init();
    Lock_Brake.Init();
    Stall_Guard.Init();
    Yaw_Hold.Init();

    // 电机PID批量初始化
    for (int i = 0; i < STEERING_WHEEL_NUM; i++)
    {
        Motor_Wheel[i].PID_Omega.Init(800.0f, 0.0f, 0.0f, 0.0f, Motor_Wheel[i].Get_Output_Max(), Motor_Wheel[i].Get_Output_Max());
    }
    #ifdef AGV
    // 轮向/舵向大疆ID（0组行进6、1组行进7、2组行进5；1组舵向8、2组舵向1；0组舵向为DM 0x04）
    Motor_Wheel[0].Init(&hfdcan1, DJI_Motor_ID_0x206, DJI_Motor_Control_Method_OPENLOOP, FRONT_WHEEL_REDUCTION_RATIO);
    Motor_Wheel[1].Init(&hfdcan1, DJI_Motor_ID_0x207, DJI_Motor_Control_Method_OPENLOOP, M3508_REDUCTION_RATIO);
    Motor_Wheel[2].Init(&hfdcan1, DJI_Motor_ID_0x205, DJI_Motor_Control_Method_OPENLOOP, M3508_REDUCTION_RATIO);

    // 0 组舵向：DM2325 MIT 框架，代码内跑角度+速度双环，只下发扭矩
    Motor_Steer_DM.Init(&hfdcan1, DM_Motor_ID_0x04, DM_Motor_Control_Method_MIT_POSITION,
                        FRONT_DM2325_OMEGA_MAX, FRONT_DM2325_TORQUE_MAX, FRONT_DM2325_ANGLE_MAX);
    Motor_Steer_DM.Set_MIT_K_P(0.0f);
    Motor_Steer_DM.Set_MIT_K_D(0.0f);

    // 0组舵向整定：速度反馈已换算到输出轴系(×25/17.75=1.408)，故Kp按输出轴口径重标。
    // 注：旧Kp扫描(0.50/0.64/0.80，结论0.64最优)是在1.2N·m继电器39Hz抖振工况下做的，
    // 数据被抖振污染，结论作废。继电器删除后重标：速度环Kp 0.64→1.00、死区0.15→0.05rad/s。
    // 死区0.15曾把自锁回正的小误差项(P输出<0.15rad/s)整体吃掉，扭矩归零、只能靠积分爬；
    // 实测自锁残差0.14rad(8°)时扭矩仅1.7N·m，顶不过地面搓胎阻力，6秒只挪5°。
    //   角度环 Kp=10、限幅6rad/s；速度环 Kp=0.64、Ki=0.08(限0.6N·m)、死区0.15、限幅5N·m
    Motor_Steer_DM.PID_Angle.Init(20.0f, 0.2f, 0.0f, 0.0f, 6.0f, 6.0f,
                                  0.0f, 0.0f, 0.0f, 0.002f);

    // 速度环增益受反馈噪声限制：DM内置测速噪声约1.3rad/s，Kp=1.00时被放大成±3.5N·m、
    // 6Hz的大幅振荡(实测95次/16s)，故Kp退回0.64、死区回到0.15。旧扫描结论方向没错，
    // 只是当时被继电器抖振污染了数值。
    Motor_Steer_DM.PID_Omega.Init(0.64f, 0.50f, 0.0f, 0.0f, 1.5f, 5.0f,
                                  0.0f, 0.0f, 0.0f, 0.002f, 0.15f);

    // 1/2 组舵向保持 C620 + MA600
    // 左后轮减速箱偏涩，Ki=3用于顶破静摩擦死区；若出现小幅振荡则回2.0
    Motor_Steer[1].PID_Angle.Init(28.0f, 3.0f, 0.0f, 0.0f, Motor_Steer[1].Get_Output_Max(), Motor_Steer[1].Get_Output_Max());
    Motor_Steer[1].PID_Omega.Init(1000.0f, 0.0f, 0.0f, 0.0f, 8000, Motor_Steer[1].Get_Output_Max());
    Motor_Steer[1].Init(&hfdcan1, DJI_Motor_ID_0x208, DJI_Motor_Control_Method_AGV_MODE, 8.0f);

    Motor_Steer[2].PID_Angle.Init(28.0f, 3.0f, 0.0f, 0.0f, Motor_Steer[2].Get_Output_Max(), Motor_Steer[2].Get_Output_Max());
    Motor_Steer[2].PID_Omega.Init(1000.0f, 0.0f, 0.0f, 0.0f, 8000, Motor_Steer[2].Get_Output_Max());
    Motor_Steer[2].Init(&hfdcan1, DJI_Motor_ID_0x201, DJI_Motor_Control_Method_AGV_MODE, 8.0f);

    // 舵向零点：各轮摆到机械正前方时读取的Single_Radian
    // 新零点 = 摆正时读到的 Zero_Position + Zero_Offset_Radian：
    //   0组 -1.62 + 2.45  = 0.83
    //   1组 -0.26 - 1.91  = -2.17
    //   2组 -2.48 - 1.633 = -4.113 -> 归一化 +2.17
    Motor_Steer_DM.Set_Zero_Position(0.83f);
    Motor_Steer[1].Set_Zero_Position(-2.17f);
    Motor_Steer[2].Set_Zero_Position(2.17f);

    // 三个舵轮安装位置（m，相对三角形质心；x向左为正、y向前为正）
    Wheel_Pos_X[0] = 0.0f;          Wheel_Pos_Y[0] = POS_FRONT_FWD;   // 前轮居中
    Wheel_Pos_X[1] = POS_REAR_LAT;  Wheel_Pos_Y[1] = POS_REAR_FWD;    // 左后轮
    Wheel_Pos_X[2] = -POS_REAR_LAT; Wheel_Pos_Y[2] = POS_REAR_FWD;    // 右后轮

    // 原点平移：解算中心由三角形几何重心平移到前舵轮舵轴线正后方214mm(云台处)，
    // 使云台成为旋转中心；正解/逆解/力分配共用这套坐标，改这一处即整体一致
    Com_Offset_X = ROT_CENTER_X;
    Com_Offset_Y = ROT_CENTER_Y;
    for (uint8_t w = 0; w < STEERING_WHEEL_NUM; w++)
    {
        Wheel_Pos_X[w] -= Com_Offset_X;
        Wheel_Pos_Y[w] -= Com_Offset_Y;
    }

    // 各轮静载(N)：三秤标定值；未标定时按整车质量均载回退（忽略动载转移，由摩擦裕度覆盖）
    float load_m[STEERING_WHEEL_NUM] = {COM_CALIB_M0, COM_CALIB_M1, COM_CALIB_M2};
    if (COM_MASS_SUM <= 0.0f)
    {
        for (uint8_t w = 0; w < STEERING_WHEEL_NUM; w++)
        {
            load_m[w] = CHASSIS_TOTAL_MASS / STEERING_WHEEL_NUM;
        }
    }
    for (uint8_t w = 0; w < STEERING_WHEEL_NUM; w++)
    {
        Wheel_Static_Load_N[w] = load_m[w] * GRAVITY_ACCELERATE;
    }

    // 逐轮摩擦系数：宏给初值，标定期可在OZONE在线修改
    float mu_m[STEERING_WHEEL_NUM] = {TRACTION_MU_0, TRACTION_MU_1, TRACTION_MU_2};
    for (uint8_t w = 0; w < STEERING_WHEEL_NUM; w++)
    {
        Wheel_Traction_MU[w] = mu_m[w];
    }    
    // 驱动轮滚动方向符号（机械相关，首次通电逐个核对，反向改-1）
    // 2026-12-13实测：0组(前轮)、2组(右后)与原假设相反
    Wheel_Roll_Sign[0] = -1.0f;
    Wheel_Roll_Sign[1] = 1.0f;
    Wheel_Roll_Sign[2] = 1.0f;
    #endif

    // X速度环：输出摩擦力；Kp=75使力快速顶到摩擦圆上限，限幅170N贴近总摩擦圆176N，
    // 打滑由f_lim逐轮钳位+滑轮降权兜底
    PID_Velocity_X.Init(75.0f, 60.0f, 0.0f, 0.0f, 30.0f, 170.0f, 0.0f, 0.0f, 0.15f, 0.002f);

    // 一阶LADRC：b0=1/整车质量=1/36.062kg=0.02773；限幅170N，与总摩擦圆(186N)匹配——
    // 原150N在平移换向的低速段(功率有余量)先于摩擦圆饱和，白丢了可用力
    // 带宽按Step0架空数据下调(原wo=40/wc=15)：架空时正解算车速逐拍跳变0.16~0.22m/s，
    // 力纹波≈(wc/b0)×测速噪声，wc=15时已到27~30N并反复顶满±150N。
    // 先取wo=25/wc=8上地面，确认里程计干净后再逐步提回10~15
    // 带宽扫描(2026-12-17 落地横移): wc=8 跟随RMS0.679/滞后101ms → wc=10 0.592/59ms →
    // wc=12 0.650/57ms(限幅占比回到89%)。wc=10 为拐点, 再高只是更频繁打满170N限幅, 故选 10
    LADRC_Velocity_X.Init(LADRC_Order_1, 0.02773f, 25.0f, 10.0f, 170.0f, 0.002f);
    // 扰动估计z2限幅4m/s^2(≈144N)：旋转/单轮打滑时正解车速失真，z2会累积出不存在的
    // 恒定扰动(实测达-2m/s^2→凭空输出60~80N)，限幅后可显著减小虚假恒力
    LADRC_Velocity_X.Set_Z2_Max(4.0f);

    // Y速度环：输出摩擦力；Ki=60用于低速尾段顶过滚阻收尾，积分分离阈值0.15防超调，
    // Kp=75/限幅170N与X环一致
    PID_Velocity_Y.Init(75.0f, 60.0f, 0.0f, 0.0f, 30.0f, 170.0f, 0.0f, 0.0f, 0.15f, 0.002f);

    // Y速度环一阶LADRC：x环同参起步(wo=25/wc=8)实测跟随0.72→0.98但力纹波std36→113、频繁贴150N限幅，
    // 故降带宽 wo=25→15(ESO别追那么紧)、wc=8→5(降增益减力纹波), z2限幅维持4
    // 带宽扫描(2026-12-17 落地前后换向): wc=5 跟随RMS0.708/滞后126ms → 7: 0.646/70ms →
    // 9: 0.456/59ms/力纹波18.7N/限幅66% → 11: 0.595/63ms/限幅83%(退化)。wc=9 为拐点
    // 注: 2026-12-17 试过把 b0 改成实测"指令力->加速度"回归值 0.0236(1/m=0.0373 x eta0.70 x 力分配0.80),
    // 实测跟随不变(0.664 vs 0.669)但滞后从57ms恶化到92ms、力纹波18.2N -> b0 与 ESO 耦合,
    // 不能直接照搬线性回归值, 维持 0.02773(按 36kg 标称, 与内环整定一致)
    LADRC_Velocity_Y.Init(LADRC_Order_1, 0.02773f, 15.0f, 9.0f, 170.0f, 0.002f);
    LADRC_Velocity_Y.Set_Z2_Max(4.0f);

    // 偏航环：输出扭矩；Kp=30，限幅49N·m取纯转向起步克服静摩擦所需上限
    PID_Omega.Init(30.0f, 0.0f, 0.0f, 0.0f, 10.0f, 49.0f, 0.0f, 0.0f, 0.00f, 0.002f);

    // 偏航环一阶LADRC: b0 应取"指令→角加速度"的真实增益 η/J (η=力分配力矩通道实现率)
    // 历史 b0=0.5 是在 η=0.266(力矩行未归一化)下的取值, 与真实 η/J=0.133 失配3.76倍:
    // ESO 只能把这部分失配当成扰动吸收, 导致 z2 扰动补偿的"落地率"只有 η/b0=0.53,
    // 即算出来的补偿力矩一半多都落不了地; 实测直行仍有 0.039rad/s(每米偏4.5°)的
    // 持续弧线, 而偏航环已把指令顶到 -32N·m(落地8.5N·m)仍扳不回——执行侧效率太低。
    // 现力矩行归一化后 η≈0.80 → b0=η/J=0.80/2=0.40, z2 补偿落地率提到 2.0(×3.76);
    // 同时按比例降 Kp 保持实测甜点的比例增益 η·Kp/b0=0.266×14/0.5=7.45N·m/(rad/s):
    //   Kp = 7.45×0.40/0.80 = 3.72 → 噪声放大与原版一致, 扰动抑制能力提升约3.8倍。
    // 力矩上限同时由 13N·m 提到 0.8×49≈39N·m(物理上限33.5N·m)。
    // 注意: 不要按"b0 0.5→1.5 保持手感"改, 那等于放弃 z2 补偿落地率的提升。
    // 历史实测(旧η下): b0=0.28 使纹波放大4倍, 该"扭矩-角加速度"回归 R²仅0.337 不可作依据。
    // z2限幅20rad/s^2(≈40N*m)；wo*T=0.084<<0.3，离散稳定
    // 带宽扫描(2026-12-17 原地小陀螺): wc=3.72 与 5.0 的阶跃到90%时间几乎相同(620 vs 636ms),
    // 互相关滞后指标反而变差; 限幅占比仅3~5%(扭矩没打满49N·m), 说明瓶颈在力矩落地效率η而非带宽,
    // 提 wc 只会放大噪声。故维持 3.72（等效环路增益 η·wc/b0=7.44，与旧车甜点 7.45 一致）
    LADRC_Omega.Init(LADRC_Order_1, 0.40f, 42.0f, 3.72f, 49.0f, 0.002f);
    LADRC_Omega.Set_Z2_Max(20.0f);

    Kalman_Filter_Init(&Chassis_Speed_Kalman, 6, 0, 6);

    memcpy(Chassis_Speed_Kalman.F_data, Chassis_Speed_Kalman_F, sizeof(Chassis_Speed_Kalman_F));
    memcpy(Chassis_Speed_Kalman.H_data, Chassis_Speed_Kalman_H, sizeof(Chassis_Speed_Kalman_H));
    memcpy(Chassis_Speed_Kalman.P_data, Chassis_Speed_Kalman_P, sizeof(Chassis_Speed_Kalman_P));
    memcpy(Chassis_Speed_Kalman.Q_data, Chassis_Speed_Kalman_Q, sizeof(Chassis_Speed_Kalman_Q));
    memcpy(Chassis_Speed_Kalman.R_data, Chassis_Speed_Kalman_R, sizeof(Chassis_Speed_Kalman_R));

    // 底盘控制方式初始化
    Chassis_Control_Type = Chassis_Control_Type_DISABLE;
}

/**
 * @brief 速度解算（三舵轮逆运动学）
 *
 */
void Class_Steering_Wheel_Chassis::Speed_Resolution()
{
    // 磁编安全检查：任一舵向磁编离线，全部电机立即停转，防止无角度反馈时舵向失控
    uint8_t Encoder_Offline_Flag = 0;
    for (uint8_t i = 0; i < STEERING_WHEEL_NUM; i++)
    {
        if (Steer_Get_MA600(i) == MA600_Status_DISABLE)
        {
            Encoder_Offline_Flag = 1;
        }
    }
    if (Encoder_Offline_Flag)
    {
        for (uint8_t i = 0; i < STEERING_WHEEL_NUM; i++)
        {
            Motor_Wheel[i].Set_DJI_Motor_Control_Method(DJI_Motor_Control_Method_OPENLOOP);
            Motor_Wheel[i].PID_Omega.Set_Integral_Error(0.0f);
            Motor_Wheel[i].Set_Out(0.0f);

            Steer_Set_Method(i, DJI_Motor_Control_Method_OPENLOOP);
            Steer_Clear_Integral(i);
            Steer_Set_Out(i, 0.0f);
        }
        return;
    }

    #ifdef AGV
    switch (Chassis_Control_Type)
    {
        case(Chassis_Control_Type_DISABLE):
        {
            for (uint8_t i = 0; i < STEERING_WHEEL_NUM; i++)
            {
                Motor_Wheel[i].Set_DJI_Motor_Control_Method(DJI_Motor_Control_Method_OPENLOOP);
                Motor_Wheel[i].PID_Omega.Set_Integral_Error(0.0f);
                Motor_Wheel[i].Set_Out(0.0f);

                Steer_Set_Method(i, DJI_Motor_Control_Method_OPENLOOP);
                Steer_Clear_Integral(i);
                Steer_Set_Out(i, 0.0f);
            }
            break;
        }
        // 舵轮运动学逆解（随动/小陀螺/反小陀螺/直驱共用同一套三舵轮逆解）
        case(Chassis_Control_Type_FLLOW):
        case(Chassis_Control_Type_SPIN_Positive):
        case(Chassis_Control_Type_SPIN_NePositive):
        case(Chassis_Control_Type_Drive):
        {
            // 静止自锁计时与标志（本函数在2ms周期任务中被调用）
            static uint32_t Lock_Time = 0;
            static uint8_t  Lock_Flag = 0;

            // Y形静止自锁角度表：三个舵轮方向互成120°
            const float Lock_Angle[STEERING_WHEEL_NUM] = {LOCK_ANGLE_0, LOCK_ANGLE_1, LOCK_ANGLE_2};

            // 三个速度指令全为0时开始计时，静止超过500ms进入自锁（2ms周期×250）
            if (fabs(Target_Velocity_X) < 0.01f && fabs(Target_Velocity_Y) < 0.01f && fabs(Target_Omega) < 0.01f)
            {
                Lock_Time++;
                if (Lock_Time > 250)
                {
                    Lock_Flag = 1;
                }

                if (Lock_Flag)
                {
                    for (uint8_t i = 0; i < STEERING_WHEEL_NUM; i++)
                    {
                        Motor_Wheel[i].Set_DJI_Motor_Control_Method(DJI_Motor_Control_Method_OMEGA);
                        Steer_Set_Method(i, DJI_Motor_Control_Method_AGV_MODE);

                        // 轮子不滚，舵向就近转到自锁角（优劣弧处理，避免原地多转半圈）
                        float Now_Angle = Steer_Get_Angle(i);
                        float delta_Angle = Normalize_Angle_Radian_PI_to_PI(Lock_Angle[i] - Now_Angle);
                        if (delta_Angle > PI / 2.0f)
                        {
                            delta_Angle -= PI;
                        }
                        else if (delta_Angle < -PI / 2.0f)
                        {
                            delta_Angle += PI;
                        }

                        Steer_Set_Target(i, Now_Angle + delta_Angle);
                        Steer_Set_Transform(i, Now_Angle);
                        Motor_Wheel[i].Set_Target_Omega_Radian(0.0f);

                        Motor_Wheel[i].TIM_PID_PeriodElapsedCallback();
                        Steer_TIM_PID(i);
                    }
                    break;
                }
            }
            else
            {
                Lock_Time = 0;
                Lock_Flag = 0;
            }

            // 斜坡后的底盘整体速度（SI单位）
            float Vx_Body = Slope_Velocity_X.Get_Out();   // m/s，向左为正
            float Vy_Body = Slope_Velocity_Y.Get_Out();   // m/s，向前为正
            float W_Body  = Slope_Omega.Get_Out();        // rad/s，俯视逆时针为正

            for (uint8_t i = 0; i < STEERING_WHEEL_NUM; i++)
            {
                Motor_Wheel[i].Set_DJI_Motor_Control_Method(DJI_Motor_Control_Method_OMEGA);
                Steer_Set_Method(i, DJI_Motor_Control_Method_AGV_MODE);

                // 三舵轮逆运动学：自转在轮心处产生速度分量
                // 俯视逆时针自转时，轮心(x向左,y向前)的速度分量为 (+w*y, -w*x)
                float Wheel_Vx = Vx_Body + W_Body * Wheel_Pos_Y[i];
                float Wheel_Vy = Vy_Body - W_Body * Wheel_Pos_X[i];

                // 轮心线速度大小 m/s
                float Wheel_Speed = sqrtf(Wheel_Vx * Wheel_Vx + Wheel_Vy * Wheel_Vy);

                // 舵向目标角α：0朝前、向左为正，故atan2参数顺序为(x分量, y分量)
                float Now_Angle = Steer_Get_Angle(i);
                float Target_Angle;
                if (Wheel_Speed < 0.001f)
                {
                    Target_Angle = Now_Angle;   //速度近乎0时保持当前舵向，防止角度乱跳
                }
                else
                {
                    Target_Angle = atan2f(Wheel_Vx, Wheel_Vy);
                }

                // 优劣弧优化：目标与当前舵向差超过±90°时，舵向折180°、轮速取反，少转半圈
                float delta_Angle = Normalize_Angle_Radian_PI_to_PI(Target_Angle - Now_Angle);
                if (delta_Angle > PI / 2.0f)
                {
                    delta_Angle -= PI;
                    Wheel_Speed = -Wheel_Speed;
                }
                else if (delta_Angle < -PI / 2.0f)
                {
                    delta_Angle += PI;
                    Wheel_Speed = -Wheel_Speed;
                }

                Steer_Set_Target(i, Now_Angle + delta_Angle);
                Steer_Set_Transform(i, Now_Angle);

                // 线速度→轮子自转角速度(rad/s)，再乘该轮机械滚动方向符号
                float Wheel_Omega = Wheel_Speed / Wheel_Radius[i] * Wheel_Roll_Sign[i];
                Motor_Wheel[i].Set_Target_Omega_Radian(Wheel_Omega);
            }

            for (uint8_t i = 0; i < STEERING_WHEEL_NUM; i++)
            {
                Motor_Wheel[i].TIM_PID_PeriodElapsedCallback();
                Steer_TIM_PID(i);
            }
            break;
        }
    }
    #endif
}

void Class_Steering_Wheel_Chassis::Set_Chassis_Kalman_Measure(float value1, float value2, float value3, float value4, float value5, float value6)
{
    Chassis_Speed_Kalman.MeasuredVector[0] = value1;
    Chassis_Speed_Kalman.MeasuredVector[1] = value2;
    Chassis_Speed_Kalman.MeasuredVector[2] = value3;
    Chassis_Speed_Kalman.MeasuredVector[3] = value4;
    Chassis_Speed_Kalman.MeasuredVector[4] = value5;
    Chassis_Speed_Kalman.MeasuredVector[5] = value6;
}

float tmp_Velocity_Vx, tmp_Velocity_Vy, tmp_Omega;
float Ins_Accel_X_b, Ins_Accel_Y_b;
float wwx, wwy;
// IMU离心补偿偏移：解算旋转中心(云台，见 crt_chassis.h 的 ROT_CENTER_*)相对IMU的位移，
// 按IMU物理轴命名(X前/Y左)。补偿公式 a_ref = a_imu − H7_Offset·ω²，故 H7_Offset = −r。
// 历史值按"质心"标定：r=(x左,y前)=(-0.0021,+0.0403)，故H7_X=-r_y=-0.0403，H7_Y=-r_x=+0.0021。
// 注意：解算原点已由质心前移到云台(约+77mm)，且本车IMU安装位置与原版不同(仅方向一致)，
//       该值不随原点平移递推，需按云台参考点实测重标；未重标前仅保留原值，勿按质心推算。
// 校验：架空匀速原地自转(云台处加速度应为0)时wwx/wwy应≈0，若反号则两值取反
float H7_Offset_X = -0.0403f, H7_Offset_Y = 0.0021f, Distance_Offset = 0.0f;

// 重力前馈调试观测（OZONE Watch）：架空抬车头/侧倾确认符号后再启用前馈
float dbg_imu_pitch_deg = 0.0f;  // BMI088 INS.Pitch（度）：手抬车头看正/负
float dbg_imu_roll_deg  = 0.0f;  // BMI088 INS.Roll（度）：手抬左侧看正/负
float dbg_ff_x          = 0.0f;  // 重力前馈X分量 N
float dbg_ff_y          = 0.0f;  // 重力前馈Y分量 N
// 摩擦圆侧向预算调试（OZONE Watch）：每轮切向可用额度N，仅CHASSIS_FRICTION_CIRCLE_LAT启用时更新
float dbg_ft_allow[STEERING_WHEEL_NUM] = {0.0f, 0.0f, 0.0f};
// δ_sat标定观测（宏关闭时也更新）：
// dbg_steer_err 舵向误差δ(rad)；dbg_v_plane 轮触地面内速度；dbg_v_roll 轮滚动速度，
// 二者之差=纵向滑磨量，直行时应≈0
float dbg_steer_err[STEERING_WHEEL_NUM] = {0.0f, 0.0f, 0.0f};
float dbg_v_plane[STEERING_WHEEL_NUM]   = {0.0f, 0.0f, 0.0f};
float dbg_v_roll[STEERING_WHEEL_NUM]    = {0.0f, 0.0f, 0.0f};
float dbg_load_n[STEERING_WHEEL_NUM]    = {0.0f, 0.0f, 0.0f};   // 坡道修正后法向载荷
float dbg_f_lim[STEERING_WHEEL_NUM]     = {0.0f, 0.0f, 0.0f};   // 摩擦圆限幅值
float dbg_f_cmd[STEERING_WHEEL_NUM]     = {0.0f, 0.0f, 0.0f};   // 力分配最终输出(钳位后)

/**
 * @brief 底盘速度估计（3轮正解算 + IMU + 卡尔曼滤波）
 *
 */
void Class_Steering_Wheel_Chassis::Chassis_Speed_Estimate()
{
    // 3×3正运动学：由3个轮速+舵角估计整机Vx/Vy/Omega
    // v_i = Vx·sinα_i + Vy·cosα_i + ω·(y_i·sinα_i - x_i·cosα_i)
    // A · [Vx, Vy, ω]ᵀ = [v0, v1, v2]ᵀ

    float A[3][3];
    float b[3];
    float x[3];

    /*
     * 轮速陷波滤波：二阶带阻（直接I型），fs=500Hz、中心29Hz、Q=4
     * C620按霍尔边沿估速，上报轮速含约29Hz抖动(±15rad/s)，经正运动学变成虚假车速，
     * 力控PID追着它正反输出，形成29Hz自激颤振。先前20Hz低通在12.75Hz引入约56°滞后，
     * 反而把极限环拉低到12.75Hz；改窄带陷波只在29Hz挖增益，带外相位基本无损。
     * 频响：直流增益1；12.75Hz约-0.1dB/7.7°；29Hz约-61dB。
     * 注：上述29Hz是旧车传动谐振，新底盘须重新扫频标定后再启用
     */
#if CHASSIS_WHEEL_NOTCH
    // 分子系数b：输入(原始轮速)加权，零点对落在29Hz
    static const float WL_b0 = 0.95735f, WL_b1 = -1.78896f, WL_b2 = 0.95735f;
    // 分母系数a：输出(滤波结果)加权；a1为负，差分方程中已取负
    static const float WL_a1 = -1.78896f, WL_a2 = 0.91470f;

    // 滤波器状态（static保留）；三轮各一套
    // wl_u1/wl_u2 = x[n-1]/x[n-2]，wl_y1/wl_y2 = y[n-1]/y[n-2]
    static float wl_u1[3] = {0.0f, 0.0f, 0.0f};
    static float wl_u2[3] = {0.0f, 0.0f, 0.0f};
    static float wl_y1[3] = {0.0f, 0.0f, 0.0f};
    static float wl_y2[3] = {0.0f, 0.0f, 0.0f};
#endif

    for (int i = 0; i < STEERING_WHEEL_NUM; i++)
    {
        // 原始轮速x[n]（含29Hz抖动）
        float wheel_omega_raw = Motor_Wheel[i].Get_Now_Omega_Radian();

#if CHASSIS_WHEEL_NOTCH
        // 差分方程(直接I型)：y[n]=b0x[n]+b1x[n-1]+b2x[n-2]-a1y[n-1]-a2y[n-2]
        float wheel_omega_f = WL_b0 * wheel_omega_raw
                            + WL_b1 * wl_u1[i] + WL_b2 * wl_u2[i]
                            - WL_a1 * wl_y1[i] - WL_a2 * wl_y2[i];

        // 状态移位：必须在差分方程计算完成之后
        wl_u2[i] = wl_u1[i];          // x[n-1]→x[n-2]
        wl_u1[i] = wheel_omega_raw;   // x[n]→x[n-1]
        wl_y2[i] = wl_y1[i];          // y[n-1]→y[n-2]
        wl_y1[i] = wheel_omega_f;     // y[n]→y[n-1]
#else
        // 新底盘未扫频标定：直接用原始轮速，不做陷波
        float wheel_omega_f = wheel_omega_raw;
#endif

        // 该轮当前舵向角（相对机械零点）
        float alpha = Steer_Get_Angle(i);
        // 滤波后轮端线速度 = 滤波后轮速 × 滚动方向符号 × 轮半径（m/s）
        float v_i = wheel_omega_f * Wheel_Roll_Sign[i] * Wheel_Radius[i];

        // 正运动学方程 v_i = Vx*sinα + Vy*cosα + ω*(y*sinα − x*cosα) 的系数
        // ω列量纲归一化：ω项系数是长度量级(≈0.3m)，与λ=0.39同量级会被过度压制
        // (实测架空旋转时轮速已等效6.1rad/s，阻尼解只给出2.5)，统一除以特征长度后
        // 三个分量的阻尼比例一致；求解后 ω = x[2] / SPEED_EST_OMEGA_LEN
        A[i][0] = sinf(alpha);                                    // Vx 项系数 sinα_i
        A[i][1] = cosf(alpha);                                    // Vy 项系数 cosα_i
        A[i][2] = (Wheel_Pos_Y[i] * sinf(alpha) - Wheel_Pos_X[i] * cosf(alpha))
                / SPEED_EST_OMEGA_LEN;                            // ω 项系数(归一化)

        b[i] = v_i;                                               // 方程右端观测轮速
    }

    // 打滑降权：slip=本轮轮速与上周期正运动学投影之差，按滑移量线性衰减该轮权重，
    // 防止空转轮污染车速估计；Σw过低时回退全1（宁被骗不失明）
    float w_k[STEERING_WHEEL_NUM];
    float sum_w = 0.0f;
    for (int i = 0; i < STEERING_WHEEL_NUM; i++)
    {
        float slip_i = fabsf(b[i] - dbg_v_plane[i]);
        w_k[i] = 1.0f - (slip_i - 0.05f) * 10.0f;   // 0.05m/s起线性衰减, 0.15m/s权重归零
        if (w_k[i] < 0.0f) w_k[i] = 0.0f;
        else if (w_k[i] > 1.0f) w_k[i] = 1.0f;
        sum_w += w_k[i];
    }
    if (sum_w < 0.5f)
    {
        for (int i = 0; i < STEERING_WHEEL_NUM; i++) w_k[i] = 1.0f;
    }

    // 阻尼最小二乘求解：x = (A转置A + λI)的逆 · A转置 · b
    float AtA[3][3] = {{0.0f,0.0f,0.0f},{0.0f,0.0f,0.0f},{0.0f,0.0f,0.0f}};
    for (int r = 0; r < 3; r++)
        for (int c = 0; c < 3; c++)
            for (int k = 0; k < STEERING_WHEEL_NUM; k++)
                AtA[r][c] += w_k[k] * w_k[k] * A[k][r] * A[k][c];
    for (int r = 0; r < 3; r++) AtA[r][r] += FORCE_ALLOC_DAMP_LAMBDA;
    float Atb[3] = {0.0f, 0.0f, 0.0f};
    for (int r = 0; r < 3; r++)
        for (int k = 0; k < STEERING_WHEEL_NUM; k++)
            Atb[r] += w_k[k] * w_k[k] * A[k][r] * b[k];
    Solve3x3(AtA, Atb, x);
    tmp_Velocity_Vx = x[0];
    tmp_Velocity_Vy = x[1];
    tmp_Omega       = x[2] / SPEED_EST_OMEGA_LEN;   // 反归一化：求解量 = ω × 特征长度

    // IMU横装90°：物理X↔底盘Y(前)，物理Y↔底盘X(左)，加速度计方向与底盘系一致
    Ins_Accel_X_b = IMU->Get_Accel_Y_b();   // 底盘+X(左) ← IMU物理Y
    Ins_Accel_Y_b = IMU->Get_Accel_X_b();   // 底盘+Y(前) ← IMU物理X

    float offset_angle = atan2f(H7_Offset_X, H7_Offset_Y);
    arm_sqrt_f32(H7_Offset_X * H7_Offset_X + H7_Offset_Y * H7_Offset_Y, &Distance_Offset);

    Ins_Accel_X_b = Ins_Accel_X_b - Distance_Offset * IMU->Get_Gyro_Yaw() * IMU->Get_Gyro_Yaw() * arm_cos_f32(offset_angle);
    Ins_Accel_Y_b = Ins_Accel_Y_b - Distance_Offset * IMU->Get_Gyro_Yaw() * IMU->Get_Gyro_Yaw() * arm_sin_f32(offset_angle);

    wwx = Ins_Accel_X_b;
    wwy = Ins_Accel_Y_b;

    // 整车静止判定：三轮滚动线速都接近0且连续保持100ms(2ms×50)才置位。
    // 用轮速而不是里程计wz：直行时真实慢偏航仅0.02~0.05rad/s，里程计同样落在该区间，
    // 若拿它判静止，陀螺零偏学习会把真实偏航吃掉，偏航环永远看不到航向漂移
    {
        float wheel_v_max = 0.0f;
        for (int i = 0; i < STEERING_WHEEL_NUM; i++)
        {
            float wheel_v = fabsf(Motor_Wheel[i].Get_Now_Omega_Radian()) * Wheel_Radius[i];
            if (wheel_v > wheel_v_max)
            {
                wheel_v_max = wheel_v;
            }
        }
        if (wheel_v_max < CHASSIS_STILL_WHEEL_V)
        {
            if (Chassis_Still_Cnt < 50)
            {
                Chassis_Still_Cnt++;
            }
        }
        else
        {
            Chassis_Still_Cnt = 0;
        }
        Chassis_Still = (Chassis_Still_Cnt >= 50) ? 1 : 0;
    }


#if CHASSIS_BYPASS_KALMAN
    // 绕过卡尔曼：直接使用轮式里程计（Vx/Vy/Wz 全部来自三轮轮速逆解算，不依赖IMU）
    Now_Velocity_X = tmp_Velocity_Vx;
    Now_Velocity_Y = tmp_Velocity_Vy;
    Now_Omega_Odometry = tmp_Omega;     // 保留里程计结果供诊断/掉线回退
#if CHASSIS_WZ_GYRO
    // 偏航反馈改用IMU陀螺：里程计在三轮原地搓地时因轮胎滑移低估约20%，且其29Hz噪声
    // 会被偏航环wc放大成扭矩抖动。刻度系数见 CHASSIS_GYRO_YAW_SCALE，零偏静止在线估计。
    if (IMU->Get_IMU_Status() != IMU_Status_DISABLE)
    {
        // 零偏只在车体真正静止时学习(三轮都不转)，缓慢跟随以抵消温漂(τ≈2s)。
        // 禁止用里程计wz判静止：直行缓慢跑偏时里程计wz也<0.05，会把真实偏航学成零偏
        if (Chassis_Still)
        {
            Gyro_Yaw_Bias += 0.001f * (IMU->Get_Gyro_Yaw() - Gyro_Yaw_Bias);
        }
        Now_Omega = (IMU->Get_Gyro_Yaw() - Gyro_Yaw_Bias) * CHASSIS_GYRO_YAW_SCALE;
    }
    else
    {
        Now_Omega = tmp_Omega;          // IMU掉线回退里程计，避免偏航环失去反馈
    }
#else
    Now_Omega = tmp_Omega;
#endif
#else
    // 无云台，IMU量测即车体系，无需坐标旋转
    Set_Chassis_Kalman_Measure(tmp_Velocity_Vx, tmp_Velocity_Vy, Ins_Accel_X_b, Ins_Accel_Y_b, tmp_Omega, IMU->Get_Gyro_Yaw());
    Kalman_Filter_Update(&Chassis_Speed_Kalman, NULL);
    Now_Velocity_X = Chassis_Speed_Kalman.FilteredValue[0];
    Now_Velocity_Y = Chassis_Speed_Kalman.FilteredValue[1];
    Now_Omega      = Chassis_Speed_Kalman.FilteredValue[4];
#endif

    // 航向角积分：只用扣过零偏的偏航角速度，连续累加不卷绕。
    // 零偏已在上面按"整车真静止"学习，实测静止4.3s只漂0.007°，够航向保持用
    Chassis_Yaw_Angle += Now_Omega * 0.002f;

    // 航向保持外环：必须在 Now_Omega / Chassis_Yaw_Angle 更新之后、舵向解算之前算，
    // 保证舵向逆解与wz环拿到的是同一个 wz 目标
    Omega_Target_Effective = Yaw_Hold.Update(Chassis_Yaw_Angle,
                                             Slope_Omega.Get_Out(),
                                             Target_Omega,
                                             sqrtf(Target_Velocity_X * Target_Velocity_X
                                                 + Target_Velocity_Y * Target_Velocity_Y),
                                             (Chassis_Control_Type != Chassis_Control_Type_DISABLE) ? 1 : 0);
}

/**
 * @brief 直行航向保持状态机初始化: 两状态, 初始为非保持态
 *
 */
void Class_FSM_Chassis_Yaw_Hold::Init()
{
    Class_FSM::Init(2, Yaw_Hold_Status_IDLE);

    Yaw_Ref = 0.0f;
    Omega_Out = 0.0f;
    Now_Yaw = 0.0f;
    Ramp_Omega = 0.0f;
    Target_Omega_Cmd = 0.0f;
    Cmd_Velocity = 0.0f;
    Enable = 0;
}

/**
 * @brief 每2ms控制周期调用: 缓存输入、推进状态机, 返回本周期生效的wz目标
 *
 * @param __Now_Yaw 陀螺积分航向角(rad)
 * @param __Ramp_Omega 斜坡后的wz目标(rad/s), 保持态作为输出底值
 * @param __Target_Omega_Command 原始转向指令(rad/s), 判"用户想不想转"
 * @param __Cmd_Velocity 平移指令模(m/s), 判"在不在走"
 * @param __Enable 底盘使能(1=允许保持)
 * @return float 本周期生效的wz目标(rad/s, 已含死区与变化率限幅)
 */
float Class_FSM_Chassis_Yaw_Hold::Update(float __Now_Yaw, float __Ramp_Omega, float __Target_Omega_Command,
                                         float __Cmd_Velocity, uint8_t __Enable)
{
    // 缓存本周期输入, 状态转移逻辑在Reload_TIM_Status_PeriodElapsedCallback里使用
    Now_Yaw = __Now_Yaw;
    Ramp_Omega = __Ramp_Omega;
    Target_Omega_Cmd = __Target_Omega_Command;
    Cmd_Velocity = __Cmd_Velocity;
    Enable = __Enable;

    // 非保持态(静止/松杆/正在主动转向/失能)：基准持续跟随当前航向。
    // 不能"进入直行那一刻才锁存"——起步瞬间可能已经甩掉几度，锁存等于把歪掉的角度当成
    // 目标，外环就永远纠不回来；跟随到起步前一刻才能把这段甩尾拉回来
    if (Now_Status_Serial == Yaw_Hold_Status_IDLE)
    {
        Yaw_Ref = Now_Yaw;
    }

    // 推进状态机(父类计时 + 本类状态转移)
    Reload_TIM_Status_PeriodElapsedCallback();

    // 保持态：航向偏左(θ>θ_ref)时 dθ<0 → wz目标为负 → 顺时针转回，符号与车体系一致
    float wz_target = Ramp_Omega;
    if (Now_Status_Serial == Yaw_Hold_Status_HOLD)
    {
        float d_theta = Yaw_Ref - Now_Yaw;
        // 死区用"削减"而不是归零：保留死区外的连续量，避免在阈值边界抖振
        if (d_theta > YAW_HOLD_DB)
        {
            d_theta -= YAW_HOLD_DB;
        }
        else if (d_theta < -YAW_HOLD_DB)
        {
            d_theta += YAW_HOLD_DB;
        }
        else
        {
            d_theta = 0.0f;
        }
        wz_target += YAW_HOLD_KP * d_theta;
        Math_Constrain(&wz_target, -YAW_HOLD_WZ_MAX, YAW_HOLD_WZ_MAX);
    }

    // 变化率限幅：退出保持的瞬间目标可能从±限幅突变到0，直接跳变会把车扭一下
    Math_Constrain(&wz_target, Omega_Out - YAW_HOLD_WZ_SLEW, Omega_Out + YAW_HOLD_WZ_SLEW);
    Omega_Out = wz_target;

    return (Omega_Out);
}

/**
 * @brief 直行航向保持状态机周期回调(2ms一次): 父类计时 + 状态转移
 * IDLE→(使能 + 无转向指令 + 在平移)→HOLD; 任一条件失效回IDLE
 *
 */
void Class_FSM_Chassis_Yaw_Hold::Reload_TIM_Status_PeriodElapsedCallback()
{
    // 父类计时: Status[当前状态].Time 每2ms自增一次
    Class_FSM::Reload_TIM_Status_PeriodElapsedCallback();

    // 保持条件：想走直线(不想转 + 在走 + 底盘使能)
    bool want_hold = (Enable != 0)
                  && (fabsf(Target_Omega_Cmd) < YAW_HOLD_CMD_W)
                  && (Cmd_Velocity > YAW_HOLD_CMD_V);

    switch (Now_Status_Serial)
    {
        case Yaw_Hold_Status_IDLE:
        {
            if (want_hold)
            {
                Set_Status(Yaw_Hold_Status_HOLD);
            }
        }
        break;

        case Yaw_Hold_Status_HOLD:
        {
            if (!want_hold)
            {
                Set_Status(Yaw_Hold_Status_IDLE);
            }
        }
        break;
    }
}

/**
 * @brief 舵向角解算（三舵轮逆运动学，含Y形自锁）
 *
 */
void Class_Steering_Wheel_Chassis::Stree_Angle_Resolution()
{
    // 底盘失能：全部开环零输出，不进入舵向闭环，也不推进Y形自锁
    // 注意DM控制帧是调用即发送，这里若仍跑闭环，会先发一帧真实扭矩再被0覆盖，
    // 电机会收到500Hz的扭矩脉冲（表现为持续嗡鸣）
    if (Chassis_Control_Type == Chassis_Control_Type_DISABLE)
    {
        for (uint8_t i = 0; i < STEERING_WHEEL_NUM; i++)
        {
            Motor_Wheel[i].Set_DJI_Motor_Control_Method(DJI_Motor_Control_Method_OPENLOOP);
            Motor_Wheel[i].PID_Omega.Set_Integral_Error(0.0f);
            Motor_Wheel[i].Set_Out(0.0f);

            Steer_Set_Method(i, DJI_Motor_Control_Method_OPENLOOP);
            Steer_Clear_Integral(i);
            Steer_Set_Out(i, 0.0f);
        }
        return;
    }

    // 磁编安全检查：任一舵向磁编离线，全部电机立即停转
    uint8_t Encoder_Offline_Flag = 0;
    for (uint8_t i = 0; i < STEERING_WHEEL_NUM; i++)
    {
        if (Steer_Get_MA600(i) == MA600_Status_DISABLE)
        {
            Encoder_Offline_Flag = 1;
        }
    }
    if (Encoder_Offline_Flag)
    {
        buzzer_setTask(&buzzer, BUZZER_DJI_STARTUP_PRIORITY);
        for (uint8_t i = 0; i < STEERING_WHEEL_NUM; i++)
        {
            Motor_Wheel[i].Set_DJI_Motor_Control_Method(DJI_Motor_Control_Method_OPENLOOP);
            Motor_Wheel[i].PID_Omega.Set_Integral_Error(0.0f);
            Motor_Wheel[i].Set_Out(0.0f);

            Steer_Set_Method(i, DJI_Motor_Control_Method_OPENLOOP);
            Steer_Clear_Integral(i);
            Steer_Set_Out(i, 0.0f);
        }
        Motor_Steer_DM.Set_Torque_Feedforward(0.0f);   // 失能时撤除静摩擦前馈
        return;
    }

    // 松杆冻结舵向角锁存(松杆上升沿锁存一次, 冻结期间保持恒定目标)
    static float Freeze_Angle[STEERING_WHEEL_NUM] = {0.0f, 0.0f, 0.0f};

#if CHASSIS_LOCK_BRAKE_FSM
    // 静止自锁状态机推进(松杆判定/停稳判定/500ms计时收编于 Class_FSM_Chassis_Lock_Brake, 本函数只做执行动作)
    Lock_Brake.Update(Target_Velocity_X, Target_Velocity_Y, Target_Omega,
                      Now_Velocity_X, Now_Velocity_Y, Now_Omega);

    const float Lock_Angle[STEERING_WHEEL_NUM] = {LOCK_ANGLE_0, LOCK_ANGLE_1, LOCK_ANGLE_2};

    // 杆量回中与松杆上升沿由状态机提供(自锁与刹停冻结共用)
    uint8_t Stick_Released = Lock_Brake.Get_Stick_Released();
    uint8_t Stick_Release_Edge = Lock_Brake.Get_Stick_Release_Edge();

    // Y形自锁执行态: 舵向就近转自锁角, 轮速指令清零, 本周期逆解算到此为止
    if (Lock_Brake.Get_Now_Status_Serial() == Lock_Brake_Status_LOCKED)
    {
        // 自锁分支在下面for之前就return，不会走到前馈计算那一段；
        // 必须在这里清零，否则上一周期算出的前馈扭矩会一直挂着推舵轴
        Motor_Steer_DM.Set_Torque_Feedforward(0.0f);
        for (int i = 0; i < STEERING_WHEEL_NUM; i++)
        {
            Steer_Set_Method(i, DJI_Motor_Control_Method_AGV_MODE);

            // 舵向就近转到自锁角（优劣弧处理）
            float Now_Angle = Steer_Get_Angle(i);
            float delta_Angle = Normalize_Angle_Radian_PI_to_PI(Lock_Angle[i] - Now_Angle);
            if (delta_Angle > PI / 2.0f)
            {
                delta_Angle -= PI;
            }
            else if (delta_Angle < -PI / 2.0f)
            {
                delta_Angle += PI;
            }

            Steer_Set_Target(i, Now_Angle + delta_Angle);
            Steer_Set_Transform(i, Now_Angle);
            Steer_TIM_PID(i);
            Target_Wheel_Omega[i] = 0.0f;
        }
        return;
    }
#else
    // 自锁关闭：不做松杆冻结，始终按逆解算给出目标
    uint8_t Stick_Released = 0;
    uint8_t Stick_Release_Edge = 0;
#endif

    // 斜坡后的底盘整体速度（SI单位）
    // X向叠加破锚摆振注入（取上周期值）：注入须同时加到逆解算/X速度环/steer_scale三处，
    // 否则舵向目标仍用纯斜坡值，摆振无效
    float Wiggle_VX = 0.0f;
#if CHASSIS_WIGGLE_BREAKAWAY
    Wiggle_VX = Wiggle_Breakaway.Get_Wiggle_Vx();
#endif
    float Vx_Body = Slope_Velocity_X.Get_Out() + Wiggle_VX;   // m/s，向左为正
    float Vy_Body = Slope_Velocity_Y.Get_Out();   // m/s，向前为正
    // 用叠加了航向外环的有效值：舵向逆解与wz环必须看到同一个目标，否则轮子转向与力矩打架
    float W_Body  = Omega_Target_Effective;       // rad/s，俯视逆时针为正

    for (int i = 0; i < STEERING_WHEEL_NUM; i++)
    {
        Steer_Set_Method(i, DJI_Motor_Control_Method_AGV_MODE);

        // 三舵轮逆运动学
        float Wheel_Vx = Vx_Body + W_Body * Wheel_Pos_Y[i];
        float Wheel_Vy = Vy_Body - W_Body * Wheel_Pos_X[i];

        float Wheel_Speed = sqrtf(Wheel_Vx * Wheel_Vx + Wheel_Vy * Wheel_Vy);

        float Now_Angle = Steer_Get_Angle(i);
        float Target_Angle;
        // 轮速指令方向：低速时沿用上次有效方向，而不是当前实测角。
        // 原因：小转速指令时单轮线速正好在0.15m/s死区边缘，若在"保持实测角"和
        // "atan2重新解算"之间来回切换，再叠加180°翻转，行进轮目标轮速会每秒翻转
        // 1~2次，表现为"一会儿正常一会儿猛转"（实测15s内翻转22次）
        static float Last_Dir[STEERING_WHEEL_NUM] = {0.0f, 0.0f, 0.0f};
        if (Stick_Released)
        {
            // 松杆冻结：锁存松杆瞬间的舵向角并保持恒定目标，沿当前轮面刹车/滑行。
            // 若跟随衰减中的目标，方向会突变/抖动把车甩偏；恒定目标使拖移产生真实误差，
            // 位置环主动回顶，抑制舵轴被地面拖转
            if (Stick_Release_Edge)
            {
                Freeze_Angle[i] = Now_Angle;
            }
            Target_Angle = Freeze_Angle[i];
        }
        else if (Wheel_Speed < 0.15f)
        {
            // 跟随死区：轮速指令模<0.15m/s时方向无意义，沿用上次有效方向
            Target_Angle = Last_Dir[i];
        }
        else
        {
            float dir = atan2f(Wheel_Vx, Wheel_Vy);
            // 与上次方向连续化：选择最近的等价角，避免±180°跳变
            Target_Angle = Last_Dir[i] + Normalize_Angle_Radian_PI_to_PI(dir - Last_Dir[i]);
            Last_Dir[i] = Target_Angle;
        }

        // 优劣弧优化（带滞回）：仅在另一侧确实更近时才翻转，避免目标在±90°边界
        // 反复翻转导致 Wheel_Speed 正负跳变
        static uint8_t Flip_State[STEERING_WHEEL_NUM] = {0, 0, 0};
        float d_orig = Normalize_Angle_Radian_PI_to_PI(Target_Angle - Now_Angle);
        float d_flip = Normalize_Angle_Radian_PI_to_PI(Target_Angle + PI - Now_Angle);
        if (!Flip_State[i] && fabsf(d_flip) < fabsf(d_orig) - STEER_FLIP_HYST)
        {
            Flip_State[i] = 1;
        }
        else if (Flip_State[i] && fabsf(d_orig) < fabsf(d_flip) - STEER_FLIP_HYST)
        {
            Flip_State[i] = 0;
        }
        float delta_Angle = Flip_State[i] ? d_flip : d_orig;
        if (Flip_State[i])
        {
            Wheel_Speed = -Wheel_Speed;
        }

        Steer_Set_Target(i, Now_Angle + delta_Angle);
        Steer_Set_Transform(i, Now_Angle);
        // 前舵静摩擦前馈（带滞回）：小角度误差时PID输出顶不过静摩擦，会留下可见静差；
        // 误差>STEER_FF_ON 时沿误差方向叠加固定扭矩，<STEER_FF_OFF 或反向时撤除
        if (i == 0)
        {
            static float ff_dir = 0.0f;
            float abs_d = fabsf(delta_Angle);
            if (ff_dir == 0.0f && abs_d > STEER_FF_ON)
            {
                ff_dir = (delta_Angle > 0.0f) ? 1.0f : -1.0f;
            }
            else if (ff_dir != 0.0f && (abs_d < STEER_FF_OFF || delta_Angle * ff_dir < 0.0f))
            {
                ff_dir = 0.0f;
            }
            Motor_Steer_DM.Set_Torque_Feedforward(ff_dir * STEER_FF_TORQUE);
        }
        Steer_TIM_PID(i);

        // 舵向PID输出变化率限制（防抖动）
        float steer_out_now = Steer_Get_Out(i);
        float steer_out_delta = steer_out_now - steer_out_last[i];
        if (fabsf(steer_out_delta) > STEER_OUT_SLEW)
        {
            steer_out_now = steer_out_last[i] + copysignf(STEER_OUT_SLEW, steer_out_delta);
            Steer_Set_Out(i, steer_out_now);
            Steer_ReOutput(i);
        }
        steer_out_last[i] = steer_out_now;

        // 线速度→轮子自转角速度(rad/s)，乘机械滚动方向符号
        Target_Wheel_Omega[i] = Wheel_Speed / Wheel_Radius[i] * Wheel_Roll_Sign[i];
    }
}

/**
 * @brief 摆振状态机初始化: 三个状态, 初始为监测态
 *
 */
void Class_FSM_Chassis_Wiggle::Init()
{
    Class_FSM::Init(3, Wiggle_Status_IDLE);

    Detect_Cnt = 0;
    Wiggle_Vx = 0.0f;
    Fout_Sum_Last = 0.0f;
    Fcmd_Sum_Last = 0.0f;
    Wheel_Omega_Sum = 0.0f;
    Now_Vx = 0.0f;
    Now_Vy = 0.0f;
    Tgt_Vx = 0.0f;
    Tgt_Vy = 0.0f;
}

/**
 * @brief 每2ms控制周期调用: 缓存输入并推进状态机
 *
 * @param __Wheel_Omega_Sum 三轮角速度绝对值之和(rad/s)
 * @param __Now_Velocity_X 车体实际Vx(m/s)
 * @param __Now_Velocity_Y 车体实际Vy(m/s)
 * @param __Target_Velocity_X 斜坡后目标Vx(m/s, 取注入前斜坡输出)
 * @param __Target_Velocity_Y 斜坡后目标Vy(m/s)
 * @return float X向摆振注入量(m/s, 非摆振状态恒为0)
 */
float Class_FSM_Chassis_Wiggle::Update(float __Wheel_Omega_Sum, float __Now_Velocity_X, float __Now_Velocity_Y,
                                       float __Target_Velocity_X, float __Target_Velocity_Y)
{
    // 缓存本周期输入, 状态转移逻辑在Reload_TIM_Status_PeriodElapsedCallback里使用
    Wheel_Omega_Sum = __Wheel_Omega_Sum;
    Now_Vx = __Now_Velocity_X;
    Now_Vy = __Now_Velocity_Y;
    Tgt_Vx = __Target_Velocity_X;
    Tgt_Vy = __Target_Velocity_Y;

    // 全局节拍(跨状态累计, Set_Status不清零)：方波相位基准
    // 用状态内Time会每次进ACTIVE都从sin(0)起步恒取+AMP，导致"只往左偏"
    Global_Tick++;

    // 推进状态机(父类计时 + 本类状态转移)
    Reload_TIM_Status_PeriodElapsedCallback();

    return (Wiggle_Vx);
}

/**
 * @brief 摆振状态机周期回调(2ms一次): 状态计时与转移逻辑
 *
 */
void Class_FSM_Chassis_Wiggle::Reload_TIM_Status_PeriodElapsedCallback()
{
    // 父类计时: Status[当前状态].Time 每2ms自增一次
    Class_FSM::Reload_TIM_Status_PeriodElapsedCallback();

    switch (Now_Status_Serial)
    {
        case Wiggle_Status_IDLE: //监测态
        {
            Wiggle_Vx = 0.0f;

            // 堵转四判据：需求贴圆 + 三轮停转 + 车体未动 + 有驱动意图
            // 用fcmd是否钳在摩擦圆上限判断力分配饱和，避免被功率限制器的收缩效应干扰
            bool f_at_circle = (Flim_Sum_Last > 1.0f)
                               && (fabsf(Fcmd_Sum_Last) >= WIGGLE_FLIM_RATIO * Flim_Sum_Last);
            bool wheels_stop = (Wheel_Omega_Sum < WIGGLE_OMEGA_SUM_MAX);
            bool body_stop = (sqrtf(Now_Vx * Now_Vx + Now_Vy * Now_Vy) < WIGGLE_V_BODY_MAX);
            bool cmd_intent = (fabsf(Tgt_Vy) > WIGGLE_CMD_VY_MIN);

            if (f_at_circle && wheels_stop && body_stop && cmd_intent)
            {
                Detect_Cnt++;
            }
            else
            {
                Detect_Cnt = 0;
            }

            // 四判据连续保持 WIGGLE_DETECT_TIME_MS 才确认堵转, 转入摆振
            if (Detect_Cnt >= (uint16_t)(WIGGLE_DETECT_TIME_MS * 0.5f))
            {
                Detect_Cnt = 0;
                Set_Status(Wiggle_Status_ACTIVE);
            }
        }
        break;

        case Wiggle_Status_ACTIVE: //摆振态
        {
            // X向方波注入（每半周期满幅保持）：0.5Hz方波每向保持500ms，
            // 给舵向转位并建立滚动的时间窗；相位用全局节拍保证±AMP交替
            Wiggle_Vx = (sinf(2.0f * PI * WIGGLE_FREQ * (float)Global_Tick * 0.002f) >= 0.0f)
                        ? WIGGLE_AMP : -WIGGLE_AMP;

            // 破锚成功判据: 速度在目标方向上的带符号投影(区分向前破锚与向坡下溜车)
            float tgt_norm = sqrtf(Tgt_Vx * Tgt_Vx + Tgt_Vy * Tgt_Vy);
            float v_proj = 0.0f;
            if (tgt_norm > 0.01f)
            {
                v_proj = (Now_Vx * Tgt_Vx + Now_Vy * Tgt_Vy) / tgt_norm;
            }

            // 松杆判据看总驱动意图模：用户Y换X过程中Tgt_Vy会划过零点，
            // 只判|Tgt_Vy|会把换向误判成松杆
            if (sqrtf(Tgt_Vx * Tgt_Vx + Tgt_Vy * Tgt_Vy) <= WIGGLE_CMD_VY_MIN) //中途松杆: 立即撤除回监测态
            {
                Wiggle_Vx = 0.0f;
                Set_Status(Wiggle_Status_IDLE);
            }
            else if (v_proj > WIGGLE_EXIT_V) //破锚成功: 撤除摆振回监测态
            {
                Wiggle_Vx = 0.0f;
                Set_Status(Wiggle_Status_IDLE);
            }
            else if (Status[Wiggle_Status_ACTIVE].Time >= (uint32_t)(WIGGLE_TIMEOUT_MS * 0.5f)) //超时未破锚
            {
                Wiggle_Vx = 0.0f;
                Set_Status(Wiggle_Status_COOLDOWN);
            }
        }
        break;

        case Wiggle_Status_COOLDOWN: //冷却态
        {
            Wiggle_Vx = 0.0f;

            // 冷却结束回监测态重新检测(堵转若仍在会再次触发摆振)
            if (Status[Wiggle_Status_COOLDOWN].Time >= (uint32_t)(WIGGLE_COOLDOWN_MS * 0.5f))
            {
                Set_Status(Wiggle_Status_IDLE);
            }
        }
        break;
    }
}

/**
 * @brief 静止自锁状态机初始化: 四状态, 初始为正常控制态
 *
 */
void Class_FSM_Chassis_Lock_Brake::Init()
{
    Class_FSM::Init(4, Lock_Brake_Status_NORMAL);

    Stick_Released = 0;
    Stick_Released_Last = 0;
    Stick_Release_Edge = 0;
    Tgt_Vx = 0.0f;
    Tgt_Vy = 0.0f;
    Tgt_W = 0.0f;
    Now_Vx = 0.0f;
    Now_Vy = 0.0f;
    Now_W = 0.0f;
}

/**
 * @brief 每2ms控制周期调用: 缓存输入, 判定松杆沿并推进状态机
 *
 * @param __Target_Velocity_X 斜坡前目标Vx(m/s)
 * @param __Target_Velocity_Y 斜坡前目标Vy(m/s)
 * @param __Target_Omega 斜坡前目标W(rad/s)
 * @param __Now_Velocity_X 实际Vx(m/s)
 * @param __Now_Velocity_Y 实际Vy(m/s)
 * @param __Now_Omega 实际W(rad/s)
 */
void Class_FSM_Chassis_Lock_Brake::Update(float __Target_Velocity_X, float __Target_Velocity_Y, float __Target_Omega,
                                          float __Now_Velocity_X, float __Now_Velocity_Y, float __Now_Omega)
{
    // 缓存本周期输入, 状态转移逻辑在Reload_TIM_Status_PeriodElapsedCallback里使用
    Tgt_Vx = __Target_Velocity_X;
    Tgt_Vy = __Target_Velocity_Y;
    Tgt_W = __Target_Omega;
    Now_Vx = __Now_Velocity_X;
    Now_Vy = __Now_Velocity_Y;
    Now_W = __Now_Omega;

    // 杆量回中判定(松杆): 自锁与刹停冻结共用, 阈值取值依据见 crt_chassis.h 的 LOCK_STICK_RELEASE_TH
    Stick_Released = (fabsf(Tgt_Vx) < LOCK_STICK_RELEASE_TH
                   && fabsf(Tgt_Vy) < LOCK_STICK_RELEASE_TH
                   && fabsf(Tgt_W) < LOCK_STICK_RELEASE_TH);
    Stick_Release_Edge = (Stick_Released && !Stick_Released_Last);
    Stick_Released_Last = Stick_Released;

    // 推进状态机(父类计时 + 本类状态转移)
    Reload_TIM_Status_PeriodElapsedCallback();
}

/**
 * @brief 静止自锁状态机周期回调(2ms一次): 状态计时与转移逻辑
 * NORMAL→松杆→FREEZE→停稳→SETTLE_WAIT→计满500ms→LOCKED; 任意状态拨杆回NORMAL
 *
 */
void Class_FSM_Chassis_Lock_Brake::Reload_TIM_Status_PeriodElapsedCallback()
{
    // 父类计时: Status[当前状态].Time 每2ms自增一次
    Class_FSM::Reload_TIM_Status_PeriodElapsedCallback();

    // 停稳判定：目标清零不等于停稳，高功率挡松杆滑行时间长，
    // 未停稳就转Y形锁会被舵向转位甩偏
    bool speed_settled = (fabsf(Now_Vx) < LOCK_SETTLE_V
                       && fabsf(Now_Vy) < LOCK_SETTLE_V
                       && fabsf(Now_W) < LOCK_SETTLE_W);

    switch (Now_Status_Serial)
    {
        case Lock_Brake_Status_NORMAL: //正常遥控控制
        {
            // 松杆即进入冻结刹停态(舵向锁存动作由 Stree_Angle_Resolution 在松杆上升沿执行)
            if (Stick_Released)
            {
                Set_Status(Lock_Brake_Status_FREEZE);
            }
        }
        break;

        case Lock_Brake_Status_FREEZE: //松杆滑行/刹车: 沿锁存轮向刹停, 此态不计时
        {
            if (!Stick_Released) //重新拨杆: 回正常控制
            {
                Set_Status(Lock_Brake_Status_NORMAL);
            }
            else if (speed_settled) //已停稳: 进入500ms自锁计时
            {
                Set_Status(Lock_Brake_Status_SETTLE_WAIT);
            }
            // 未停稳: 停留本态，刹停后重新计时
        }
        break;

        case Lock_Brake_Status_SETTLE_WAIT: //已停稳, 500ms计时等待转Y形
        {
            if (!Stick_Released) //重新拨杆: 回正常控制
            {
                Set_Status(Lock_Brake_Status_NORMAL);
            }
            else if (!speed_settled) //计时期间被推动/扰动: 退回冻结态重新等停(计时随之清零)
            {
                Set_Status(Lock_Brake_Status_FREEZE);
            }
            else if (Status[Lock_Brake_Status_SETTLE_WAIT].Time >= (uint32_t)(LOCK_DELAY_MS * 0.5f)) //2ms×250=500ms
            {
                Set_Status(Lock_Brake_Status_LOCKED);
            }
        }
        break;

        case Lock_Brake_Status_LOCKED: //Y形自锁保持
        {
            // 拨杆解锁；车被推动但杆仍回中时保持自锁
            if (!Stick_Released)
            {
                Set_Status(Lock_Brake_Status_NORMAL);
            }
        }
        break;
    }
}

/**
 * @brief IMU锚死打滑守卫状态机初始化: 三状态, 初始为监测态
 *
 */
void Class_FSM_Chassis_Stall_Guard::Init()
{
    Class_FSM::Init(3, Stall_Guard_Status_IDLE);

    V_Est_Fwd = 0.0f;
    V_Est_Lat = 0.0f;
    for (uint8_t i = 0; i < STEERING_WHEEL_NUM; i++)
    {
        Shrink[i] = 1.0f;
        V_Roll[i] = 0.0f;
    }
    A_Fwd_True = 0.0f;
    A_Lat_True = 0.0f;
    Cmd_V_Body = 0.0f;
    Gyro_Yaw = 0.0f;
    Detect_Cnt = 0;
}

/**
 * @brief 每2ms控制周期调用: 漏极积分推进速度估计, 缓存输入并推进状态机
 *
 * @param __A_Fwd_True 去重力后前向真实加速度(m/s², 调用点由IMU比力−g·sin(climb)算得)
 * @param __A_Lat_True 去重力后侧向真实加速度(m/s², 调用点由IMU比力+g·sin(tilt)算得)
 * @param __Cmd_V_Body 斜坡后平移指令模(m/s)
 * @param __V_Roll 逐轮滚动速度数组(m/s, 带滚动方向符号)
 * @param __Gyro_Yaw 陀螺偏航角速度(rad/s)
 */
void Class_FSM_Chassis_Stall_Guard::Update(float __A_Fwd_True, float __A_Lat_True, float __Cmd_V_Body,
                                           const float *__V_Roll, float __Gyro_Yaw)
{
    // 漏极积分推进车体速度独立估计：v += (a − λ·v)·dt，dt=0.002s；
    // λ使零偏漂移有界(稳态≈零偏/λ)，且三状态共用、持续更新
    V_Est_Fwd += (__A_Fwd_True - STALL_GUARD_VEL_LEAK * V_Est_Fwd) * 0.002f;
    V_Est_Lat += (__A_Lat_True - STALL_GUARD_VEL_LEAK * V_Est_Lat) * 0.002f;

    // 缓存本周期输入, 状态转移逻辑在Reload_TIM_Status_PeriodElapsedCallback里使用
    A_Fwd_True = __A_Fwd_True;
    A_Lat_True = __A_Lat_True;
    Cmd_V_Body = __Cmd_V_Body;
    for (uint8_t i = 0; i < STEERING_WHEEL_NUM; i++)
    {
        V_Roll[i] = __V_Roll[i];
    }
    Gyro_Yaw = __Gyro_Yaw;

    // 推进状态机(父类计时 + 本类状态转移)
    Reload_TIM_Status_PeriodElapsedCallback();
}

/**
 * @brief IMU锚死打滑守卫状态机周期回调(2ms一次): 状态计时与转移逻辑
 * IDLE→四判据持续300ms→ACTIVE→车动/松杆/超时2s→COOLDOWN→计满500ms→IDLE
 *
 */
void Class_FSM_Chassis_Stall_Guard::Reload_TIM_Status_PeriodElapsedCallback()
{
    // 父类计时: Status[当前状态].Time 每2ms自增一次
    Class_FSM::Reload_TIM_Status_PeriodElapsedCallback();

    switch (Now_Status_Serial)
    {
        case Stall_Guard_Status_IDLE: //监测态
        {
            // 恢复全额摩擦圆(监测/冷却态一律不收缩, 收缩仅在ACTIVE期间生效)
            for (uint8_t i = 0; i < STEERING_WHEEL_NUM; i++)
            {
                Shrink[i] = 1.0f;
            }

            // 纯打滑四判据（IMU独立参照，不依赖轮速正解算）：
            // ①有驱动意图 ②IMU积分速度模<V_BODY(车没动) ③max|v_roll|>V_SPIN(轮在转)
            // ④|gyro_yaw|<上限(排除小陀螺/转向，其离心加速度会污染v_est)
            bool cmd_intent = (Cmd_V_Body > STALL_GUARD_CMD_V_MIN);
            bool body_stop = (sqrtf(V_Est_Fwd * V_Est_Fwd + V_Est_Lat * V_Est_Lat) < STALL_GUARD_V_BODY);
            float max_v_roll = 0.0f;
            for (uint8_t i = 0; i < STEERING_WHEEL_NUM; i++)
            {
                if (fabsf(V_Roll[i]) > max_v_roll)
                {
                    max_v_roll = fabsf(V_Roll[i]);
                }
            }
            bool wheel_spinning = (max_v_roll > STALL_GUARD_V_SPIN);
            bool not_rotating = (fabsf(Gyro_Yaw) < STALL_GUARD_OMEGA_MAX);

            if (cmd_intent && body_stop && wheel_spinning && not_rotating)
            {
                Detect_Cnt++;
            }
            else
            {
                Detect_Cnt = 0;
            }

            // 四判据连续保持 STALL_GUARD_CONFIRM_T 才确认纯打滑, 转入守卫
            if (Detect_Cnt >= (uint16_t)(STALL_GUARD_CONFIRM_T * 0.5f))
            {
                Detect_Cnt = 0;
                Set_Status(Stall_Guard_Status_ACTIVE);
            }
        }
        break;

        case Stall_Guard_Status_ACTIVE: //守卫态
        {
            // 逐轮空转判定：|v_roll|>V_SPIN则收缩该轮摩擦圆；每周期重判，
            // 转速回落后自动恢复，缺额由重分配转给有裕度轮
            for (uint8_t i = 0; i < STEERING_WHEEL_NUM; i++)
            {
                Shrink[i] = (fabsf(V_Roll[i]) > STALL_GUARD_V_SPIN) ? STALL_GUARD_F_LIM_KEEP : 1.0f;
            }

            // 破锚成功：IMU速度模超过EXIT_V（进入0.10/退出0.15滞回，防临界抖动）
            float v_est_norm = sqrtf(V_Est_Fwd * V_Est_Fwd + V_Est_Lat * V_Est_Lat);
            if (v_est_norm > STALL_GUARD_EXIT_V)
            {
                Set_Status(Stall_Guard_Status_COOLDOWN);
            }
            // 松杆：驱动意图消失立即撤守，回监测态
            else if (Cmd_V_Body <= STALL_GUARD_CMD_V_MIN)
            {
                Set_Status(Stall_Guard_Status_IDLE);
            }
            // 超时：守卫最长2s，防IMU零偏漂移/持续振动导致永久砍力
            else if (Status[Stall_Guard_Status_ACTIVE].Time >= (uint32_t)(STALL_GUARD_ACTIVE_T * 0.5f))
            {
                Set_Status(Stall_Guard_Status_COOLDOWN);
            }
        }
        break;

        case Stall_Guard_Status_COOLDOWN: //冷却态
        {
            // 冷却期间恢复全额摩擦圆(恢复正常控制顶住), 观察车动情况
            for (uint8_t i = 0; i < STEERING_WHEEL_NUM; i++)
            {
                Shrink[i] = 1.0f;
            }

            // 计满回监测态重新检测（堵转仍在会再次触发）
            if (Status[Stall_Guard_Status_COOLDOWN].Time >= (uint32_t)(STALL_GUARD_COOLDOWN_T * 0.5f))
            {
                Set_Status(Stall_Guard_Status_IDLE);
            }
        }
        break;
    }
}

float Fx, Fy, bbb;

// 牵引力控制(打滑反馈)状态: 每轮滚动-平移速度差的低通滤波值(m/s), DISABLE时清零
static float TC_Slip_F[STEERING_WHEEL_NUM] = {0.0f, 0.0f, 0.0f};

/**
 * @brief 力控速度解算（PID输出力→3轮力分配→扭矩输出）
 *
 */
void Class_Steering_Wheel_Chassis::Force_Speed_Resolution()
{
    switch (Chassis_Control_Type)
    {
    case (Chassis_Control_Type_DISABLE):
    {
        // 底盘失能
        for (int i = 0; i < STEERING_WHEEL_NUM; i++)
        {
#if CHASSIS_LOOP_LADRC
            // 清TD/观测器历史, 防止再使能瞬间输出跳变
            LADRC_Velocity_X.Reset();
            LADRC_Velocity_Y.Reset();
            LADRC_Omega.Reset();
#else
            PID_Velocity_X.Set_Integral_Error(0.0f);
            PID_Velocity_Y.Set_Integral_Error(0.0f);
            PID_Omega.Set_Integral_Error(0.0f);
#endif
#if CHASSIS_B0_CALIB
            // 失能时复位标定状态机, 防止再使能时继续施力(与速度环用PID还是LADRC无关)
            B0_Calib_State = 0.0f;
            B0_Calib_Trigger = 0.0f;
#endif
        }

        for (int i = 0; i < STEERING_WHEEL_NUM; i++)
        {
            TC_Slip_F[i] = 0.0f;    //清打滑滤波状态, 防再使能瞬间残留旧值误削力
            Motor_Wheel[i].Disable();
            Steer_Disable(i);
        }

#if CHASSIS_IMU_STALL_GUARD
        Stall_Guard.Reset();        //守卫回监测态并清速度估计/收缩因子, 防再使能瞬间残留误砍力
#endif

        break;
    }
    case (Chassis_Control_Type_FLLOW):
    case (Chassis_Control_Type_SPIN_Positive):
    case (Chassis_Control_Type_SPIN_NePositive):
    case (Chassis_Control_Type_Drive):
    {
#if CHASSIS_IMU_STALL_GUARD
        // IMU锚死打滑守卫：先去重力算真实加速度再喂状态机（须在PID计算前，
        // ACTIVE时本周期即清积分/收缩f_lim）；前向a=比力−g·sin(climb)，
        // 侧向a=比力+g·sin(tilt)，坡上静止残差应≈0
        {
            float sg_climb = -(IMU->Get_Rad_Roll() - IMU_ROLL_OFFSET_DEG * 0.0174532925f); //抬头为正(与f_lim坡道修正同源)
            float sg_tilt  =  IMU->Get_Rad_Pitch() - IMU_PITCH_OFFSET_DEG * 0.0174532925f; //左倾为正(2026-12-17实测)
            float sg_a_fwd =  Ins_Accel_Y_b - GRAVITY_ACCELERATE * sinf(sg_climb);
            // 注意: 左倾(Pitch>0)时加速度计左向分量读到 +g·sin，必须减去才得到真实侧向加速度；
            // 原代码为 "+"，符号与实测相反（该功能当前关闭，修正后备开启）
            float sg_a_lat =  Ins_Accel_X_b - GRAVITY_ACCELERATE * sinf(sg_tilt);
            float sg_v_roll[STEERING_WHEEL_NUM];
            for (int i = 0; i < STEERING_WHEEL_NUM; i++)
            {
                // 带滚动方向符号的轮滚动速度(m/s), 与dbg_v_roll同口径
                sg_v_roll[i] = Motor_Wheel[i].Get_Now_Omega_Radian() * Wheel_Radius[i] * Wheel_Roll_Sign[i];
            }
            Stall_Guard.Update(sg_a_fwd, sg_a_lat,
                               sqrtf(Slope_Velocity_X.Get_Out() * Slope_Velocity_X.Get_Out()
                                   + Slope_Velocity_Y.Get_Out() * Slope_Velocity_Y.Get_Out()),
                               sg_v_roll, IMU->Get_Gyro_Yaw());

            // 与摆振互斥：守卫接管时强制摆振回监测态，避免两者同时触发
            if (Stall_Guard.Get_Now_Status_Serial() != Stall_Guard_Status_IDLE
                && Wiggle_Breakaway.Get_Now_Status_Serial() != Wiggle_Status_IDLE)
            {
                Wiggle_Breakaway.Set_Status(Wiggle_Status_IDLE);
            }
        }
#endif
#if CHASSIS_WIGGLE_BREAKAWAY
        // 摆振注入到X速度环目标（取上周期值）
        const float vpx_inject = Wiggle_Breakaway.Get_Wiggle_Vx();
#else
        const float vpx_inject = 0.0f;
#endif
#if CHASSIS_IMU_STALL_GUARD
        // 守卫ACTIVE：每周期清速度环积分，切断"Ki加需求→贴圆→功率砍→打滑加剧"死锁链
        if (Stall_Guard.Get_Now_Status_Serial() == Stall_Guard_Status_ACTIVE)
        {
            PID_Velocity_X.Set_Integral_Error(0.0f);
            PID_Velocity_Y.Set_Integral_Error(0.0f);
        }
#endif
#if CHASSIS_LOOP_LADRC
        // X/Y/WZ 三环一阶LADRC, 接口习惯与Class_PID一致, 直接替换
        // 静止冻结：指令与实测都接近0时复位观测器（清z1/z2并输出0）。
        // 旋转/横移/单轮打滑时正解车速失真，ESO会把失真积分成虚假扰动，
        // 实测静止时z2≈-2m/s^2、凭空输出60~80N，触发摩擦圆饱和与"有的轮飞转有的不转"
        // 冻结判据需连续保持30周期(60ms)才生效：平移换向过零瞬间斜坡目标与实测速度同时落进
        // 阈值，若当拍就Reset，会把ESO状态和输出力一起清零、重新建立需要时间，实测表现为
        // 换向中段"力断档"(|LADRC输出|min 多次为0)。真静止时多等60ms无副作用。
        static uint16_t vx_idle_cnt = 0;
        static uint16_t vy_idle_cnt = 0;
        const bool vx_idle = (fabsf(Slope_Velocity_X.Get_Out() + vpx_inject) < 0.05f)
                          && (fabsf(Now_Velocity_X) < 0.08f);
        const bool vy_idle = (fabsf(Slope_Velocity_Y.Get_Out()) < 0.05f)
                          && (fabsf(Now_Velocity_Y) < 0.08f);
        vx_idle_cnt = vx_idle ? ((vx_idle_cnt < 30) ? (uint16_t)(vx_idle_cnt + 1) : 30) : 0;
        vy_idle_cnt = vy_idle ? ((vy_idle_cnt < 30) ? (uint16_t)(vy_idle_cnt + 1) : 30) : 0;
        const bool vx_freeze = (vx_idle_cnt >= 30);
        const bool vy_freeze = (vy_idle_cnt >= 30);

        if (vx_freeze)
        {
            LADRC_Velocity_X.Reset();
        }
        else
        {
            LADRC_Velocity_X.Set_Target(Slope_Velocity_X.Get_Out() + vpx_inject);
            LADRC_Velocity_X.Set_Now(Now_Velocity_X);
            LADRC_Velocity_X.TIM_Adjust_PeriodElapsedCallback();
        }

        if (vy_freeze)
        {
            LADRC_Velocity_Y.Reset();
        }
        else
        {
            LADRC_Velocity_Y.Set_Target(Slope_Velocity_Y.Get_Out());
            LADRC_Velocity_Y.Set_Now(Now_Velocity_Y);
            LADRC_Velocity_Y.TIM_Adjust_PeriodElapsedCallback();
        }

        // 静止冻结: wz目标与实测都接近0、且车体真正静止(三轮不转)时复位，避免ESO把里程计横摆
        // 失真积分成虚假扰动。必须带Chassis_Still：直行时wz目标恒为0、实测也常常<0.08，
        // 只按这两条判会把行驶中的偏航环整环Reset，漂移得不到任何纠正
        const bool wz_idle = (fabsf(Slope_Omega.Get_Out()) < 0.05f)
                          && (fabsf(Now_Omega) < 0.08f)
                          && Chassis_Still;
        if (wz_idle)
        {
            LADRC_Omega.Reset();
        }
        else
        {
            LADRC_Omega.Set_Target(Omega_Target_Effective);
            LADRC_Omega.Set_Now(Now_Omega);
            LADRC_Omega.TIM_Adjust_PeriodElapsedCallback();
        }
#else
        PID_Velocity_X.Set_Target(Slope_Velocity_X.Get_Out() + vpx_inject);
        PID_Velocity_X.Set_Now(Now_Velocity_X);
        PID_Velocity_X.TIM_Adjust_PeriodElapsedCallback();

        PID_Velocity_Y.Set_Target(Slope_Velocity_Y.Get_Out());
        PID_Velocity_Y.Set_Now(Now_Velocity_Y);
        PID_Velocity_Y.TIM_Adjust_PeriodElapsedCallback();

        PID_Omega.Set_Target(Omega_Target_Effective);
        PID_Omega.Set_Now(Now_Omega);
        PID_Omega.TIM_Adjust_PeriodElapsedCallback();
#endif

        float force_x, force_y, torque_omega;

#if CHASSIS_LOOP_LADRC
        force_x      = vx_freeze ? 0.0f : LADRC_Velocity_X.Get_Out();
        force_y      = vy_freeze ? 0.0f : LADRC_Velocity_Y.Get_Out();
        torque_omega = wz_idle ? 0.0f : LADRC_Omega.Get_Out();
#else
        force_x      = PID_Velocity_X.Get_Out();
        force_y      = PID_Velocity_Y.Get_Out();
        torque_omega = PID_Omega.Get_Out();
#endif

        // 重力前馈姿态观测：车头抬起(上坡)→ROLL减小，逆时针转→YAW增大；
        // 底盘前后俯仰对应IMU ROLL(横装)，左右侧倾对应PITCH
        {
            dbg_imu_pitch_deg = IMU->Get_Angle_Pitch();   // 度，左右侧倾
            dbg_imu_roll_deg  = IMU->Get_Angle_Roll();    // 度，前后俯仰(上坡/下坡)
        }

#if CHASSIS_GRAVITY_FF
        // 重力前馈：Ff=-m*g*sin(姿态-零偏)，抵消重力沿坡面/侧倾分量
        // 符号：上坡(车头抬)→ROLL<0→ff_y>0向前；右倾→PITCH>0→ff_x<0向左
        {
            const float g = 9.81f;
            const float deg2rad = 0.0174532925f;
            // 扣平地零偏，避免平地产生虚假前馈力
            float roll_rad  = (IMU->Get_Rad_Roll()  - IMU_ROLL_OFFSET_DEG  * deg2rad);  // 前后俯仰：上坡时<0
            float pitch_rad = (IMU->Get_Rad_Pitch() - IMU_PITCH_OFFSET_DEG * deg2rad);  // 左右侧倾：右倾时>0

            dbg_ff_y = -CHASSIS_TOTAL_MASS * g * sinf(roll_rad);    // 前后前馈(±y)
            dbg_ff_x = -CHASSIS_TOTAL_MASS * g * sinf(pitch_rad);   // 左右前馈(±x)

            force_x += dbg_ff_x;
            force_y += dbg_ff_y;
        }
#endif

        // 转向协调：当舵轮正在转向新方向时，
        // 将输出力与力矩按比例衰减，抑制转向瞬间的抖动
        float steer_vx = Slope_Velocity_X.Get_Out();
        float steer_vy = Slope_Velocity_Y.Get_Out();
        float steer_w  = Omega_Target_Effective;
#if CHASSIS_WIGGLE_BREAKAWAY
        // 摆振注入：仅影响δ→steer_scale衰减路径；舵向目标与X速度环各自已叠加，
        // 必须加在斜坡之后，否则波形被斜坡滤平
        float wiggle_omega_sum = 0.0f;
        for (int wi = 0; wi < STEERING_WHEEL_NUM; wi++)
        {
            wiggle_omega_sum += fabsf(Motor_Wheel[wi].Get_Now_Omega_Radian());
        }
        steer_vx += Wiggle_Breakaway.Update(wiggle_omega_sum, Now_Velocity_X, Now_Velocity_Y, steer_vx, steer_vy);
#endif
        float steer_emax = 0.0f;
        float steer_err_w[STEERING_WHEEL_NUM] = {0.0f, 0.0f, 0.0f};  // 每轮舵向-目标方向夹角δ(rad)，摩擦圆侧向预算用
        if (sqrtf(steer_vx * steer_vx + steer_vy * steer_vy) > 0.05f || fabsf(steer_w) > 0.3f)
        {
            for (int si = 0; si < STEERING_WHEEL_NUM; si++)
            {
                float wv_x = steer_vx + steer_w * Wheel_Pos_Y[si];
                float wv_y = steer_vy - steer_w * Wheel_Pos_X[si];
                float target_dir = atan2f(wv_x, wv_y);
                float now_dir = Steer_Get_Angle(si);
                float err = fabsf(Normalize_Angle_Radian_PI_to_PI(target_dir - now_dir));
                if (err > PI / 2.0f)
                {
                    err = PI - err;   // 短路径翻转180°时二者等价
                }
                steer_err_w[si] = err;
                if (err > steer_emax)
                {
                    steer_emax = err;
                }
            }
        }
        float steer_scale = 1.0f;
        if (steer_emax > STEER_TURN_E0)
        {
            if (steer_emax >= STEER_TURN_E1)
            {
                steer_scale = STEER_TURN_SMIN;
            }
            else
            {
                steer_scale = STEER_TURN_SMIN + (1.0f - STEER_TURN_SMIN)
                            * (STEER_TURN_E1 - steer_emax) / (STEER_TURN_E1 - STEER_TURN_E0);
            }
        }

        // 变化率限制：扭矩平滑衰减/恢复，不允许单周期跳变
        static float steer_scale_last = 1.0f;
        const float steer_dt = 0.002f;
        if (steer_scale > steer_scale_last + STEER_TURN_RATE_UP * steer_dt)
        {
            steer_scale = steer_scale_last + STEER_TURN_RATE_UP * steer_dt;
        }
        if (steer_scale < steer_scale_last - STEER_TURN_RATE_DOWN * steer_dt)
        {
            steer_scale = steer_scale_last - STEER_TURN_RATE_DOWN * steer_dt;
        }
        steer_scale_last = steer_scale;

        force_x      *= steer_scale;
        force_y      *= steer_scale;
        torque_omega *= steer_scale;

#if CHASSIS_B0_CALIB
        // b0标定: 施力窗口内覆盖控制器输出为开环恒定力（OZONE触发, 仅X通道）
        B0_Calib_Inject(&force_x, &force_y, &torque_omega);
#endif

        // 无云台，力向量即车体系，无需坐标旋转
        Fx = force_x;
        Fy = force_y;

        // 3×3力分配矩阵（虚功一致性，与正运动学共用同一矩阵结构）
        // [Fx, Fy, τ]ᵀ = Aᵀ · [f0, f1, f2]ᵀ  →  f = (Aᵀ)⁻¹ · [Fx, Fy, τ]ᵀ
        // M 为 A 的转置：M[0][i]=sinα_i, M[1][i]=cosα_i, M[2][i]=(y_i·sinα_i - x_i·cosα_i)/L
        // 力矩行必须与力行同量级再进阻尼最小二乘：力臂(≈0.27m)和sin/cos(≈1)一起加同一个λ=0.39，
        // τ通道会被压到只剩26.6%实现率(指令49N·m只落地13N·m，实测每米偏13.5°)，而Fy还有88.5%。
        // 统一除以特征长度后三通道一致(τ→80%)，与正运动学里ω列的归一化是同一处理。
        // 注意 F_vec 的力矩项必须同步除以 L，f 仍是真实轮端力N，物理合成 ΣM_real·f = τ 不受影响。

        float M[3][3];
        float F_vec[3] = {force_x, force_y, torque_omega / SPEED_EST_OMEGA_LEN};
        float f[3];

        for (int i = 0; i < STEERING_WHEEL_NUM; i++)
        {
            float alpha = Steer_Get_Angle(i);
            M[0][i] = sinf(alpha);                                    // sinα_i
            M[1][i] = cosf(alpha);                                    // cosα_i
            M[2][i] = (Wheel_Pos_Y[i] * sinf(alpha) - Wheel_Pos_X[i] * cosf(alpha))
                    / SPEED_EST_OMEGA_LEN;                            // (y_i·sinα_i - x_i·cosα_i)/L
        }

        // 阻尼最小二乘力分配：f = M转置 · (M·M转置 + λI)的逆 · F
        float G[3][3] = {{0.0f,0.0f,0.0f},{0.0f,0.0f,0.0f},{0.0f,0.0f,0.0f}};
        for (int r = 0; r < 3; r++)
            for (int c = 0; c < 3; c++)
                for (int i = 0; i < STEERING_WHEEL_NUM; i++)
                    G[r][c] += M[r][i] * M[c][i];
        for (int r = 0; r < 3; r++) G[r][r] += FORCE_ALLOC_DAMP_LAMBDA;
        float z[3];
        Solve3x3(G, F_vec, z);
        for (int i = 0; i < STEERING_WHEEL_NUM; i++)
        {
            f[i] = 0.0f;
            for (int r = 0; r < 3; r++) f[i] += M[r][i] * z[r];
        }

        // 牵引约束重分配：轮面力超过摩擦圆μ·N会打滑，将该轮饱和在圆上，
        // 缺额交有裕度轮重新最小二乘承担
        // 坡道法向载荷修正：上坡载荷后移，前轮减载、后轮各加载半额，总法向=mg·cosθ
        // IMU符号：上坡ROLL<0，故climb=−roll_rad使抬头为正；下坡自动反向
#if CHASSIS_SLOPE_LOAD_SHIFT
        float climb_rad = -(IMU->Get_Rad_Roll() - IMU_ROLL_OFFSET_DEG * 0.0174532925f);
#else
        // 新底盘IMU未标定：按水平路面处理，cos=1、无载荷转移
        float climb_rad = 0.0f;
#endif
        float cos_climb = cosf(climb_rad);
        float load_shift = CHASSIS_TOTAL_MASS * GRAVITY_ACCELERATE * sinf(climb_rad)
                         * (CHASSIS_COM_HEIGHT_M / TRI_HEIGHT_M);
        float f_lim[STEERING_WHEEL_NUM];
        for (int i = 0; i < STEERING_WHEEL_NUM; i++)
        {
            // 静载份额×总法向(mg·cosθ) ∓ 转移项(前轮[0]减载, 后轮各+半); 下限1N防极端坡度负载荷
            float load_n = Wheel_Static_Load_N[i] * cos_climb
                         + ((i == 0) ? -load_shift : load_shift * 0.5f);
            if (load_n < 1.0f)
            {
                load_n = 1.0f;
            }
            f_lim[i] = Wheel_Traction_MU[i] * load_n;
            dbg_load_n[i] = load_n;
            dbg_f_lim[i] = f_lim[i];
            // δ_sat标定观测：v_plane=正运动学行投影，v_roll=轮滚动速度；
            // slip=v_roll-v_plane，直行≈0，90°转弯随δ增大而发散
            float alpha_i = Steer_Get_Angle(i);
            float sin_a = sinf(alpha_i), cos_a = cosf(alpha_i);
            dbg_v_plane[i] = Now_Velocity_X * sin_a + Now_Velocity_Y * cos_a
                           + Now_Omega * (Wheel_Pos_Y[i] * sin_a - Wheel_Pos_X[i] * cos_a);
            dbg_v_roll[i]  = Motor_Wheel[i].Get_Now_Omega_Radian() * Wheel_Radius[i] * Wheel_Roll_Sign[i];
            dbg_steer_err[i] = steer_err_w[i];
#if CHASSIS_FRICTION_CIRCLE_LAT
            // 摩擦圆侧向预算：切向额度=μN·sqrt(1−min(1,δ/δ_sat)²)，
            // δ≥δ_sat时切向归零，避免转位擦地损耗；仅轮速>下限时启用
            // 稳态行驶δ≈0额度自动恢复满值，无需额外状态机。
            float wheel_speed_ms = fabsf(Motor_Wheel[i].Get_Now_Omega_Radian()) * Wheel_Radius[i];
            if (wheel_speed_ms > CHASSIS_LAT_BUDGET_V_MIN)
            {
                float s_lat = steer_err_w[i] / CHASSIS_SLIP_ANGLE_SAT;
                if (s_lat > 1.0f)
                {
                    s_lat = 1.0f;
                }
                float ft_ratio = 0.0f;
                arm_sqrt_f32(1.0f - s_lat * s_lat, &ft_ratio);
                f_lim[i] *= ft_ratio;
            }
            dbg_ft_allow[i] = f_lim[i];
#endif
            // 牵引力控制(打滑反馈)：轮向贴地(δ小)时用滚动-平移速度差判纵向打滑，
            // 超阈值按比例收缩该轮摩擦圆；δ大属转弯侧偏不介入。
            // 阈值随|v_plane|缩放，避免加速/旋转时车体估计滞后被误判为打滑；
            // 平移指令模<0.15时TC整体退出，防止转位时砍力自锁
#if CHASSIS_TC
            if (steer_err_w[i] < CHASSIS_TC_DELTA_MAX
                && sqrtf(steer_vx * steer_vx + steer_vy * steer_vy) > CHASSIS_TC_CMD_V_MIN)
            {
                TC_Slip_F[i] += 0.05f * ((dbg_v_roll[i] - dbg_v_plane[i]) - TC_Slip_F[i]);
            }
            else
            {
                TC_Slip_F[i] = 0.0f;
            }
            float tc_slip_abs = fabsf(TC_Slip_F[i]);
            float tc_thresh = CHASSIS_TC_SLIP_V + CHASSIS_TC_VK * fabsf(dbg_v_plane[i]);
            if (tc_slip_abs > tc_thresh)
            {
                float tc_scale = 1.0f - CHASSIS_TC_GAIN * (tc_slip_abs - tc_thresh);
                f_lim[i] *= (tc_scale > 0.0f) ? tc_scale : 0.0f;
            }
#endif
#if CHASSIS_IMU_STALL_GUARD
            // 守卫收缩：空转轮摩擦圆×保留比例，缺额由重分配转给有裕度轮
            f_lim[i] *= Stall_Guard.Get_Shrink(i);
#endif
        }
        bool f_locked[STEERING_WHEEL_NUM] = {false};
        for (int iter = 0; iter < 2; iter++)
        {
            bool any_locked = false;
            for (int i = 0; i < STEERING_WHEEL_NUM; i++)
            {
                if (!f_locked[i] && fabsf(f[i]) > f_lim[i])
                {
                    f_locked[i] = true;
                    any_locked = true;
                }
            }
            if (!any_locked)
            {
                break;
            }
            // 已饱和轮固定在摩擦圆上, 计算剩余需求向量
            float f_res[3];
            for (int r = 0; r < 3; r++)
            {
                f_res[r] = F_vec[r];
                for (int i = 0; i < STEERING_WHEEL_NUM; i++)
                {
                    if (f_locked[i])
                    {
                        f_res[r] -= M[r][i] * ((f[i] > 0.0f) ? f_lim[i] : -f_lim[i]);
                    }
                }
            }
            // 自由轮集合上重新阻尼最小二乘, 全饱和时z2不会被使用
            float G2[3][3] = {{0.0f,0.0f,0.0f},{0.0f,0.0f,0.0f},{0.0f,0.0f,0.0f}};
            for (int r = 0; r < 3; r++)
                for (int c = 0; c < 3; c++)
                    for (int i = 0; i < STEERING_WHEEL_NUM; i++)
                        if (!f_locked[i]) G2[r][c] += M[r][i] * M[c][i];
            for (int r = 0; r < 3; r++) G2[r][r] += FORCE_ALLOC_DAMP_LAMBDA;
            float z2[3];
            Solve3x3(G2, f_res, z2);
            for (int i = 0; i < STEERING_WHEEL_NUM; i++)
            {
                if (f_locked[i])
                {
                    f[i] = (f[i] > 0.0f) ? f_lim[i] : -f_lim[i];
                }
                else
                {
                    f[i] = 0.0f;
                    for (int r = 0; r < 3; r++) f[i] += M[r][i] * z2[r];
                }
            }
        }
        // 迭代上限保护: 仍越限的轮强制钳位, 合成力矩残差由控制闭环吸收
        for (int i = 0; i < STEERING_WHEEL_NUM; i++)
        {
            if (f[i] > f_lim[i]) f[i] = f_lim[i];
            else if (f[i] < -f_lim[i]) f[i] = -f_lim[i];
            dbg_f_cmd[i] = f[i];            // 打滑排查: 与dbg_f_lim对比, 钳位触发即摩擦圆饱和
        }
        // 空转参考：三轮 |ω| 的中位数。防超速的本意是"单轮飞转"(打滑/架空时被同向力推着飞转)，
        // 原判据拿"目标轮速"当基准：松杆/减杆时斜坡目标瞬间掉下来、车还在惯性滑行，
        // 会被判成超速而把三轮驱动同时清零(实测占行驶帧13%，个别段72%)，
        // 偏航环输出再大也没有执行器可用，车靠惯性滑成一条弧线
        float wheel_abs[STEERING_WHEEL_NUM];
        for (int i = 0; i < STEERING_WHEEL_NUM; i++)
        {
            wheel_abs[i] = fabsf(Motor_Wheel[i].Get_Now_Omega_Radian());
        }
        float wheel_abs_min = wheel_abs[0];
        float wheel_abs_max = wheel_abs[0];
        for (int i = 1; i < STEERING_WHEEL_NUM; i++)
        {
            if (wheel_abs[i] < wheel_abs_min) { wheel_abs_min = wheel_abs[i]; }
            if (wheel_abs[i] > wheel_abs_max) { wheel_abs_max = wheel_abs[i]; }
        }
        float wheel_abs_med = wheel_abs[0] + wheel_abs[1] + wheel_abs[2] - wheel_abs_min - wheel_abs_max;

        for (int i = 0; i < STEERING_WHEEL_NUM; i++)
        {
            // 切向力→转子扭矩，乘机械滚动方向符号
            float wheel_now = Motor_Wheel[i].Get_Now_Omega_Radian();
            float drive_tq = f[i] * Wheel_Radius[i] * Wheel_Roll_Sign[i];
            // 防超速：本周期该轮明显快于其余两轮的中位数(同向且超出裕度)才切断，只打断"单轮飞转"；
            // 三轮一起快于斜坡目标属于正常惯性滑行，不切断(原判据实测目标-4rad/s冲到-52的工况仍会被抓)
            if (wheel_abs[i] > wheel_abs_med + WHEEL_OVERSPEED_MARGIN
                && wheel_now * Target_Wheel_Omega[i] > 0.0f)
            {
                drive_tq = 0.0f;
            }
            Target_Wheel_Torque[i] = drive_tq;
            // 速度误差回拉：未超速时是正常阻尼，超速时提供制动
            Target_Wheel_Torque[i] += Wheel_Speed_Limit_Factor
                                    * (Target_Wheel_Omega[i] - wheel_now);
#if !CHASSIS_DISABLE_FEEDFORWARD
            // 滚阻前馈：仅在主动驱动时补偿速度环稳态下垂；停止/滑行时不补偿，避免助力拖长滑行
            if (Target_Wheel_Omega[i] > Wheel_Resistance_Omega_Threshold)
            {
                Target_Wheel_Torque[i] += Dynamic_Resistance_Wheel_Current[i];
            }
            else if (Target_Wheel_Omega[i] < -Wheel_Resistance_Omega_Threshold)
            {
                Target_Wheel_Torque[i] -= Dynamic_Resistance_Wheel_Current[i];
            }
#endif
            // 扭矩变化率限制：防止大扭矩突变引起打滑振荡
            static float torque_last[STEERING_WHEEL_NUM] = {0.0f, 0.0f, 0.0f};
            const float TORQUE_SLEW = 2.0f; // 每2ms周期最大扭矩变化量（太大无效，太小响应迟钝，需实车调整）
            float dtorque = Target_Wheel_Torque[i] - torque_last[i];
            if (fabsf(dtorque) > TORQUE_SLEW)
            {
                Target_Wheel_Torque[i] = torque_last[i] + copysignf(TORQUE_SLEW, dtorque);
            }
            torque_last[i] = Target_Wheel_Torque[i];

            Motor_Wheel[i].Set_DJI_Motor_Control_Method(DJI_Motor_Control_Method_TORQUE);
            Motor_Wheel[i].Set_Target_Torque(Target_Wheel_Torque[i]);
            Motor_Wheel[i].TIM_PID_PeriodElapsedCallback();
        }
        break;
    }
    }
}

/**
 * @brief TIM定时器中断计算回调函数
 *
 */
uint32_t _cntm = 0;
float aaa = 0;
float Max_Power_test = CHASSIS_DRIVE_POWER_LIMIT; // 固定功率上限W（不依赖裁判系统），当前 50W 调试
float Chassis_Buffer = 0.0;
float a, b, c;
void Class_Steering_Wheel_Chassis::TIM_Calculate_PeriodElapsedCallback(Enum_Sprint_Status __Sprint_Status)
{
    PERF_START(Chassis_Control_Timing);
    // 斜坡函数计算用于速度解算初始值获取
    Slope_Velocity_X.Set_Target(Target_Velocity_X);
    Slope_Velocity_X.TIM_Calculate_PeriodElapsedCallback();

    Slope_Velocity_Y.Set_Target(Target_Velocity_Y);
    Slope_Velocity_Y.TIM_Calculate_PeriodElapsedCallback();

    Slope_Omega.Set_Target(Target_Omega);
    Slope_Omega.TIM_Calculate_PeriodElapsedCallback();

    // 旧速度逆解算（已停用）
    // Speed_Resolution();

    DWT_GetDeltaT(&_cntm);
    PERF_START(Chassis_Speed_Estimate_Timing);
    Chassis_Speed_Estimate();
    PERF_STOP(Chassis_Speed_Estimate_Timing);
    aaa = DWT_GetDeltaT(&_cntm);
    Stree_Angle_Resolution();
    Force_Speed_Resolution();

    /***************************超级电容*********************************/
#ifdef POWER_LIMIT_JH
    // 先刷新超电：固定功率模式下它输出恒定上限，作为底盘功率限制的唯一来源
    Supercap.Set_Supercap_Control_Status(Supercap_Control_Status_ENABLE);
    Supercap.Set_Referee_MaxPower(Max_Power_test);
    Supercap.TIM_Supercap_PeriodElapsedCallback();          //向超电发送信息

    // 超电异常(上限非正)时回退到固定值，保证底盘仍能受控
    float Chassis_Power_Limit = Supercap.Get_Chassis_Device_LimitPower();
    if (Chassis_Power_Limit <= 0.0f)
    {
        Chassis_Power_Limit = Max_Power_test;
    }
    // 仅行进轮计入功率，舵向轮不参与限制
    Power_Management.Max_Power = Chassis_Power_Limit;

    // 平移目标速度上限跟随功率预算缩放（超电放开到 200W 时自动放宽，不再写死某个车速）：
    // 50W→1.3m/s（实测平衡 1.24），200W 及以上→3.0m/s（电机空载转速限制）。
    // 实测依据：目标写死 4.0/50W 时巡航即吃满 48W、换向反向到 90% 需 2.25s；
    // 目标贴住预算值后过零延迟 0.78→0.21s、到 90% 2.25→1.19s。
    {
        static float V_Target_Max_Last = -1.0f;
        if (fabsf(Power_Management.Max_Power - V_Target_Max_Last) > 0.5f)
        {
            V_Target_Max_Last = Power_Management.Max_Power;
            float p_ratio = (V_Target_Max_Last - CHASSIS_DRIVE_POWER_LIMIT)
                          / (CHASSIS_TARGET_V_P_FULL - CHASSIS_DRIVE_POWER_LIMIT);
            if (p_ratio < 0.0f)
            {
                p_ratio = 0.0f;
            }
            else if (p_ratio > 1.0f)
            {
                p_ratio = 1.0f;
            }
            Velocity_X_Max = CHASSIS_TARGET_V_50W
                           + (CHASSIS_TARGET_V_MAX - CHASSIS_TARGET_V_50W) * p_ratio;
            Velocity_Y_Max = Velocity_X_Max;
        }
    }

    #ifdef AGV
    for (int i = 0; i < STEERING_WHEEL_NUM; i++)         // 数据传递（仅行进轮）
    {
        Power_Management.Motor_Data[i].feedback_omega = Motor_Wheel[i].Get_Now_Omega_Radian() * RAD_TO_RPM * Motor_Wheel[i].Get_Gearbox_Rate();
        Power_Management.Motor_Data[i].feedback_torque = Motor_Wheel[i].Get_Now_Torque() * M3508_CMD_CURRENT_TO_TORQUE;
        Power_Management.Motor_Data[i].torque = Motor_Wheel[i].Get_Out() * M3508_CMD_CURRENT_TO_TORQUE;
        Power_Management.Motor_Data[i].pid_output = Motor_Wheel[i].Get_Out();
    }

    Power_Limit.Power_Task(Power_Management);

    for (int i = 0; i < STEERING_WHEEL_NUM; i++)
    {
        Motor_Wheel[i].Set_Out(Power_Management.Motor_Data[i].output);

    }

#if CHASSIS_WIGGLE_BREAKAWAY
    // 喂入破锚检测：功率限制后轮端力绝对值和 + 力分配需求绝对值和 + Σ摩擦圆上限
    // 用绝对值和，避免三轮方向翻转时带符号求和相互抵消
    float wiggle_fout_sum = 0.0f, wiggle_fcmd_sum = 0.0f, wiggle_flim_sum = 0.0f;
    for (int i = 0; i < STEERING_WHEEL_NUM; i++)
    {
        wiggle_fout_sum += fabsf(Power_Management.Motor_Data[i].output * M3508_CMD_CURRENT_TO_TORQUE
                                 * Motor_Wheel[i].Get_Gearbox_Rate() / Wheel_Radius[i] * Wheel_Roll_Sign[i]);
        wiggle_fcmd_sum += fabsf(dbg_f_cmd[i]);
        wiggle_flim_sum += dbg_f_lim[i];
    }
    Wiggle_Breakaway.Feed_Force(wiggle_fout_sum, wiggle_fcmd_sum, wiggle_flim_sum);
#endif

    #if CHASSIS_VOFA_TEST
    // VOFA+ JustFloat打包发送(UART7 DMA, 非阻塞；上帧未发完则本帧丢弃)
    // 用DMA避免逐字节中断风暴，UART7优先级已降为(5,1)
    vofa_ch[0] = vofa_t;
    vofa_t += 0.002f;
    vofa_ch[1] = Slope_Velocity_X.Get_Out();                                 //斜坡后目标Vx
    vofa_ch[2] = Now_Velocity_X;                                             //实际Vx
    vofa_ch[3] = Slope_Velocity_Y.Get_Out();                                 //斜坡后目标Vy
    vofa_ch[4] = Now_Velocity_Y;                                             //实际Vy
    vofa_ch[5] = Slope_Omega.Get_Out();                                      //斜坡后目标Omega
    vofa_ch[6] = Now_Omega;                                                  //实际Omega
    float vofa_pw = 0.0f;                                                    //行进轮理论功率和(限制前)
    for (int i = 0; i < STEERING_WHEEL_NUM; i++)
    {
        vofa_ch[7 + i]  = Steer_Get_Angle(i);       //舵向角±π
        vofa_ch[10 + i] = Motor_Wheel[i].Get_Now_Omega_Radian();             //轮轴rad/s
        vofa_ch[13 + i] = dbg_f_cmd[i];                                      //力分配需求N(功率限制前)
        if (Power_Management.Motor_Data[i].theoretical_power > 0.0f)
        {
            vofa_pw += Power_Management.Motor_Data[i].theoretical_power;     //只计>0, 与Power_Task口径一致
        }
        // 限制后实际下发轮端力N：电流cmd→扭矩→×减速比/轮半径→×滚动方向符号
        vofa_ch[18 + i] = Power_Management.Motor_Data[i].output * M3508_CMD_CURRENT_TO_TORQUE
                          * Motor_Wheel[i].Get_Gearbox_Rate() / Wheel_Radius[i] * Wheel_Roll_Sign[i];
        // 转子扭矩反馈N·m，与ch18-20指令并排看执行效果（打滑/堵转时明显背离）
        vofa_ch[22 + i] = Motor_Wheel[i].Get_Now_Torque() * M3508_CMD_CURRENT_TO_TORQUE;
    }
    vofa_ch[25] = (float)Wiggle_Breakaway.Get_Now_Status_Serial();           //摆振状态机状态0/1/2
    vofa_ch[26] = Wiggle_Breakaway.Get_Wiggle_Vx();                          //X向摆振注入量m/s
    vofa_ch[27] = (float)Stall_Guard.Get_Now_Status_Serial();                //IMU守卫状态0/1/2
    vofa_ch[28] = Stall_Guard.Get_V_Est_Fwd();                              //守卫前向速度估计m/s
    vofa_ch[29] = Stall_Guard.Get_V_Est_Lat();                              //守卫侧向速度估计m/s
    for (int i = 0; i < STEERING_WHEEL_NUM; i++)
    {
        vofa_ch[30 + i] = Stall_Guard.Get_Shrink(i);                         //逐轮守卫收缩因子
    }
    vofa_ch[16] = vofa_pw;                                                   //行进轮理论功率和W
    vofa_ch[17] = (vofa_pw > Power_Management.Max_Power) ? Power_Management.Max_Power / vofa_pw : 1.0f; //收缩系数,复现Power_Task
#if CHASSIS_LOOP_LADRC
    // LADRC验证通道: 输出力(限幅后)→力分配需求ch13-15可核对; z1跟踪ch2看观测器相位;
    // z2×整车质量即等效扰动力N, 坡道/滚阻/堵转时应有明显非零偏移
    vofa_ch[33] = LADRC_Velocity_X.Get_Out();                                //控制器输出力N
    vofa_ch[34] = LADRC_Velocity_X.Get_Z1();                                 //ESO输出估计m/s
    vofa_ch[35] = LADRC_Velocity_X.Get_Z2();                                 //总扰动估计m/s^2
#endif
    // 超电实测整车功率W，用于核对理论功率模型与限幅效果
    vofa_ch[21] = Supercap.Get_Chassis_Actual_Power();                       //超电实测实际功率W
    static const uint8_t vofa_tail[4] = {0x00, 0x00, 0x80, 0x7F};            //JustFloat帧尾
    uint8_t *frame = vofa_frame[vofa_sel];
    memcpy(frame, (const uint8_t *)vofa_ch, VOFA_CH_NUM * 4);
    memcpy(frame + VOFA_CH_NUM * 4, vofa_tail, 4);
    // 连续50次发起失败则复位HAL发送状态机，防止gState卡死BUSY_TX
    static uint16_t vofa_fail_cnt = 0;
    if (HAL_UART_Transmit_DMA(&huart7, frame, VOFA_FRAME_LEN) == HAL_OK)
    {
        vofa_sel ^= 1;   //仅发起成功才切换缓冲, 失败时下帧重写当前块
        vofa_fail_cnt = 0;
    }
    else
    {
        vofa_fail_cnt++;
        if (vofa_fail_cnt >= 50)
        {
            HAL_UART_AbortTransmit(&huart7);
            vofa_fail_cnt = 0;
        }
    }
    #endif

    #if CHASSIS_DBG_EXPORT
    // 扩展调试快照（供 OpenOCD/SWD 导出，通道表见文件头 dbg_ext 定义处）
#if CHASSIS_LOOP_LADRC
    dbg_ext[0] = LADRC_Velocity_Y.Get_Out();                //Y速度环输出力N(LADRC)
    dbg_ext[1] = LADRC_Omega.Get_Out();                     //横摆力矩N·m(LADRC)
#else
    dbg_ext[0] = PID_Velocity_Y.Get_Out();                  //Y速度环输出力N(PID)
    dbg_ext[1] = PID_Omega.Get_Out();                       //横摆力矩N·m(PID)
#endif
    dbg_ext[2] = Target_Velocity_X;                         //原始目标Vx(斜坡前)
    dbg_ext[3] = Target_Velocity_Y;                         //原始目标Vy(斜坡前)
    dbg_ext[4] = Target_Omega;                              //原始目标Wz(斜坡前)
    for (int i = 0; i < STEERING_WHEEL_NUM; i++)
    {
        dbg_ext[5 + i] = Steer_Get_Target_Angle(i);         //舵向目标角rad(电机实际目标)
        dbg_ext[8 + i] = Target_Wheel_Omega[i];             //目标轮速rad/s
    }
    dbg_ext[11] = Get_Now_Power();                          //当前功率W
    dbg_ext[12] = Motor_Steer_DM.Get_Target_Torque();       //前舵扭矩指令N·m
    dbg_ext[13] = Motor_Steer_DM.Get_Now_Torque();          //前舵扭矩反馈N·m
    dbg_ext[14] = Motor_Steer_DM.Get_Now_MOS_Temperature(); //前舵MOS温度℃
    dbg_ext[15] = Motor_Steer_DM.Get_Now_Rotor_Temperature();//前舵绕组温度℃
    dbg_ext[16] = Steer_Get_Out(1);                         //左后舵向C620输出
    dbg_ext[17] = Steer_Get_Out(2);                         //右后舵向C620输出
    dbg_ext[18] = Motor_Steer_DM.Get_Now_Angle();           //前舵DM编码器原始角度(本体方向)
    dbg_ext[19] = -Motor_Steer_DM.Get_Now_Omega();          //前舵DM裸测速(α方向)
    dbg_ext[20] = Motor_Steer_DM.Get_MA600_Omega();         //前舵MA600磁编测速(α方向)
#if CHASSIS_LOOP_LADRC
    dbg_ext[21] = LADRC_Velocity_Y.Get_Z1();                //Y速度环z1观测速度m/s
    dbg_ext[22] = LADRC_Velocity_Y.Get_Z2();                //Y速度环z2总扰动m/s^2
#endif
    // IMU轴向标定：陀螺/加速度均取BMI088原始轴(加速度含重力、未做离心补偿)。
    // 编码器定标用：静止水平时竖直轴≈±9.8即可判Z极性；手转车体看Gyro_Z符号定正方向；
    // 原地多档匀速自转时对横向加速度做ω²回归即得质心相对IMU的位移r
    dbg_ext[23] = IMU->Get_Gyro_Pitch();                    //陀螺原始X轴rad/s
    dbg_ext[24] = IMU->Get_Gyro_Roll();                     //陀螺原始Y轴rad/s
    dbg_ext[25] = IMU->Get_Gyro_Yaw();                      //陀螺原始Z轴rad/s(车体竖轴)
    dbg_ext[26] = IMU->Get_Accel_X();                       //加速度原始X轴m/s^2(含重力)
    dbg_ext[27] = IMU->Get_Accel_Y();                       //加速度原始Y轴m/s^2(含重力)
    dbg_ext[28] = IMU->Get_Accel_Z();                       //加速度原始Z轴m/s^2(含重力)
    dbg_ext[29] = IMU->Get_Angle_Roll();                    //解算Roll 度
    dbg_ext[30] = IMU->Get_Angle_Pitch();                   //解算Pitch 度
    dbg_ext[31] = Now_Omega_Odometry;                       //里程计偏航角速度rad/s(对比陀螺反馈)
    dbg_ext[32] = (float)Chassis_Still;                     //整车静止标志(直行时应为0=偏航环未被冻结)
    dbg_ext[33] = Chassis_Yaw_Angle;                        //陀螺积分航向角rad(航向保持基准)
    dbg_ext[34] = Omega_Target_Effective;                   //叠加航向保持后的wz目标rad/s
    dbg_ext[35] = (float)Yaw_Hold.Get_Is_Holding();         //航向保持态(1=直行锁航向中)
    dbg_ext[36] = Gyro_Yaw_Bias;                            //固件内部陀螺yaw零偏rad/s(离线分析用)
    #endif

    #if CHASSIS_POWER_TRACE
    // 触发后顺序填满即停（jt_pow_full=1，下一轮前先清零）
    if (!jt_pow_full && Get_Chassis_Control_Type() != Chassis_Control_Type_DISABLE
        && fabsf(Target_Velocity_X) > 0.2f)
    {
        jt_pow_buf[0][jt_pow_idx] = Slope_Velocity_X.Get_Out();                          //斜坡后目标Vx
        jt_pow_buf[1][jt_pow_idx] = Target_Velocity_X;                                   //原始目标Vx
        jt_pow_buf[2][jt_pow_idx] = Now_Velocity_X;                                      //实际Vx
        jt_pow_buf[3][jt_pow_idx] = Power_Management.Theoretical_Total_Power;            //理论总功率W(含舵向)
        jt_pow_buf[4][jt_pow_idx] = Power_Management.Motor_Data[0].theoretical_power;    //前轮理论功率W
        jt_pow_buf[5][jt_pow_idx] = Power_Management.Motor_Data[0].pid_output;           //前轮限制前电流cmd
        jt_pow_buf[6][jt_pow_idx] = Power_Management.Motor_Data[0].output;               //前轮限制后电流cmd
        jt_pow_buf[7][jt_pow_idx] = Motor_Wheel[0].Get_Now_Omega_Radian();               //前轮轮轴角速度rad/s
        jt_pow_idx++;
        if (jt_pow_idx >= JT_POW_LEN)
        {
            jt_pow_idx = JT_POW_LEN;
            jt_pow_full = 1;
        }
    }
    #endif
    #endif
    if (Get_Chassis_Control_Type() == Chassis_Control_Type_DISABLE)
    {
        for (int i = 0; i < STEERING_WHEEL_NUM; i++)
        {
            Motor_Wheel[i].Set_DJI_Motor_Control_Method(DJI_Motor_Control_Method_OPENLOOP);
            Motor_Wheel[i].PID_Omega.Set_Integral_Error(0.0f);
            Motor_Wheel[i].Set_Out(0.0f);

            Steer_Set_Method(i, DJI_Motor_Control_Method_OPENLOOP);
            Steer_Clear_Integral(i);
            Steer_Set_Out(i, 0.0f);
        }
    }
#endif

#if CHASSIS_WHEEL_CMD_MUTE
    // 只调舵向阶段：三路行进轮指令恒为0。
    // 不能整帧停发 0x200/0x1FF，因为 1/2 组舵向 C620(0x201/0x208) 也在同一组帧里，
    // 停发会让它们保持上一帧指令；所以这里只把行进轮占用的字节写0
    for (uint8_t i = 0; i < STEERING_WHEEL_NUM; i++)
    {
        Motor_Wheel[i].Set_DJI_Motor_Control_Method(DJI_Motor_Control_Method_OPENLOOP);
        Motor_Wheel[i].PID_Omega.Set_Integral_Error(0.0f);
        Motor_Wheel[i].Set_Out(0.0f);
    }
#endif

    PERF_STOP(Chassis_Control_Timing);
}

#if CHASSIS_B0_CALIB
/**
 * @brief b0标定开环力注入（三步实测法自动版, 见docs/ladrc-whitepaper.md 5.3节）
 *
 * @param fx X通道力指针（标定施力时被覆盖）
 * @param fy Y通道力指针（标定施力时被清零）
 * @param tq 偏航力矩指针（标定施力时被清零）
 * @note  2ms周期调用; 状态机: 空闲→预稳0.5s→恒力采样→完成;
 *        仅在采样窗速度区间内累积最小二乘量, 避开起转静摩擦区与高速区;
 *        必须落地直行标定（架空测得的是轮系惯量而非整车质量, b0会严重偏大）
 */
void Class_Steering_Wheel_Chassis::B0_Calib_Inject(float *fx, float *fy, float *tq)
{
    // 触发沿检测: 空闲态且Trigger置1 → 清零累加器进入预稳
    if (B0_Calib_State == 0.0f && B0_Calib_Trigger > 0.5f)
    {
        calib_t = 0.0f;
        calib_sum_t = calib_sum_v = calib_sum_tt = calib_sum_tv = 0.0f;
        calib_n = 0;
        B0_Calib_Samples = 0.0f;
        B0_Calib_State = 1.0f;
    }

    // 预稳段: 不注入, 计时0.5s让车体静止
    if (B0_Calib_State == 1.0f)
    {
        calib_t += 0.002f;
        if (calib_t >= 0.5f)
        {
            calib_t = 0.0f;
            B0_Calib_State = 2.0f;
        }
        return;
    }

    // 施力段
    if (B0_Calib_State == 2.0f)
    {
        calib_t += 0.002f;
        float v = Now_Velocity_X;

        // 采样窗内累积最小二乘量
        if (v > B0_CALIB_V_START && v < B0_CALIB_V_END)
        {
            calib_sum_t  += calib_t;
            calib_sum_v  += v;
            calib_sum_tt += calib_t * calib_t;
            calib_sum_tv += calib_t * v;
            calib_n++;
            B0_Calib_Samples = (float)calib_n;
        }

        // 结束条件: 到达速度上限或超时
        if (v >= B0_CALIB_V_END || calib_t >= B0_CALIB_T_MAX)
        {
            // 斜率 a0 = (n*S(tv) - S(t)S(v)) / (n*S(tt) - S(t)^2)
            float den = (float)calib_n * calib_sum_tt - calib_sum_t * calib_sum_t;
            if (calib_n > 10 && fabsf(den) > 1e-6f)
            {
                B0_Calib_A0  = ((float)calib_n * calib_sum_tv - calib_sum_t * calib_sum_v) / den;
                B0_Calib_Est = B0_Calib_A0 / B0_CALIB_FORCE;
            }
            else
            {
                // 样本不足: 结果无效保持0, 提示检查打滑或反馈符号
                B0_Calib_A0  = 0.0f;
                B0_Calib_Est = 0.0f;
            }
            B0_Calib_State  = 3.0f;
            B0_Calib_Trigger = 0.0f;
            return;
        }

        // 恒力注入, 仅X通道, Y与偏航清零保证直行
        *fx = B0_CALIB_FORCE;
        *fy = 0.0f;
        *tq = 0.0f;
        return;
    }
}
#endif
/************************ COPYRIGHT(C) USTC-ROBOWALKER **************************/
