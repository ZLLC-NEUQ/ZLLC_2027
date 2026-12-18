/**
 * @file crt_chassis.cpp
 * @author cjw
 * @brief 底盘
 * @version 0.1
 * @date 2025-07-01 0.1 26赛季定稿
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

#if CHASSIS_POWER_TRACE
/* 功率插桩：|目标Vx|>0.2触发，录满即停（8通道×JT_POW_LEN，2ms采样）
 * 通道：[0]斜坡后Vx [1]原始Vx [2]实际Vx [3]理论总功率W [4]前轮理论功率W
 *       [5]前轮限制前电流 [6]前轮限制后电流 [7]前轮轮轴角速度 */
#define JT_POW_LEN 6000
float jt_pow_buf[8][JT_POW_LEN];
uint32_t jt_pow_idx = 0;
uint8_t jt_pow_full = 0;
#endif

#if CHASSIS_VOFA_TEST
/* VOFA+ JustFloat(UART7, 921600)：每2ms一帧，float32小端+帧尾{00,00,80,7F}
 * 通道：[0]时间s [1]目标Vx [2]实际Vx [3]目标Vy [4]实际Vy [5]目标Omega [6]实际Omega
 *       [7..9]舵向角(rad) [10..12]轮轴角速度(rad/s) [13..15]力分配需求N
 *       [16]行进轮理论功率和W [17]功率收缩系数 [18..20]限制后轮端力N
 *       [21]超电实测功率W [22..24]转子扭矩反馈N·m [25]摆振状态 [26]摆振注入量m/s
 *       [27]守卫状态 [28][29]守卫速度估计 [30..32]逐轮守卫收缩因子
 *       [33]LADRC输出力N [34]z1观测速度m/s [35]z2总扰动m/s^2（LADRC开启时） */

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
/* 调试快照：写入RAM供OpenOCD经SWD读取（不占UART带宽）
 * 通道：[0]Y速度环输出力N [1]横摆力矩 [2..4]原始目标Vx/Vy/Wz
 *       [5..7]舵向目标角 [8..10]目标轮速 [11]当前功率W
 *       [12][13]前舵DM扭矩指令/反馈 [14][15]前舵MOS/绕组温度
 *       [16][17]左后/右后舵向输出 [18]前舵编码器角度 [19]前舵裸测速 [20]前舵磁编测速
 *       [21][22]Y环z1/z2 [23..25]陀螺原始X/Y/Z [26..28]加速度原始X/Y/Z
 *       [29][30]解算Roll/Pitch [31]里程计偏航角速度 [32]整车静止标志
 *       [33]陀螺积分航向角 [34]生效wz目标 [35]航向保持态 [36]陀螺yaw零偏
 *       [37]转位削力系数(0.10~1) [38]三轮最大舵向误差(rad)
 *      （[18]~[31]仅用于离线分析，不参与控制） */
#define DBG_EXT_NUM 39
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
            // 仅速度环：反馈取反并换算到输出轴系(×25/17.75)，一阶低通后进PID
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
            // 外磁编角度环 → 目标输出轴速度
            PID_Angle.Set_Target(Target_Angle);
            PID_Angle.Set_Now(Zero_Offset_Radian);
            PID_Angle.TIM_Adjust_PeriodElapsedCallback();

            // 代码内速度环 → 扭矩；DM与磁编α方向相反，反馈与扭矩均取反
            float target_omega = PID_Angle.Get_Out();
            // 目标速度斜率限制，削弱大误差/180°翻转时的过冲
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
            // 反馈取反、换算输出轴系并一阶低通
            Omega_LPF += 0.20f * (-Get_Now_Omega() * (25.0f / 17.75f) - Omega_LPF);
            PID_Omega.Set_Now(Omega_LPF);
            PID_Omega.TIM_Adjust_PeriodElapsedCallback();

            // 静摩擦前馈：方向由 Stree_Angle_Resolution 按角度误差(带滞回)给出
            float tq_alpha = PID_Omega.Get_Out();
            // 前馈仅在舵轴基本静止时施加，避免突破静摩擦后过冲
            if (fabsf(Omega_LPF) < 0.3f)
            {
                tq_alpha += Torque_Feedforward;
            }
            // 堵转保护：误差大且轴不动时计时，超时后衰减扭矩，防DM长时间发热
            float abs_err = fabsf(Normalize_Angle_Radian_PI_to_PI(Target_Angle - Zero_Offset_Radian));
            if (abs_err < STEER_STALL_ERR)
            {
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
                // 轴在动：缓慢退计时（测速噪声会间断越限，不能硬清零）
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
 */
void Class_Steering_Wheel_Chassis::Init(float __Velocity_X_Max, float __Velocity_Y_Max, float __Omega_Max, float __Steer_Power_Ratio)
{
    Supercap.Init(&hfdcan1, CHASSIS_DRIVE_POWER_LIMIT); // 超电与底盘同在CAN1总线
    Supercap.Set_Supercap_Usage_Stratage(Supercap_Usage_Stratage_Fixed); // 固定功率模式，上限见 CHASSIS_DRIVE_POWER_LIMIT
    Supercap.Set_Referee_MaxPower(CHASSIS_DRIVE_POWER_LIMIT);

    Velocity_X_Max = __Velocity_X_Max;
    Velocity_Y_Max = __Velocity_Y_Max;
    Omega_Max = __Omega_Max;
    Steer_Power_Ratio = __Steer_Power_Ratio;

    // 目标斜坡(2ms周期)：X/Y 加速0.010、减速/反向0.020；角速度0.08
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

    // 0组舵向：角度环输出目标速度，速度环输出扭矩；速度反馈已换算到输出轴系
    Motor_Steer_DM.PID_Angle.Init(20.0f, 0.2f, 0.0f, 0.0f, 6.0f, 6.0f,
                                  0.0f, 0.0f, 0.0f, 0.002f);

    // 速度环Kp受DM测速噪声(约1.3rad/s)限制，再加大即6Hz振荡
    Motor_Steer_DM.PID_Omega.Init(0.64f, 0.50f, 0.0f, 0.0f, 1.5f, 5.0f,
                                  0.0f, 0.0f, 0.0f, 0.002f, 0.15f);

    // 1/2 组舵向保持 C620 + MA600，Ki=3 用于顶破减速箱静摩擦
    Motor_Steer[1].PID_Angle.Init(28.0f, 3.0f, 0.0f, 0.0f, Motor_Steer[1].Get_Output_Max(), Motor_Steer[1].Get_Output_Max());
    Motor_Steer[1].PID_Omega.Init(1000.0f, 0.0f, 0.0f, 0.0f, 8000, Motor_Steer[1].Get_Output_Max());
    Motor_Steer[1].Init(&hfdcan1, DJI_Motor_ID_0x208, DJI_Motor_Control_Method_AGV_MODE, 8.0f);

    Motor_Steer[2].PID_Angle.Init(28.0f, 3.0f, 0.0f, 0.0f, Motor_Steer[2].Get_Output_Max(), Motor_Steer[2].Get_Output_Max());
    Motor_Steer[2].PID_Omega.Init(1000.0f, 0.0f, 0.0f, 0.0f, 8000, Motor_Steer[2].Get_Output_Max());
    Motor_Steer[2].Init(&hfdcan1, DJI_Motor_ID_0x201, DJI_Motor_Control_Method_AGV_MODE, 8.0f);

    // 舵向零点：各轮摆到机械正前方时读到的角度
    Motor_Steer_DM.Set_Zero_Position(0.83f);
    Motor_Steer[1].Set_Zero_Position(-2.17f);
    Motor_Steer[2].Set_Zero_Position(2.17f);

    // 三个舵轮安装位置(m，相对三角形质心)
    Wheel_Pos_X[0] = 0.0f;          Wheel_Pos_Y[0] = POS_FRONT_FWD;   // 前轮居中
    Wheel_Pos_X[1] = POS_REAR_LAT;  Wheel_Pos_Y[1] = POS_REAR_FWD;    // 左后轮
    Wheel_Pos_X[2] = -POS_REAR_LAT; Wheel_Pos_Y[2] = POS_REAR_FWD;    // 右后轮

    // 把坐标原点平移到旋转中心（前舵轴线后 214mm），正解/逆解/力分配共用
    Com_Offset_X = ROT_CENTER_X;
    Com_Offset_Y = ROT_CENTER_Y;
    for (uint8_t w = 0; w < STEERING_WHEEL_NUM; w++)
    {
        Wheel_Pos_X[w] -= Com_Offset_X;
        Wheel_Pos_Y[w] -= Com_Offset_Y;
    }

    // 各轮静载(N)：三秤实测，未标定时按整车质量均载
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

    // 逐轮摩擦系数
    float mu_m[STEERING_WHEEL_NUM] = {TRACTION_MU_0, TRACTION_MU_1, TRACTION_MU_2};
    for (uint8_t w = 0; w < STEERING_WHEEL_NUM; w++)
    {
        Wheel_Traction_MU[w] = mu_m[w];
    }    
    // 驱动轮滚动方向符号（机械相关）
    Wheel_Roll_Sign[0] = -1.0f;
    Wheel_Roll_Sign[1] = 1.0f;
    Wheel_Roll_Sign[2] = 1.0f;
    #endif

    // X速度环：PID 版本（CHASSIS_LOOP_LADRC=0 时使用）
    PID_Velocity_X.Init(75.0f, 60.0f, 0.0f, 0.0f, 30.0f, 170.0f, 0.0f, 0.0f, 0.15f, 0.002f);

    // X速度环 LADRC：b0=1/m=0.02773，wo=25、wc=10，输出限幅170N
    LADRC_Velocity_X.Init(LADRC_Order_1, 0.02773f, 25.0f, 10.0f, CHASSIS_FORCE_CAP_MAX, 0.002f);
    // z2限幅4m/s^2：车速失真时抑制虚假恒定扰动
    LADRC_Velocity_X.Set_Z2_Max(4.0f);

    // Y速度环：PID 版本（备用）
    PID_Velocity_Y.Init(75.0f, 60.0f, 0.0f, 0.0f, 30.0f, 170.0f, 0.0f, 0.0f, 0.15f, 0.002f);

    // Y速度环 LADRC：b0=1/m=0.02773，wo=15、wc=9，输出限幅170N
    LADRC_Velocity_Y.Init(LADRC_Order_1, 0.02773f, 15.0f, 9.0f, CHASSIS_FORCE_CAP_MAX, 0.002f);
    LADRC_Velocity_Y.Set_Z2_Max(4.0f);

    // 偏航环：PID 版本（备用）
    PID_Omega.Init(30.0f, 0.0f, 0.0f, 0.0f, 10.0f, 49.0f, 0.0f, 0.0f, 0.00f, 0.002f);

    // 偏航环 LADRC：b0=η/J=0.40（力矩行已归一化），wo=42、wc=3.72，限幅49N·m
    LADRC_Omega.Init(LADRC_Order_1, 0.40f, 42.0f, 3.72f, CHASSIS_TORQUE_CAP_MAX, 0.002f);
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
// IMU离心补偿偏移(m)：H7_Offset = −r（r 为旋转中心相对IMU的位移），由迷你主机在线写入
// 校验：架空原地自转时补偿后横向加速度应≈0，反号则两值取反
float H7_Offset_X = -0.0403f, H7_Offset_Y = 0.0021f, Distance_Offset = 0.0f;

// 调试观测量（OZONE Watch / dbg_ext）
float dbg_imu_pitch_deg = 0.0f;  // 解算Pitch(度)
float dbg_imu_roll_deg  = 0.0f;  // 解算Roll(度)
float dbg_ff_x          = 0.0f;  // 重力前馈X分量 N
float dbg_ff_y          = 0.0f;  // 重力前馈Y分量 N
// 侧向预算：每轮切向可用额度N
float dbg_ft_allow[STEERING_WHEEL_NUM] = {0.0f, 0.0f, 0.0f};
// 打滑观测：舵向误差δ、轮面速度、滚动速度
float dbg_steer_err[STEERING_WHEEL_NUM] = {0.0f, 0.0f, 0.0f};
// 转位削力观测：本周期生效的力比例系数、三轮最大舵向误差
float dbg_steer_scale = 1.0f;
float dbg_steer_emax  = 0.0f;
float dbg_v_plane[STEERING_WHEEL_NUM]   = {0.0f, 0.0f, 0.0f};
float dbg_v_roll[STEERING_WHEEL_NUM]    = {0.0f, 0.0f, 0.0f};
float dbg_load_n[STEERING_WHEEL_NUM]    = {0.0f, 0.0f, 0.0f};   // 坡道修正后法向载荷
float dbg_f_lim[STEERING_WHEEL_NUM]     = {0.0f, 0.0f, 0.0f};   // 摩擦圆限幅值
float dbg_f_cmd[STEERING_WHEEL_NUM]     = {0.0f, 0.0f, 0.0f};   // 力分配最终输出(钳位后)

/**
 * @brief 底盘速度估计：三轮正解算 + IMU + 卡尔曼
 */
void Class_Steering_Wheel_Chassis::Chassis_Speed_Estimate()
{
    // ---- 1. 三轮正运动学：v_i = Vx·sinα_i + Vy·cosα_i + ω·(y_i·sinα_i − x_i·cosα_i) ----

    float A[3][3];
    float b[3];
    float x[3];

    // 轮速陷波：二阶带阻，fs=500Hz、中心29Hz、Q=4（只挖该频点，带外相位基本无损）
    // 新底盘未扫频标定，默认关闭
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

        // 正运动学系数；ω列除以特征长度归一化，避免被λ过度压制（求解后再乘回）
        A[i][0] = sinf(alpha);                                    // Vx 项系数 sinα_i
        A[i][1] = cosf(alpha);                                    // Vy 项系数 cosα_i
        A[i][2] = (Wheel_Pos_Y[i] * sinf(alpha) - Wheel_Pos_X[i] * cosf(alpha))
                / SPEED_EST_OMEGA_LEN;                            // ω 项系数(归一化)

        b[i] = v_i;                                               // 方程右端观测轮速
    }

    // 打滑降权：轮速与投影速度差越大权重越低，防止空转轮污染估计；权重和过低则回退全1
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

    // IMU横装90°：物理X↔底盘Y(前)，物理Y↔底盘X(左)
    Ins_Accel_X_b = IMU->Get_Accel_Y_b();   // 底盘+X(左) ← IMU物理Y
    Ins_Accel_Y_b = IMU->Get_Accel_X_b();   // 底盘+Y(前) ← IMU物理X

    // 离心补偿 a_ref = a_imu − r·ω²（H7_Offset = −r）
    float offset_angle = atan2f(H7_Offset_X, H7_Offset_Y);
    arm_sqrt_f32(H7_Offset_X * H7_Offset_X + H7_Offset_Y * H7_Offset_Y, &Distance_Offset);

    Ins_Accel_X_b = Ins_Accel_X_b - Distance_Offset * IMU->Get_Gyro_Yaw() * IMU->Get_Gyro_Yaw() * arm_cos_f32(offset_angle);
    Ins_Accel_Y_b = Ins_Accel_Y_b - Distance_Offset * IMU->Get_Gyro_Yaw() * IMU->Get_Gyro_Yaw() * arm_sin_f32(offset_angle);

    // ---- 2. 整车静止判定：三轮线速<阈值持续100ms（零偏学习/偏航环冻结/复位门控）----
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

    // ---- 3. 反馈源选择：里程计 / 卡尔曼融合 / 陀螺偏航 ----
#if CHASSIS_BYPASS_KALMAN
    // 旁路卡尔曼：直接用轮式里程计
    Now_Velocity_X = tmp_Velocity_Vx;
    Now_Velocity_Y = tmp_Velocity_Vy;
    Now_Omega_Odometry = tmp_Omega;     // 保留里程计结果供诊断/掉线回退
#if CHASSIS_WZ_GYRO
    // 偏航反馈用IMU陀螺，刻度见 CHASSIS_GYRO_YAW_SCALE
    if (IMU->Get_IMU_Status() != IMU_Status_DISABLE)
    {
        // 零偏仅在整车静止时学习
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
    Set_Chassis_Kalman_Measure(tmp_Velocity_Vx, tmp_Velocity_Vy, Ins_Accel_X_b, Ins_Accel_Y_b, tmp_Omega, IMU->Get_Gyro_Yaw());
    Kalman_Filter_Update(&Chassis_Speed_Kalman, NULL);
    Now_Velocity_X = Chassis_Speed_Kalman.FilteredValue[0];
    Now_Velocity_Y = Chassis_Speed_Kalman.FilteredValue[1];
    Now_Omega      = Chassis_Speed_Kalman.FilteredValue[4];
#endif

    // ---- 4. 航向积分 + 直行航向保持外环 ----
    // 航向角连续累加不卷绕
    Chassis_Yaw_Angle += Now_Omega * 0.002f;

    // 必须在舵向解算之前更新，保证逆解与wz环用同一个目标
    Omega_Target_Effective = Yaw_Hold.Update(Chassis_Yaw_Angle,
                                             Slope_Omega.Get_Out(),
                                             Target_Omega,
                                             sqrtf(Target_Velocity_X * Target_Velocity_X
                                                 + Target_Velocity_Y * Target_Velocity_Y),
                                             (Chassis_Control_Type != Chassis_Control_Type_DISABLE) ? 1 : 0);
}

/**
 * @brief 直行航向保持状态机初始化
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
 * @brief 每2ms调用：推进状态机并返回本周期生效的wz目标(rad/s)
 */
float Class_FSM_Chassis_Yaw_Hold::Update(float __Now_Yaw, float __Ramp_Omega, float __Target_Omega_Command,
                                         float __Cmd_Velocity, uint8_t __Enable)
{
    // 缓存本周期输入
    Now_Yaw = __Now_Yaw;
    Ramp_Omega = __Ramp_Omega;
    Target_Omega_Cmd = __Target_Omega_Command;
    Cmd_Velocity = __Cmd_Velocity;
    Enable = __Enable;

    // 非保持态：基准持续跟随当前航向（若进入直行时才锁存，起步甩尾将纠不回）
    if (Now_Status_Serial == Yaw_Hold_Status_IDLE)
    {
        Yaw_Ref = Now_Yaw;
    }

    // 推进状态机
    Reload_TIM_Status_PeriodElapsedCallback();

    // 保持态：wz = Kp×(基准−当前)
    float wz_target = Ramp_Omega;
    if (Now_Status_Serial == Yaw_Hold_Status_HOLD)
    {
        float d_theta = Yaw_Ref - Now_Yaw;
        // 死区用削减而非归零，避免阈值边界抖振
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
    // 父类计时(每2ms自增)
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
    // ---- 1. 安全门控：失能或磁编离线时全部零输出 ----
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

    // 松杆冻结舵向角
    static float Freeze_Angle[STEERING_WHEEL_NUM] = {0.0f, 0.0f, 0.0f};

    // ---- 2. 静止自锁状态机：判定在 Lock_Brake，执行动作在本函数 ----
#if CHASSIS_LOCK_BRAKE_FSM
    // 松杆/停稳/500ms 计时判定均在状态机内部完成
    Lock_Brake.Update(Target_Velocity_X, Target_Velocity_Y, Target_Omega,
                      Now_Velocity_X, Now_Velocity_Y, Now_Omega);

    const float Lock_Angle[STEERING_WHEEL_NUM] = {LOCK_ANGLE_0, LOCK_ANGLE_1, LOCK_ANGLE_2};

    // 松杆状态与上升沿（自锁与刹停冻结共用）
    uint8_t Stick_Released = Lock_Brake.Get_Stick_Released();
    uint8_t Stick_Release_Edge = Lock_Brake.Get_Stick_Release_Edge();

    // Y形自锁：舵向就近转自锁角，轮速清零
    if (Lock_Brake.Get_Now_Status_Serial() == Lock_Brake_Status_LOCKED)
    {
        // 本分支提前 return，必须在这里撤掉上周期残留的前馈扭矩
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

    // ---- 3. 三舵轮逆运动学：车体速度 → 每轮舵向角与轮速 ----
    // 斜坡后速度 + 摆振注入（注入需同时进入逆解、X环与削力，缺一无效）
    float Wiggle_VX = 0.0f;
#if CHASSIS_WIGGLE_BREAKAWAY
    Wiggle_VX = Wiggle_Breakaway.Get_Wiggle_Vx();
#endif
    float Vx_Body = Slope_Velocity_X.Get_Out() + Wiggle_VX;   // m/s，向左为正
    float Vy_Body = Slope_Velocity_Y.Get_Out();   // m/s，向前为正
    // 舵向逆解与wz环共用同一目标
    float W_Body  = Omega_Target_Effective;       // rad/s，逆时针为正

    for (int i = 0; i < STEERING_WHEEL_NUM; i++)
    {
        Steer_Set_Method(i, DJI_Motor_Control_Method_AGV_MODE);

        // 三舵轮逆运动学
        float Wheel_Vx = Vx_Body + W_Body * Wheel_Pos_Y[i];
        float Wheel_Vy = Vy_Body - W_Body * Wheel_Pos_X[i];

        float Wheel_Speed = sqrtf(Wheel_Vx * Wheel_Vx + Wheel_Vy * Wheel_Vy);

        float Now_Angle = Steer_Get_Angle(i);
        float Target_Angle;
        // 低速时沿用上次方向：若在"实测角"与"atan2解算"间来回切换，叠加180°反转会让
        // 目标轮速每秒翻转1~2次（表现为忽快忽慢）
        static float Last_Dir[STEERING_WHEEL_NUM] = {0.0f, 0.0f, 0.0f};
        if (Stick_Released)
        {
            // 松杆冻结：锁存松杆瞬间的舵向角，沿当前轮面刹停
            if (Stick_Release_Edge)
            {
                Freeze_Angle[i] = Now_Angle;
            }
            Target_Angle = Freeze_Angle[i];
        }
        else if (Wheel_Speed < 0.15f)
        {
            // 低于死区沿用上次方向
            Target_Angle = Last_Dir[i];
        }
        else
        {
            float dir = atan2f(Wheel_Vx, Wheel_Vy);
            // 与上次方向连续化：选择最近的等价角，避免±180°跳变
            Target_Angle = Last_Dir[i] + Normalize_Angle_Radian_PI_to_PI(dir - Last_Dir[i]);
            Last_Dir[i] = Target_Angle;
        }

        // 优劣弧（带滞回）：另一侧明显更近才翻转，避免±90°边界来回跳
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
        // 前舵静摩擦前馈（带滞回）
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

        // 舵向输出变化率限制
        float steer_out_now = Steer_Get_Out(i);
        float steer_out_delta = steer_out_now - steer_out_last[i];
        if (fabsf(steer_out_delta) > STEER_OUT_SLEW)
        {
            steer_out_now = steer_out_last[i] + copysignf(STEER_OUT_SLEW, steer_out_delta);
            Steer_Set_Out(i, steer_out_now);
            Steer_ReOutput(i);
        }
        steer_out_last[i] = steer_out_now;

        // 线速度→轮轴角速度
        Target_Wheel_Omega[i] = Wheel_Speed / Wheel_Radius[i] * Wheel_Roll_Sign[i];
    }
}

/**
 * @brief 摆振状态机初始化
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
 * @brief 每2ms调用：推进状态机并返回X向摆振注入量(m/s)
 */
float Class_FSM_Chassis_Wiggle::Update(float __Wheel_Omega_Sum, float __Now_Velocity_X, float __Now_Velocity_Y,
                                       float __Target_Velocity_X, float __Target_Velocity_Y)
{
    // 缓存本周期输入
    Wheel_Omega_Sum = __Wheel_Omega_Sum;
    Now_Vx = __Now_Velocity_X;
    Now_Vy = __Now_Velocity_Y;
    Tgt_Vx = __Target_Velocity_X;
    Tgt_Vy = __Target_Velocity_Y;

    // 全局节拍：方波相位基准，保证±AMP严格交替
    Global_Tick++;

    // 推进状态机
    Reload_TIM_Status_PeriodElapsedCallback();

    return (Wiggle_Vx);
}

/**
 * @brief 摆振状态机周期回调
 */
void Class_FSM_Chassis_Wiggle::Reload_TIM_Status_PeriodElapsedCallback()
{
    // 父类计时(每2ms自增)
    Class_FSM::Reload_TIM_Status_PeriodElapsedCallback();

    switch (Now_Status_Serial)
    {
        case Wiggle_Status_IDLE: //监测态
        {
            Wiggle_Vx = 0.0f;

            // 四判据：需求贴圆 + 三轮停转 + 车体未动 + 有驱动意图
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

            // 连续保持确认时间后转入摆振
            if (Detect_Cnt >= (uint16_t)(WIGGLE_DETECT_TIME_MS * 0.5f))
            {
                Detect_Cnt = 0;
                Set_Status(Wiggle_Status_ACTIVE);
            }
        }
        break;

        case Wiggle_Status_ACTIVE: //摆振态
        {
            // X向方波注入（0.5Hz，每向保持500ms）
            Wiggle_Vx = (sinf(2.0f * PI * WIGGLE_FREQ * (float)Global_Tick * 0.002f) >= 0.0f)
                        ? WIGGLE_AMP : -WIGGLE_AMP;

            // 沿目标方向的带符号投影，区分破锚与溜车
            float tgt_norm = sqrtf(Tgt_Vx * Tgt_Vx + Tgt_Vy * Tgt_Vy);
            float v_proj = 0.0f;
            if (tgt_norm > 0.01f)
            {
                v_proj = (Now_Vx * Tgt_Vx + Now_Vy * Tgt_Vy) / tgt_norm;
            }

            // 松杆看总驱动意图模（换向时Vy会过零）
            if (sqrtf(Tgt_Vx * Tgt_Vx + Tgt_Vy * Tgt_Vy) <= WIGGLE_CMD_VY_MIN) //中途松杆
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

            // 冷却结束回监测态
            if (Status[Wiggle_Status_COOLDOWN].Time >= (uint32_t)(WIGGLE_COOLDOWN_MS * 0.5f))
            {
                Set_Status(Wiggle_Status_IDLE);
            }
        }
        break;
    }
}

/**
 * @brief 静止自锁状态机初始化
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
 * @brief 每2ms调用：判定松杆并推进状态机
 */
void Class_FSM_Chassis_Lock_Brake::Update(float __Target_Velocity_X, float __Target_Velocity_Y, float __Target_Omega,
                                          float __Now_Velocity_X, float __Now_Velocity_Y, float __Now_Omega)
{
    // 缓存本周期输入
    Tgt_Vx = __Target_Velocity_X;
    Tgt_Vy = __Target_Velocity_Y;
    Tgt_W = __Target_Omega;
    Now_Vx = __Now_Velocity_X;
    Now_Vy = __Now_Velocity_Y;
    Now_W = __Now_Omega;

    // 松杆判定：三轴目标均小于阈值
    Stick_Released = (fabsf(Tgt_Vx) < LOCK_STICK_RELEASE_TH
                   && fabsf(Tgt_Vy) < LOCK_STICK_RELEASE_TH
                   && fabsf(Tgt_W) < LOCK_STICK_RELEASE_TH);
    Stick_Release_Edge = (Stick_Released && !Stick_Released_Last);
    Stick_Released_Last = Stick_Released;

    // 推进状态机
    Reload_TIM_Status_PeriodElapsedCallback();
}

/**
 * @brief 静止自锁状态机周期回调
 */
void Class_FSM_Chassis_Lock_Brake::Reload_TIM_Status_PeriodElapsedCallback()
{
    // 父类计时(每2ms自增)
    Class_FSM::Reload_TIM_Status_PeriodElapsedCallback();

    // 停稳判定：目标清零不等于停稳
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
 * @brief IMU打滑守卫状态机初始化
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
 * @brief 每2ms调用：更新速度估计并推进状态机
 */
void Class_FSM_Chassis_Stall_Guard::Update(float __A_Fwd_True, float __A_Lat_True, float __Cmd_V_Body,
                                           const float *__V_Roll, float __Gyro_Yaw)
{
    // 漏极积分推进车体速度独立估计：v += (a − λ·v)·dt，dt=0.002s；
    // λ使零偏漂移有界(稳态≈零偏/λ)，且三状态共用、持续更新
    V_Est_Fwd += (__A_Fwd_True - STALL_GUARD_VEL_LEAK * V_Est_Fwd) * 0.002f;
    V_Est_Lat += (__A_Lat_True - STALL_GUARD_VEL_LEAK * V_Est_Lat) * 0.002f;

    // 缓存本周期输入
    A_Fwd_True = __A_Fwd_True;
    A_Lat_True = __A_Lat_True;
    Cmd_V_Body = __Cmd_V_Body;
    for (uint8_t i = 0; i < STEERING_WHEEL_NUM; i++)
    {
        V_Roll[i] = __V_Roll[i];
    }
    Gyro_Yaw = __Gyro_Yaw;

    // 推进状态机
    Reload_TIM_Status_PeriodElapsedCallback();
}

/**
 * @brief IMU打滑守卫状态机周期回调
 */
void Class_FSM_Chassis_Stall_Guard::Reload_TIM_Status_PeriodElapsedCallback()
{
    // 父类计时(每2ms自增)
    Class_FSM::Reload_TIM_Status_PeriodElapsedCallback();

    switch (Now_Status_Serial)
    {
        case Stall_Guard_Status_IDLE: //监测态
        {
            // 监测态恢复全额摩擦圆
            for (uint8_t i = 0; i < STEERING_WHEEL_NUM; i++)
            {
                Shrink[i] = 1.0f;
            }

            // 四判据：有驱动意图 + 车没动 + 轮在转 + 不旋转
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

            // 连续保持确认时间后进入守卫
            if (Detect_Cnt >= (uint16_t)(STALL_GUARD_CONFIRM_T * 0.5f))
            {
                Detect_Cnt = 0;
                Set_Status(Stall_Guard_Status_ACTIVE);
            }
        }
        break;

        case Stall_Guard_Status_ACTIVE: //守卫态
        {
            // 空转轮收缩摩擦圆，转速回落自动恢复
            for (uint8_t i = 0; i < STEERING_WHEEL_NUM; i++)
            {
                Shrink[i] = (fabsf(V_Roll[i]) > STALL_GUARD_V_SPIN) ? STALL_GUARD_F_LIM_KEEP : 1.0f;
            }

            // 破锚成功（与进入阈值构成滞回）
            float v_est_norm = sqrtf(V_Est_Fwd * V_Est_Fwd + V_Est_Lat * V_Est_Lat);
            if (v_est_norm > STALL_GUARD_EXIT_V)
            {
                Set_Status(Stall_Guard_Status_COOLDOWN);
            }
            // 松杆立即退出
            else if (Cmd_V_Body <= STALL_GUARD_CMD_V_MIN)
            {
                Set_Status(Stall_Guard_Status_IDLE);
            }
            // 超时保护
            else if (Status[Stall_Guard_Status_ACTIVE].Time >= (uint32_t)(STALL_GUARD_ACTIVE_T * 0.5f))
            {
                Set_Status(Stall_Guard_Status_COOLDOWN);
            }
        }
        break;

        case Stall_Guard_Status_COOLDOWN: //冷却态
        {
            // 冷却态恢复全额摩擦圆
            for (uint8_t i = 0; i < STEERING_WHEEL_NUM; i++)
            {
                Shrink[i] = 1.0f;
            }

            // 计满回监测态
            if (Status[Stall_Guard_Status_COOLDOWN].Time >= (uint32_t)(STALL_GUARD_COOLDOWN_T * 0.5f))
            {
                Set_Status(Stall_Guard_Status_IDLE);
            }
        }
        break;
    }
}

// 打滑滤波值(m/s)，失能时清零
static float TC_Slip_F[STEERING_WHEEL_NUM] = {0.0f, 0.0f, 0.0f};

/**
 * @brief 力控速度解算：控制器输出 → 三轮力分配 → 扭矩
 */
void Class_Steering_Wheel_Chassis::Force_Speed_Resolution()
{
    switch (Chassis_Control_Type)
    {
    case (Chassis_Control_Type_DISABLE):
    {
        // 失能：复位控制器历史，防止再使能瞬间输出跳变
#if CHASSIS_LOOP_LADRC
        LADRC_Velocity_X.Reset();
        LADRC_Velocity_Y.Reset();
        LADRC_Omega.Reset();
#else
        PID_Velocity_X.Set_Integral_Error(0.0f);
        PID_Velocity_Y.Set_Integral_Error(0.0f);
        PID_Omega.Set_Integral_Error(0.0f);
#endif
#if CHASSIS_B0_CALIB
        // 标定状态机同时复位，防止再使能时继续施力
        B0_Calib_State = 0.0f;
        B0_Calib_Trigger = 0.0f;
#endif

        for (int i = 0; i < STEERING_WHEEL_NUM; i++)
        {
            TC_Slip_F[i] = 0.0f;    //清打滑滤波状态, 防再使能瞬间残留旧值误削力
            Motor_Wheel[i].Disable();
            Steer_Disable(i);
        }

#if CHASSIS_IMU_STALL_GUARD
        Stall_Guard.Reset();        // 守卫复位，防止再使能残留砍力
#endif

        break;
    }
    case (Chassis_Control_Type_FLLOW):
    case (Chassis_Control_Type_SPIN_Positive):
    case (Chassis_Control_Type_SPIN_NePositive):
    case (Chassis_Control_Type_Drive):
    {
        // ============ 1. 三环控制：目标速度 → 车体系力 / 力矩 ============
#if CHASSIS_IMU_STALL_GUARD
        // 打滑守卫：先去重力算真实加速度，再喂状态机（须在控制器计算前）
        {
            float sg_climb = -(IMU->Get_Rad_Roll() - IMU_ROLL_OFFSET_DEG * 0.0174532925f); //抬头为正
            float sg_tilt  =  IMU->Get_Rad_Pitch() - IMU_PITCH_OFFSET_DEG * 0.0174532925f; //左倾为正
            float sg_a_fwd =  Ins_Accel_Y_b - GRAVITY_ACCELERATE * sinf(sg_climb);
            // 左倾时加速度计左向分量为 +g·sin，需减去
            float sg_a_lat =  Ins_Accel_X_b - GRAVITY_ACCELERATE * sinf(sg_tilt);
            float sg_v_roll[STEERING_WHEEL_NUM];
            for (int i = 0; i < STEERING_WHEEL_NUM; i++)
            {
                sg_v_roll[i] = Motor_Wheel[i].Get_Now_Omega_Radian() * Wheel_Radius[i] * Wheel_Roll_Sign[i];
            }
            Stall_Guard.Update(sg_a_fwd, sg_a_lat,
                               sqrtf(Slope_Velocity_X.Get_Out() * Slope_Velocity_X.Get_Out()
                                   + Slope_Velocity_Y.Get_Out() * Slope_Velocity_Y.Get_Out()),
                               sg_v_roll, IMU->Get_Gyro_Yaw());

            // 与摆振互斥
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
        // 守卫态每周期清速度环积分，切断打滑死锁
        if (Stall_Guard.Get_Now_Status_Serial() == Stall_Guard_Status_ACTIVE)
        {
            PID_Velocity_X.Set_Integral_Error(0.0f);
            PID_Velocity_Y.Set_Integral_Error(0.0f);
        }
#endif
#if CHASSIS_LOOP_LADRC
        // X/Y/WZ 三环一阶LADRC（与PID接口一致）
        // 静止冻结：指令与实测都接近0时复位观测器，避免ESO把失真的车速积分成虚假扰动；
        // 需连续保持30周期(60ms)才生效，防止换向过零瞬间误复位造成"力断档"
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

        // 偏航环静止冻结必须带 Chassis_Still：直行时wz目标与实测都接近0，
        // 只按这两条判会把行驶中的偏航环整环复位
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

        // 重力前馈姿态观测（OZONE看符号）
        {
            dbg_imu_pitch_deg = IMU->Get_Angle_Pitch();   // 左右侧倾
            dbg_imu_roll_deg  = IMU->Get_Angle_Roll();    // 前后俯仰
        }

#if CHASSIS_GRAVITY_FF
        // 重力前馈 Ff = -m*g*sin(姿态-零偏)，抵消坡度/侧倾分量
        {
            const float g = 9.81f;
            const float deg2rad = 0.0174532925f;
            float roll_rad  = (IMU->Get_Rad_Roll()  - IMU_ROLL_OFFSET_DEG  * deg2rad);  // 上坡<0
            float pitch_rad = (IMU->Get_Rad_Pitch() - IMU_PITCH_OFFSET_DEG * deg2rad);  // 右倾>0

            dbg_ff_y = -CHASSIS_TOTAL_MASS * g * sinf(roll_rad);    // 前后前馈(±y)
            dbg_ff_x = -CHASSIS_TOTAL_MASS * g * sinf(pitch_rad);   // 左右前馈(±x)

            force_x += dbg_ff_x;
            force_y += dbg_ff_y;
        }
#endif

        // 力/力矩限幅与功率预算对齐：P≈F·v，按当前车速把需求压到"能落地"的范围。
        // 固定 170N 会让分配器长期贴摩擦圆、扭曲合力方向，实际执行又只剩约1/3
        {
            float p_budget = (Power_Management.Max_Power > 0.0f)
                           ? Power_Management.Max_Power : CHASSIS_DRIVE_POWER_LIMIT;
            static float v_cap_lpf = 0.0f;
            static float w_cap_lpf = 0.0f;
            float v_abs = sqrtf(Now_Velocity_X * Now_Velocity_X + Now_Velocity_Y * Now_Velocity_Y);
            v_cap_lpf += CHASSIS_CAP_LPF * (v_abs - v_cap_lpf);
            w_cap_lpf += CHASSIS_CAP_LPF * (fabsf(Now_Omega) - w_cap_lpf);

            float f_cap = p_budget / fmaxf(v_cap_lpf, CHASSIS_CAP_V_FLOOR);
            float t_cap = p_budget / fmaxf(w_cap_lpf, CHASSIS_CAP_W_FLOOR);
            f_cap = fminf(fmaxf(f_cap, CHASSIS_FORCE_CAP_MIN), CHASSIS_FORCE_CAP_MAX);
            t_cap = fminf(fmaxf(t_cap, CHASSIS_TORQUE_CAP_MIN), CHASSIS_TORQUE_CAP_MAX);

            force_x      = fminf(fmaxf(force_x, -f_cap), f_cap);
            force_y      = fminf(fmaxf(force_y, -f_cap), f_cap);
            torque_omega = fminf(fmaxf(torque_omega, -t_cap), t_cap);
        }

        // ============ 2. 转位削力：舵向尚未转正时按比例收力 ============
        // 舵轮转向新方向的过程中，按最大舵向误差衰减合力与力矩，抑制转位瞬间的抖动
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
        // 最小力比例随"近期车速"提高：静止/原地转位保留 0.10，行进中换向升到 SMIN_HI。
        // 参考速度 = min(指令速度, max(实测速度, 速度包络))：静止起步时包络为0→0.10，
        // 行进中换向时实测速度会掉、但包络仍高→保持高值，原地小陀螺指令为0→0.10
        static float v_env = 0.0f;
        float v_cmd = sqrtf(steer_vx * steer_vx + steer_vy * steer_vy);
        float v_now = sqrtf(Now_Velocity_X * Now_Velocity_X + Now_Velocity_Y * Now_Velocity_Y);
        v_env = (v_now > v_env) ? v_now : (v_env - 1.0f * 0.002f);
        if (v_env < 0.0f)
        {
            v_env = 0.0f;
        }
        float v_ref = fminf(v_cmd, fmaxf(v_now, v_env));
        float steer_smin = STEER_TURN_SMIN;
        {
            float k = (v_ref - STEER_TURN_SMIN_V0) / (STEER_TURN_SMIN_V1 - STEER_TURN_SMIN_V0);
            if (k < 0.0f)
            {
                k = 0.0f;
            }
            else if (k > 1.0f)
            {
                k = 1.0f;
            }
            steer_smin = STEER_TURN_SMIN + (STEER_TURN_SMIN_HI - STEER_TURN_SMIN) * k;
        }
        float steer_scale = 1.0f;
        if (steer_emax > STEER_TURN_E0)
        {
            if (steer_emax >= STEER_TURN_E1)
            {
                steer_scale = steer_smin;
            }
            else
            {
                steer_scale = steer_smin + (1.0f - steer_smin)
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
        dbg_steer_emax  = steer_emax;
        dbg_steer_scale = steer_scale;

        force_x      *= steer_scale;
        force_y      *= steer_scale;
        torque_omega *= steer_scale;

#if CHASSIS_B0_CALIB
        // b0标定：施力窗口内覆盖为开环恒力
        B0_Calib_Inject(&force_x, &force_y, &torque_omega);
#endif

        // ============ 3. 力分配：3×3 阻尼最小二乘 + 摩擦圆重分配 ============
        // [Fx, Fy, τ]ᵀ = M · [f0, f1, f2]ᵀ，M 为逆解矩阵的转置
        // 力矩行除以特征长度 L，与力行同量级后再加同一个 λ，否则 τ 通道会被过度压制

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

        // 摩擦圆钳位重分配：超 μN 的轮饱和在圆上，缺额交有裕度轮重新最小二乘
        // 坡道载荷修正：上坡载荷后移（前轮减载），仅 CHASSIS_SLOPE_LOAD_SHIFT=1 时启用
#if CHASSIS_SLOPE_LOAD_SHIFT
        float climb_rad = -(IMU->Get_Rad_Roll() - IMU_ROLL_OFFSET_DEG * 0.0174532925f);
#else
        // 关闭时按水平路面处理
        float climb_rad = 0.0f;
#endif
        float cos_climb = cosf(climb_rad);
        float load_shift = CHASSIS_TOTAL_MASS * GRAVITY_ACCELERATE * sinf(climb_rad)
                         * (CHASSIS_COM_HEIGHT_M / TRI_HEIGHT_M);
        float f_lim[STEERING_WHEEL_NUM];
        for (int i = 0; i < STEERING_WHEEL_NUM; i++)
        {
            // 法向载荷：静载份额 × cos(坡度) ∓ 转移项，下限1N
            float load_n = Wheel_Static_Load_N[i] * cos_climb
                         + ((i == 0) ? -load_shift : load_shift * 0.5f);
            if (load_n < 1.0f)
            {
                load_n = 1.0f;
            }
            f_lim[i] = Wheel_Traction_MU[i] * load_n;
            dbg_load_n[i] = load_n;
            dbg_f_lim[i] = f_lim[i];
            // 打滑观测：v_plane 为轮面投影速度，v_roll 为滚动速度，二者之差即纵向滑磨
            float alpha_i = Steer_Get_Angle(i);
            float sin_a = sinf(alpha_i), cos_a = cosf(alpha_i);
            dbg_v_plane[i] = Now_Velocity_X * sin_a + Now_Velocity_Y * cos_a
                           + Now_Omega * (Wheel_Pos_Y[i] * sin_a - Wheel_Pos_X[i] * cos_a);
            dbg_v_roll[i]  = Motor_Wheel[i].Get_Now_Omega_Radian() * Wheel_Radius[i] * Wheel_Roll_Sign[i];
            dbg_steer_err[i] = steer_err_w[i];
#if CHASSIS_FRICTION_CIRCLE_LAT
            // 侧向预算：切向额度 = μN·sqrt(1−(δ/δ_sat)²)，δ≥δ_sat 时切向归零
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
            // 打滑控制：仅舵向贴地时判纵向滑磨，超阈值按比例收缩摩擦圆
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
            // 守卫收缩：空转轮摩擦圆×保留比例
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
            // 已饱和轮固定在圆上，计算剩余需求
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
            // 自由轮上重新最小二乘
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
        // 仍越限的轮强制钳位，残差由外环吸收
        for (int i = 0; i < STEERING_WHEEL_NUM; i++)
        {
            if (f[i] > f_lim[i]) f[i] = f_lim[i];
            else if (f[i] < -f_lim[i]) f[i] = -f_lim[i];
            dbg_f_cmd[i] = f[i];            // 与dbg_f_lim对比，触发钳位即摩擦圆饱和
        }
        // 以三轮 |ω| 中位数为基准识别"单轮飞转"（不用目标轮速：松杆滑行会误判）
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

        // ============ 4. 扭矩落地：轮端力 → 转子扭矩 ============
        for (int i = 0; i < STEERING_WHEEL_NUM; i++)
        {
            // 轮端力→转子扭矩
            float wheel_now = Motor_Wheel[i].Get_Now_Omega_Radian();
            float drive_tq = f[i] * Wheel_Radius[i] * Wheel_Roll_Sign[i];
            // 单轮明显快于其余两轮且同向时切断驱动，只打断飞转
            if (wheel_abs[i] > wheel_abs_med + WHEEL_OVERSPEED_MARGIN
                && wheel_now * Target_Wheel_Omega[i] > 0.0f)
            {
                drive_tq = 0.0f;
            }
            Target_Wheel_Torque[i] = drive_tq;
            // 速度误差回拉：正常时作阻尼，超速时提供制动
            Target_Wheel_Torque[i] += Wheel_Speed_Limit_Factor
                                    * (Target_Wheel_Omega[i] - wheel_now);
#if !CHASSIS_DISABLE_FEEDFORWARD
            // 滚阻前馈：仅主动驱动时补偿
            if (Target_Wheel_Omega[i] > Wheel_Resistance_Omega_Threshold)
            {
                Target_Wheel_Torque[i] += Dynamic_Resistance_Wheel_Current[i];
            }
            else if (Target_Wheel_Omega[i] < -Wheel_Resistance_Omega_Threshold)
            {
                Target_Wheel_Torque[i] -= Dynamic_Resistance_Wheel_Current[i];
            }
#endif
            // 扭矩变化率限制，防突变引起打滑振荡
            static float torque_last[STEERING_WHEEL_NUM] = {0.0f, 0.0f, 0.0f};
            const float TORQUE_SLEW = 2.0f; // 每2ms最大变化量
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

float Max_Power_test = CHASSIS_DRIVE_POWER_LIMIT; // 固定功率上限W（不依赖裁判系统），当前 50W 调试

/**
 * @brief TIM定时器中断计算回调函数
 *
 */
void Class_Steering_Wheel_Chassis::TIM_Calculate_PeriodElapsedCallback(Enum_Sprint_Status __Sprint_Status)
{
    PERF_START(Chassis_Control_Timing);

    // ---- 1. 目标斜坡：把遥控阶跃平滑成可跟踪的速度/角速度 ----
    Slope_Velocity_X.Set_Target(Target_Velocity_X);
    Slope_Velocity_X.TIM_Calculate_PeriodElapsedCallback();

    Slope_Velocity_Y.Set_Target(Target_Velocity_Y);
    Slope_Velocity_Y.TIM_Calculate_PeriodElapsedCallback();

    Slope_Omega.Set_Target(Target_Omega);
    Slope_Omega.TIM_Calculate_PeriodElapsedCallback();

    // ---- 2. 状态估计与解算：正解算 → 舵向逆解 → 力环与力分配 ----
    PERF_START(Chassis_Speed_Estimate_Timing);
    Chassis_Speed_Estimate();
    PERF_STOP(Chassis_Speed_Estimate_Timing);

    Stree_Angle_Resolution();
    Force_Speed_Resolution();

    /***************************超级电容*********************************/
#ifdef POWER_LIMIT_JH
    // 刷新超电：固定功率模式下它是功率上限的唯一来源
    Supercap.Set_Supercap_Control_Status(Supercap_Control_Status_ENABLE);
    Supercap.Set_Referee_MaxPower(Max_Power_test);
    Supercap.TIM_Supercap_PeriodElapsedCallback();          //向超电发送信息

    // 超电异常(上限≤0)时回退固定值
    float Chassis_Power_Limit = Supercap.Get_Chassis_Device_LimitPower();
    if (Chassis_Power_Limit <= 0.0f)
    {
        Chassis_Power_Limit = Max_Power_test;
    }
    // 仅行进轮计入功率，舵向轮不参与限制
    Power_Management.Max_Power = Chassis_Power_Limit;

    // 平移目标上限随功率预算线性缩放：50W→1.3m/s，200W→3.0m/s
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
    // 喂入破锚检测：功率限制后轮端力 / 力分配需求 / Σ摩擦圆上限（均取绝对值和）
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
    // VOFA+ JustFloat，DMA非阻塞发送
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
    // LADRC：输出力(限幅后) / z1观测速度 / z2总扰动
    vofa_ch[33] = LADRC_Velocity_X.Get_Out();                                //控制器输出力N
    vofa_ch[34] = LADRC_Velocity_X.Get_Z1();                                 //ESO输出估计m/s
    vofa_ch[35] = LADRC_Velocity_X.Get_Z2();                                 //总扰动估计m/s^2
#endif
    // 超电实测功率W
    vofa_ch[21] = Supercap.Get_Chassis_Actual_Power();                       //超电实测实际功率W
    static const uint8_t vofa_tail[4] = {0x00, 0x00, 0x80, 0x7F};            //JustFloat帧尾
    uint8_t *frame = vofa_frame[vofa_sel];
    memcpy(frame, (const uint8_t *)vofa_ch, VOFA_CH_NUM * 4);
    memcpy(frame + VOFA_CH_NUM * 4, vofa_tail, 4);
    // 连续50次失败复位发送状态机，防止卡死BUSY_TX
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
    // 调试快照（通道表见文件头）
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
    // IMU原始轴（加速度含重力、未做离心补偿），仅用于标定分析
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
    dbg_ext[37] = dbg_steer_scale;                          //转位削力系数(0.10~1)
    dbg_ext[38] = dbg_steer_emax;                           //三轮最大舵向误差rad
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
    // 只调舵向：行进轮输出恒为0（不能整帧停发，同帧里还有1/2组舵向C620）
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
 * @brief b0标定：开环恒力注入，最小二乘拟合速度斜率
 * @note 状态机：空闲→预稳0.5s→恒力采样→完成；须落地直行标定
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
