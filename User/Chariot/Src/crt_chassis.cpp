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
 *       [27]守卫状态 [28]守卫前向速度估计 [29]侧向速度估计 [30..32]逐轮守卫收缩因子 */

#define VOFA_CH_NUM 33
#define VOFA_FRAME_LEN (VOFA_CH_NUM * 4 + 4)
static uint8_t vofa_frame[2][VOFA_FRAME_LEN];
static float vofa_ch[VOFA_CH_NUM];
static uint8_t vofa_sel = 0;
static float vofa_t = 0.0f;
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
 * @brief 底盘初始化
 *
 * @param __Chassis_Control_Type 底盘控制方式, 默认舵轮方式
 * @param __Speed 底盘速度限制最大值
 */
void Class_Steering_Wheel_Chassis::Init(float __Velocity_X_Max, float __Velocity_Y_Max, float __Omega_Max, float __Steer_Power_Ratio)
{
    // Power_Limit.Init(400,3500);
    Supercap.Init(&hfdcan1, 100.f); // 超电与底盘同在CAN1总线

    Velocity_X_Max = __Velocity_X_Max;
    Velocity_Y_Max = __Velocity_Y_Max;
    Omega_Max = __Omega_Max;
    Steer_Power_Ratio = __Steer_Power_Ratio;

    // 斜坡函数：控制周期2ms；X/Y加减速0.05，角速度0.08（加长斜坡平滑转向瞬态）
    Slope_Velocity_X.Init(0.05f, 0.05f);
    Slope_Velocity_Y.Init(0.05f, 0.05f);
    Slope_Omega.Init(0.08f, 0.08f);
    // 状态机初始化（均在2ms控制周期内tick）
    Wiggle_Breakaway.Init();
    Lock_Brake.Init();
    Stall_Guard.Init();

    // 电机PID批量初始化
    for (int i = 0; i < STEERING_WHEEL_NUM; i++)
    {
        Motor_Wheel[i].PID_Omega.Init(800.0f, 0.0f, 0.0f, 0.0f, Motor_Wheel[i].Get_Output_Max(), Motor_Wheel[i].Get_Output_Max());
    }
    #ifdef AGV
    // 轮向电机ID（拨码：左后1→201，前3→203，右后5→205）
    Motor_Wheel[1].Init(&hfdcan1, DJI_Motor_ID_0x201, DJI_Motor_Control_Method_OPENLOOP, M3508_REDUCTION_RATIO);
    Motor_Wheel[0].Init(&hfdcan1, DJI_Motor_ID_0x203, DJI_Motor_Control_Method_OPENLOOP, M3508_REDUCTION_RATIO);
    Motor_Wheel[2].Init(&hfdcan1, DJI_Motor_ID_0x205, DJI_Motor_Control_Method_OPENLOOP, M3508_REDUCTION_RATIO);

    // 舵向电机PID与ID（拨码：左后2→202，前4→204，右后6→206）
    // 角度环Ki=3：在稳态残差时持续积分，顶破静摩擦死区
    Motor_Steer[0].PID_Angle.Init(28.0f, 3.0f, 0.0f, 0.0f, Motor_Steer[0].Get_Output_Max(), Motor_Steer[0].Get_Output_Max());
    Motor_Steer[0].PID_Omega.Init(1000.0f, 0.0f, 0.0f, 0.0f, 8000, Motor_Steer[0].Get_Output_Max());
    Motor_Steer[0].Init(&hfdcan1, DJI_Motor_ID_0x204, DJI_Motor_Control_Method_AGV_MODE, 8.0f);

    // 左后轮减速箱偏涩，Ki=3用于顶破静摩擦死区；若出现小幅振荡则回2.0
    Motor_Steer[1].PID_Angle.Init(28.0f, 3.0f, 0.0f, 0.0f, Motor_Steer[1].Get_Output_Max(), Motor_Steer[1].Get_Output_Max());
    Motor_Steer[1].PID_Omega.Init(1000.0f, 0.0f, 0.0f, 0.0f, 8000, Motor_Steer[1].Get_Output_Max());
    Motor_Steer[1].Init(&hfdcan1, DJI_Motor_ID_0x202, DJI_Motor_Control_Method_AGV_MODE, 8.0f);

    Motor_Steer[2].PID_Angle.Init(28.0f, 3.0f, 0.0f, 0.0f, Motor_Steer[2].Get_Output_Max(), Motor_Steer[2].Get_Output_Max());
    Motor_Steer[2].PID_Omega.Init(1000.0f, 0.0f, 0.0f, 0.0f, 8000, Motor_Steer[2].Get_Output_Max());
    Motor_Steer[2].Init(&hfdcan1, DJI_Motor_ID_0x206, DJI_Motor_Control_Method_AGV_MODE, 8.0f);

    // 舵向零点：各轮摆到机械正前方时读取的Single_Radian
    Motor_Steer[0].Set_Zero_Position(-1.62f);
    Motor_Steer[1].Set_Zero_Position(-0.26f);
    Motor_Steer[2].Set_Zero_Position(-2.48f);

    // 三个舵轮安装位置（m，相对三角形质心；x向左为正、y向前为正）
    Wheel_Pos_X[0] = 0.0f;          Wheel_Pos_Y[0] = POS_FRONT_FWD;   // 前轮居中
    Wheel_Pos_X[1] = POS_REAR_LAT;  Wheel_Pos_Y[1] = POS_REAR_FWD;    // 左后轮
    Wheel_Pos_X[2] = -POS_REAR_LAT; Wheel_Pos_Y[2] = POS_REAR_FWD;    // 右后轮

    // 重心化：按三秤反算的重心偏移，将解算中心由三角形几何重心平移到真实质心
    Com_Offset_X = COM_OFFSET_X;
    Com_Offset_Y = COM_OFFSET_Y;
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
    Wheel_Roll_Sign[0] = 1.0f;
    Wheel_Roll_Sign[1] = 1.0f;
    Wheel_Roll_Sign[2] = -1.0f;
    #endif

    // X速度环：输出摩擦力；Kp=75使力快速顶到摩擦圆上限，限幅170N贴近总摩擦圆176N，
    // 打滑由f_lim逐轮钳位+滑轮降权兜底
    PID_Velocity_X.Init(75.0f, 60.0f, 0.0f, 0.0f, 30.0f, 170.0f, 0.0f, 0.0f, 0.15f, 0.002f);

    // 一阶LADRC：b0=1/整车质量=1/36.062kg=0.02773；观测器带宽40、控制器带宽15，限幅150N
    LADRC_Velocity_X.Init(LADRC_Order_1, 0.02773f, 40.0f, 15.0f, 150.0f, 0.002f);

    // Y速度环：输出摩擦力；Ki=60用于低速尾段顶过滚阻收尾，积分分离阈值0.15防超调，
    // Kp=75/限幅170N与X环一致
    PID_Velocity_Y.Init(75.0f, 60.0f, 0.0f, 0.0f, 30.0f, 170.0f, 0.0f, 0.0f, 0.15f, 0.002f);

    // 偏航环：输出扭矩；Kp=30，限幅49N·m取纯转向起步克服静摩擦所需上限
    PID_Omega.Init(30.0f, 0.0f, 0.0f, 0.0f, 10.0f, 49.0f, 0.0f, 0.0f, 0.00f, 0.002f);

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
        if (Motor_Steer[i].Get_MA600_Status() == MA600_Status_DISABLE)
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

            Motor_Steer[i].Set_DJI_Motor_Control_Method(DJI_Motor_Control_Method_OPENLOOP);
            Motor_Steer[i].PID_Omega.Set_Integral_Error(0.0f);
            Motor_Steer[i].PID_Angle.Set_Integral_Error(0.0f);
            Motor_Steer[i].Set_Out(0.0f);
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

                Motor_Steer[i].Set_DJI_Motor_Control_Method(DJI_Motor_Control_Method_OPENLOOP);
                Motor_Steer[i].PID_Omega.Set_Integral_Error(0.0f);
                Motor_Steer[i].PID_Angle.Set_Integral_Error(0.0f);
                Motor_Steer[i].Set_Out(0.0f);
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
                        Motor_Steer[i].Set_DJI_Motor_Control_Method(DJI_Motor_Control_Method_AGV_MODE);

                        // 轮子不滚，舵向就近转到自锁角（优劣弧处理，避免原地多转半圈）
                        float Now_Angle = Motor_Steer[i].Get_Now_Zero_Offset_Radian();
                        float delta_Angle = Normalize_Angle_Radian_PI_to_PI(Lock_Angle[i] - Now_Angle);
                        if (delta_Angle > PI / 2.0f)
                        {
                            delta_Angle -= PI;
                        }
                        else if (delta_Angle < -PI / 2.0f)
                        {
                            delta_Angle += PI;
                        }

                        Motor_Steer[i].Set_Target_Radian(Now_Angle + delta_Angle);
                        Motor_Steer[i].Set_Transform_Radian(Now_Angle);
                        Motor_Wheel[i].Set_Target_Omega_Radian(0.0f);

                        Motor_Wheel[i].TIM_PID_PeriodElapsedCallback();
                        Motor_Steer[i].TIM_PID_PeriodElapsedCallback();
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
                Motor_Steer[i].Set_DJI_Motor_Control_Method(DJI_Motor_Control_Method_AGV_MODE);

                // 三舵轮逆运动学：自转在轮心处产生速度分量
                // 俯视逆时针自转时，轮心(x向左,y向前)的速度分量为 (+w*y, -w*x)
                float Wheel_Vx = Vx_Body + W_Body * Wheel_Pos_Y[i];
                float Wheel_Vy = Vy_Body - W_Body * Wheel_Pos_X[i];

                // 轮心线速度大小 m/s
                float Wheel_Speed = sqrtf(Wheel_Vx * Wheel_Vx + Wheel_Vy * Wheel_Vy);

                // 舵向目标角α：0朝前、向左为正，故atan2参数顺序为(x分量, y分量)
                float Now_Angle = Motor_Steer[i].Get_Now_Zero_Offset_Radian();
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

                Motor_Steer[i].Set_Target_Radian(Now_Angle + delta_Angle);
                Motor_Steer[i].Set_Transform_Radian(Now_Angle);

                // 线速度→轮子自转角速度(rad/s)，再乘该轮机械滚动方向符号
                float Wheel_Omega = Wheel_Speed / WHEEL_RADIUS_M * Wheel_Roll_Sign[i];
                Motor_Wheel[i].Set_Target_Omega_Radian(Wheel_Omega);
            }

            for (uint8_t i = 0; i < STEERING_WHEEL_NUM; i++)
            {
                Motor_Wheel[i].TIM_PID_PeriodElapsedCallback();
                Motor_Steer[i].TIM_PID_PeriodElapsedCallback();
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
// IMU离心补偿偏移：质心相对IMU的位移，按IMU物理轴命名(X前/Y左)
// 实测r=(x左,y前)=(-0.0021,+0.0403)，故H7_X=-r_y=-0.0403，H7_Y=-r_x=+0.0021
// 校验：匀速原地自转(质心加速度应为0)时wwx/wwy应≈0，若反号则两值取反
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
     */

    // 分子系数b：输入(原始轮速)加权，零点对落在29Hz
    const float WL_b0 = 0.95735f, WL_b1 = -1.78896f, WL_b2 = 0.95735f;
    // 分母系数a：输出(滤波结果)加权；a1为负，差分方程中已取负
    const float WL_a1 = -1.78896f, WL_a2 = 0.91470f;

    // 滤波器状态（static保留）；三轮各一套
    // wl_u1/wl_u2 = x[n-1]/x[n-2]，wl_y1/wl_y2 = y[n-1]/y[n-2]
    static float wl_u1[3] = {0.0f, 0.0f, 0.0f};
    static float wl_u2[3] = {0.0f, 0.0f, 0.0f};
    static float wl_y1[3] = {0.0f, 0.0f, 0.0f};
    static float wl_y2[3] = {0.0f, 0.0f, 0.0f};

    for (int i = 0; i < STEERING_WHEEL_NUM; i++)
    {
        // 原始轮速x[n]（含29Hz抖动）
        float wheel_omega_raw = Motor_Wheel[i].Get_Now_Omega_Radian();

        // 差分方程(直接I型)：y[n]=b0x[n]+b1x[n-1]+b2x[n-2]-a1y[n-1]-a2y[n-2]
        float wheel_omega_f = WL_b0 * wheel_omega_raw
                            + WL_b1 * wl_u1[i] + WL_b2 * wl_u2[i]
                            - WL_a1 * wl_y1[i] - WL_a2 * wl_y2[i];

        // 状态移位：必须在差分方程计算完成之后
        wl_u2[i] = wl_u1[i];          // x[n-1]→x[n-2]
        wl_u1[i] = wheel_omega_raw;   // x[n]→x[n-1]
        wl_y2[i] = wl_y1[i];          // y[n-1]→y[n-2]
        wl_y1[i] = wheel_omega_f;     // y[n]→y[n-1]

        // 该轮当前舵向角（相对机械零点）
        float alpha = Motor_Steer[i].Get_Now_Zero_Offset_Radian();
        // 滤波后轮端线速度 = 滤波后轮速 × 滚动方向符号 × 轮半径（m/s）
        float v_i = wheel_omega_f * Wheel_Roll_Sign[i] * WHEEL_RADIUS_M;

        // 正运动学方程 v_i = Vx*sinα + Vy*cosα + ω*(y*sinα − x*cosα) 的系数
        A[i][0] = sinf(alpha);                                    // Vx 项系数 sinα_i
        A[i][1] = cosf(alpha);                                    // Vy 项系数 cosα_i
        A[i][2] = Wheel_Pos_Y[i] * sinf(alpha) - Wheel_Pos_X[i] * cosf(alpha); // ω 项系数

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
    tmp_Omega       = x[2];

    // IMU横装90°：物理X↔底盘Y(前)，物理Y↔底盘X(左)，加速度计方向与底盘系一致
    Ins_Accel_X_b = IMU->Get_Accel_Y_b();   // 底盘+X(左) ← IMU物理Y
    Ins_Accel_Y_b = IMU->Get_Accel_X_b();   // 底盘+Y(前) ← IMU物理X

    float offset_angle = atan2f(H7_Offset_X, H7_Offset_Y);
    arm_sqrt_f32(H7_Offset_X * H7_Offset_X + H7_Offset_Y * H7_Offset_Y, &Distance_Offset);

    Ins_Accel_X_b = Ins_Accel_X_b - Distance_Offset * IMU->Get_Gyro_Yaw() * IMU->Get_Gyro_Yaw() * arm_cos_f32(offset_angle);
    Ins_Accel_Y_b = Ins_Accel_Y_b - Distance_Offset * IMU->Get_Gyro_Yaw() * IMU->Get_Gyro_Yaw() * arm_sin_f32(offset_angle);

    wwx = Ins_Accel_X_b;
    wwy = Ins_Accel_Y_b;

    

#if CHASSIS_BYPASS_KALMAN
    // 绕过卡尔曼：直接使用轮式里程计（Vx/Vy/Wz 全部来自三轮轮速逆解算，不依赖IMU）
    Now_Velocity_X = tmp_Velocity_Vx;
    Now_Velocity_Y = tmp_Velocity_Vy;
    Now_Omega      = tmp_Omega;
#else
    // 无云台，IMU量测即车体系，无需坐标旋转
    Set_Chassis_Kalman_Measure(tmp_Velocity_Vx, tmp_Velocity_Vy, Ins_Accel_X_b, Ins_Accel_Y_b, tmp_Omega, IMU->Get_Gyro_Yaw());
    Kalman_Filter_Update(&Chassis_Speed_Kalman, NULL);
    Now_Velocity_X = Chassis_Speed_Kalman.FilteredValue[0];
    Now_Velocity_Y = Chassis_Speed_Kalman.FilteredValue[1];
    Now_Omega      = Chassis_Speed_Kalman.FilteredValue[4];
#endif
}

/**
 * @brief 舵向角解算（三舵轮逆运动学，含Y形自锁）
 *
 */
void Class_Steering_Wheel_Chassis::Stree_Angle_Resolution()
{
    // 磁编安全检查：任一舵向磁编离线，全部电机立即停转
    uint8_t Encoder_Offline_Flag = 0;
    for (uint8_t i = 0; i < STEERING_WHEEL_NUM; i++)
    {
        if (Motor_Steer[i].Get_MA600_Status() == MA600_Status_DISABLE)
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

            Motor_Steer[i].Set_DJI_Motor_Control_Method(DJI_Motor_Control_Method_OPENLOOP);
            Motor_Steer[i].PID_Omega.Set_Integral_Error(0.0f);
            Motor_Steer[i].PID_Angle.Set_Integral_Error(0.0f);
            Motor_Steer[i].Set_Out(0.0f);
        }
        return;
    }

    // 静止自锁状态机推进(松杆判定/停稳判定/500ms计时收编于 Class_FSM_Chassis_Lock_Brake, 本函数只做执行动作)
    Lock_Brake.Update(Target_Velocity_X, Target_Velocity_Y, Target_Omega,
                      Now_Velocity_X, Now_Velocity_Y, Now_Omega);

    // 松杆冻结舵向角锁存(松杆上升沿锁存一次, 冻结期间保持恒定目标)
    static float Freeze_Angle[STEERING_WHEEL_NUM] = {0.0f, 0.0f, 0.0f};

    const float Lock_Angle[STEERING_WHEEL_NUM] = {LOCK_ANGLE_0, LOCK_ANGLE_1, LOCK_ANGLE_2};

    // 杆量回中与松杆上升沿由状态机提供(自锁与刹停冻结共用)
    uint8_t Stick_Released = Lock_Brake.Get_Stick_Released();
    uint8_t Stick_Release_Edge = Lock_Brake.Get_Stick_Release_Edge();

    // Y形自锁执行态: 舵向就近转自锁角, 轮速指令清零, 本周期逆解算到此为止
    if (Lock_Brake.Get_Now_Status_Serial() == Lock_Brake_Status_LOCKED)
    {
        for (int i = 0; i < STEERING_WHEEL_NUM; i++)
        {
            Motor_Steer[i].Set_DJI_Motor_Control_Method(DJI_Motor_Control_Method_AGV_MODE);

            // 舵向就近转到自锁角（优劣弧处理）
            float Now_Angle = Motor_Steer[i].Get_Now_Zero_Offset_Radian();
            float delta_Angle = Normalize_Angle_Radian_PI_to_PI(Lock_Angle[i] - Now_Angle);
            if (delta_Angle > PI / 2.0f)
            {
                delta_Angle -= PI;
            }
            else if (delta_Angle < -PI / 2.0f)
            {
                delta_Angle += PI;
            }

            Motor_Steer[i].Set_Target_Radian(Now_Angle + delta_Angle);
            Motor_Steer[i].Set_Transform_Radian(Now_Angle);
            Motor_Steer[i].TIM_PID_PeriodElapsedCallback();
            Target_Wheel_Omega[i] = 0.0f;
        }
        return;
    }

    // 斜坡后的底盘整体速度（SI单位）
    // X向叠加破锚摆振注入（取上周期值）：注入须同时加到逆解算/X速度环/steer_scale三处，
    // 否则舵向目标仍用纯斜坡值，摆振无效
    float Wiggle_VX = 0.0f;
#if CHASSIS_WIGGLE_BREAKAWAY
    Wiggle_VX = Wiggle_Breakaway.Get_Wiggle_Vx();
#endif
    float Vx_Body = Slope_Velocity_X.Get_Out() + Wiggle_VX;   // m/s，向左为正
    float Vy_Body = Slope_Velocity_Y.Get_Out();   // m/s，向前为正
    float W_Body  = Slope_Omega.Get_Out();        // rad/s，俯视逆时针为正

    for (int i = 0; i < STEERING_WHEEL_NUM; i++)
    {
        Motor_Steer[i].Set_DJI_Motor_Control_Method(DJI_Motor_Control_Method_AGV_MODE);

        // 三舵轮逆运动学
        float Wheel_Vx = Vx_Body + W_Body * Wheel_Pos_Y[i];
        float Wheel_Vy = Vy_Body - W_Body * Wheel_Pos_X[i];

        float Wheel_Speed = sqrtf(Wheel_Vx * Wheel_Vx + Wheel_Vy * Wheel_Vy);

        float Now_Angle = Motor_Steer[i].Get_Now_Zero_Offset_Radian();
        float Target_Angle;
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
            // 跟随死区：轮速指令模<0.15m/s时方向无意义，保持当前轮向，避免atan2乱向
            Target_Angle = Now_Angle;
        }
        else
        {
            Target_Angle = atan2f(Wheel_Vx, Wheel_Vy);
        }

        // 优劣弧优化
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

        Motor_Steer[i].Set_Target_Radian(Now_Angle + delta_Angle);
        Motor_Steer[i].Set_Transform_Radian(Now_Angle);
        Motor_Steer[i].TIM_PID_PeriodElapsedCallback();

        // 舵向PID输出变化率限制（防抖动）
        float steer_out_now = Motor_Steer[i].Get_Out();
        float steer_out_delta = steer_out_now - steer_out_last[i];
        if (fabsf(steer_out_delta) > STEER_OUT_SLEW)
        {
            steer_out_now = steer_out_last[i] + copysignf(STEER_OUT_SLEW, steer_out_delta);
            Motor_Steer[i].Set_Out(steer_out_now);
            Motor_Steer[i].ReOutput();
        }
        steer_out_last[i] = steer_out_now;

        // 线速度→轮子自转角速度(rad/s)，乘机械滚动方向符号
        Target_Wheel_Omega[i] = Wheel_Speed / WHEEL_RADIUS_M * Wheel_Roll_Sign[i];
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
#if CHASSIS_VX_LOOP_LADRC
            LADRC_Velocity_X.Reset();   // 清TD/观测器历史, 防止再使能瞬间输出跳变
#if CHASSIS_B0_CALIB
            B0_Calib_State = 0.0f;    // 失能时复位标定状态机, 防止再使能时继续施力
            B0_Calib_Trigger = 0.0f;
#endif
#else
            PID_Velocity_X.Set_Integral_Error(0.0f);
#endif
            PID_Velocity_Y.Set_Integral_Error(0.0f);
            PID_Omega.Set_Integral_Error(0.0f);
        }

        for (int i = 0; i < STEERING_WHEEL_NUM; i++)
        {
            TC_Slip_F[i] = 0.0f;    //清打滑滤波状态, 防再使能瞬间残留旧值误削力
            Motor_Wheel[i].Disable();
            Motor_Steer[i].Disable();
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
            float sg_tilt  =  IMU->Get_Rad_Pitch() - IMU_PITCH_OFFSET_DEG * 0.0174532925f; //右倾为正
            float sg_a_fwd =  Ins_Accel_Y_b - GRAVITY_ACCELERATE * sinf(sg_climb);
            float sg_a_lat =  Ins_Accel_X_b + GRAVITY_ACCELERATE * sinf(sg_tilt);
            float sg_v_roll[STEERING_WHEEL_NUM];
            for (int i = 0; i < STEERING_WHEEL_NUM; i++)
            {
                // 带滚动方向符号的轮滚动速度(m/s), 与dbg_v_roll同口径
                sg_v_roll[i] = Motor_Wheel[i].Get_Now_Omega_Radian() * WHEEL_RADIUS_M * Wheel_Roll_Sign[i];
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
#if CHASSIS_VX_LOOP_LADRC
        // 一阶LADRC速度环（验证期）: 接口习惯与Class_PID一致, 直接替换
        LADRC_Velocity_X.Set_Target(Slope_Velocity_X.Get_Out() + vpx_inject);
        LADRC_Velocity_X.Set_Now(Now_Velocity_X);
        LADRC_Velocity_X.TIM_Adjust_PeriodElapsedCallback();
#else
        PID_Velocity_X.Set_Target(Slope_Velocity_X.Get_Out() + vpx_inject);
        PID_Velocity_X.Set_Now(Now_Velocity_X);
        PID_Velocity_X.TIM_Adjust_PeriodElapsedCallback();
#endif

        PID_Velocity_Y.Set_Target(Slope_Velocity_Y.Get_Out());
        PID_Velocity_Y.Set_Now(Now_Velocity_Y);
        PID_Velocity_Y.TIM_Adjust_PeriodElapsedCallback();

        PID_Omega.Set_Target(Slope_Omega.Get_Out()); // 使用斜坡目标，与X/Y速度环保持一致
        PID_Omega.Set_Now(Now_Omega);
        PID_Omega.TIM_Adjust_PeriodElapsedCallback();

        float force_x, force_y, torque_omega;

#if CHASSIS_VX_LOOP_LADRC
        force_x = LADRC_Velocity_X.Get_Out();
#else
        force_x = PID_Velocity_X.Get_Out();
#endif
        force_y = PID_Velocity_Y.Get_Out();
        torque_omega = PID_Omega.Get_Out();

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
        float steer_w  = Slope_Omega.Get_Out();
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
                float now_dir = Motor_Steer[si].Get_Now_Zero_Offset_Radian();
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
        // M 为 A 的转置：M[0][i]=sinα_i, M[1][i]=cosα_i, M[2][i]=y_i·sinα_i - x_i·cosα_i

        float M[3][3];
        float F_vec[3] = {force_x, force_y, torque_omega};
        float f[3];

        for (int i = 0; i < STEERING_WHEEL_NUM; i++)
        {
            float alpha = Motor_Steer[i].Get_Now_Zero_Offset_Radian();
            M[0][i] = sinf(alpha);                                    // sinα_i
            M[1][i] = cosf(alpha);                                    // cosα_i
            M[2][i] = Wheel_Pos_Y[i] * sinf(alpha) - Wheel_Pos_X[i] * cosf(alpha); // y_i·sinα_i - x_i·cosα_i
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
        float climb_rad = -(IMU->Get_Rad_Roll() - IMU_ROLL_OFFSET_DEG * 0.0174532925f);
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
            float alpha_i = Motor_Steer[i].Get_Now_Zero_Offset_Radian();
            float sin_a = sinf(alpha_i), cos_a = cosf(alpha_i);
            dbg_v_plane[i] = Now_Velocity_X * sin_a + Now_Velocity_Y * cos_a
                           + Now_Omega * (Wheel_Pos_Y[i] * sin_a - Wheel_Pos_X[i] * cos_a);
            dbg_v_roll[i]  = Motor_Wheel[i].Get_Now_Omega_Radian() * WHEEL_RADIUS_M * Wheel_Roll_Sign[i];
            dbg_steer_err[i] = steer_err_w[i];
#if CHASSIS_FRICTION_CIRCLE_LAT
            // 摩擦圆侧向预算：切向额度=μN·sqrt(1−min(1,δ/δ_sat)²)，
            // δ≥δ_sat时切向归零，避免转位擦地损耗；仅轮速>下限时启用
            // 稳态行驶δ≈0额度自动恢复满值，无需额外状态机。
            float wheel_speed_ms = fabsf(Motor_Wheel[i].Get_Now_Omega_Radian()) * WHEEL_RADIUS_M;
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
        for (int i = 0; i < STEERING_WHEEL_NUM; i++)
        {
            // 切向力→转子扭矩，乘机械滚动方向符号
            Target_Wheel_Torque[i] = f[i] * WHEEL_RADIUS_M * Wheel_Roll_Sign[i];
#if !CHASSIS_DISABLE_FEEDFORWARD
            // 防超速阻尼
            Target_Wheel_Torque[i] += Wheel_Speed_Limit_Factor * (Target_Wheel_Omega[i] - Motor_Wheel[i].Get_Now_Omega_Radian());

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
float Max_Power_test = CHASSIS_DRIVE_POWER_LIMIT; // 功率上限W（不依赖裁判系统）；125W陡坡定挡，详见docs/chassis-uphill-deadlock.md §4.6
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
    // 功率上限取Max_Power_test，仅行进轮计入功率，舵向轮不参与限制
    Power_Management.Max_Power = Max_Power_test;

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
                                 * Motor_Wheel[i].Get_Gearbox_Rate() / WHEEL_RADIUS_M * Wheel_Roll_Sign[i]);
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
        vofa_ch[7 + i]  = Motor_Steer[i].Get_Now_Zero_Offset_Radian();       //舵向角±π
        vofa_ch[10 + i] = Motor_Wheel[i].Get_Now_Omega_Radian();             //轮轴rad/s
        vofa_ch[13 + i] = dbg_f_cmd[i];                                      //力分配需求N(功率限制前)
        if (Power_Management.Motor_Data[i].theoretical_power > 0.0f)
        {
            vofa_pw += Power_Management.Motor_Data[i].theoretical_power;     //只计>0, 与Power_Task口径一致
        }
        // 限制后实际下发轮端力N：电流cmd→扭矩→×减速比/轮半径→×滚动方向符号
        vofa_ch[18 + i] = Power_Management.Motor_Data[i].output * M3508_CMD_CURRENT_TO_TORQUE
                          * Motor_Wheel[i].Get_Gearbox_Rate() / WHEEL_RADIUS_M * Wheel_Roll_Sign[i];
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
    vofa_ch[17] = (vofa_pw > Max_Power_test) ? Max_Power_test / vofa_pw : 1.0f; //收缩系数,复现Power_Task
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

    Supercap.Set_Supercap_Control_Status(Supercap_Control_Status_ENABLE);
    Supercap.Set_Limit_Power(Max_Power_test);
    Supercap.Set_Referee_MaxPower(Max_Power_test);
    Supercap.Set_Referee_BufferPower(0.0f); //无裁判系统依赖，缓冲能量固定0
    Supercap.TIM_Supercap_PeriodElapsedCallback();          //向超电发送信息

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

            Motor_Steer[i].Set_DJI_Motor_Control_Method(DJI_Motor_Control_Method_OPENLOOP);
            Motor_Steer[i].PID_Omega.Set_Integral_Error(0.0f);
            Motor_Steer[i].PID_Angle.Set_Integral_Error(0.0f);
            Motor_Steer[i].Set_Out(0.0f);
        }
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
