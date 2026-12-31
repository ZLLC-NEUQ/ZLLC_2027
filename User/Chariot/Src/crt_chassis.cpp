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
 * @brief 轮组编号
 * 3 2
 *  1
 */

/* Includes ------------------------------------------------------------------*/

#include "crt_chassis.h"

/* Private macros ------------------------------------------------------------*/

/* Private types -------------------------------------------------------------*/

/* Private variables ---------------------------------------------------------*/

/* Private function declarations ---------------------------------------------*/

/* Function prototypes -------------------------------------------------------*/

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
//过程模型噪声
float Chassis_Speed_Kalman_Q[36] = {0.01f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f,            //Vx
                              0.0f, 0.01f, 0.0f, 0.0f, 0.0f, 0.0f,            //Vy
                              0.0f, 0.0f, 0.1f, 0.0f, 0.0f, 0.0f,            //ax
                              0.0f, 0.0f, 0.0f, 0.1f, 0.0f, 0.0f,            //ay
                              0.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f,            //w
                              0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.001f};           //b(陀螺仪漂移)
//观测过程噪声                              
float Chassis_Speed_Kalman_R[36] = {15.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f,               //Vx
                              0.0f, 15.0f, 0.0f, 0.0f, 0.0f, 0.0f,               //Vy
                              0.0f, 0.0f, 15.0f, 0.0f, 0.0f, 0.0f,               //ax
                              0.0f, 0.0f, 0.0f, 15.0f, 0.0f, 0.0f,               //ay
                              0.0f, 0.0f, 0.0f, 0.0f, 5.0f, 0.0f,               //逆解算出的角速度
                              0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.3f};              //陀螺仪的角速度


/**
 * @brief 底盘初始化
 *
 * @param __Chassis_Control_Type 底盘控制方式, 默认舵轮方式
 * @param __Speed 底盘速度限制最大值
 */
void Class_Tricycle_Chassis::Init(float __Velocity_X_Max, float __Velocity_Y_Max, float __Omega_Max, float __Steer_Power_Ratio)
{
    Power_Limit.Init(0,0);
    Supercap.Init(&hfdcan2,200.f);
    
    Velocity_X_Max = __Velocity_X_Max;
    Velocity_Y_Max = __Velocity_Y_Max;
    Omega_Max = __Omega_Max;
    Steer_Power_Ratio = __Steer_Power_Ratio;

        //斜坡函数加减速速度X  控制周期1ms
    Slope_Velocity_X.Init(0.0070f,0.003f);
    //斜坡函数加减速速度Y  控制周期1ms
    Slope_Velocity_Y.Init(0.0070f,0.003f);
    //斜坡函数加减速角速度
    Slope_Omega.Init(0.05f, 0.05f);

    //电机PID批量初始化
    for (int i = 0; i < 4; i++)
    {
        Motor_Wheel[i].PID_Omega.Init(1000.0f, 0.0f, 0.0f, 0.0f, Motor_Wheel[i].Get_Output_Max(), Motor_Wheel[i].Get_Output_Max());
    }

    Motor_Wheel[0].Init(&hfdcan1, DJI_Motor_ID_0x201, DJI_Motor_Control_Method_OMEGA, 15.76f);
    Motor_Wheel[1].Init(&hfdcan1, DJI_Motor_ID_0x202, DJI_Motor_Control_Method_OMEGA, 15.76f);
    Motor_Wheel[2].Init(&hfdcan1, DJI_Motor_ID_0x203, DJI_Motor_Control_Method_OMEGA, 15.76f);
    Motor_Wheel[3].Init(&hfdcan1, DJI_Motor_ID_0x204, DJI_Motor_Control_Method_OMEGA, 15.76f);

    // // 底盘速度xPID, 输出摩擦力
    // PID_Velocity_X.Init(600.0f, 0.0f, 0.0f, 0.0f, 150.0f, 3000.0f, 0.002f);

    // // 底盘速度yPID, 输出摩擦力
    // PID_Velocity_Y.Init(600.0f, 0.0f, 0.0f, 0.0f, 150.0f, 3000.0f, 0.002f);

    // // 底盘角速度PID, 输出扭矩
    // PID_Omega.Init(25.0f, 0.0f, 0.0f, 0.0f, 10.0f, 400.0f, 0.002f);

    // 底盘速度xPID, 输出摩擦力
    PID_Velocity_X.Init(50.0f, 0.0f, 0.0f, 0.0f, 150.0f, 500.0f, 0.002f);

    // 底盘速度yPID, 输出摩擦力
    PID_Velocity_Y.Init(50.0f, 0.0f, 0.0f, 0.0f, 150.0f, 500.0f, 0.002f);

    // 底盘角速度PID, 输出扭矩
    PID_Omega.Init(3.0f, 0.0f, 0.0f, 0.0f, 100.0f, 100.0f, 0.002f);

    Kalman_Filter_Init(&Chassis_Speed_Kalman, 6, 0, 6);                               

    memcpy(Chassis_Speed_Kalman.F_data, Chassis_Speed_Kalman_F, sizeof(Chassis_Speed_Kalman_F));
    memcpy(Chassis_Speed_Kalman.H_data, Chassis_Speed_Kalman_H, sizeof(Chassis_Speed_Kalman_H));
    memcpy(Chassis_Speed_Kalman.P_data, Chassis_Speed_Kalman_P, sizeof(Chassis_Speed_Kalman_P));
    memcpy(Chassis_Speed_Kalman.Q_data, Chassis_Speed_Kalman_Q, sizeof(Chassis_Speed_Kalman_Q));
    memcpy(Chassis_Speed_Kalman.R_data, Chassis_Speed_Kalman_R, sizeof(Chassis_Speed_Kalman_R));

    //底盘控制方式初始化
    Chassis_Control_Type = Chassis_Control_Type_DISABLE;
}


/**
 * @brief 速度解算
 *
 */
float car_V,car_yaw;//车体总体朝向与速度
float see1,see2,see3;

void Class_Tricycle_Chassis::Speed_Resolution()
{
    #ifdef OMNI_WHEEL
    switch (Chassis_Control_Type)
    {
        case (Chassis_Control_Type_DISABLE):
        {
            //底盘失能 轮组无力
            for (int i = 0; i < 4; i++)
            {
                //Motor_Wheel[i].Set_DJI_Motor_Control_Method(DJI_Motor_Control_Method_OMEGA);
                Motor_Wheel[i].PID_Angle.Set_Integral_Error(0.0f);
                Motor_Wheel[i].Set_Target_Omega_Radian(0.0f);
                Motor_Wheel[i].Set_Out(0.0f);
               // Motor_Wheel[i].TIM_PID_PeriodElapsedCallback();
            }            
        }
        break;
        case (Chassis_Control_Type_FLLOW) :
        {
            // 底盘四电机模式配置
            for (int i = 0; i < 4; i++)
            {
                Motor_Wheel[i].Set_DJI_Motor_Control_Method(DJI_Motor_Control_Method_OMEGA);
            }
            //底盘限速
            if (Velocity_X_Max != 0)
            {
                Math_Constrain(&Target_Velocity_X, -Velocity_X_Max, Velocity_X_Max);
            }
            if (Velocity_Y_Max != 0)
            {
                Math_Constrain(&Target_Velocity_Y, -Velocity_Y_Max, Velocity_Y_Max);
            }
            if (Omega_Max != 0)
            {
                Math_Constrain(&Target_Omega, -Omega_Max, Omega_Max);
            }

            // 速度换算，正运动学分解
            float motor1_temp_linear_vel = Get_Target_Velocity_Y() - Get_Target_Velocity_X() + Get_Target_Omega() * (HALF_WIDTH + HALF_LENGTH);
            float motor2_temp_linear_vel = Get_Target_Velocity_Y() + Get_Target_Velocity_X() - Get_Target_Omega() * (HALF_WIDTH + HALF_LENGTH);
            float motor3_temp_linear_vel = Get_Target_Velocity_Y() + Get_Target_Velocity_X() + Get_Target_Omega() * (HALF_WIDTH + HALF_LENGTH);
            float motor4_temp_linear_vel = Get_Target_Velocity_Y() - Get_Target_Velocity_X() - Get_Target_Omega() * (HALF_WIDTH + HALF_LENGTH);

            // 斜坡函数
            // float motor1_temp_linear_vel = Slope_Velocity_Y.Get_Out() - Slope_Velocity_X.Get_Out() + Slope_Omega.Get_Out() * (HALF_WIDTH + HALF_LENGTH);
            // float motor2_temp_linear_vel = Slope_Velocity_Y.Get_Out() + Slope_Velocity_X.Get_Out() - Slope_Omega.Get_Out() * (HALF_WIDTH + HALF_LENGTH);
            // float motor3_temp_linear_vel = Slope_Velocity_Y.Get_Out() + Slope_Velocity_X.Get_Out() + Slope_Omega.Get_Out() * (HALF_WIDTH + HALF_LENGTH);
            // float motor4_temp_linear_vel = Slope_Velocity_Y.Get_Out() - Slope_Velocity_X.Get_Out() - Slope_Omega.Get_Out() * (HALF_WIDTH + HALF_LENGTH);

            // 线速度 cm/s  转角速度  RAD
            float motor1_temp_rad = motor1_temp_linear_vel * VEL2RPM * RPM2RAD;
            float motor2_temp_rad = motor2_temp_linear_vel * VEL2RPM * RPM2RAD;
            float motor3_temp_rad = motor3_temp_linear_vel * VEL2RPM * RPM2RAD;
            float motor4_temp_rad = motor4_temp_linear_vel * VEL2RPM * RPM2RAD;
            // 角速度*减速比  设定目标
            Motor_Wheel[0].Set_Target_Omega_Radian(motor2_temp_rad * M3508_REDUCTION_RATIO);
            Motor_Wheel[1].Set_Target_Omega_Radian(-motor1_temp_rad * M3508_REDUCTION_RATIO);
            Motor_Wheel[2].Set_Target_Omega_Radian(-motor3_temp_rad * M3508_REDUCTION_RATIO);
            Motor_Wheel[3].Set_Target_Omega_Radian(motor4_temp_rad * M3508_REDUCTION_RATIO);

            //原代码 Target_Wheel_Omega[4] 从未赋值(恒0), 使 Force_Speed_Resolution 里的
            //"Wheel_Speed_Limit_Factor*(Target_Wheel_Omega[i]-Now_Omega)"退化成纯阻尼 -0.3*Now_Omega
            //这里补上目标轮速: 输出轴 rad/s, 与 Get_Now_Omega_Radian() 同量纲, 符号与上面的下发目标一致
            //实测补完后直行会偏45°: 这里的轮序/符号(w0=m2,w1=-m1,w2=-m3,w3=m4)与力矩分配用的
            //Wheel_Azimuth 方位角模型在1、3号轮相反, 阻尼前馈会给1、3号轮反向力矩把车拽偏, 先注释回纯阻尼
            // Target_Wheel_Omega[0] =  motor2_temp_linear_vel / WHEEL_RADIUS;
            // Target_Wheel_Omega[1] = -motor1_temp_linear_vel / WHEEL_RADIUS;
            // Target_Wheel_Omega[2] = -motor3_temp_linear_vel / WHEEL_RADIUS;
            // Target_Wheel_Omega[3] =  motor4_temp_linear_vel / WHEEL_RADIUS;

            // for(int i=0;i<4;i++)
            // {
            //     Motor_Wheel[i].TIM_PID_PeriodElapsedCallback();
            // }
        }
        break;
        case (Chassis_Control_Type_SPIN) :
        {
            // 底盘四电机模式配置
            for (int i = 0; i < 4; i++)
            {
                Motor_Wheel[i].Set_DJI_Motor_Control_Method(DJI_Motor_Control_Method_OMEGA);
            }
            //底盘限速
            if (Velocity_X_Max != 0)
            {
                Math_Constrain(&Target_Velocity_X, -Velocity_X_Max, Velocity_X_Max);
            }
            if (Velocity_Y_Max != 0)
            {
                Math_Constrain(&Target_Velocity_Y, -Velocity_Y_Max, Velocity_Y_Max);
            }
            if (Omega_Max != 0)
            {
                Math_Constrain(&Target_Omega, -Omega_Max, Omega_Max);
            }

            // 速度换算，正运动学分解
            float motor1_temp_linear_vel = Get_Target_Velocity_Y() - Get_Target_Velocity_X() + Get_Target_Omega() * (HALF_WIDTH + HALF_LENGTH);
            float motor2_temp_linear_vel = Get_Target_Velocity_Y() + Get_Target_Velocity_X() - Get_Target_Omega() * (HALF_WIDTH + HALF_LENGTH);
            float motor3_temp_linear_vel = Get_Target_Velocity_Y() + Get_Target_Velocity_X() + Get_Target_Omega() * (HALF_WIDTH + HALF_LENGTH);
            float motor4_temp_linear_vel = Get_Target_Velocity_Y() - Get_Target_Velocity_X() - Get_Target_Omega() * (HALF_WIDTH + HALF_LENGTH);

            // 线速度 cm/s  转角速度  RAD
            float motor1_temp_rad = motor1_temp_linear_vel * VEL2RPM * RPM2RAD;
            float motor2_temp_rad = motor2_temp_linear_vel * VEL2RPM * RPM2RAD;
            float motor3_temp_rad = motor3_temp_linear_vel * VEL2RPM * RPM2RAD;
            float motor4_temp_rad = motor4_temp_linear_vel * VEL2RPM * RPM2RAD;
            // 角速度*减速比  设定目标
            Motor_Wheel[0].Set_Target_Omega_Radian(motor2_temp_rad * M3508_REDUCTION_RATIO);
            Motor_Wheel[1].Set_Target_Omega_Radian(-motor1_temp_rad * M3508_REDUCTION_RATIO);
            Motor_Wheel[2].Set_Target_Omega_Radian(-motor3_temp_rad * M3508_REDUCTION_RATIO);
            Motor_Wheel[3].Set_Target_Omega_Radian(motor4_temp_rad * M3508_REDUCTION_RATIO);

            //原代码 Target_Wheel_Omega[4] 从未赋值(恒0), 使 Force_Speed_Resolution 里的
            //"Wheel_Speed_Limit_Factor*(Target_Wheel_Omega[i]-Now_Omega)"退化成纯阻尼 -0.3*Now_Omega
            //这里补上目标轮速: 输出轴 rad/s, 与 Get_Now_Omega_Radian() 同量纲, 符号与上面的下发目标一致
            //实测补完后直行会偏45°: 这里的轮序/符号(w0=m2,w1=-m1,w2=-m3,w3=m4)与力矩分配用的
            //Wheel_Azimuth 方位角模型在1、3号轮相反, 阻尼前馈会给1、3号轮反向力矩把车拽偏, 先注释回纯阻尼
            // Target_Wheel_Omega[0] =  motor2_temp_linear_vel / WHEEL_RADIUS;
            // Target_Wheel_Omega[1] = -motor1_temp_linear_vel / WHEEL_RADIUS;
            // Target_Wheel_Omega[2] = -motor3_temp_linear_vel / WHEEL_RADIUS;
            // Target_Wheel_Omega[3] =  motor4_temp_linear_vel / WHEEL_RADIUS;

            // for(int i=0;i<4;i++)
            // {
            //     Motor_Wheel[i].TIM_PID_PeriodElapsedCallback();
            // }
        }
        break;
    }
    #endif
}

void Class_Tricycle_Chassis::Set_Chassis_Kalman_Measure(float value1, float value2, float value3, float value4, float value5, float value6)
{
    Chassis_Speed_Kalman.MeasuredVector[0] = value1;
    Chassis_Speed_Kalman.MeasuredVector[1] = value2;
    Chassis_Speed_Kalman.MeasuredVector[2] = value3;
    Chassis_Speed_Kalman.MeasuredVector[3] = value4;
    Chassis_Speed_Kalman.MeasuredVector[4] = value5;
    Chassis_Speed_Kalman.MeasuredVector[5] = value6;


}

float tmp_Velocity_Vx, tmp_Velocity_Vy, tmp_Omega;
void Class_Tricycle_Chassis::Chassis_Speed_Estimate()
{
    //底盘坐标系的X，Y方向加速度
    float Ins_Accel_X_b = IMU->Get_Accel_X_b();
    float Ins_Accel_Y_b = IMU->Get_Accel_Y_b();

    float Distance_Offset = 0.0f;
    float offset_angle = atan2f(H7_Offset_Y, H7_Offset_X);

    // 原实现(有问题, 保留作对照):
    // 1) 四轮 45° 布局 Σcos²θ = Σsin²θ = 2, 最小二乘解应除以 2, 除以 4 只有真实速度的一半
    // 2) 角速度项用 cosθ 求和, 而 cosθ = {+, -, -, +} 求和恒为 0, 该估计实际上永远为 0
    // tmp_Velocity_Vx = tmp_Velocity_Vy = tmp_Omega = 0.0f;
    // for (int i = 0; i < 4; i++)
    // {
    //     tmp_Velocity_Vx += (Motor_Wheel[i].Get_Now_Omega_Radian() * arm_cos_f32(Wheel_Azimuth[i]) * WHEEL_RADIUS) / 4.0f;
    //     tmp_Velocity_Vy += (Motor_Wheel[i].Get_Now_Omega_Radian() * arm_sin_f32(Wheel_Azimuth[i]) * WHEEL_RADIUS) / 4.0f;
    //     tmp_Omega += (Motor_Wheel[i].Get_Now_Omega_Radian() * arm_cos_f32(Wheel_Azimuth[i]) * WHEEL_RADIUS / CHASSIS_RADIUS) / 4.0f;
    // }

    // 修正后的最小二乘 + 四组回溯:
    // 运动学模型与力矩分配同一套: v_i = Vx*cosθ_i + Vy*sinθ_i + w  (w 为旋转项, 与 ω*R 同量纲)
    // 四个方程三个未知量: 每次去掉一个轮子、用其余三个解一组, 共四组;
    // 取"对去掉那个轮子预测得最准"的一组作为一致解, 空转/悬空的轮子会被自动排除
    for (int i = 0; i < 4; i++)
    {
        // 实测轮速(m/s) = 电机输出轴角速度 * 轮半径
        Wheel_Linear_Speed[i] = Motor_Wheel[i].Get_Now_Omega_Radian() * WHEEL_RADIUS;
    }

    float best_error = 1e9f;
    float best_vx = 0.0f;
    float best_vy = 0.0f;
    float best_w = 0.0f;
    bool solved = false;

    for (int skip = 0; skip < 4; skip++)
    {
        float cc = 0.0f, ss = 0.0f, cs = 0.0f, c_sum = 0.0f, s_sum = 0.0f;
        float vc = 0.0f, vs = 0.0f, v_sum = 0.0f;

        for (int i = 0; i < 4; i++)
        {
            if (i == skip)
            {
                continue;
            }
            float c = arm_cos_f32(Wheel_Azimuth[i]);
            float s = arm_sin_f32(Wheel_Azimuth[i]);
            float v = Wheel_Linear_Speed[i];
            cc += c * c;
            ss += s * s;
            cs += c * s;
            c_sum += c;
            s_sum += s;
            vc += v * c;
            vs += v * s;
            v_sum += v;
        }

        // 3x3 方程: [cc cs c_sum; cs ss s_sum; c_sum s_sum 3] * [Vx; Vy; w] = [vc; vs; v_sum]
        float det = cc * (ss * 3.0f - s_sum * s_sum)
                  - cs * (cs * 3.0f - s_sum * c_sum)
                  + c_sum * (cs * s_sum - ss * c_sum);
        if (fabsf(det) < 1e-6f)
        {
            continue;
        }

        float vx = (vc * (ss * 3.0f - s_sum * s_sum)
                  - cs * (vs * 3.0f - s_sum * v_sum)
                  + c_sum * (vs * s_sum - ss * v_sum)) / det;
        float vy = (cc * (vs * 3.0f - s_sum * v_sum)
                  - vc * (cs * 3.0f - s_sum * c_sum)
                  + c_sum * (cs * v_sum - vs * c_sum)) / det;
        float w  = (cc * (ss * v_sum - vs * s_sum)
                  - cs * (cs * v_sum - vs * c_sum)
                  + vc * (cs * s_sum - ss * c_sum)) / det;

        // 用这组解预测被去掉的那个轮子, 误差越小说明这组解越可信
        float pred = vx * arm_cos_f32(Wheel_Azimuth[skip])
                   + vy * arm_sin_f32(Wheel_Azimuth[skip]) + w;
        float error = fabsf(Wheel_Linear_Speed[skip] - pred);

        if (error < best_error)
        {
            best_error = error;
            best_vx = vx;
            best_vy = vy;
            best_w = w;
            solved = true;
        }
    }

    // 兜底: 四组都解不出来时退回普通最小二乘
    if (!solved)
    {
        best_vx = 0.0f;
        best_vy = 0.0f;
        for (int i = 0; i < 4; i++)
        {
            best_vx += Wheel_Linear_Speed[i] * arm_cos_f32(Wheel_Azimuth[i]) / 2.0f;
            best_vy += Wheel_Linear_Speed[i] * arm_sin_f32(Wheel_Azimuth[i]) / 2.0f;
        }
        best_error = 1e9f;
    }

    // 逐轮残差: 与一致解的偏离, 偏离最大且超过阈值的那个轮判为打滑(空转/悬空)
    Slip_Wheel_Index = -1;
    float max_abs_residual = 0.0f;
    for (int i = 0; i < 4; i++)
    {
        Wheel_Slip_Residual[i] = Wheel_Linear_Speed[i]
                               - (best_vx * arm_cos_f32(Wheel_Azimuth[i])
                                + best_vy * arm_sin_f32(Wheel_Azimuth[i]) + best_w);
        if (fabsf(Wheel_Slip_Residual[i]) > max_abs_residual)
        {
            max_abs_residual = fabsf(Wheel_Slip_Residual[i]);
            Slip_Wheel_Index = i;
        }
    }

    // 残差不够大, 或者连一致解都对不上(两个以上轮异常)时, 不判打滑
    if ((max_abs_residual < Slip_Residual_Threshold) || (best_error > Slip_Residual_Threshold))
    {
        Slip_Wheel_Index = -1;
    }

    // 底盘几乎没有运动指令时(松杆/停车)不判打滑, 避免减速末段断扭导致"停不下来"
    if (((fabsf(Target_Velocity_X) + fabsf(Target_Velocity_Y)) < Slip_Min_Command_Speed)
        && (fabsf(Target_Omega) < Slip_Min_Command_Omega))
    {
        Slip_Wheel_Index = -1;
    }

    // ===== 速度估计开关 =====
    // 1 = 恢复原始估计(除以4, 角速度用原公式): 与现有速度环整定匹配, 手感回到改动前
    // 0 = 新的四组一致性估计(除以2, 角速度用陀螺): 更准, 但需要重新整定速度环
#define CHASSIS_ESTIMATOR_ORIGINAL 1
#if CHASSIS_ESTIMATOR_ORIGINAL
    tmp_Velocity_Vx = 0.0f;
    tmp_Velocity_Vy = 0.0f;
    tmp_Omega = 0.0f;
    for (int i = 0; i < 4; i++)
    {
        tmp_Velocity_Vx += (Wheel_Linear_Speed[i] * arm_cos_f32(Wheel_Azimuth[i])) / 4.0f;
        tmp_Velocity_Vy += (Wheel_Linear_Speed[i] * arm_sin_f32(Wheel_Azimuth[i])) / 4.0f;
        tmp_Omega      += (Wheel_Linear_Speed[i] * arm_cos_f32(Wheel_Azimuth[i]) / CHASSIS_RADIUS) / 4.0f;
    }
    // 原始估计下不做打滑判定
    Slip_Wheel_Index = -1;
#else
    tmp_Velocity_Vx = best_vx;
    tmp_Velocity_Vy = best_vy;
    // 角速度直接取陀螺仪: 打滑时轮速反解不可信
    tmp_Omega = IMU->Get_Gyro_Yaw();
#endif

    //离心加速度补偿
    arm_sqrt_f32(H7_Offset_X * H7_Offset_X + H7_Offset_Y * H7_Offset_Y, &Distance_Offset);
    Ins_Accel_X_b = Ins_Accel_X_b - Distance_Offset * IMU->Get_Gyro_Yaw() * IMU->Get_Gyro_Yaw() * arm_cos_f32(offset_angle);
    Ins_Accel_Y_b = Ins_Accel_Y_b - Distance_Offset * IMU->Get_Gyro_Yaw() * IMU->Get_Gyro_Yaw() * arm_sin_f32(offset_angle);

    Chassis_To_Gimbal_Coordinate_Transform(Ins_Accel_X_b, Ins_Accel_Y_b);
    Chassis_To_Gimbal_Coordinate_Transform(tmp_Velocity_Vx, tmp_Velocity_Vy);

    if(Chassis_Control_Type == Chassis_Control_Type_SPIN){
        Ins_Accel_X_b = 0.0f;
        Ins_Accel_Y_b = 0.0f;
    }

    //注意数据单位
    Set_Chassis_Kalman_Measure(tmp_Velocity_Vx, tmp_Velocity_Vy, Ins_Accel_X_b, Ins_Accel_Y_b, tmp_Omega, IMU->Get_Gyro_Yaw());
    
    Kalman_Filter_Update(&Chassis_Speed_Kalman, NULL);

    Now_Velocity_X = Chassis_Speed_Kalman.FilteredValue[0];
    Now_Velocity_Y = Chassis_Speed_Kalman.FilteredValue[1];
    Now_Omega      = Chassis_Speed_Kalman.FilteredValue[4];

    Now_Velocity_X_Chassis = Now_Velocity_X;
    Now_Velocity_Y_Chassis = Now_Velocity_Y;
    Now_Omega_Chassis = Now_Omega;
    Gimbal_To_Chassis_Coordinate_Transform(Now_Velocity_X_Chassis, Now_Velocity_Y_Chassis);

    Now_Velocity_X = Chassis_Speed_Kalman.FilteredValue[0];
    Now_Velocity_Y = Chassis_Speed_Kalman.FilteredValue[1];
    Now_Omega      = Chassis_Speed_Kalman.FilteredValue[4];

    //零速死区: 抑制静止时积分漂移
    if(fabsf(Now_Velocity_X) < 0.05f) Now_Velocity_X = 0.0f;
    if(fabsf(Now_Velocity_Y) < 0.05f) Now_Velocity_Y = 0.0f;
    if(fabsf(Now_Omega)      < 0.02f) Now_Omega      = 0.0f;

}

void Class_Tricycle_Chassis::Force_Speed_Resolution()
{
    switch (Chassis_Control_Type)
    {
    case (Chassis_Control_Type_DISABLE):
    {
        // 底盘失能
        for (int i = 0; i < 4; i++)
        {
            PID_Velocity_X.Set_Integral_Error(0.0f);
            PID_Velocity_Y.Set_Integral_Error(0.0f);
            PID_Omega.Set_Integral_Error(0.0f);
        }

        for(int i = 0; i < 4;i++){
            Motor_Wheel[i].Disable();
        }

        break;
    }
    case (Chassis_Control_Type_FLLOW):
    case (Chassis_Control_Type_SPIN):
    {
        PID_Velocity_X.Set_Target(Gimbal_Target_Velocity_X);
        PID_Velocity_X.Set_Now(Now_Velocity_X);
        PID_Velocity_X.TIM_Adjust_PeriodElapsedCallback();

        PID_Velocity_Y.Set_Target(Gimbal_Target_Velocity_Y);
        PID_Velocity_Y.Set_Now(Now_Velocity_Y);
        PID_Velocity_Y.TIM_Adjust_PeriodElapsedCallback();

        PID_Omega.Set_Target(Target_Omega);
        PID_Omega.Set_Now(Now_Omega);
        PID_Omega.TIM_Adjust_PeriodElapsedCallback();

        force_x = -PID_Velocity_X.Get_Out();
        force_y = -PID_Velocity_Y.Get_Out();
        torque_omega = -PID_Omega.Get_Out();

        Gimbal_To_Chassis_Coordinate_Transform(force_x, force_y);

        // 每个轮的扭力
        float tmp_force[4];
        for (int i = 0; i < 4; i++)
        {
            // 解算到每个轮组的具体摩擦力
        tmp_force[i] = force_x * arm_cos_f32(Wheel_Azimuth[i])
             + force_y * arm_sin_f32(Wheel_Azimuth[i])
             + torque_omega / CHASSIS_RADIUS;       
         }

        for (int i = 0; i < 4; i++)
        {
            // 摩擦力转换至扭矩
            Target_Wheel_Torque[i] = tmp_force[i] * WHEEL_RADIUS + Wheel_Speed_Limit_Factor * (Target_Wheel_Omega[i] - Motor_Wheel[i].Get_Now_Omega_Radian());
            // 动摩擦阻力前馈
            if (Target_Wheel_Omega[i] > Wheel_Resistance_Omega_Threshold)
            {
                Target_Wheel_Torque[i] += Dynamic_Resistance_Wheel_Current[i];
            }
            else if (Target_Wheel_Omega[i] < -Wheel_Resistance_Omega_Threshold)
            {
                Target_Wheel_Torque[i] -= Dynamic_Resistance_Wheel_Current[i];
            }
            else
            {
                Target_Wheel_Torque[i] += Motor_Wheel[i].Get_Now_Omega_Radian() / Wheel_Resistance_Omega_Threshold * Dynamic_Resistance_Wheel_Current[i];
            }

            //原公式量纲错误(a=v^2, b=(wR)^2 当成余弦定理的两边, c 是速度^4, sqrt 后是速度^2),
            //且 Wheel_Azimuth[i]-tmp_theta 恒等于速度方向角, 不是轮子与速度的夹角; 注释保留
            // float tmp_theta = Wheel_Azimuth[i] - atan2f(Now_Velocity_Y_Chassis, Now_Velocity_X_Chassis);
            // float a = Now_Velocity_X_Chassis * Now_Velocity_X_Chassis + Now_Velocity_Y_Chassis * Now_Velocity_Y_Chassis;
            // float b = (Chassis_Radius * Now_Omega_Chassis) * (Chassis_Radius * Now_Omega_Chassis);
            // float c = a * a + b * b - 2 * a * b * arm_cos_f32(Wheel_Azimuth[i] - tmp_theta);
            // Theory_WHeel_Omega[i] = sqrtf(c) / WHEEL_RADIUS;
            //理论轮速(带符号, 输出轴 rad/s): 与 Chassis_Speed_Estimate 同一运动学模型
            // v_i = Vx*cos(theta_i) + Vy*sin(theta_i) + w, w 为旋转项(与 omega*CHASSIS_RADIUS 同量纲)
            float theory_linear = Now_Velocity_X_Chassis * arm_cos_f32(Wheel_Azimuth[i])
                                + Now_Velocity_Y_Chassis * arm_sin_f32(Wheel_Azimuth[i])
                                + Now_Omega_Chassis * CHASSIS_RADIUS;
            Theory_WHeel_Omega[i] = theory_linear / WHEEL_RADIUS;
            //除零保护: 理论轮速接近0时不算打滑率
            if (fabsf(Theory_WHeel_Omega[i]) > 0.1f)
            {
                Slip_Rate[i] = (Theory_WHeel_Omega[i] - Motor_Wheel[i].Get_Now_Omega_Radian()) / Theory_WHeel_Omega[i];
            }
            else
            {
                Slip_Rate[i] = 0.0f;
            }
            // Math_Constrain(&Slip_Rate[i], -1.0f, 1.0f);
            // if(Slip_Rate[i] < -0.3f){
            //     Target_Wheel_Torque[i] -= (Slip_Rate[i] + 0.3f) * 20000.0f; 
            // }


            // Target_Wheel_Torque[i] = (Math_Abs(Target_Wheel_Torque[i]) > 0.25f) ? Target_Wheel_Torque[i] : 0;

            // [防打滑] 单轮断扭: 该轮相对其余三轮明显超转(空转/悬空), 且力矩确实在驱动它的转动方向时,
            // 直接把这一轮的力矩给 0, 只动这一个轮, 不改其他轮, 因此不会引入额外偏航/跑偏
            if ((i == Slip_Wheel_Index)
                && (fabsf(Wheel_Linear_Speed[i]) > Slip_Min_Wheel_Speed)
                && (Target_Wheel_Torque[i] * Wheel_Linear_Speed[i] > 0.0f))
            {
                Target_Wheel_Torque[i] = 0.0f;
            }

            Motor_Wheel[i].Set_DJI_Motor_Control_Method(DJI_Motor_Control_Method_TORQUE);
            Motor_Wheel[i].Set_Target_Torque(Target_Wheel_Torque[i]);
            Motor_Wheel[i].TIM_PID_PeriodElapsedCallback();
        }
        break;
    }
    }
}
void Class_Tricycle_Chassis::Chassis_To_Gimbal_Coordinate_Transform(float &Var_X, float &Var_Y)
{
    float temp_X = Var_X * arm_cos_f32(-delta_angle) - Var_Y * arm_sin_f32(-delta_angle);
    float temp_Y = Var_X * arm_sin_f32(-delta_angle) + Var_Y * arm_cos_f32(-delta_angle);
    Var_X = temp_X;
    Var_Y = temp_Y;
}

void Class_Tricycle_Chassis::Gimbal_To_Chassis_Coordinate_Transform(float &Var_X, float &Var_Y)
{
    float temp_X = Var_X * arm_cos_f32(delta_angle) - Var_Y * arm_sin_f32(delta_angle);
    float temp_Y = Var_X * arm_sin_f32(delta_angle) + Var_Y * arm_cos_f32(delta_angle);
    Var_X = temp_X;
    Var_Y = temp_Y;
}

uint32_t nb=0;
float nb666;
/**
 * @brief TIM定时器中断计算回调函数
 *
 */
void Class_Tricycle_Chassis::TIM_Calculate_PeriodElapsedCallback()
{
    //斜坡函数计算用于速度解算初始值获取
    Slope_Velocity_X.Set_Target(Gimbal_Target_Velocity_X);
    Slope_Velocity_X.TIM_Calculate_PeriodElapsedCallback();

    Slope_Velocity_Y.Set_Target(Gimbal_Target_Velocity_Y);
    Slope_Velocity_Y.TIM_Calculate_PeriodElapsedCallback();

    Slope_Omega.Set_Target(Target_Omega);
    Slope_Omega.TIM_Calculate_PeriodElapsedCallback();
    
    nb666=DWT_GetDeltaT(&nb);

    //速度解算
     Speed_Resolution();

    Chassis_Speed_Estimate();//用全向轮底盘是要改角度(还未改)
    //Stree_Angle_Resolution();
    Force_Speed_Resolution();

    #if POWER_CONTROL == 1
    /*************************功率限制策略*******************************/
    #ifdef POWER_LIMIT_1

    Power_Limit.Set_Motor(Motor_Wheel);                         //添加四个电机的控制电流和当前转速
    Power_Limit.Set_Power_Limit(Limit_Power);
    Power_Limit.Set_Chassis_Buffer(Chassis_Energy_Power);
    Power_Limit.TIM_Adjust_PeriodElapsedCallback(Motor_Wheel);

    #elif defined (POWER_LIMIT_2)
    static uint8_t supercap_flag = 0;                   //超电能量低于50J的标志位

    // 计算限制功率
    if (Referee->Get_Referee_Status() == Referee_Status_ENABLE)
    {
        // 缓冲环限制功率
        Power_Management.Buffer_Power = 0.0f;    //Referee->Get_Chassis_Energy_Buffer() - 30.0f; 
        //Power_Management.Buffer_Power = (Referee->Get_Chassis_Energy_Buffer() - 30.0f) * 1.5f;
        Math_Constrain(&Power_Management.Buffer_Power, -50.0f, 30.0f);

        if (Supercap.Get_Supercap_Status() != Supercap_Status_DISABLE)              //&& Sprint_Status == Sprint_Status_ENABLE
        {
            if(supercap_flag == 1){                     //超电低电量了
                Power_Management.Max_Power = Referee->Get_Chassis_Power_Max();
                if(Supercap.Get_Supercap_Charge_Percentage() > (uint8_t)75){
                    supercap_flag = 0;                  //充满电可以使用
                }
            }
            else{
                if (Supercap.Get_Supercap_Charge_Percentage() > (uint8_t)40)
                {
                    Power_Management.Max_Power = Supercap.Get_Supercap_Buffer_Power() + Power_Management.Buffer_Power + Referee->Get_Chassis_Power_Max();
                }
                else
                {
                    supercap_flag = 1;
                    Power_Management.Max_Power = Referee->Get_Chassis_Power_Max();
                }
            }
        }
        else
        {
            // Power_Management.Max_Power = Power_Management.Buffer_Power + Referee->Get_Chassis_Power_Max();
            supercap_flag = 0;
            Power_Management.Max_Power = Referee->Get_Chassis_Power_Max();              //不吃缓冲能量
        }
    }
    else
    {
        // 裁判系统离线限制功率
        supercap_flag = 0;
        Power_Management.Max_Power = 100.0f;
        Power_Management.Buffer_Power = 0.0f;
    }

    Power_Management.Actual_Power = Supercap.Get_Chassis_Power();
    Power_Management.Total_error = 0.0f;

    #ifdef AGV

    for (int i = 0; i < 4; i++) // 数据传递处理
    {
        // 都是计算转子的
        Power_Management.Motor_Data[i].feedback_omega = Motor_Wheel[i].Get_Now_Omega_Radian() * RAD_TO_RPM * Motor_Wheel[i].Get_Gearbox_Rate();
        Power_Management.Motor_Data[i].feedback_torque = Motor_Wheel[i].Get_Now_Torque() * M3508_CMD_CURRENT_TO_TORQUE; // 与减速比有关
        Power_Management.Motor_Data[i].torque = Motor_Wheel[i].Get_Out() * M3508_CMD_CURRENT_TO_TORQUE;                 // 与减速比有关
        Power_Management.Motor_Data[i].pid_output = Motor_Wheel[i].Get_Out();   
    }

    Power_Limit.Power_Task(Power_Management);

    for (int i = 0; i < 4; i++)
    {
        Motor_Wheel[i].Set_Out(Power_Management.Motor_Data[i].output);
        Motor_Wheel[i].Output();
    }

    #else
    for (int i = 0; i < 4; i++) // 数据传递处理
    {
        // 都是计算转子的
        Power_Management.Motor_Data[i].feedback_omega = Motor_Wheel[i].Get_Now_Omega_Radian() * RAD_TO_RPM * Motor_Wheel[i].Get_Gearbox_Rate();
        Power_Management.Motor_Data[i].feedback_torque = Motor_Wheel[i].Get_Now_Torque() * M3508_CMD_CURRENT_TO_TORQUE; // 与减速比有关
        Power_Management.Motor_Data[i].torque = Motor_Wheel[i].Get_Out() * M3508_CMD_CURRENT_TO_TORQUE;                 // 与减速比有关
        Power_Management.Motor_Data[i].pid_output = Motor_Wheel[i].Get_Out();

        Power_Management.Motor_Data[i].Target_error = fabs(Motor_Wheel[i].Get_Target_Omega_Radian() - Motor_Wheel[i].Get_Now_Omega_Radian());
    }
    Power_Management.Total_error = 0.0;
    Power_Limit.Power_Task(Power_Management);

    for (int i = 0; i < 4; i++)
    {
        Motor_Wheel[i].Set_Out(Power_Management.Motor_Data[i].output);
        Motor_Wheel[i].Output();
    }
    #endif

    Supercap.Set_Supercap_Control_Status(Supercap_Control_Status_ENABLE);
    if(Referee->Get_Referee_Status() != Referee_Status_DISABLE){
        Supercap.Set_Limit_Power(Referee->Get_Chassis_Power_Max());               //这样子是优先使用的缓冲功率
    }
    else{
        Supercap.Set_Limit_Power(60.0f);
    }
    Supercap.Set_Referee_MaxPower(static_cast<float>(Referee->Get_Chassis_Power_Max()));
    Supercap.Set_Referee_BufferPower(static_cast<float>(Referee->Get_Chassis_Energy_Buffer()));
    Supercap.TIM_Supercap_PeriodElapsedCallback();

    #endif

    #endif
}

void Class_Tricycle_Chassis::Power_Limit_Update()
{

}
/************************ COPYRIGHT(C) USTC-ROBOWALKER **************************/
