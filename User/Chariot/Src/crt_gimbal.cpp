/**
 * @file crt_gimbal.cpp
 * @author cjw
 * @brief 云台
 * @version 0.1
 * @date 2025-07-1 0.1 26赛季定稿
 *
 * @copyright ZLLC 2026
 *
 */

/* Includes ------------------------------------------------------------------*/

#include "crt_gimbal.h"

/* Private macros ------------------------------------------------------------*/

/* Private types -------------------------------------------------------------*/

/* Private variables ---------------------------------------------------------*/

/* Private function declarations ---------------------------------------------*/

/* Function prototypes -------------------------------------------------------*/
#define LOCK_Omega 0.0f

//折叠/抬升限速: 离目标远时kp小 + 加一点kd, 靠近目标恢复kp并减小kd
#define FOLD_KD_FAR 0.025f
#define FOLD_KD_NEAR 0.0f
#define FOLD_KP_FAR 0.4f
//#define FOLD_KP_NEAR 1.0f
#define FOLD_KP_NEAR 1.0f
#define FOLD_KD_SWITCH_ANGLE 0.2f   //距目标小于该值视为到位
//折叠到位/卡住判定(反馈给上位机导航组用)
#define FOLD_ARRIVE_TOLERANCE_DEG 10.0f    //Roll离折叠目标角小于该值(度)判折叠到位(原5°, 放宽)
#define FOLD_TIMEOUT_COUNT        2500    //折叠总超时: 2500×2ms = 5s 内未到位判卡住(原1500=3s)
float ROLL_VERTICAL = 3.977f;
//(已弃用) Roll到位目标相对机械限位退让量方案: 到位后抖动改为用 kp/kd 按误差连续插值处理(见 Set_Roll_MIT_KD)

//#define ROLL_TARGET_MARGIN 0.03f

/**
 * @brief 对于电机角度控制时的突变点处理
 * @param Target_Angle 
 * @param Now_Angle 
 */
void Angle_Continuity_Process(float* Target_Angle, float Now_Angle){
    float Diff_Angle = *Target_Angle - Now_Angle;
    while (Diff_Angle > 180.0f)
    {
        *Target_Angle -= (2 * 180.0f);
        Diff_Angle = *Target_Angle - Now_Angle;
    }
    while (Diff_Angle < -180.0f)
    {
        *Target_Angle += (2 * 180.0f);
        Diff_Angle = *Target_Angle - Now_Angle;
    }
}

/**
 * @brief 云台初始化
 *
 */
void Class_Gimbal::Init()
{
    // imu初始化
    Boardc_BMI.Init();
    // 2027 的 Class_IMU 不再提供 Motor_Main_Yaw 融合接口
    // Boardc_BMI.Motor_Main_Yaw = &Motor_Main_Yaw;

    External_IMU.Init(7.9999998e-05);

    // main电机
    Motor_Main_Yaw.PID_Angle.Init(0.60f, 0.0f, 0.002f, 0.0f, 3, 25);
    Motor_Main_Yaw.PID_Omega.Init(1500.0f, 0.0f, 0.0f, 0.0f, 400.0f, 4096.0f);
    Motor_Main_Yaw.PID_Torque.Init(0.f, 0.0f, 0.0f, 0.0f, Motor_Main_Yaw.Get_Output_Max(), Motor_Main_Yaw.Get_Output_Max());            //这样一直输出的都是0，失能
   
    Motor_Main_Yaw.Init(&hfdcan2, LK_Motor_ID_0x141, 200.0f,
                        MAIN_YAW_ENCODER_OFFSET, 33.0f,
                        LK_Motor_Control_Method_ANGLE, LK_Motor_Control_Torque);

    // yaw轴电机  0.6876f `
    Motor_Yaw.PID_Angle.Init(0.8f, 0.0f, 0.0f, 0.012f, 10, 10);
    //Kp给大容易因为大小Yaw联动的噪声出问题，达不到理想的想要，用大Ki补偿误差，还有Ki对抖动不敏感（积分，相位延迟）强制补偿掉，也可以尝试LESO，但他可能对噪声敏感一些（重在抗扰动）
    //Ki太大对阶跃信号抖动滞后，不用了
    Motor_Yaw.PID_Omega.Init(3600.0f, 500.0f, 0.0f, 0.0f, Motor_Yaw.Get_Output_Max(), Motor_Yaw.Get_Output_Max());
    Motor_Yaw.PID_Torque.Init(0.f, 0.0f, 0.0f, 0.0f, Motor_Yaw.Get_Output_Max(), Motor_Yaw.Get_Output_Max());

    Motor_Yaw.SMC_Control.Init(0.005, 85.0, 85.0, 5.0);

    Motor_Yaw.Init(&hfdcan1, DJI_Motor_ID_0x206, DJI_Motor_Control_Method_ANGLE, YAW_ENCODER_OFFSET);
    
    // pitch轴电机
    // Motor_Pitch.PID_Angle.Init(0.70f, 0.0f, 0.00f, 0.0f, 10.0f, 10.0f);
    // Motor_Pitch.PID_Omega.Init(120.0f, 0.0f, 0.0f, 0.0f, 2048.0f, 2048.0f);
    // Motor_Pitch.PID_Angle.Init(0.30f, 0.0f, 0.0f, 0.0f, 7.0f, 7.0f);
    // Motor_Pitch.PID_Omega.Init(5000.0f, 0.0f, 0.0f, 0.0f, 16384.0f, 16384.0f);
    // Motor_Pitch.PID_Angle.Init(0.55f, 0.0f, 0.0017, 0.0f, 7.0f, 7.0f);
    // Motor_Pitch.PID_Omega.Init(7000.0f, 5000.0f, 0.0f, 0.0f, 16384.0f, 16384.0f);
    // Motor_Pitch.PID_Angle.Init(0.0f, 0.0f, 0.0f, 0.0f, 10.0f, 10.0f);
    // Motor_Pitch.PID_Omega.Init(0.0f, 0.0f, 0.0f, 0.0f, 2048.0f, 2048.0f);
    // Motor_Pitch.Init(&hfdcan1, DM_Motor_ID_0xA1, DM_Motor_Control_Method_MIT_TORQUE, 0, 20.94359f, 3.0f);
    // Motor_Pitch.Init(&hfdcan1, DJI_Motor_ID_0x206, DJI_Motor_Control_Method_ANGLE);
    // Motor_Pitch_LESO.Init(0.08, 20.0, 1.0, Observe_Motor_Omega, Motor_GM6020, 0.002f);

    //Pitch外环 Ki 2.0→0.3: 原Ki是Kp的2.5倍, PI零点2.5rad/s, 0.5~1Hz动态轨迹上有-20~-38°相位滞后且积分易顶饱和;
    //稳态重力差已由重力前馈Pitch_Compensite_Output抵消, 不需要大积分硬推
    //原: Init(0.8f, 2.0f, 0.001f, 0.0f, 4.0f, 10.0f)
    Motor_Pitch.PID_Angle.Init(0.8f, 0.3f, 0.001f, 0.0f, 4.0f, 10.0f);
    Motor_Pitch.PID_Omega.Init(400.0f, 30.f, 0.0f, 0.0f, 2048.0f, 2048.0f);
    //CTC 试验参数(已回退, 注释保留备查):
    // Motor_Pitch.PID_Angle.Init(600.0f, 0.0f, 60.0f, 0.0f, 4.0f, 10.0f, 0.0f, 0.0f, 0.0f, 0.002f, 0.0f);
    Motor_Pitch.Init(&hfdcan1, DM_Motor_ID_0x02, DM_Motor_Control_Method_MIT_TORQUE, 0.0f, 30.0f, 7.0f);

    // Motor_Pitch.Set_Motor_Parameters(0.0f, 0.0f, 0.0f, 0.0f);
    Motor_Yaw.Set_Motor_Parameters(0.024701f, 0.0f, 0.0f, 0.0f);
    // Motor_Pitch.Set_Motor_Parameters(0.00557f, 0.0f, 0.0f, 0.0f);
    // pitch总惯量实测标定: CAD的0.00557只含转子/单件, 实测约0.055(由 -2Nm 和 -1.5Nm 两次阶跃的角加速度差算得)
    Motor_Pitch.Set_Motor_Parameters(0.055f, 0.0f, 0.0f, 0.0f);

    //Roll用MIT位置模式, 闭环在电机内部(小惯量轴用MCU侧双环会因CAN/采样延迟自激, 试过不可用)
    Motor_Roll.Init(&hfdcan2, DM_Motor_ID_0x04, DM_Motor_Control_Method_MIT_POSITION, 13.0f);
    //Roll反馈归一化到 ROLL_VERTICAL±π: 电机上电位置不同读数会多/少一整圈(2π), 不归一化会导致目标差2π顶限位堵转过温
    Motor_Roll.Set_Angle_Normalize(ROLL_VERTICAL);
    Motor_Roll.Set_MIT_K_P(1.0f); // MIT位置模式刚度, 量程0~500；kp继续下探, 找能稳住且不颤的最小值
    Motor_Roll.Set_MIT_K_D(0.f); // MIT位置模式阻尼, 量程0~5
    Motor_Roll.Set_Target_Omega(0.0f);
    // //MIT_POSITION下仓库PID只做慢速积分(消静差): 已删除(试过仍高频抖, 且MIT_POSITION下无用)
    // Motor_Roll.PID_Angle.Init(0.0f, 2.0f, 0.0f, 0.0f, 0.5f, 0.5f);

    // 2027基类的在线回调按DM_Motor_Control_Status选择使能/失能帧, 该状态默认DISABLE且无人置位,
    // 会导致每50ms发出失能帧, 电机一直红灯。此处置为ENABLE, 恢复2026的"保持使能"行为。
    Motor_Pitch.Set_DM_Control_Status(DM_Motor_Control_Status_ENABLE);
    Motor_Roll.Set_DM_Control_Status(DM_Motor_Control_Status_ENABLE);

    External_IMU_Gyro_Yaw.Init(0.99,0.07);
    External_IMU_Gyro_Pitch.Init(0.99,0.07);
    Motor_Yaw_Angle_Filter.Init(0.34, 0.34);
}


/**
 * @brief 输出到电机
 *
 */
float tmp_Target_Angle = 0.0f, tmp_Target_Pitch_Angle = 0.0f;
//float test_c =  0.5895f;
//float test_c =  0.5f;
// 实测重力矩幅值: T_hold约1.4Nm(含静摩擦), 扣动摩擦后重力矩约0.9Nm, 反推mgl约1.0Nm
float test_c =  1.0f;
extern float Sin_Single;

// ===== 临时标定模式(测J/B/重力用, 测完删除) =====
// Pitch_Calib_Enable = 1: pitch断开PID闭环, 直接输出恒力矩 Pitch_Calib_Torque(Nm)
// Pitch_Calib_Record = 1: 以500Hz(2ms)记录最多1000点(2s)的pitch角速度/角度, 采满自动清0
volatile uint8_t Pitch_Calib_Enable = 0;
volatile float   Pitch_Calib_Torque = 0.5f;
volatile uint8_t Pitch_Calib_Record = 0;
uint16_t Pitch_Calib_Count = 0;
#define PITCH_CALIB_LOG_SIZE 1000
// 临时标定自动断力矩阈值: 炮管相对起始角转过该角度(度)或超过该时间(ms)就自动断力矩, 防撞限位
#define PITCH_CALIB_STOP_ANGLE_DEG 5.0f
#define PITCH_CALIB_STOP_TIME_MS   80
float Pitch_Calib_ImuOmega_Log[PITCH_CALIB_LOG_SIZE];    // 外置IMU陀螺 pitch, rad/s
float Pitch_Calib_ImuAngle_Log[PITCH_CALIB_LOG_SIZE];    // 外置IMU pitch, 度(与控制反馈同坐标)
float Pitch_Calib_MotorOmega_Log[PITCH_CALIB_LOG_SIZE];  // 电机自身速度, rad/s
// 自动停止用的状态: Enable==0 时每周期都会复位, 保证每次 0->1 都重新记录起始角
uint8_t  Pitch_Calib_Was_Enable = 0;
uint16_t Pitch_Calib_Elapsed_Ms = 0;
float    Pitch_Calib_Start_Angle = 0.0f;
// ===== 临时标定模式结束 =====

//Roll MIT位置模式的 kp/kd 按误差连续插值(原在FOLD_KD_SWITCH_ANGLE处硬切换kp/kd, 到位后在阈值附近来回切换会抖)
// err = 0 → NEAR档; err ≥ FOLD_KD_SWITCH_ANGLE → FAR档; 中间线性过渡
void Class_Gimbal::Set_Roll_MIT_KD(float target)
{
    float err = fabs(target - Motor_Roll.Get_Now_Angle());
    float w = 1.0f - err / FOLD_KD_SWITCH_ANGLE;
    if (w < 0.0f) w = 0.0f;
    if (w > 1.0f) w = 1.0f;
    Motor_Roll.Set_MIT_K_P(FOLD_KP_FAR + (FOLD_KP_NEAR - FOLD_KP_FAR) * w);
    Motor_Roll.Set_MIT_K_D(FOLD_KD_FAR + (FOLD_KD_NEAR - FOLD_KD_FAR) * w);
}

void Class_Gimbal::Output()
{
    static uint32_t camera_switch_time = 0;
    static uint8_t camera_switch_status = 0;
    static uint8_t last_cam_id = 0xFF ;//增
    static float pre_yaw_angle = 0.0f, pre_pitch_angle = 0.0f, pre_main_yaw_angle = 0.0f, pre_roll_angle = 0.0f;
    static uint8_t main_yaw_aligned = 0;
    // fold_step 已改为 Class_Gimbal 的成员变量(crt_gimbal.h), 方便在 Watch 窗口观察折叠卡在哪一步

    // unfold_pending 是 Class_Gimbal 的成员变量, 由 ita_chariot 在 Fold_Cmd==0 退出 FOLD 时置 1

    if (Gimbal_Control_Type == Gimbal_Control_Type_DISABLE)
    {
        Gimbal_Disable();

        camera_switch_status = 0;
        camera_switch_time = 0;
        main_yaw_aligned = 0;           //失能时大Yaw轴是自由的, 重新使能后必须重新回正
        fold_step = 0;
        unfold_pending = 0;             //失能时清掉待展开标记, 避免下次使能误触发
        fold_state = 0;                 //失能清折叠状态反馈
        fold_timer = 0;
    }
    else // 非失能模式
    {
        // Fold_Cmd==0 退出折叠时, 先把 Roll/Pitch/小Yaw 拉回正前方
        // 放在所有 control type 分支之前, 避免 MiniPC 离线时被 MINIPC 分支外层条件挡住
        if (unfold_pending)
        {
            unfold_pending = 0;
            Motor_Roll.Set_Target_Angle(ROLL_VERTICAL);
            Motor_Pitch.Set_Target_Angle(0.0f);
            Motor_Yaw.Set_DJI_Motor_Control_Method(DJI_Motor_Control_Method_ANGLE);
            Motor_Yaw.Set_Target_Angle(YAW_MOUNT_OFFSET);
            Motor_Yaw.Set_Transform_Target_Vel(0.0f);
            Motor_Yaw.Set_Transform_Target_Acc(0.0f);
            Motor_Pitch.Set_Transform_Target_Vel(0.0f);
            Motor_Pitch.Set_Transform_Target_Acc(0.0f);
        }

        if(Gimbal_Control_Type != Gimbal_Control_Type_FOLD)
        {
            fold_step = 0;
            fold_state = 0;             //不在折叠状态: 折叠状态反馈清零
            fold_timer = 0;
        }
        if (Gimbal_Control_Type == Gimbal_Control_Type_NORMAL)
        {
             

           //控制方式
            Motor_Yaw.Set_DJI_Motor_Control_Method(DJI_Motor_Control_Method_ANGLE);
            Motor_Main_Yaw.Set_LK_Motor_Control_Method(LK_Motor_Control_Method_ANGLE);
            Motor_Pitch.Set_DM_Motor_Control_Alg(DM_PID_Angle);
            
            //一次性回正
            if(main_yaw_aligned == 0){
                float encoder_err = MAIN_YAW_ALIGN_ENCODER_ANGLE - Motor_Main_Yaw.Get_Now_Angle();
                Target_Main_Yaw_Angle = Boardc_BMI.Get_Angle_Yaw() + MAIN_YAW_IMU_ENCODER_SAME_DIR * encoder_err;
                main_yaw_aligned = 1;
            }

            Target_Yaw_Angle = tmp_Target_Angle;
            //Target_Pitch_Angle=Sin_Single;
           // Target_Pitch_Angle = tmp_Target_Pitch_Angle;//会和dr16的遥控器输入冲突
            //对于大Yaw控制的突变点与优劣弧处理       0--2*PI

            Angle_Continuity_Process(&Target_Main_Yaw_Angle, Boardc_BMI.Get_Angle_Yaw());
            Angle_Continuity_Process(&Target_Yaw_Angle, Motor_Yaw.Get_Zero_Offset_Angle());

            // 限制角度
            Math_Constrain(&Target_Pitch_Angle, Min_Pitch_Angle, Max_Pitch_Angle);
            Math_Constrain(&Target_Roll_Angle, Min_Roll_Angle, Max_Roll_Angle);

            // 设置目标角度    Motor_Yaw的角度是以偏置零点为原点，改Encoder_offset实现校准
            Motor_Yaw.Set_Target_Angle(Target_Yaw_Angle + YAW_MOUNT_OFFSET);                        //可能可以加前馈
            // Motor_Yaw.Set_Target_Angle(test_1);
            Motor_Pitch.Set_Target_Angle(Target_Pitch_Angle);
            Motor_Main_Yaw.Set_Target_Angle(Target_Main_Yaw_Angle);
            //Roll: MIT位置模式, kp/kd按误差连续插值(原0.2rad硬切换会在阈值附近抖)
            Motor_Roll.Set_DM_Motor_Control_Method(DM_Motor_Control_Method_MIT_POSITION);
            Motor_Roll.Set_Target_Angle(ROLL_VERTICAL);
            Set_Roll_MIT_KD(ROLL_VERTICAL);

            Motor_Yaw.Set_Transform_Target_Vel(0.0f);
            Motor_Yaw.Set_Transform_Target_Acc(0.0f);
            Motor_Pitch.Set_Transform_Target_Vel(0.0f);
            Motor_Pitch.Set_Transform_Target_Acc(0.0f);

            pre_yaw_angle      = 0.0f;
            pre_pitch_angle    = Motor_Pitch.Get_Transform_Angle();
            pre_main_yaw_angle = Boardc_BMI.Get_Angle_Yaw();
            pre_roll_angle = 0.0f;

            camera_switch_status = 0;
            camera_switch_time = 0;
            last_mode_for_cruise = -1;       //重置巡航状态
        }
        // else if (Get_Gimbal_Control_Type() == Gimbal_Control_Type_FOLD)
        // {
        //     Motor_Main_Yaw.Set_LK_Motor_Control_Method(LK_Motor_Control_Method_ANGLE);
        //     Motor_Roll.Set_DM_Motor_Control_Method(DM_Motor_Control_Method_POSITION_OMEGA);
        //     Motor_Pitch.Set_DM_Motor_Control_Alg(DM_PID_Angle);
        //     Target_Roll_Angle = ROLL_VERTICAL + FOLD_ROLL;      //折叠目标角, 见第3条

        //     // crt_gimbal.cpp FOLD 分支里，Set_Target_Angle 之前加
        //     Math_Constrain(&Target_Roll_Angle, Min_Roll_Angle, Max_Roll_Angle);
        //     //大Yaw目标沿用Control_Gimbal里摇杆累加的Target_Main_Yaw_Angle, 只做连续性处理, 随动环跟随大Yaw实现折叠时旋转
        //     Angle_Continuity_Process(&Target_Main_Yaw_Angle, Boardc_BMI.Get_Angle_Yaw());
        //     Motor_Main_Yaw.Set_Target_Angle(Target_Main_Yaw_Angle);
        //     Motor_Roll.Set_Target_Angle(Target_Roll_Angle);
        //     Motor_Pitch.Set_Target_Angle(5.90486765f);
        //     Motor_Roll.Set_Target_Omega(5.0f);
        // }
        else if (Get_Gimbal_Control_Type() == Gimbal_Control_Type_FOLD)
        {
            //折叠状态机(反馈给上位机导航组): 0未折叠 → 1折叠中 → 2到位 / 3卡住(超时未到位)
            if (fold_state == 0)
            {
                fold_state = 1;
                fold_timer = 0;
            }

            Motor_Main_Yaw.Set_LK_Motor_Control_Method(LK_Motor_Control_Method_ANGLE);
            Motor_Roll.Set_DM_Motor_Control_Method(DM_Motor_Control_Method_MIT_POSITION);
            Motor_Roll.Set_Target_Omega(0.0f);
            Motor_Pitch.Set_DM_Motor_Control_Alg(DM_PID_Angle);

            //折叠时小Yaw不参与折叠动作: 保持进入折叠时的角度, 并清掉上位机残留的速度/加速度前馈
            Motor_Yaw.Set_DJI_Motor_Control_Method(DJI_Motor_Control_Method_ANGLE);
            Motor_Yaw.Set_Transform_Target_Vel(0.0f);
            Motor_Yaw.Set_Transform_Target_Acc(0.0f);
            Motor_Pitch.Set_Transform_Target_Vel(0.0f);         //折叠时不带自瞄残留的速度前馈
            Motor_Pitch.Set_Transform_Target_Acc(0.0f);
            Target_Yaw_Angle = tmp_Target_Angle;
            Angle_Continuity_Process(&Target_Yaw_Angle, Motor_Yaw.Get_Zero_Offset_Angle());
            //折叠时小Yaw在正前基础上偏5°, 且要等它先转到这个避让角(见下面fold_step判据)再折Roll
            // Motor_Yaw.Set_Target_Angle(Target_Yaw_Angle + YAW_MOUNT_OFFSET - 10.0f);
            Motor_Yaw.Set_Target_Angle(Target_Yaw_Angle + YAW_MOUNT_OFFSET);
            //折叠准备(上位机Fold_Cmd或遥控手势触发都走这里): 先让大Yaw回正+小Yaw转到避让角, 到位后再折Roll
            //原条件: if((MiniPC->Get_Gimbal_Fold_Cmd() == 1) && (fold_step == 0))  只认上位机指令, 遥控手势折叠会跳步
            if(fold_step == 0)
            {
                //把"正前方"换算到IMU系: 编码器角转到MAIN_YAW_ALIGN_ENCODER_ANGLE
                Target_Main_Yaw_Angle = Boardc_BMI.Get_Angle_Yaw() + MAIN_YAW_IMU_ENCODER_SAME_DIR * (MAIN_YAW_ALIGN_ENCODER_ANGLE - Motor_Main_Yaw.Get_Now_Angle());
                Angle_Continuity_Process(&Target_Main_Yaw_Angle, Boardc_BMI.Get_Angle_Yaw());
                Motor_Main_Yaw.Set_Target_Angle(Target_Main_Yaw_Angle);

                //回正期间: Roll保持垂直, Pitch原地保持
                Motor_Roll.Set_Target_Angle(ROLL_VERTICAL);
                Set_Roll_MIT_KD(ROLL_VERTICAL);
                //折叠全过程Pitch压到最大限位(反馈已统一为"度"坐标, 直接给限位角)
                Motor_Pitch.Set_Target_Angle(Max_Pitch_Angle);

                //回正到位判断
                //编码器角是多圈累加的(可能已累计到 1799.58° 这种值), 而回正基准 MAIN_YAW_ALIGN_ENCODER_ANGLE 是单圈值,
                //直接相减会差 N×360°, 判据永远不成立, fold_step 卡在 0 折不下去; 先把差值归一化到 ±180° 再比较
                float fold_encoder_err = MAIN_YAW_ALIGN_ENCODER_ANGLE - Motor_Main_Yaw.Get_Now_Angle();
                Angle_Continuity_Process(&fold_encoder_err, 0.0f);
                //小Yaw也先转到避让角(正前+YAW_MOUNT_OFFSET+5°), 到位后再开始折Roll, 避免旋转中卡住
                float fold_yaw_err = (Target_Yaw_Angle + YAW_MOUNT_OFFSET) - Motor_Yaw.Get_Zero_Offset_Angle();
                Angle_Continuity_Process(&fold_yaw_err, 0.0f);
                if((fabs(fold_encoder_err) < 8.0f) && (fabs(fold_yaw_err) < 3.0f))
                {
                    fold_step = 1;
                }
            }
            else
            {
                Target_Roll_Angle = ROLL_VERTICAL + FOLD_ROLL;      //折叠目标角
                Math_Constrain(&Target_Roll_Angle, Min_Roll_Angle, Max_Roll_Angle);
                //大Yaw沿用Control_Gimbal里摇杆累加的目标, 只做连续性处理
                Angle_Continuity_Process(&Target_Main_Yaw_Angle, Boardc_BMI.Get_Angle_Yaw());
                Motor_Main_Yaw.Set_Target_Angle(Target_Main_Yaw_Angle);
                //Roll: MIT位置模式, kp/kd按误差连续插值
                Motor_Roll.Set_Target_Angle(Target_Roll_Angle);
                Set_Roll_MIT_KD(Target_Roll_Angle);
                //折叠到位判据: Roll接近折叠目标角即认为折叠到位(已报卡住后若后来到位也更新为2)
                if ((fold_state != 2) && (fabs(Target_Roll_Angle - Motor_Roll.Get_Now_Angle()) < FOLD_ARRIVE_TOLERANCE_DEG))
                {
                    fold_state = 2;     //折叠到位
                }
                //折叠到位后Pitch压到最大限位(反馈已统一为"度"坐标, 直接给限位角)
                //原固定角: Motor_Pitch.Set_Target_Angle(5.50486765f);
                Motor_Pitch.Set_Target_Angle(Max_Pitch_Angle);
            }

            //折叠超时判卡住: 仍在折叠中且超过FOLD_TIMEOUT_COUNT(5s)未到位 → 卡住
            if (fold_state == 1)
            {
                fold_timer++;
                if (fold_timer > FOLD_TIMEOUT_COUNT)
                {
                    fold_state = 3;
                }
            }
        }
        else if ((Get_Gimbal_Control_Type() == Gimbal_Control_Type_MINIPC) && (MiniPC->Get_MiniPC_Status() != MiniPC_Status_DISABLE))
        {
            //Roll每周期锁竖直位: 原MINIPC分支完全不碰Roll, 靠unfold_pending单帧下发,
            //开机直接进MINIPC或失能恢复时Roll就没有目标, 会停在折叠角起不来
            Motor_Roll.Set_DM_Motor_Control_Method(DM_Motor_Control_Method_MIT_POSITION);
            Motor_Roll.Set_Target_Angle(ROLL_VERTICAL);
            Motor_Roll.Set_Target_Omega(0.0f);
            //从折叠位回垂直位距离较远: kp/kd按误差连续插值(远时小kp+阻尼, 近时才用大kp)
            Set_Roll_MIT_KD(ROLL_VERTICAL);

            uint8_t cur_cam_id = MiniPC-> Get_Camera_Id ();//增
            if (cur_cam_id == 0 || cur_cam_id == 4 ){
                last_cam_id = 0xFF ;
            }//增
            if(MiniPC->Get_Camera_Id() != 0 && MiniPC->Get_Camera_Id() != 4 && cur_cam_id!= last_cam_id && camera_switch_status == 0 && camera_switch_time > 500)
            {
                camera_switch_time = 0;
                camera_switch_status = 1;
                last_cam_id = cur_cam_id;//增

                Target_Yaw_Angle      = 0.0f;
                Target_Pitch_Angle    = 0.0f;
                Motor_Pitch.Set_Transform_Target_Vel(0.0f);     //切相机期间清掉自瞄残留的速度前馈
                Motor_Pitch.Set_Transform_Target_Acc(0.0f);
                //Target_Main_Yaw_Angle = Boardc_BMI.Get_Angle_Yaw() + MiniPC->Get_Camera_Id() * 90.0f;
                if (MiniPC->Get_Camera_Id() == 1)
                {
                    Target_Main_Yaw_Angle = Boardc_BMI.Get_Angle_Yaw() +  120.0f;
                }
                else if (MiniPC->Get_Camera_Id() == 2)
                {
                    Target_Main_Yaw_Angle = Boardc_BMI.Get_Angle_Yaw() -  120.0f;
                }
                
                
                Motor_Yaw.Set_DJI_Motor_Control_Method(DJI_Motor_Control_Method_ANGLE);
                Motor_Main_Yaw.Set_LK_Motor_Control_Method(LK_Motor_Control_Method_ANGLE);
                Motor_Pitch.Set_DM_Motor_Control_Alg(DM_PID_Angle);
            }

            if(camera_switch_status == 1){          //正在转动大Yaw
                Angle_Continuity_Process(&Target_Yaw_Angle, Motor_Yaw.Get_Zero_Offset_Angle());
                Angle_Continuity_Process(&Target_Main_Yaw_Angle, Boardc_BMI.Get_Angle_Yaw());

                Motor_Yaw.Set_Target_Angle(Target_Yaw_Angle+YAW_MOUNT_OFFSET);                       //可能可以加前馈
                Motor_Pitch.Set_Target_Angle(Target_Pitch_Angle);
                Motor_Main_Yaw.Set_Target_Angle(Target_Main_Yaw_Angle);

                if(fabs(Motor_Main_Yaw.Get_Transform_Angle() - Target_Main_Yaw_Angle) < 1.0f){
                    camera_switch_status = 2;             //清空状态
                    camera_switch_time = 0;
                }

                camera_switch_time ++;              //记录距离上一次全向感知执行完成的时间间隔

                pre_yaw_angle      = 0.0f;
                pre_pitch_angle    = 0.0f;
                pre_main_yaw_angle = Boardc_BMI.Get_Angle_Yaw();

                return;
            }
            else if(camera_switch_status == 2){         //大Yaw转动完成，保持一定时间不动
                Motor_Main_Yaw.Set_LK_Motor_Control_Method(LK_Motor_Control_Method_ANGLE);
                Target_Main_Yaw_Angle = pre_main_yaw_angle;
                Angle_Continuity_Process(&Target_Main_Yaw_Angle, Boardc_BMI.Get_Angle_Yaw());
                Motor_Main_Yaw.Set_Target_Angle(Target_Main_Yaw_Angle);

                camera_switch_time ++;              //
                if(camera_switch_time > 2000){
                    camera_switch_status = 0;
                    camera_switch_time = 0;
                }
            }
            else if(camera_switch_status == 0){         //上位机可以控制大Yaw，正常状态
                camera_switch_time ++;              //记录距离上一次全向感知执行完成的时间间隔
                
                if(fabs(MiniPC->Get_Rx_Target_Omega_Yaw_Main()) < 0.01f){
                    // 导航的控制
                    Motor_Main_Yaw.Set_LK_Motor_Control_Method(LK_Motor_Control_Method_ANGLE);
                    Target_Main_Yaw_Angle = pre_main_yaw_angle;
                    Angle_Continuity_Process(&Target_Main_Yaw_Angle, Boardc_BMI.Get_Angle_Yaw());
                    Motor_Main_Yaw.Set_Target_Angle(Target_Main_Yaw_Angle);
                }
                else{
                    //全向感知的控制
                    Motor_Main_Yaw.Set_LK_Motor_Control_Method(LK_Motor_Control_Method_OMEGA);
                    float Target_Main_Yaw_Omega = MiniPC->Get_Rx_Target_Omega_Yaw_Main();
                    Motor_Main_Yaw.Set_Target_Omega_Angle(Target_Main_Yaw_Omega);               //rad/s
                    
                    Target_Main_Yaw_Angle= Boardc_BMI.Get_Angle_Yaw();
                    pre_main_yaw_angle = Boardc_BMI.Get_Angle_Yaw();
                }

            }

            if (MiniPC->Get_mode() == 1 || MiniPC->Get_mode() == 2 || MiniPC->Get_mode() == 3)
            { // 当进入巡航或者目标丢失时，进入巡航状态
                Motor_Yaw.Set_DJI_Motor_Control_Method(DJI_Motor_Control_Method_ANGLE);
                Motor_Pitch.Set_DM_Motor_Control_Alg(DM_PID_Angle);

                float MiniPC_Target_Yaw = MiniPC->Get_Rx_Yaw_Angle();
                float MiniPC_Target_Pitch = MiniPC->Get_Rx_Pitch_Angle();

                if (MiniPC->Get_mode() == 3)
                {
                    Target_Yaw_Angle = pre_yaw_angle;
                    Target_Pitch_Angle = pre_pitch_angle;
                }
                else
                {
                    if(MiniPC->Get_Camera_Id() == 1 || MiniPC->Get_Camera_Id() == 2)
                    {
                        Target_Yaw_Angle = 0.0f;    //侧后相机: 小Yaw回正前方
                    }
                    else
                    {
                        /* M67绝对角方案: 上位机的yaw字段是目标的世界角(与IMU同一世界系)
                           目标相对大Yaw平台的水平角 = 视觉世界角 - 大Yaw的IMU世界角 (0=炮管正前) */
                        Target_Yaw_Angle = MiniPC_Target_Yaw - Motor_Main_Yaw.Get_Transform_Angle();
                        //优劣弧: Rx与BMI都是±180内的角, 直接相减可能得到±358(两者分居±180两侧)
                        //必须先归一到±180再限幅, 否则会被钳成反方向的±70, 小Yaw就会从一端甩到另一端
                        Angle_Continuity_Process(&Target_Yaw_Angle, 0.0f);
                        Math_Constrain(&Target_Yaw_Angle, -LIMIT_YAW_ANGLE, LIMIT_YAW_ANGLE);
                    }
                    Target_Pitch_Angle = MiniPC_Target_Pitch;
                    
                    pre_yaw_angle = Target_Yaw_Angle;
                    pre_pitch_angle = Target_Pitch_Angle;
                }

                // 限幅: 0=炮管正前方, ±LIMIT_YAW_ANGLE
                Math_Constrain(&Target_Yaw_Angle, -LIMIT_YAW_ANGLE, LIMIT_YAW_ANGLE);
                Math_Constrain(&Target_Pitch_Angle, Min_Pitch_Angle, Max_Pitch_Angle);

                //先把平台角换算到与反馈同一坐标系(编码器系), 再做连续性处理, 才会走最近的一侧
                float Target_Yaw_Encoder = Target_Yaw_Angle ;
                Angle_Continuity_Process(&Target_Yaw_Encoder, Motor_Yaw.Get_Zero_Offset_Angle());

                //Motor_Yaw.Set_Target_Angle(Target_Yaw_Angle + YAW_MOUNT_OFFSET);
                //Motor_Yaw.Set_Target_Angle(Target_Yaw_Angle);
                Motor_Yaw.Set_Target_Angle(Target_Yaw_Encoder);
                Motor_Pitch.Set_Target_Angle(Target_Pitch_Angle);

                Motor_Yaw.Set_Transform_Target_Vel(MiniPC->Get_yaw_vel() / 57.3f);
                Motor_Yaw.Set_Transform_Target_Acc(MiniPC->Get_yaw_acc() / 57.3f);
                Motor_Pitch.Set_Transform_Target_Vel(MiniPC->Get_pitch_vel() / 57.3f);
                Motor_Pitch.Set_Transform_Target_Acc(MiniPC->Get_pitch_acc() / 57.3f);

                if (MiniPC->Get_mode() == 3)
                {
                    last_mode_for_cruise = 1;
                }
                else
                {
                    last_mode_for_cruise = MiniPC->Get_mode();
                }
            }
            else
            {
                // 检测是否刚进入巡航
                if (last_mode_for_cruise == 1 || last_mode_for_cruise == 2 || last_mode_for_cruise == -1)
                {
                    float cur_yaw = Motor_Yaw.Get_Transform_Angle();
                    float cur_pitch = Motor_Pitch.Get_Transform_Angle();

                    float ratio_yaw = (cur_yaw - YAW_OFFSET) / YAW_AMPLITUDE;
                    float ratio_pitch = (cur_pitch - PITCH_OFFSET) / PITCH_AMPLITUDE;

                    // 钳位到 [-1, 1]
                    if (ratio_yaw > 1.0f)
                        ratio_yaw = 1.0f;
                    if (ratio_yaw < -1.0f)
                        ratio_yaw = -1.0f;
                    if (ratio_pitch > 1.0f)
                        ratio_pitch = 1.0f;
                    if (ratio_pitch < -1.0f)
                        ratio_pitch = -1.0f;

                    phi0_yaw = asinf(ratio_yaw);
                    phi0_pitch = asinf(ratio_pitch);
                    cruise_start_time = Single_time;
                }
                last_mode_for_cruise = 0;

                float t = (float)(Single_time - cruise_start_time) / 1000.0f;

                Target_Yaw_Angle = YAW_AMPLITUDE * sinf(2.0f * PI * YAW_FREQ * t + phi0_yaw) + YAW_OFFSET;
                Target_Pitch_Angle = PITCH_AMPLITUDE * sinf(2.0f * PI * PITCH_FREQ * t + phi0_pitch) + PITCH_OFFSET;

                Motor_Yaw.Set_DJI_Motor_Control_Method(DJI_Motor_Control_Method_ANGLE);
                Motor_Pitch.Set_DM_Motor_Control_Alg(DM_PID_Angle);
                Angle_Continuity_Process(&Target_Yaw_Angle, Motor_Yaw.Get_Zero_Offset_Angle());
                Math_Constrain(&Target_Yaw_Angle, -LIMIT_YAW_ANGLE, LIMIT_YAW_ANGLE);
                Math_Constrain(&Target_Pitch_Angle, Min_Pitch_Angle, Max_Pitch_Angle);
                Motor_Yaw.Set_Target_Angle(Target_Yaw_Angle+YAW_MOUNT_OFFSET);
                Motor_Pitch.Set_Target_Angle(Target_Pitch_Angle);
                Motor_Yaw.Set_Transform_Target_Vel(0.0f);
                Motor_Yaw.Set_Transform_Target_Acc(0.0f);
                Motor_Pitch.Set_Transform_Target_Vel(0.0f);
                Motor_Pitch.Set_Transform_Target_Acc(0.0f);

                pre_yaw_angle = Motor_Yaw.Get_Zero_Offset_Angle() - YAW_MOUNT_OFFSET;   //统一存"0=炮管正前"坐标系
                pre_pitch_angle = Motor_Pitch.Get_Transform_Angle();
            }
        }
       else if ((Get_Gimbal_Control_Type() == Gimbal_Control_Type_MINIPC) && (MiniPC->Get_MiniPC_Status() == MiniPC_Status_DISABLE))
        {
            Motor_Yaw.Set_DJI_Motor_Control_Method(DJI_Motor_Control_Method_ANGLE);
            Motor_Pitch.Set_DM_Motor_Control_Alg(DM_PID_Angle);
            Motor_Main_Yaw.Set_LK_Motor_Control_Method(LK_Motor_Control_Method_ANGLE);

            Target_Yaw_Angle      = pre_yaw_angle;
            Target_Pitch_Angle    = pre_pitch_angle;
            Target_Main_Yaw_Angle = pre_main_yaw_angle;
            Angle_Continuity_Process(&Target_Main_Yaw_Angle, Boardc_BMI.Get_Angle_Yaw());
            Angle_Continuity_Process(&Target_Yaw_Angle, Motor_Yaw.Get_Zero_Offset_Angle());

            // 限制角度
            Math_Constrain(&Target_Yaw_Angle,-LIMIT_YAW_ANGLE, LIMIT_YAW_ANGLE);            
            Math_Constrain(&Target_Pitch_Angle, Min_Pitch_Angle, Max_Pitch_Angle);

            // 设置目标角度
            Motor_Yaw.Set_Target_Angle(Target_Yaw_Angle+YAW_MOUNT_OFFSET);
            Motor_Pitch.Set_Target_Angle(Target_Pitch_Angle);
            Motor_Main_Yaw.Set_Target_Angle(Target_Main_Yaw_Angle);

            Motor_Yaw.Set_Transform_Target_Vel(0.0f);
            Motor_Yaw.Set_Transform_Target_Acc(0.0f);
            Motor_Pitch.Set_Transform_Target_Vel(0.0f);
            Motor_Pitch.Set_Transform_Target_Acc(0.0f);

            camera_switch_status = 0;
            camera_switch_time = 0;
            last_mode_for_cruise = -1;       //重置巡航状态
        }

        //小Yaw掉线保护: 只让该轴目标跟随当前角度并清积分, 输出为0, 不影响Pitch/Roll/大Yaw
        if(Motor_Yaw.Get_DJI_Motor_Status() == DJI_Motor_Status_DISABLE)
        {
            Motor_Yaw.Set_Target_Angle(Motor_Yaw.Get_Zero_Offset_Angle());
            Motor_Yaw.PID_Angle.Set_Integral_Error(0.0f);
            Motor_Yaw.PID_Omega.Set_Integral_Error(0.0f);
        }
    }
}

void Class_Gimbal::Gimbal_Disable()
{
    // 云台失能
    Motor_Yaw.Set_DJI_Motor_Control_Method(DJI_Motor_Control_Method_OPENLOOP);
    Motor_Main_Yaw.Set_LK_Motor_Control_Method(LK_Motor_Control_Method_TORQUE);
    Motor_Pitch.Set_DM_Motor_Control_Alg(DM_Motor_DISANLE);
    Motor_Roll.Set_DM_Motor_Control_Method(DM_Motor_Control_Method_MIT_TORQUE);
    Motor_Roll.Set_DM_Motor_Control_Alg(DM_Motor_DISANLE);   //发0扭矩, 电机瘫

    Motor_Yaw.PID_Angle.Set_Integral_Error(0.0f);
    Motor_Yaw.PID_Omega.Set_Integral_Error(0.0f);
    Motor_Yaw.PID_Torque.Set_Integral_Error(0.0f);
    Motor_Pitch.PID_Angle.Set_Integral_Error(0.0f);
    Motor_Pitch.PID_Omega.Set_Integral_Error(0.0f);
    Motor_Main_Yaw.PID_Angle.Set_Integral_Error(0.0f);
    Motor_Main_Yaw.PID_Omega.Set_Integral_Error(0.0f);
    Motor_Main_Yaw.PID_Torque.Set_Integral_Error(0.0f);

    Motor_Yaw.Set_Target_Torque(0.0f);
    Motor_Pitch.Set_Target_Torque(0.0f);
    Motor_Main_Yaw.Set_Target_Torque(0.0f);

    Motor_Roll.Set_Target_Omega(0.0f);

    last_mode_for_cruise = -1;       //重置巡航状态
}

/**
 * @brief TIM定时器中断计算回调函数
 *
 */
void Class_Gimbal::TIM_Calculate_PeriodElapsedCallback()
{
    if (Get_Gimbal_Control_Type() == Gimbal_Control_Type_FOLD)
    {
        Motor_Yaw.PID_Omega.Init(1000.0f, 500.0f, 0.0f, 0.0f, Motor_Yaw.Get_Output_Max(), Motor_Yaw.Get_Output_Max());
    }
    else{
        Motor_Yaw.PID_Omega.Init(2000.0f, 500.0f, 0.0f, 0.0f, Motor_Yaw.Get_Output_Max(), Motor_Yaw.Get_Output_Max());
    }
    External_IMU_Gyro_Yaw.Set_Now(External_IMU.Get_Gyro_Yaw());
    External_IMU_Gyro_Yaw.Recv_Adjust_PeriodElapsedCallback();              //滤除由于大Yaw转动带来的联动噪声
    External_IMU_Gyro_Pitch.Set_Now(External_IMU.Get_Gyro_Pitch());
    External_IMU_Gyro_Pitch.Recv_Adjust_PeriodElapsedCallback();              //滤除由于大Yaw转动带来的联动噪声
    // Motor_Yaw_Angle_Filter.Set_Now(Motor_Yaw.Get_Zero_Offset_Angle());
    // Motor_Yaw_Angle_Filter.Recv_Adjust_PeriodElapsedCallback();

    //数据传输更新        记得对方向
    Motor_Yaw.Set_Transform_Omega(External_IMU_Gyro_Yaw.Get_Out());
    Motor_Yaw.Set_Transform_Angle(Motor_Yaw.Get_Zero_Offset_Angle());

    Motor_Main_Yaw.Set_Transform_Omega(Boardc_BMI.Get_Gyro_Yaw());
    Motor_Main_Yaw.Set_Transform_Angle(Boardc_BMI.Get_Angle_Yaw());

    //调试观测: 分别记录两种Pitch角度来源
    Debug_Pitch_Encoder_Angle = (Motor_Pitch.Get_Now_Angle() - 5.37f) * 57.2958f;
    Debug_Pitch_External_IMU_Angle = -External_IMU.Get_Angle_Pitch() + PITCH_IMU_OFFSET;
    //角速度统一换成°/s, 方便和外置IMU陀螺同轴对比
    Debug_Pitch_Encoder_Omega = Motor_Pitch.Get_Now_Omega() * 57.2958f;
    Debug_External_IMU_Gyro_Pitch = External_IMU.Get_Gyro_Pitch() * 57.2958f;

    //Pitch速度反馈: 用电机自带速度(无串口延迟), 一阶低通截止约50Hz抑制零速量化噪声
    //alpha = dt/(dt+RC), dt=1ms, fc=50Hz -> RC=3.18ms -> alpha≈0.24
    Pitch_Omega_LPF += 1.0f * (Motor_Pitch.Get_Now_Omega() - Pitch_Omega_LPF);
    Debug_Pitch_Omega_Feedback = Pitch_Omega_LPF * 57.2958f;
//    Debug_Pitch_Target_Angle = Motor_Pitch.Get_Target_Angle();
    Debug_Pitch_Out_Torque = Motor_Pitch.Get_Output_Torque();

    // ===== 临时标定记录(测完删除) =====
    if (Pitch_Calib_Record)
    {
        if (Pitch_Calib_Count < PITCH_CALIB_LOG_SIZE)
        {
            Pitch_Calib_ImuOmega_Log[Pitch_Calib_Count] = External_IMU.Get_Gyro_Pitch();
            Pitch_Calib_ImuAngle_Log[Pitch_Calib_Count] = -External_IMU.Get_Angle_Pitch() + PITCH_IMU_OFFSET;
            Pitch_Calib_MotorOmega_Log[Pitch_Calib_Count] = Motor_Pitch.Get_Now_Omega();
            Pitch_Calib_Count++;
        }
        else
        {
            Pitch_Calib_Record = 0;
        }
    }
    // ===== 临时标定记录结束 =====

    if (Get_Gimbal_Control_Type() == Gimbal_Control_Type_FOLD)
    {
    //折叠时Roll翻转导致IMU坐标失效, 小Yaw/Pitch改用电机自身编码器闭环
    Motor_Yaw.Set_Transform_Omega(Motor_Yaw.Get_Now_Omega_Radian());
    Motor_Yaw.Set_Transform_Angle(Motor_Yaw.Get_Zero_Offset_Angle());
    Motor_Pitch.Set_Transform_Omega(Motor_Pitch.Get_Now_Omega());
    //折叠时IMU不可信, 用电机编码器; 但要保持和正常分支相同的"度"坐标,
    //否则PID的kp/ki(按度整定)作用在弧度上会小57倍, 表现就是"很软、到不了位"
    Motor_Pitch.Set_Transform_Angle((Motor_Pitch.Get_Now_Angle() - 5.37f) * 57.2958f);
    }
    else
    {
    //速度反馈用电机自带速度的低通结果, 避开外置IMU串口延迟
    Motor_Pitch.Set_Transform_Omega(Pitch_Omega_LPF);
    // Motor_Pitch.Set_Transform_Angle((Motor_Pitch.Get_Now_Angle() - 5.37f) * 57.2958f);
    //Pitch反馈改用外置IMU的重力绝对俯仰(度)
    Motor_Pitch.Set_Transform_Angle(-External_IMU.Get_Angle_Pitch() + PITCH_IMU_OFFSET);
    }
    //Roll反馈: MIT_POSITION闭环在电机内部, MCU不需要反馈(仓库PID积分项已删除)
    // Motor_Roll.Set_Transform_Angle(Motor_Roll.Get_Now_Angle());
    // Motor_Roll.Set_Transform_Omega(Motor_Roll.Get_Now_Omega());
    

    //控制更新
    Output();
    

    //可能得写死区严重时的强制保护

    // Motor_Pitch_LESO.Set_CMD_Torque(Motor_Pitch.Get_Out());               //上一时刻的输出力矩
    // Motor_Pitch_LESO.Set_Now_Omega(Motor_Pitch.Get_Transform_Omega());
    // Motor_Pitch_LESO.TIM_Adjust_PeriodElapsedCallback();

    // if(Motor_Yaw.Get_Control_Method() == DJI_Motor_Control_Method_ANGLE){
    //     Motor_Yaw.TIM_SMC_PeriodElapsedCallback();
    // }
    // else{
    //     Motor_Yaw.TIM_PID_PeriodElapsedCallback();
    // }

    //PID输出
    Motor_Yaw.TIM_PID_PeriodElapsedCallback();
    // ===== 临时标定: 自动开始记录 + 自动断力矩(测完删除) =====
    // 只需设 Pitch_Calib_Torque 和 Pitch_Calib_Enable=1, 其余自动完成:
    //   1) Enable 0->1 时自动清Count并开始记录
    //   2) 炮管相对起始角转过 PITCH_CALIB_STOP_ANGLE_DEG 或超过 PITCH_CALIB_STOP_TIME_MS 自动把Enable清0断力矩
    if (Pitch_Calib_Enable == 0)
    {
        // 未使能: 状态全部复位, 保证每次 0->1 都重新记录起始角
        Pitch_Calib_Was_Enable = 0;
        Pitch_Calib_Elapsed_Ms = 0;
    }
    else
    {
        float calib_angle = -External_IMU.Get_Angle_Pitch() + PITCH_IMU_OFFSET;
        if (Pitch_Calib_Was_Enable == 0)
        {
            // 刚使能: 自动开始记录并记录起始角
            Pitch_Calib_Was_Enable = 1;
            Pitch_Calib_Count = 0;
            Pitch_Calib_Record = 1;
            Pitch_Calib_Start_Angle = calib_angle;
            Pitch_Calib_Elapsed_Ms = 0;
        }
        else
        {
            Pitch_Calib_Elapsed_Ms += 2;      // 本回调2ms一次
            if ((fabs(calib_angle - Pitch_Calib_Start_Angle) >= PITCH_CALIB_STOP_ANGLE_DEG) ||
                (Pitch_Calib_Elapsed_Ms >= PITCH_CALIB_STOP_TIME_MS))
            {
                Pitch_Calib_Enable = 0; // 自动断力矩, 防撞限位
                Pitch_Calib_Was_Enable = 0;
                Pitch_Calib_Elapsed_Ms = 0;
            }
        }
    }
    // ===== 临时标定结束 =====
    // ===== 临时标定: 把标定开关同步给pitch电机(测完删除) =====
    Motor_Pitch.Calib_Enable = (Pitch_Calib_Enable != 0);
    float calib_torque = Pitch_Calib_Torque;
    Math_Constrain(&calib_torque, -2.0f, 2.0f);   // 标定限幅, 防止误设大值
    Motor_Pitch.Calib_Torque = calib_torque;
    // ===== 临时标定结束 =====
    Motor_Pitch.TIM_PID_PeriodElapsedCallback();
    Motor_Main_Yaw.TIM_Process_PeriodElapsedCallback();
    Motor_Roll.TIM_PID_PeriodElapsedCallback();
    Motor_Roll.TIM_Process_PeriodElapsedCallback();
    // Pitch重力前馈: T_ff = C * cos(theta + phi)
    // 角度统一由编码器原始弧度换算(与FOLD分支无关), 避免Transform_Angle在折叠时是弧度导致补偿变成常数
    // ===== 临时标定: 不叠加重力前馈, 保证输出是纯恒力矩(测完删除) =====
    if (Pitch_Calib_Enable)
    {
        Pitch_Compensite_Output = 0.0f;
    }
    // ===== 临时标定结束 =====
    else if((Get_Gimbal_Control_Type() != Gimbal_Control_Type_DISABLE) && (Get_Gimbal_Control_Type() != Gimbal_Control_Type_FOLD)){
        Pitch_Compensite_Output = test_c * cosf((Motor_Pitch.Get_Now_Angle() - 5.37f) + atan2f(9.718f, 58.285f));
        Motor_Pitch.Compensite_Out(Pitch_Compensite_Output);
    }
    else{
        Pitch_Compensite_Output = 0.0f;
        Motor_Pitch.Compensite_Out(0.0f);
    }

    // 补偿必须进入本周期控制帧；派生类已关闭基类自动发送，Pitch每周期仅发送一次。
    Motor_Pitch.TIM_Process_PeriodElapsedCallback();

}

/************************ COPYRIGHT(C) USTC-ROBOWALKER **************************/
