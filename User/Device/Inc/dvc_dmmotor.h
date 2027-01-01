/**
 * @file dvc_dmmotor.h
 * @author HGCSJ by yssickjgd
 * @brief 达妙电机配置与操作
 * @version V1.1
 * @date 2026-10-30 27赛季定稿
 *
 * @copyright ZLLC 2027
 *
 */

#ifndef DVC_DMMOTOR_H
#define DVC_DMMOTOR_H

/* Includes ------------------------------------------------------------------*/

#include "drv_math.h"
#include "drv_can.h"
#include "alg_pid.h"

/* Exported macros -----------------------------------------------------------*/

/* Exported types ------------------------------------------------------------*/

/**
 * @brief 达妙电机状态
 *
 */
enum Enum_DM_Motor_Status
{
    DM_Motor_Status_DISABLE = 0,
    DM_Motor_Status_ENABLE,
};

/**
 * @brief 达妙电机的ID枚举类型
 *
 */
enum Enum_DM_Motor_ID : uint16_t
{
    DM_Motor_ID_UNDEFINED = 0,
    // 枚举值为上位机实际配置的 CAN_ID。
    DM_Motor_ID_0xA1 = 0xF1,
    DM_Motor_ID_0xA2 = 0xF2,
    DM_Motor_ID_0xA3 = 0xF3,
    DM_Motor_ID_0xA4 = 0xF4,
    DM_Motor_ID_0xA5 = 0xF5,
    DM_Motor_ID_0xA6 = 0xF6,
    DM_Motor_ID_0xA7 = 0xF7,
    DM_Motor_ID_0xA8 = 0xF8,

    // 同总线尾号须唯一。速度模式占用 0x201～0x208，禁止与大疆电机共线。
    DM_Motor_ID_0x01 = 0x01,
    DM_Motor_ID_0x02 = 0x02,
    DM_Motor_ID_0x03 = 0x03,
    DM_Motor_ID_0x04 = 0x04,
    DM_Motor_ID_0x05 = 0x05,
    DM_Motor_ID_0x06 = 0x06,
    DM_Motor_ID_0x07 = 0x07,
    DM_Motor_ID_0x08 = 0x08,
};

enum Enum_DM_Motor_ErrorCode : uint8_t
{
    ERROR_Disabled = 0x0,               // 失能
    ERROR_Enabled = 0x1,                // 使能
    ERROR_OutputShaftCalibration = 0x3, // 输出轴校准异常
    ERROR_SensorOutput = 0x4,           // 传感器输出异常
    ERROR_MotorSensor = 0x5,
    ERROR_MotorParameterRead = 0x6,     // 读取电机参数错误
    ERROR_OverVoltage = 0x8,            // 超压
    ERROR_UnderVoltage = 0x9,           // 欠压
    ERROR_OverCurrent = 0xA,            // 过电流
    ERROR_MOS_OverTemp = 0xB,           // MOS 过温
    ERROR_Motor_OverTemp = 0xC,         // 电机线圈过温
    ERROR_LossCAN = 0xD,                // 通讯丢失
    ERROR_OverLoad = 0xE,               // 过载
};


/**
 * @brief 达妙电机控制状态
 *
 */
enum Enum_DM_Motor_Control_Status
{
    DM_Motor_Control_Status_DISABLE = 0,
    DM_Motor_Control_Status_ENABLE,
};

/**
 * @brief 达妙电机控制方式
 *
 */
enum Enum_DM_Motor_Control_Method
{
    DM_Motor_Control_Method_MIT_POSITION = 0,
    DM_Motor_Control_Method_MIT_OMEGA,
    DM_Motor_Control_Method_MIT_ANGLE,
    DM_Motor_Control_Method_POSITION_OMEGA,
    DM_Motor_Control_Method_OMEGA,
    DM_Motor_Control_Method_MIT_IMU_Angle,
    DM_Motor_Control_Method_MIT_OPENLOOP
};
/**
 * @brief 达妙电机源数据
 *
 */
struct Struct_DM_Motor_CAN_Rx_Data
{
    uint8_t CAN_ID; // 原始 D0：高四位 ERR，低四位 ID
    uint16_t Position_Reverse;
    uint8_t Omega_11_4;
    uint8_t Omega_3_0_Torque_11_8;
    uint8_t Torque_7_0;
    uint8_t MOS_Temperature;
    uint8_t Rotor_Temperature;
} __attribute__((packed));

/**
 * @brief 达妙电机公共反馈数据
 */
struct Struct_DM_Motor_Feedback
{
    uint8_t CAN_ID; // 反馈 D0 的低四位
    Enum_DM_Motor_ErrorCode ErrorCode;
    float Now_Angle;
    float Now_Omega;
    float Now_Torque;
    float Now_MOS_Temperature;
    float Now_Rotor_Temperature;
};

/**
 * @brief 达妙电机通用驱动基类（标准输出轴侧协议，可直接实例化或派生特化）
 */
class Class_DM_Motor
{
public:

    // PID角度环控制
    Class_PID PID_Angle;
    // PID角速度环控制
    Class_PID PID_Omega;

    Class_DM_Motor() = default;
    Class_DM_Motor(const Class_DM_Motor&) = default;
    virtual ~Class_DM_Motor() = default;

    void Init(FDCAN_HandleTypeDef *hcan, Enum_DM_Motor_ID __CAN_ID, Enum_DM_Motor_Control_Method __Control_Method, float __Omega_Max, float __Torque_Max, float __Angle_Max);

    Enum_DM_Motor_Status Get_DM_Motor_Status();
    Enum_DM_Motor_Control_Status Get_DM_Motor_Control_Status();
    Enum_DM_Motor_ErrorCode Get_ErrorCode();
    // 获取电机当前角度, rad
    float Get_Now_Angle();
    // 获取电机当前角速度，rad/s
    float Get_Now_Omega();
    // 获取电机当前扭矩，Nm
    float Get_Now_Torque();
    // 获取电机当前MOS管温度，摄氏度
    float Get_Now_MOS_Temperature();
    // 获取电机当前绕组温度，摄氏度
    float Get_Now_Rotor_Temperature();
    Enum_DM_Motor_Control_Method Get_Control_Method();
    float Get_MIT_K_P();
    float Get_MIT_K_D();
    float Get_Target_Angle();
    float Get_Target_Omega();
    float Get_Target_Torque();

    void Set_DM_Control_Status(Enum_DM_Motor_Control_Status __Control_Status);
    void Set_DM_Motor_Control_Method(Enum_DM_Motor_Control_Method __Control_Method);
    void Set_MIT_K_P(float __MIT_K_P);
    void Set_MIT_K_D(float __MIT_K_D);
    void Set_Target_Angle(float __Target_Angle);
    // 目标角以每个周期最多 __Max_Step 的步长逼近 __Target_Angle, 用于限制机构运动速度
    void Slew_To_Target_Angle(float __Target_Angle, float __Max_Step);
    void Set_Target_Omega(float __Target_Omega);
    void Set_Target_Torque(float __Target_Torque);

    // Rx_Data 指向一帧已分发给本对象的 8 字节反馈
    void CAN_RxCpltCallback(uint8_t *Rx_Data);
    virtual void TIM_Alive_PeriodElapsedCallback();
    virtual void TIM_Process_PeriodElapsedCallback();
    virtual void TIM_PID_PeriodElapsedCallback();

    // 提交最近一次打包的控制帧, 返回CAN发送状态
    uint8_t Send_Control_Frame();

protected:
    //初始化相关变量
    Struct_CAN_Manage_Object *CAN_Manage_Object = nullptr;
    Enum_DM_Motor_ID CAN_ID;
    uint8_t *CAN_Tx_Data = nullptr;
    // 协议量程, 与调参助手中的 PMAX、VMAX、TMAX 一致
    float Angle_Max;
    float Omega_Max;
    float Torque_Max;

    //内部变量
    // 待发送控制帧的ID和长度, 长度为0表示没有待发送帧
    uint16_t Control_Tx_ID = 0;
    uint16_t Control_Tx_Length = 0;
    volatile uint32_t Flag = 0;
    uint32_t Pre_Flag = 0;

    //读变量
    Enum_DM_Motor_Status DM_Motor_Status = DM_Motor_Status_DISABLE;
    Struct_DM_Motor_Feedback Data = {};

    // 已发送过的使能/失能状态: 使能帧只在状态变化(或上电首次/电机故障失能)时发,
    // 避免每50ms重复发使能帧打断MIT位置模式下固件内部闭环
    Enum_DM_Motor_Control_Status Alive_Sent_Status = DM_Motor_Control_Status_DISABLE;
    bool Alive_Sent_Valid = false;

    //读写变量
    Enum_DM_Motor_Control_Status DM_Motor_Control_Status = DM_Motor_Control_Status_DISABLE;
    Enum_DM_Motor_Control_Method DM_Motor_Control_Method;
    float MIT_K_P = 0.0f;
    float MIT_K_D = 0.0f;
    float Target_Angle = 0.0f;
    float Target_Omega = 0.0f;
    float Target_Torque = 0.0f;

    //内部函数
    virtual void Pack_Control_Frame(float angle, float omega, float torque, float kp, float kd);
    virtual void Data_Process(uint8_t *Rx_Data);
};

/**
 * @brief 2026纯力矩模式在2027协议中复用MIT帧, Kp/Kd均置零。
 */
static const Enum_DM_Motor_Control_Method DM_Motor_Control_Method_MIT_TORQUE =
    DM_Motor_Control_Method_MIT_OMEGA;

/**
 * @brief 达妙适配类的控制算法选择
 */
enum Enum_DM_Motor_Control_Alg : uint8_t
{
    DM_Motor_DISANLE = 0,
    DM_PID_Omega,
    DM_PID_Angle,
    // 位置/速度误差直接在MCU侧合成为力矩，MIT帧仅下发力矩。
    DM_PID_Torque_Tracking,
};

/**
 * @brief 保留2026云台双环、前馈和力矩语义的2027达妙适配类
 */
class Class_DM_Motor_J4310 : public Class_DM_Motor
{
public:
    void Init(FDCAN_HandleTypeDef *hcan, Enum_DM_Motor_ID __CAN_ID,
              Enum_DM_Motor_Control_Method __Control_Method,
              int32_t __Position_Offset, float __Omega_Max, float __Torque_Max);
    void Init(FDCAN_HandleTypeDef *hcan, Enum_DM_Motor_ID __CAN_ID,
              Enum_DM_Motor_Control_Method __Control_Method, float __Angle_Max);

    inline float Get_Transform_Angle() { return Transform_Angle; }
    inline float Get_Transform_Omega() { return Transform_Omega; }
    inline float Get_Output_Torque() { return Output_Torque; }

    inline void Set_Transform_Angle(float value) { Transform_Angle = value; }
    inline void Set_Transform_Omega(float value) { Transform_Omega = value; }
    inline void Set_Transform_Target_Vel(float value) { Transform_Target_Vel = value; }
    inline void Set_Transform_Target_Acc(float value) { Transform_Target_Acc = value; }
    inline void Set_Motor_Parameters(float __J, float __B, float __Mgl, float __C)
    {
        J = __J;
        B = __B;
        Mgl = __Mgl;
        C = __C;
    }

    inline void Set_Torque_Tracking_Gains(float kp, float kd, float ki,
                                          float integral_limit)
    {
        Torque_Tracking_Kp = kp;
        Torque_Tracking_Kd = kd;
        Torque_Tracking_Ki = ki;
        Torque_Tracking_Integral_Limit = integral_limit;
    }
    inline void Reset_Torque_Tracking_Integral() { Torque_Tracking_Integral = 0.0f; }

    void Set_DM_Motor_Control_Method(Enum_DM_Motor_Control_Method method);
    inline void Set_DM_Motor_Control_Alg(Enum_DM_Motor_Control_Alg alg)
    {
        DM_Motor_Control_Alg = alg;
    }
    // Roll: 上电位置不同反馈角会多/少一整圈(2π), 把读数归一化到 ref±π 内, 并把偏移加回下发的目标角
    inline void Set_Angle_Normalize(float ref)
    {
        Angle_Normalize_Enable = true;
        Angle_Normalize_Ref    = ref;
    }

    void TIM_PID_PeriodElapsedCallback() override;
    void TIM_Process_PeriodElapsedCallback() override;
    void Compensite_Out(float Compensite_Value);

protected:
    void Data_Process(uint8_t *Rx_Data) override;

    Enum_DM_Motor_Control_Alg DM_Motor_Control_Alg = DM_PID_Omega;
    bool Torque_Only = true;
    // 位置反馈坐标偏移: Pitch保持[0, 2PI]故为PI; Roll置0后反馈与下发目标同为±Angle_Max
    float Angle_Feedback_Offset = PI;
    // 反馈角归一化(仅Roll启用): 默认关闭, 偏移为0时不影响原有行为
    bool  Angle_Normalize_Enable = false;
    float Angle_Normalize_Ref    = 0.0f;
    float Angle_Raw_Offset       = 0.0f;   // 归一化造成的偏移(原始读数 - 归一化读数), 下发目标时加回
    float J = 0.0f;
    float B = 0.0f;
    float Mgl = 0.0f;
    float C = 0.0f;
    // CTC 摩擦补偿参数(CTC已回退, 注释保留备查)
    // float CTC_FRICTION_C = 0.2f;
    // float CTC_FRICTION_VS = 0.1f;
    float Transform_Target_Vel = 0.0f;
    float Transform_Target_Acc = 0.0f;
    float Transform_Angle = 0.0f;
    float Transform_Omega = 0.0f;
    float Out = 0.0f;
    float Output_Angle = 0.0f;
    float Output_Omega = 0.0f;
    float Output_Torque = 0.0f;
    float Torque_Tracking_Kp = 0.0f;
    float Torque_Tracking_Kd = 0.0f;
    float Torque_Tracking_Ki = 0.0f;
    float Torque_Tracking_Integral = 0.0f;
    float Torque_Tracking_Integral_Limit = 0.0f;
};

/* Exported variables --------------------------------------------------------*/

/* Exported function declarations --------------------------------------------*/

#endif

/************************ COPYRIGHT(C) USTC-ROBOWALKER **************************/
