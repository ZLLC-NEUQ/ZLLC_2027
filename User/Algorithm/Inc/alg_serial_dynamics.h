/**
 * @file alg_serial_dynamics.h
 * @author ZLLC 2027
 * @brief 串联机械臂动力学 - 通用重力项(RNEA)
 * @version V1.0
 * @date 2026-12-06
 *
 * @copyright ZLLC 2027
 *
 */

#ifndef ALG_SERIAL_DYNAMICS_H
#define ALG_SERIAL_DYNAMICS_H

/* Includes ------------------------------------------------------------------*/

#include <stdint.h>

/* Exported macros -----------------------------------------------------------*/

// 栈上数组的最大关节数, 超过时按该值截断
#define ALG_SERIAL_DYNAMICS_MAX_JOINT_NUM 8U

/* Exported types ------------------------------------------------------------*/

/**
 * @brief 单个旋转关节及其子连杆的URDF参数
 *
 * - xyz/R : 父连杆坐标系 -> 子连杆零位坐标系的固定变换(R为行主序)
 * - axis  : 关节转轴, 在子连杆零位坐标系下表达(应为单位向量)
 * - mass  : 子连杆质量(kg)
 * - com   : 子连杆质心(子连杆坐标系, m)
 * - I     : 转动惯量, 重力项不使用, 预留给完整动力学
 */
struct Struct_URDF_Link
{
    float xyz[3];
    float R[9];
    float axis[3];
    float q_min;
    float q_max;
    float mass;
    float com[3];
    float I[6];
};

/**
 * @brief 通用串联链重力项计算
 *
 * 递归牛顿-欧拉(RNEA)重力项, 只依赖关节角与质量/质心, 与具体机械臂无关;
 * 模型由外部传入, 支持任意单链旋转关节(yaw-pitch-pitch、六轴臂等)。
 *
 * 输出为"平衡重力所需施加的关节力矩", 可直接叠加到目标力矩上。
 * 非均匀外扰(底盘自转离心等)不在本类范围内。
 */
class Class_Serial_Dynamics
{
public:
    void Init(const Struct_URDF_Link *__Model, uint8_t __Joint_Num);
    void Set_Joint_Angles(const float *__Joint_Angles, uint8_t __Joint_Num);
    void Set_Joint_Angle(uint8_t __Joint_ID, float __Joint_Angle);
    void Set_Gravity_Vector(float __Gx, float __Gy, float __Gz);
    void Calculate();

    inline float Get_Gravity_Torque(uint8_t __Joint_ID) const;
    inline uint8_t Get_Joint_Num() const;

protected:
    // 模型指针与关节数由外部注入, 不再绑定具体机械臂
    const Struct_URDF_Link *Model = nullptr;
    uint8_t Joint_Num = 0;

    float Joint_Angle[ALG_SERIAL_DYNAMICS_MAX_JOINT_NUM] = {0.0f};
    float Gravity_Torque[ALG_SERIAL_DYNAMICS_MAX_JOINT_NUM] = {0.0f};

    // 基座系重力加速度向量; 外扰补偿时传入 g - a_base
    float Gravity[3] = {0.0f, 0.0f, -9.81f};

    void Calculate_Gravity_Term();
};

inline float Class_Serial_Dynamics::Get_Gravity_Torque(uint8_t __Joint_ID) const
{
    return (__Joint_ID < Joint_Num ? Gravity_Torque[__Joint_ID] : 0.0f);
}

inline uint8_t Class_Serial_Dynamics::Get_Joint_Num() const
{
    return (Joint_Num);
}

#endif
