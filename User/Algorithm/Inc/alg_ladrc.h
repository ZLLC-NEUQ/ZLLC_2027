/**
 * @file alg_ladrc.h
 * @author ZLLC 2026
 * @brief LADRC线性自抗扰控制算法
 * @version 0.1
 * @date 2026-10-18 0.1 26赛季定稿
 *
 * @copyright ZLLC 2026
 *
 */

#ifndef ALG_LADRC_H
#define ALG_LADRC_H

/* Includes ------------------------------------------------------------------*/

#include "drv_math.h"

/* Exported macros -----------------------------------------------------------*/

/* Exported types ------------------------------------------------------------*/

/**
 * @brief LADRC阶数选择, 对应被控对象的积分链阶数
 *
 */
enum Enum_LADRC_Order
{
    LADRC_Order_1 = 1, // 一阶对象, 如底盘速度环: dv/dt = b0*u + f
    LADRC_Order_2 = 2, // 二阶对象, 如角度/位置环: d(theta)/dt = omega, d(omega)/dt = b0*u + f
};

/**
 * @brief 目标处理方式: 线性TD(跟踪微分器)使能开关
 *
 */
enum Enum_LADRC_TD
{
    LADRC_TD_DISABLE = 0, // 目标直通, 目标微分恒为0, 阶跃目标不产生微分前置踢
    LADRC_TD_ENABLE,      // 二阶临界阻尼TD安排过渡过程, 平滑目标并给出目标微分
};

/**
 * @brief 控制方式: 面向拨弹盘等多状态机构, 一个对象内切换开环/速度/角度
 *
 */
enum Enum_LADRC_Control_Method
{
    LADRC_Control_Method_OPENLOOP = 0, // 开环: 输出直通Target_Out, 不经过观测器
    LADRC_Control_Method_OMEGA,        // 速度环: 一阶LADRC, 反馈Now_Omega
    LADRC_Control_Method_ANGLE,        // 角度环: 二阶LADRC, 反馈Now_Angle
};

/**
 * @brief 同类可复用对象：LADRC线性自抗扰控制算法
 *
 * @note 结构: 线性TD(可选) + 线性扩张状态观测器LESO + PD状态反馈 + 扰动补偿
 * @note 带宽参数化(高志强法): 二阶观测器增益 beta1=3*wo, beta2=3*wo^2, beta3=wo^3,
 *       控制器增益 Kp=wc^2, Kd=2*wc; 一阶观测器增益 beta1=2*wo, beta2=wo^2, 控制器增益 Kp=wc
 * @note 整定时只需调两个带宽(wo, wc)与系统增益b0, wo一般取wc的3~10倍,
 *       需满足离散稳定性约束 wo*T <= 0.2~0.3 (T为时间片)
 * @note 离散化: 半隐式欧拉, 先更新ESO再算控制量, ESO反馈上一拍限幅后的实际输出, 避免代数环与积分饱和
 */
class Class_LADRC
{
public:
    void Init(Enum_LADRC_Order __Order, float __B0, float __Omega_O, float __Omega_C, float __Out_Max = 0.0f, float __T = 0.002f, Enum_LADRC_TD __TD = LADRC_TD_DISABLE, float __TD_Omega = 0.0f);

    inline float Get_Out();
    inline float Get_Z1();
    inline float Get_Z2();
    inline float Get_Z3();
    inline float Get_V1();
    inline float Get_V2();

    inline void Set_Order(Enum_LADRC_Order __Order);
    inline void Set_B0(float __B0);
    inline void Set_Omega_O(float __Omega_O);
    inline void Set_Omega_C(float __Omega_C);
    inline void Set_Out_Max(float __Out_Max);
    inline void Set_Z2_Max(float __Z2_Max);
    inline void Set_TD(Enum_LADRC_TD __TD);
    inline void Set_TD_Omega(float __TD_Omega);
    inline void Set_Target(float __Target);
    inline void Set_Now(float __Now);

    inline Enum_LADRC_Control_Method Get_Control_Method();
    inline float Get_Target_Out();

    void Set_Control_Method(Enum_LADRC_Control_Method __Control_Method);
    inline void Set_Target_Out(float __Target_Out);
    inline void Set_Target_Omega(float __Target_Omega);
    inline void Set_Now_Omega(float __Now_Omega);
    inline void Set_Target_Angle(float __Target_Angle);
    inline void Set_Now_Angle(float __Now_Angle);

    void Reset();

    void TIM_Adjust_PeriodElapsedCallback();
    void TIM_Control_PeriodElapsedCallback();

protected:
    //初始化相关常量

    // 被控对象阶数
    Enum_LADRC_Order Order;
    // 系统增益b0: 控制量u到输出变化率的增益, 符号与执行器方向一致, 0附近按1e-6处理防除零
    float B0 = 1.0f;
    // 观测器带宽, rad/s
    float Omega_O = 0.0f;
    // 控制器带宽, rad/s
    float Omega_C = 0.0f;
    // 输出限幅, 0为不限制
    float Out_Max = 0.0f;
    // 扰动估计z2限幅(单位同z2), 0为不限制; 防止旋转/滑移工况下z2累积出虚假恒定力
    float Z2_Max = 0.0f;
    // 计时器周期, s
    float T = 0.002f;
    // TD使能
    Enum_LADRC_TD TD;
    // TD带宽, rad/s, 0时自动取2倍控制器带宽
    float TD_Omega = 0.0f;

    // 控制方式, 仅TIM_Control_PeriodElapsedCallback使用
    Enum_LADRC_Control_Method Control_Method = LADRC_Control_Method_OPENLOOP;
    // 开环目标输出
    float Target_Out = 0.0f;
    // 速度环目标/反馈, rad/s
    float Target_Omega = 0.0f;
    float Now_Omega = 0.0f;
    // 角度环目标/反馈, rad
    float Target_Angle = 0.0f;
    float Now_Angle = 0.0f;
    // 复位标志, 置1后首拍用当前反馈初始化Z1, 避免从0开始造成切换冲击
    uint8_t Control_Reset_Flag = 1;

    //常量

    //内部变量

    // 目标值
    float Target = 0.0f;
    // 当前值
    float Now = 0.0f;

    //读变量

    //输出值
    float Out = 0.0f;

    //读写变量

    // 观测器增益beta1
    float Beta_1 = 0.0f;
    // 观测器增益beta2
    float Beta_2 = 0.0f;
    // 观测器增益beta3, 仅二阶使用
    float Beta_3 = 0.0f;
    // 控制器增益Kp
    float K_P = 0.0f;
    // 控制器增益Kd, 仅二阶使用
    float K_D = 0.0f;

    // 观测状态z1: 输出估计
    float Z1 = 0.0f;
    // 观测状态z2: 输出微分估计, 一阶时为总扰动估计
    float Z2 = 0.0f;
    // 观测状态z3: 总扰动估计, 仅二阶使用
    float Z3 = 0.0f;
    // 观测误差
    float E = 0.0f;
    // TD输出v1: 滤波后目标
    float V1 = 0.0f;
    // TD输出v2: 目标微分
    float V2 = 0.0f;
    // 上一拍实际输出(限幅后), 用于ESO扰动估计反馈
    float Pre_Out = 0.0f;

    //内部函数

    void Calculate_Gain();
};

/* Exported variables --------------------------------------------------------*/

/* Exported function declarations ------------------------------------------*/

/**
 * @brief 获取输出值
 *
 * @return float 输出值
 */
inline float Class_LADRC::Get_Out()
{
    return (Out);
}

/**
 * @brief 获取观测状态z1, 输出估计, 可与当前值对比判断观测器跟随质量
 *
 * @return float 观测状态z1
 */
inline float Class_LADRC::Get_Z1()
{
    return (Z1);
}

/**
 * @brief 获取观测状态z2, 二阶时为输出微分估计, 一阶时为总扰动估计
 *
 * @return float 观测状态z2
 */
inline float Class_LADRC::Get_Z2()
{
    return (Z2);
}

/**
 * @brief 获取观测状态z3, 总扰动估计(含模型失配/摩擦/负载突变), 仅二阶时有意义
 *
 * @return float 观测状态z3
 */
inline float Class_LADRC::Get_Z3()
{
    return (Z3);
}

/**
 * @brief 获取TD输出v1, 滤波后目标
 *
 * @return float TD输出v1
 */
inline float Class_LADRC::Get_V1()
{
    return (V1);
}

/**
 * @brief 获取TD输出v2, 目标微分
 *
 * @return float TD输出v2
 */
inline float Class_LADRC::Get_V2()
{
    return (V2);
}

/**
 * @brief 设定被控对象阶数, 增益随阶数重新计算
 *
 * @param __Order 被控对象阶数
 */
inline void Class_LADRC::Set_Order(Enum_LADRC_Order __Order)
{
    Order = __Order;
    Calculate_Gain();
}

/**
 * @brief 设定系统增益b0
 *
 * @param __B0 系统增益b0
 */
inline void Class_LADRC::Set_B0(float __B0)
{
    if (Math_Abs(__B0) < 1e-6f)
    {
        B0 = 1e-6f;
    }
    else
    {
        B0 = __B0;
    }
}

/**
 * @brief 设定观测器带宽, 增益重新计算
 *
 * @param __Omega_O 观测器带宽, rad/s
 */
inline void Class_LADRC::Set_Omega_O(float __Omega_O)
{
    Omega_O = __Omega_O;
    Calculate_Gain();
}

/**
 * @brief 设定控制器带宽, 增益重新计算
 *
 * @param __Omega_C 控制器带宽, rad/s
 */
inline void Class_LADRC::Set_Omega_C(float __Omega_C)
{
    Omega_C = __Omega_C;
    Calculate_Gain();
}

/**
 * @brief 设定输出限幅, 0为不限制
 *
 * @param __Out_Max 输出限幅, 0为不限制
 */
inline void Class_LADRC::Set_Out_Max(float __Out_Max)
{
    Out_Max = __Out_Max;
}

/**
 * @brief 设定扰动估计z2限幅, 0为不限制
 *
 * @param __Z2_Max z2绝对值上限, 单位与z2一致(m/s^2)
 */
inline void Class_LADRC::Set_Z2_Max(float __Z2_Max)
{
    Z2_Max = (__Z2_Max < 0.0f) ? 0.0f : __Z2_Max;
}

/**
 * @brief 设定TD使能
 *
 * @param __TD TD使能
 */
inline void Class_LADRC::Set_TD(Enum_LADRC_TD __TD)
{
    TD = __TD;
}

/**
 * @brief 设定TD带宽
 *
 * @param __TD_Omega TD带宽, rad/s, 传入0则维持当前值(回调中自动取2倍控制器带宽)
 */
inline void Class_LADRC::Set_TD_Omega(float __TD_Omega)
{
    if (__TD_Omega > 0.0f)
    {
        TD_Omega = __TD_Omega;
    }
}

/**
 * @brief 设定目标值
 *
 * @param __Target 目标值
 */
inline void Class_LADRC::Set_Target(float __Target)
{
    Target = __Target;
}

/**
 * @brief 设定当前值
 *
 * @param __Now 当前值
 */
inline void Class_LADRC::Set_Now(float __Now)
{
    Now = __Now;
}

/**
 * @brief 获取当前控制方式
 *
 * @return Enum_LADRC_Control_Method 控制方式
 */
inline Enum_LADRC_Control_Method Class_LADRC::Get_Control_Method()
{
    return (Control_Method);
}

/**
 * @brief 获取开环目标输出, 用于切换时做无扰判断
 *
 * @return float 开环目标输出
 */
inline float Class_LADRC::Get_Target_Out()
{
    return (Target_Out);
}

/**
 * @brief 设定开环目标输出, 仅在LADRC_Control_Method_OPENLOOP下生效
 *
 * @param __Target_Out 开环目标输出
 */
inline void Class_LADRC::Set_Target_Out(float __Target_Out)
{
    Target_Out = __Target_Out;
}

/**
 * @brief 设定速度环目标, 仅在LADRC_Control_Method_OMEGA下生效
 *
 * @param __Target_Omega 目标角速度, rad/s
 */
inline void Class_LADRC::Set_Target_Omega(float __Target_Omega)
{
    Target_Omega = __Target_Omega;
}

/**
 * @brief 设定速度环反馈, 仅在LADRC_Control_Method_OMEGA下生效
 *
 * @param __Now_Omega 当前角速度, rad/s
 */
inline void Class_LADRC::Set_Now_Omega(float __Now_Omega)
{
    Now_Omega = __Now_Omega;
}

/**
 * @brief 设定角度环目标, 仅在LADRC_Control_Method_ANGLE下生效
 *
 * @param __Target_Angle 目标角度, rad
 */
inline void Class_LADRC::Set_Target_Angle(float __Target_Angle)
{
    Target_Angle = __Target_Angle;
}

/**
 * @brief 设定角度环反馈, 仅在LADRC_Control_Method_ANGLE下生效
 *
 * @param __Now_Angle 当前角度, rad
 */
inline void Class_LADRC::Set_Now_Angle(float __Now_Angle)
{
    Now_Angle = __Now_Angle;
}

#endif

/************************ COPYRIGHT(C) USTC-ROBOWALKER **************************/
