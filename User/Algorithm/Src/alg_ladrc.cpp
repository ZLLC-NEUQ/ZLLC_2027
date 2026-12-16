/**
 * @file alg_ladrc.cpp
 * @author ZLLC 2026
 * @brief LADRC线性自抗扰控制算法
 * @version 0.1
 * @date 2026-10-18 0.1 26赛季定稿
 *
 * @copyright ZLLC 2026
 *
 */

/* Includes ------------------------------------------------------------------*/

#include "alg_ladrc.h"

/* Private macros ------------------------------------------------------------*/

/* Private types -------------------------------------------------------------*/

/* Private variables ---------------------------------------------------------*/

/* Private function declarations -------------------------------------------*/

/* Function prototypes -------------------------------------------------------*/

/**
 * @brief LADRC初始化
 *
 * @param __Order 被控对象阶数
 * @param __B0 系统增益b0, 控制量u到输出变化率的增益, 符号与执行器方向一致
 * @param __Omega_O 观测器带宽, rad/s
 * @param __Omega_C 控制器带宽, rad/s
 * @param __Out_Max 输出限幅, 0为不限制
 * @param __T 时间片长度
 * @param __TD TD使能
 * @param __TD_Omega TD带宽, rad/s, 0时自动取2倍控制器带宽
 */
void Class_LADRC::Init(Enum_LADRC_Order __Order, float __B0, float __Omega_O, float __Omega_C, float __Out_Max, float __T, Enum_LADRC_TD __TD, float __TD_Omega)
{
    // 阶数防呆: 非1/2一律按二阶处理
    if (__Order == LADRC_Order_1)
    {
        Order = LADRC_Order_1;
    }
    else
    {
        Order = LADRC_Order_2;
    }

    Set_B0(__B0);
    Omega_O = __Omega_O;
    Omega_C = __Omega_C;
    Out_Max = __Out_Max;
    T = __T;
    TD = __TD;
    if (__TD_Omega > 0.0f)
    {
        TD_Omega = __TD_Omega;
    }
    else
    {
        // 未指定TD带宽时取2倍控制器带宽, 保证TD不限制闭环带宽
        TD_Omega = 2.0f * Omega_C;
    }

    // 初始化后回到开环, 多状态使用需重新Set_Control_Method
    Control_Method = LADRC_Control_Method_OPENLOOP;

    Calculate_Gain();
    Reset();
}

/**
 * @brief 由带宽参数计算观测器与控制器增益
 *
 * @note 高志强带宽法: 观测器极点统一配置在-wo, 闭环极点统一配置在-wc
 *       一阶: beta1=2*wo, beta2=wo^2, Kp=wc
 *       二阶: beta1=3*wo, beta2=3*wo^2, beta3=wo^3, Kp=wc^2, Kd=2*wc
 */
void Class_LADRC::Calculate_Gain()
{
    if (Order == LADRC_Order_1)
    {
        Beta_1 = 2.0f * Omega_O;
        Beta_2 = Omega_O * Omega_O;
        Beta_3 = 0.0f;

        K_P = Omega_C;
        K_D = 0.0f;
    }
    else
    {
        Beta_1 = 3.0f * Omega_O;
        Beta_2 = 3.0f * Omega_O * Omega_O;
        Beta_3 = Omega_O * Omega_O * Omega_O;

        K_P = Omega_C * Omega_C;
        K_D = 2.0f * Omega_C;
    }
}

/**
 * @brief 复位TD与观测器状态, 一般用于底盘失能再使能时清除历史
 *
 */
void Class_LADRC::Reset()
{
    V1 = 0.0f;
    V2 = 0.0f;

    Z1 = 0.0f;
    Z2 = 0.0f;
    Z3 = 0.0f;
    E = 0.0f;

    Pre_Out = 0.0f;
    Out = 0.0f;

    // 复位后首拍用当前反馈初始化Z1
    Control_Reset_Flag = 1;
}

/**
 * @brief LADRC调整值
 *
 * @return float 输出值
 */
void Class_LADRC::TIM_Adjust_PeriodElapsedCallback()
{
    // 复位后首拍: 用当前反馈初始化Z1, 避免观测器从0开始造成输出冲击
    if (Control_Reset_Flag == 1)
    {
        Z1 = Now;
        Control_Reset_Flag = 0;
    }

    // 计算目标处理: TD安排过渡过程, 输出跟踪值v1与目标微分v2
    if (TD == LADRC_TD_ENABLE)
    {
        // 二阶临界阻尼TD: v1' = v2, v2' = r^2*(Target-v1) - 2*r*v2
        V2 += T * (TD_Omega * TD_Omega * (Target - V1) - 2.0f * TD_Omega * V2);
        V1 += T * V2;
    }
    else
    {
        // 目标直通, 目标微分取0, 阶跃目标不产生微分前置踢
        V1 = Target;
        V2 = 0.0f;
    }

    // 计算扩张状态观测器LESO: 半隐式欧拉, 由内向外依次更新提高高带宽下的数值稳定性
    E = Z1 - Now;
    if (Order == LADRC_Order_1)
    {
        // z1' = z2 - beta1*e + b0*u, z2' = -beta2*e, z2即总扰动估计
        Z2 += T * (-Beta_2 * E);
        // z2限幅: 打滑/旋转等工况下估计会累积出不存在的恒定扰动，限幅后不再产生虚假恒力
        if (Z2_Max > 0.0f)
        {
            Math_Constrain(&Z2, -Z2_Max, Z2_Max);
        }
        Z1 += T * (Z2 - Beta_1 * E + B0 * Pre_Out);
    }
    else
    {
        // z1' = z2 - beta1*e, z2' = z3 - beta2*e + b0*u, z3' = -beta3*e
        Z3 += T * (-Beta_3 * E);
        Z2 += T * (Z3 - Beta_2 * E + B0 * Pre_Out);
        Z1 += T * (Z2 - Beta_1 * E);
    }

    // 计算控制律: PD状态反馈 + 扰动补偿, 扰动估计z取反叠加实现"主动抗扰"
    if (Order == LADRC_Order_1)
    {
        // u = (Kp*(v1-z1) - z2) / b0
        Out = (K_P * (V1 - Z1) - Z2) / B0;
    }
    else
    {
        // u = (Kp*(v1-z1) + Kd*(v2-z2) - z3) / b0
        Out = (K_P * (V1 - Z1) + K_D * (V2 - Z2) - Z3) / B0;
    }

    // 计算输出限幅, 限幅后的值作为下一拍ESO的输入反馈, 天然无积分饱和
    if (Out_Max != 0.0f)
    {
        Math_Constrain(&Out, -Out_Max, Out_Max);
    }
    Pre_Out = Out;
}

/**
 * @brief 设定控制方式, 用于拨弹盘等需要在开环/速度/角度之间切换的机构
 *
 * @note 速度环自动配置为一阶, 角度环自动配置为二阶, 需在Init之后调用
 * @note 切换时复位观测器, 并用当前反馈初始化Z1, 保留上一拍输出作为ESO输入,
 *       避免状态切换瞬间因Z1=0产生大误差冲击
 *
 * @param __Control_Method 控制方式
 */
void Class_LADRC::Set_Control_Method(Enum_LADRC_Control_Method __Control_Method)
{
    // 同一种方式不重复复位, 允许上层每周期无脑调用
    if (Control_Method == __Control_Method)
    {
        return;
    }

    Control_Method = __Control_Method;

    // 控制方式与对象阶数绑定: 速度环一阶, 角度环二阶
    if (Control_Method == LADRC_Control_Method_OMEGA)
    {
        Order = LADRC_Order_1;
        Calculate_Gain();
    }
    else if (Control_Method == LADRC_Control_Method_ANGLE)
    {
        Order = LADRC_Order_2;
        Calculate_Gain();
    }

    // 保留切换前最后一拍输出, 让ESO知道执行器当前实际给了多少
    float __Pre_Out = Pre_Out;
    Reset();
    Pre_Out = __Pre_Out;
}

/**
 * @brief 多状态控制回调, 按Control_Method分派到开环/速度环/角度环
 *
 * @note 用法与电机驱动的TIM_PID_PeriodElapsedCallback一致, 每周期调用一次
 * @note 单环场景仍可直接使用TIM_Adjust_PeriodElapsedCallback, 两者互不影响
 */
void Class_LADRC::TIM_Control_PeriodElapsedCallback()
{
    switch (Control_Method)
    {
    case (LADRC_Control_Method_OPENLOOP):
    {
        // 开环直通: 不经过观测器, 仅做输出限幅
        Out = Target_Out;

        if (Out_Max != 0.0f)
        {
            Math_Constrain(&Out, -Out_Max, Out_Max);
        }

        Pre_Out = Out;
    }
    break;

    case (LADRC_Control_Method_OMEGA):
    {
        // 速度环: 一阶LADRC
        Target = Target_Omega;
        Now = Now_Omega;

        TIM_Adjust_PeriodElapsedCallback();
    }
    break;

    case (LADRC_Control_Method_ANGLE):
    {
        // 角度环: 二阶LADRC, 角速度由观测器z2给出
        Target = Target_Angle;
        Now = Now_Angle;

        TIM_Adjust_PeriodElapsedCallback();
    }
    break;

    default:
    {
        Out = 0.0f;
        Pre_Out = 0.0f;
    }
    break;
    }
}

/************************ COPYRIGHT(C) USTC-ROBOWALKER **************************/
