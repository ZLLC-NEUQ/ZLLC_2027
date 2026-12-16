/**
 * @file gimbal_urdf_model.cpp
 * @author ZLLC 2027
 * @brief 云台串联链URDF参数(占位模型)
 * @version V0.1
 * @date 2026-12-06
 *
 * 占位模型仅用于验证递推与接线, 数值为估计值, 不代表真实结构:
 * - 基座系: x前, y左, z上
 * - joint0 yaw      : 绕z, 质心在转轴上
 * - joint1 大pitch  : 绕y, 臂长0.12m
 * - joint2 小pitch  : 绕y, 臂长0.10m
 *
 * 真实参数应由URDF导出脚本生成后整体替换本文件。
 *
 * @copyright ZLLC 2027
 *
 */

/* Includes ------------------------------------------------------------------*/

#include "gimbal_urdf_model.h"

/* Variables -----------------------------------------------------------------*/

const Struct_URDF_Link Gimbal_URDF_Model[GIMBAL_URDF_JOINT_NUM] =
{
    {   // joint0: yaw, 绕z轴
        {0.0f, 0.0f, 0.0f},                         // xyz: 父->子零位平移
        {1.0f, 0.0f, 0.0f,                          // R: 行主序固定旋转
         0.0f, 1.0f, 0.0f,
         0.0f, 0.0f, 1.0f},
        {0.0f, 0.0f, 1.0f},                         // axis: 关节轴(子连杆零位系)
        -3.14159265f, 3.14159265f,                  // q_min, q_max
        0.60f,                                      // mass
        {0.0f, 0.0f, 0.06f},                        // com: 质心在转轴上
        {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f}        // I: 重力项不使用
    },
    {   // joint1: 大pitch, 绕y轴
        {0.0f, 0.0f, 0.16f},                        // xyz: yaw连杆顶端
        {1.0f, 0.0f, 0.0f,
         0.0f, 1.0f, 0.0f,
         0.0f, 0.0f, 1.0f},
        {0.0f, 1.0f, 0.0f},
        -1.80f, 0.40f,
        0.50f,
        {0.06f, 0.0f, 0.0f},                        // com: 臂长一半
        {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f}
    },
    {   // joint2: 小pitch, 绕y轴
        {0.12f, 0.0f, 0.0f},                        // xyz: 大pitch连杆末端
        {1.0f, 0.0f, 0.0f,
         0.0f, 1.0f, 0.0f,
         0.0f, 0.0f, 1.0f},
        {0.0f, 1.0f, 0.0f},
        -0.60f, 0.30f,
        0.80f,
        {0.05f, 0.0f, 0.0f},                        // com: 含负载等效质量
        {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f}
    },
};

/************************ COPYRIGHT(C) USTC-ROBOWALKER **************************/
