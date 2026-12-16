/**
 * @file gimbal_urdf_model.h
 * @author ZLLC 2027
 * @brief 云台串联链URDF参数(占位模型, 待真实URDF替换)
 * @version V0.1
 * @date 2026-12-06
 *
 * @copyright ZLLC 2027
 *
 */

#ifndef GIMBAL_URDF_MODEL_H
#define GIMBAL_URDF_MODEL_H

/* Includes ------------------------------------------------------------------*/

#include "alg_serial_dynamics.h"

/* Exported macros -----------------------------------------------------------*/

#define GIMBAL_URDF_JOINT_NUM 3U

/* Exported variables --------------------------------------------------------*/

extern const Struct_URDF_Link Gimbal_URDF_Model[GIMBAL_URDF_JOINT_NUM];

#endif
