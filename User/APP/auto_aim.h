/**
  * @file       auto_aim.h
  * @brief      自瞄误差接口声明
  * @note       提供视觉误差、激活状态和增量累计接口。
  */
#ifndef AUTO_AIM_H
#define AUTO_AIM_H

#include "robot_param.h"

#include <stdint.h>

#define AIM_INIT_TIME     500U
#define AUTO_AIM_TIMEOUT  2000U
#define AUTO_AIM_TIME     1U
#define AUTO_AIM_UDEG_TO_RAD (PI / 180000000.0f)

/* 自瞄补偿标定参数：由参数层提供默认值，auto_aim 模块只负责视觉数据处理。 */
#ifndef AUTO_AIM_YAW_OFFSET_RAD
#define AUTO_AIM_YAW_OFFSET_RAD 0.0f
#endif
#ifndef AUTO_AIM_PITCH_OFFSET_RAD
#define AUTO_AIM_PITCH_OFFSET_RAD 0.0f
#endif

typedef struct
{
    uint8_t online;
    uint32_t last_fdb;
    int32_t delta_yaw_udeg;
    int32_t delta_pitch_udeg;
    uint16_t status;
    uint64_t ts_us;
    float yaw_offset;
    float pitch_offset;
} auto_aim_t;

typedef struct
{
    float yaw_err_rad;
    float pitch_err_rad;
} auto_aim_error_t;

extern auto_aim_t aim;

void auto_aim_task(void *pvParameters);
void auto_aim_apply_delta_udeg(int32_t dyaw_udeg,
                               int32_t dpitch_udeg,
                               uint16_t status,
                               uint64_t ts_us);

float auto_aim_get_yaw_err_rad(void);
float auto_aim_get_pitch_err_rad(void);
/** @brief 视觉数据是否在线（接收超时判断）。 */
uint8_t auto_aim_is_online(void);
/** @brief 视觉数据是否在线且带有效目标。 */
uint8_t auto_aim_has_target(void);
void auto_aim_reset_delta_accum(void);

#endif
