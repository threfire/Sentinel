/**
  * @file       auto_aim.c
  * @brief      自瞄误差缓存与视觉数据接口
  * @note       接收视觉 yaw/pitch 偏差并提供给云台控制读取。
  */
#include "auto_aim.h"

#include "FreeRTOS.h"
#include "cmsis_os.h"
#include "robot_param.h"
#include "stm32h7xx_hal.h"
#include "task.h"

#include <stdbool.h>
#include <stddef.h>

auto_aim_t aim;

static auto_aim_error_t s_auto_aim_error = {0};

static void auto_aim_init(auto_aim_t *aim_obj);
static void auto_aim_set(auto_aim_t *aim_obj);

static void auto_aim_clear_error(void)
{
    taskENTER_CRITICAL();
    s_auto_aim_error.yaw_err_rad = 0.0f;
    s_auto_aim_error.pitch_err_rad = 0.0f;
    taskEXIT_CRITICAL();
}

/**
  * @brief          获取视觉 yaw 误差
  * @retval         yaw 误差，单位 rad
  */
float auto_aim_get_yaw_err_rad(void)
{
    float err;

    taskENTER_CRITICAL();
    err = s_auto_aim_error.yaw_err_rad;
    taskEXIT_CRITICAL();

    return err;
}

/**
  * @brief          获取视觉 pitch 误差
  * @retval         pitch 误差，单位 rad
  */
float auto_aim_get_pitch_err_rad(void)
{
    float err;

    taskENTER_CRITICAL();
    err = s_auto_aim_error.pitch_err_rad;
    taskEXIT_CRITICAL();

    return err;
}

/**
  * @brief          视觉数据在线状态（只看数据，不判断模式/行为）
  * @retval         1: 在线，0: 超时或未收到
  */
uint8_t auto_aim_is_online(void)
{
    uint8_t online;

    taskENTER_CRITICAL();
    online = (uint8_t)((aim.online != 0U) &&
                       (HAL_GetTick() - aim.last_fdb <= AUTO_AIM_TIMEOUT));
    taskEXIT_CRITICAL();

    return online;
}

/**
  * @brief          视觉是否在线且带有效目标
  * @retval         1: 有效目标，0: 无数据/超时/无有效目标
  */
uint8_t auto_aim_has_target(void)
{
    uint8_t has_target;

    taskENTER_CRITICAL();
    has_target = (uint8_t)((aim.online != 0U) &&
                           ((aim.status & AUTO_AIM_STATUS_TARGET_VALID) != 0U) &&
                           (HAL_GetTick() - aim.last_fdb <= AUTO_AIM_TIMEOUT));
    taskEXIT_CRITICAL();

    return has_target;
}

/**
  * @brief          清空视觉误差缓存
  * @retval         none
  */
void auto_aim_reset_delta_accum(void)
{
    auto_aim_clear_error();
}

/**
  * @brief          自瞄任务入口
  * @param[in]      pvParameters: FreeRTOS 任务参数
  * @retval         none
  */
void auto_aim_task(void *pvParameters)
{
    (void)pvParameters;

    osDelay(AIM_INIT_TIME);
    auto_aim_init(&aim);

    while (1)
    {
        auto_aim_set(&aim);
        osDelay(AUTO_AIM_TIME);
    }
}

/**
  * @brief          写入视觉增量误差
  * @param[in]      dyaw_udeg: yaw 误差，单位 1e-6 deg
  * @param[in]      dpitch_udeg: pitch 误差，单位 1e-6 deg
  * @param[in]      status: 视觉状态字
  * @param[in]      ts_us: 视觉时间戳，单位 us
  * @retval         none
  */
void auto_aim_apply_delta_udeg(int32_t dyaw_udeg,
                               int32_t dpitch_udeg,
                               uint16_t status,
                               uint64_t ts_us)
{
    const bool no_aim_data = (status & AUTO_AIM_STATUS_TARGET_VALID) == 0U;
    const float yaw_err_rad =
        no_aim_data ? 0.0f : ((-(float)dyaw_udeg * AUTO_AIM_UDEG_TO_RAD) + aim.yaw_offset);
    const float pitch_err_rad =
        no_aim_data ? 0.0f :
        ((-(float)dpitch_udeg * AUTO_AIM_UDEG_TO_RAD) +
         aim.pitch_offset);

    taskENTER_CRITICAL();
    s_auto_aim_error.yaw_err_rad = yaw_err_rad;
    s_auto_aim_error.pitch_err_rad = pitch_err_rad;
    aim.delta_yaw_udeg = dyaw_udeg;
    aim.delta_pitch_udeg = dpitch_udeg;
    aim.status = status;
    aim.ts_us = ts_us;
    aim.online = 1U;
    aim.last_fdb = HAL_GetTick();
    taskEXIT_CRITICAL();
}

static void auto_aim_init(auto_aim_t *aim_obj)
{
    if (aim_obj == NULL)
    {
        return;
    }

    aim_obj->online = 0U;
    aim_obj->last_fdb = 0U;
    aim_obj->delta_yaw_udeg = 0;
    aim_obj->delta_pitch_udeg = 0;
    aim_obj->status = 0U;
    aim_obj->ts_us = 0ULL;
    aim_obj->yaw_offset = AUTO_AIM_YAW_OFFSET_RAD;
    aim_obj->pitch_offset = AUTO_AIM_PITCH_OFFSET_RAD;
    auto_aim_clear_error();
}

static void auto_aim_set(auto_aim_t *aim_obj)
{
    if (aim_obj == NULL)
    {
        return;
    }

    taskENTER_CRITICAL();
    if (HAL_GetTick() - aim_obj->last_fdb > AUTO_AIM_TIMEOUT)
    {
        aim_obj->online = 0U;
        aim_obj->status = 0U;
        s_auto_aim_error.yaw_err_rad = 0.0f;
        s_auto_aim_error.pitch_err_rad = 0.0f;
    }
    taskEXIT_CRITICAL();
}
