/**
 * @file motor_identification.h
 * @brief 云台和摩擦轮单轴在线参数辨识。
 * @note 每台电机独立保存估计状态，仅由云台任务更新。
 */
#ifndef MOTOR_IDENTIFICATION_H
#define MOTOR_IDENTIFICATION_H

#include "rls_shadow.h"

/** @brief 输入力矩单位为 N·m，小 yaw 使用 GM6020 反馈电流计数。 */
typedef enum
{
    MOTOR_ID_GIMBAL,
    MOTOR_ID_SMALL_YAW,
    MOTOR_ID_ROLL,
    MOTOR_ID_FRICTION
} motor_id_type_e;

/** @brief 角速度用 rad/s，角加速度用 rad/s²，系数按反馈输入单位还原。 */
typedef struct
{
    float accel_gain;  /**< 输入/角加速度，力矩输入时为惯量 kg·m²。 */
    float speed_gain;  /**< 输入/角速度，力矩输入时为黏性阻尼。 */
    float friction;    /**< 平滑库仑摩擦幅值。 */
    float gravity_cos; /**< 横滚重力余弦项，N·m。 */
    float gravity_sin; /**< 横滚重力正弦项，N·m。 */
    uint8_t valid;     /**< 已得到满足发布条件的估计。 */
} motor_id_params_t;

/** @brief 单轴积分窗口和递推最小二乘估计状态。 */
typedef struct
{
    motor_id_params_t params; /**< 最近一次通过检查的结果。 */
    RlsShadow estimator;      /**< 含接受计数、拒绝计数和最后状态码。 */
    uint32_t last_tick;       /**< 反馈帧接收时间，ms。 */
    uint32_t elapsed_ms;      /**< 当前窗口累计时长。 */
    float start_speed;        /**< 窗口起点角速度，rad/s。 */
    float last[5];            /**< 输入、速度、摩擦方向、余弦、正弦。 */
    float integral[5];        /**< 同一窗口的梯形积分。 */
    uint8_t started;          /**< 已有连续采样起点。 */
    uint8_t moving_to_steady; /**< 摩擦轮变速后允许采一窗稳速数据。 */
} motor_identification_t;

/** @brief 输入同帧接收时间（ms）、角速度（rad/s）、力矩或电流计数、轴角（rad）。 */
void motor_identification_update(motor_identification_t *id, motor_id_type_e type,
                                 uint32_t tick_ms, float speed, float input, float angle);

#endif
