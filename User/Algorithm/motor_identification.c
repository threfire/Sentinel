/**
 * @file motor_identification.c
 * @brief 对旋转轴动力学方程做窗口积分，在线估计惯量、阻尼和摩擦。
 * @note 采用 LYHrmer/gimbal-lqr-eso 的 rls_shadow，仅更新观察值。
 */
#include "motor_identification.h"
#include <math.h>
#include <string.h>

/** @brief 相邻窗口共用端点，小 yaw 延长窗口以降低整数 rpm 量化影响。 */
#define MOTOR_ID_WINDOW_MS 20U
#define SMALL_YAW_ID_WINDOW_MS 200U

/** @brief 每段辨识保留启动和换向信息，避免匀速运行冲淡加速度样本。 */
static const RlsShadowConfig motor_id_config = {
    .dimension = 3U,
    .forgetting_factor = 1.0f,
    .covariance_initial = 1000.0f,
    .covariance_max = 2000.0f,
    .innovation_limit = 20.0f,
    .theta_min = {-100.0f, -100.0f, -100.0f, -20.0f, -20.0f},
    .theta_max = { 100.0f,  100.0f,  100.0f,  20.0f,  20.0f}
};

/** @brief 检查各参数方向的信息量和物理符号，保留最近一组有效结果。 */
static void motor_id_publish(motor_identification_t *id, float input_scale,
                             float speed_scale, float accel_scale)
{
    const RlsShadow *rls = &id->estimator;
    uint32_t i;

    if (rls->accepted_count < 12U || rls->theta[0] <= 0.0f ||
        rls->theta[1] < 0.0f || rls->theta[2] < 0.0f) return;

    /* 逆信息矩阵各对角项均降至初值的 1/10，才发布可独立估计的系数。 */
    for (i = 0U; i < rls->config.dimension; i++)
    {
        if (rls->p[i * RLS_SHADOW_MAX_DIM + i] > 0.1f * rls->config.covariance_initial) return;
    }
    id->params.accel_gain = rls->theta[0] * input_scale / accel_scale;
    id->params.speed_gain = rls->theta[1] * input_scale / speed_scale;
    id->params.friction = rls->theta[2] * input_scale;
    id->params.gravity_cos = rls->theta[3] * input_scale;
    id->params.gravity_sin = rls->theta[4] * input_scale;
    id->params.valid = 1U;
}

void motor_identification_update(motor_identification_t *id, motor_id_type_e type,
                                 uint32_t tick_ms, float speed, float input, float angle)
{
    const uint8_t wheel = (type == MOTOR_ID_FRICTION);
    const float speed_scale = wheel ? 1000.0f : 1.0f;
    const float accel_scale = wheel ? 2000.0f : 10.0f;
    const float input_scale = wheel ? 0.05f : (type == MOTOR_ID_SMALL_YAW ? 1000.0f : 1.0f);
    float sample[5] = {input, speed, 0.0f, 0.0f, 0.0f};
    float phi[5], y, inv_ms;
    uint32_t dt, i;
    uint8_t dynamic;

    if (id == NULL) return;
    if (!isfinite(speed) || !isfinite(input) || !isfinite(angle))
    {
        id->started = 0U;
        return;
    }
    if (!id->estimator.initialized)
    {
        RlsShadowConfig config = motor_id_config;
        if (type == MOTOR_ID_ROLL) config.dimension = 5U;
        if (rls_shadow_init(&id->estimator, &config) != RLS_SHADOW_OK) return;
    }
    dt = tick_ms - id->last_tick;
    if (id->started && dt == 0U) return;
    id->last_tick = tick_ms;
    sample[2] = tanhf(speed / (wheel ? 10.0f : 0.15f));
    if (type == MOTOR_ID_ROLL)
    {
        sample[3] = cosf(angle);
        sample[4] = sinf(angle);
    }
    /* 丢帧或暂停后重新起窗，避免跨中断区间求速度差。 */
    if (!id->started || dt > 3U)
    {
        id->started = 1U;
        id->moving_to_steady = 0U;
        id->start_speed = speed;
        id->elapsed_ms = 0U;
        memset(id->integral, 0, sizeof(id->integral));
        memcpy(id->last, sample, sizeof(sample));
        return;
    }
    for (i = 0U; i < id->estimator.config.dimension; i++)
    {
        id->integral[i] += 0.5f * (id->last[i] + sample[i]) * (float)dt;
        id->last[i] = sample[i];
    }
    id->elapsed_ms += dt;
    if (id->elapsed_ms < (type == MOTOR_ID_SMALL_YAW ? SMALL_YAW_ID_WINDOW_MS : MOTOR_ID_WINDOW_MS)) return;

    /* 输入与各项使用同一时长的平均值，速度差除以秒数得到角加速度。 */
    inv_ms = 1.0f / (float)id->elapsed_ms;
    y = id->integral[0] * inv_ms / input_scale;
    phi[0] = (speed - id->start_speed) * 1000.0f * inv_ms / accel_scale;
    phi[1] = id->integral[1] * inv_ms / speed_scale;
    for (i = 2U; i < id->estimator.config.dimension; i++) phi[i] = id->integral[i] * inv_ms;
    id->elapsed_ms = 0U;
    id->start_speed = speed;
    memset(id->integral, 0, sizeof(id->integral));

    /* 摩擦轮从变速转到稳速时保留一窗，用于分离摩擦和惯量。 */
    dynamic = fabsf(phi[0]) > 0.01f;
    if (rls_shadow_update(&id->estimator, phi, y, !wheel || fabsf(phi[0]) <= 10.0f,
                          dynamic || id->moving_to_steady) == RLS_SHADOW_OK)
    {
        motor_id_publish(id, input_scale, speed_scale, accel_scale);
    }
    id->moving_to_steady = wheel && dynamic && fabsf(phi[0]) <= 10.0f;
}
