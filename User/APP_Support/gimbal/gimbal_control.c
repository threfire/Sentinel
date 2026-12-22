/**
  * @file       gimbal_control.c
  * @brief      大 yaw、小 yaw、pitch、roll 四轴云台控制
  * @note       按模式、过渡、反馈、目标、控制和发送阶段组织四轴数据流。
  */
#include "gimbal_control.h"
#include "gimbal_behaviour.h"
#include "imu_interface.h"
#include "bsp_fdcan.h"
#include "detect_task.h"
#include "robot_param.h"
#include "user_lib.h"
#include "FreeRTOS.h"
#include "task.h"
#include <math.h>
#include <string.h>

#if (ROBOT_GIMBAL == ROBOT_GIMBAL_YAW_PITCH_DIRECT)

float yaw_can_set_current = 0.0f;
float pitch_can_set_current = 0.0f;
int16_t shoot_can_set_current = 0;
volatile uint8_t gimbal_identification_enable = 0U;
motor_identification_t gimbal_identification[4];

typedef enum
{
    PITCH_GRAVITY_CALIB_IDLE = 0,
    PITCH_GRAVITY_CALIB_SCAN,
    PITCH_GRAVITY_CALIB_BLEND,
} pitch_gravity_calib_state_e;

typedef struct
{
    pitch_gravity_calib_state_e state;
    float target_rad;
    float lower_rad;
    float upper_rad;
    float angle_sum[PITCH_GRAVITY_CALIB_PASS_COUNT][PITCH_GRAVITY_CALIB_MAX_POINTS];
    float torque_sum[PITCH_GRAVITY_CALIB_PASS_COUNT][PITCH_GRAVITY_CALIB_MAX_POINTS];
    float torque_square_sum[PITCH_GRAVITY_CALIB_PASS_COUNT][PITCH_GRAVITY_CALIB_MAX_POINTS];
    float speed_sum[PITCH_GRAVITY_CALIB_PASS_COUNT][PITCH_GRAVITY_CALIB_MAX_POINTS];
    float target_angle_sum[PITCH_GRAVITY_CALIB_PASS_COUNT][PITCH_GRAVITY_CALIB_MAX_POINTS];
    float position_error_sum[PITCH_GRAVITY_CALIB_PASS_COUNT][PITCH_GRAVITY_CALIB_MAX_POINTS];
    float pid_torque_sum[PITCH_GRAVITY_CALIB_PASS_COUNT][PITCH_GRAVITY_CALIB_MAX_POINTS];
    float static_friction_torque_sum[PITCH_GRAVITY_CALIB_PASS_COUNT][PITCH_GRAVITY_CALIB_MAX_POINTS];
    float feedforward_torque_sum[PITCH_GRAVITY_CALIB_PASS_COUNT][PITCH_GRAVITY_CALIB_MAX_POINTS];
    float command_torque_sum[PITCH_GRAVITY_CALIB_PASS_COUNT][PITCH_GRAVITY_CALIB_MAX_POINTS];
    float start_torque_table[PITCH_GRAVITY_CALIB_MAX_POINTS];
    float target_angle_table[PITCH_GRAVITY_CALIB_MAX_POINTS];
    float target_torque_table[PITCH_GRAVITY_CALIB_MAX_POINTS];
    uint16_t sample_count[PITCH_GRAVITY_CALIB_PASS_COUNT][PITCH_GRAVITY_CALIB_MAX_POINTS];
    uint8_t rls_pair_updated[(2U * PITCH_GRAVITY_CALIB_CYCLE_COUNT)][PITCH_GRAVITY_CALIB_MAX_POINTS];
    uint32_t scan_start_tick;
    uint32_t blend_start_tick;
    uint32_t last_feedback_tick;
    uint16_t point_count;
    uint16_t point_index;
    uint16_t rls_last_index[(2U * PITCH_GRAVITY_CALIB_CYCLE_COUNT)];
    uint8_t pass;
    uint8_t preposition;
    uint8_t rls_last_index_valid[(2U * PITCH_GRAVITY_CALIB_CYCLE_COUNT)];
} pitch_gravity_calib_t;

static pitch_gravity_calib_t pitch_gravity_calib;

typedef enum
{
    GIMBAL_MIT_WAIT_DISABLE = 0,
    GIMBAL_MIT_WAIT_FEEDBACK,
    GIMBAL_MIT_READY,
} gimbal_mit_state_e;

typedef struct
{
    uint32_t state_tick;
    uint32_t feedback_tick_before_enable;
    gimbal_mit_state_e state;
} gimbal_mit_lifecycle_t;

static gimbal_mit_lifecycle_t gimbal_mit_lifecycle[3];

static const uint8_t gimbal_mit_index[3] =
{
    GIMBAL_YAW_MIT_INDEX,
    GIMBAL_PITCH_MIT_INDEX,
    GIMBAL_ROLL_MIT_INDEX,
};

static const uint16_t gimbal_mit_can_id[3] =
{
    DM_BIG_YAW_CAN_ID,
    DM_PIT_CAN_ID,
    DM_ROLL_CAN_ID,
};

static FDCAN_HandleTypeDef *const gimbal_mit_can[3] =
{
    &hfdcan1,
    &hfdcan2,
    &hfdcan2,
};

static void gimbal_mit_rearm_start(uint8_t index, uint32_t now)
{
    gimbal_mit_lifecycle_t *motor;

    if (index >= 3U)
    {
        return;
    }

    motor = &gimbal_mit_lifecycle[index];
    Motor_DISABLE(gimbal_mit_can[index], gimbal_mit_can_id[index]);
    motor->state = GIMBAL_MIT_WAIT_DISABLE;
    motor->state_tick = now;
}

static void gimbal_mit_lifecycle_update(void)
{
    const uint32_t now = HAL_GetTick();

    for (uint8_t i = 0U; i < 3U; i++)
    {
        gimbal_mit_lifecycle_t *motor = &gimbal_mit_lifecycle[i];
        const MITMeasure_t *measure = &MIT_MOTOR_MEASURE[gimbal_mit_index[i]];
        const uint32_t feedback_tick = measure->fdb.last_fdb_time;

        if (motor->state == GIMBAL_MIT_WAIT_DISABLE)
        {
            if ((uint32_t)(now - motor->state_tick) >= GIMBAL_MIT_DISABLE_SETTLE_MS)
            {
                motor->feedback_tick_before_enable = feedback_tick;
                Motor_ENABLE(gimbal_mit_can[i], gimbal_mit_can_id[i]);
                motor->state = GIMBAL_MIT_WAIT_FEEDBACK;
                motor->state_tick = now;
            }
        }
        else if (motor->state == GIMBAL_MIT_WAIT_FEEDBACK)
        {
            if (feedback_tick != 0U && feedback_tick != motor->feedback_tick_before_enable &&
                (uint32_t)(now - feedback_tick) <= GIMBAL_MIT_FEEDBACK_TIMEOUT_MS)
            {
                motor->state = GIMBAL_MIT_READY;
            }
            else if ((uint32_t)(now - motor->state_tick) >= GIMBAL_MIT_ENABLE_TIMEOUT_MS)
            {
                gimbal_mit_rearm_start(i, now);
            }
        }
        else if (motor->state == GIMBAL_MIT_READY &&
                 (feedback_tick == 0U || (uint32_t)(now - feedback_tick) > GIMBAL_MIT_FEEDBACK_TIMEOUT_MS))
        {
            gimbal_mit_rearm_start(i, now);
        }
    }
}

static uint8_t gimbal_mit_lifecycle_ready(gimbal_axis_e axis)
{
    uint8_t index;
    if (axis == GIMBAL_AXIS_YAW)
    {
        index = 0U;
    }
    else if (axis == GIMBAL_AXIS_PITCH)
    {
        index = 1U;
    }
    else if (axis == GIMBAL_AXIS_ROLL)
    {
        index = 2U;
    }
    else
    {
        return 0U;
    }
    return (uint8_t)(gimbal_mit_lifecycle[index].state == GIMBAL_MIT_READY);
}

static void pitch_gravity_calib_trace_capture(gravity_comp_t *comp, uint8_t success,
                                              gravity_comp_calib_failure_e fail_reason,
                                              uint16_t table_count)
{
    uint8_t pass;
    uint16_t i;
    uint16_t trace_pass_count = success != 0U ? PITCH_GRAVITY_CALIB_PASS_COUNT :
        (uint16_t)pitch_gravity_calib.pass + 1U;

    if (comp == 0 || pitch_gravity_calib.point_count < 3U ||
        pitch_gravity_calib.point_count > GRAVITY_COMP_TABLE_MAX_POINTS ||
        gravity_comp_calib_trace_save_pending() != 0U)
    {
        return;
    }

    memset(&comp->calib_trace, 0, sizeof(comp->calib_trace));
    comp->calib_trace.pass_count = trace_pass_count;
    comp->calib_trace.point_count = pitch_gravity_calib.point_count;
    comp->calib_trace.table_count = success != 0U ? table_count : 0U;
    comp->calib_trace.rls_sample_count = comp->rls_sample_count;
    comp->calib_trace.calib_success = success;
    comp->calib_trace.fail_reason = (uint8_t)fail_reason;
    comp->calib_trace.scan_duration_ms = HAL_GetTick() - pitch_gravity_calib.scan_start_tick;
    comp->calib_trace.lower_angle_rad = pitch_gravity_calib.lower_rad;
    comp->calib_trace.upper_angle_rad = pitch_gravity_calib.upper_rad;
    comp->calib_trace.fit_a = success != 0U ? comp->fit_a : comp->rls_a;
    comp->calib_trace.fit_b = success != 0U ? comp->fit_b : comp->rls_b;
    comp->calib_trace.fit_c = success != 0U ? comp->fit_c : comp->rls_c;
    if (!isfinite(comp->calib_trace.fit_a)) comp->calib_trace.fit_a = 0.0f;
    if (!isfinite(comp->calib_trace.fit_b)) comp->calib_trace.fit_b = 0.0f;
    if (!isfinite(comp->calib_trace.fit_c)) comp->calib_trace.fit_c = 0.0f;
    comp->calib_trace.residual_rms_nm = isfinite(comp->calib_residual_rms_nm) ?
        comp->calib_residual_rms_nm : 0.0f;
    comp->calib_trace.direction_torque_spread_rms_nm =
        isfinite(comp->calib_direction_torque_spread_rms_nm) ?
        comp->calib_direction_torque_spread_rms_nm : 0.0f;
    comp->calib_trace.scan_speed_delta_rad_s = isfinite(comp->calib_scan_speed_delta_rad_s) ?
        comp->calib_scan_speed_delta_rad_s : 0.0f;

    for (i = 0U; i < comp->calib_trace.table_count; i++)
    {
        comp->calib_trace.table_angle_rad[i] = pitch_gravity_calib.target_angle_table[i];
        comp->calib_trace.table_torque_nm[i] = pitch_gravity_calib.target_torque_table[i];
    }

    for (pass = 0U; pass < trace_pass_count; pass++)
    {
        for (i = 0U; i < pitch_gravity_calib.point_count; i++)
        {
            gravity_comp_calib_trace_point_t *trace_point = &comp->calib_trace.pass[pass][i];
            const uint16_t sample_count = pitch_gravity_calib.sample_count[pass][i];

            trace_point->sample_count = sample_count;
            if (sample_count > 0U)
            {
                const float inverse_count = 1.0f / (float)sample_count;
                const float torque_mean = pitch_gravity_calib.torque_sum[pass][i] * inverse_count;
                float variance = pitch_gravity_calib.torque_square_sum[pass][i] * inverse_count -
                                 torque_mean * torque_mean;
                if (variance < 0.0f) variance = 0.0f;
                trace_point->angle_rad = pitch_gravity_calib.angle_sum[pass][i] * inverse_count;
                trace_point->torque_nm = torque_mean;
                trace_point->speed_rad_s = pitch_gravity_calib.speed_sum[pass][i] * inverse_count;
                trace_point->torque_stddev_nm = sqrtf(variance);
                trace_point->target_angle_rad = pitch_gravity_calib.target_angle_sum[pass][i] * inverse_count;
                trace_point->position_error_rad = pitch_gravity_calib.position_error_sum[pass][i] * inverse_count;
                trace_point->pid_torque_nm = pitch_gravity_calib.pid_torque_sum[pass][i] * inverse_count;
                trace_point->static_friction_torque_nm =
                    pitch_gravity_calib.static_friction_torque_sum[pass][i] * inverse_count;
                trace_point->feedforward_torque_nm =
                    pitch_gravity_calib.feedforward_torque_sum[pass][i] * inverse_count;
                trace_point->command_torque_nm =
                    pitch_gravity_calib.command_torque_sum[pass][i] * inverse_count;
            }
        }
    }
    (void)gravity_comp_calib_trace_request_save(comp);
}

/** @brief 放弃当前 pitch 重力补偿标定并清除使能开关。 */
static void pitch_gravity_calib_abort(gravity_comp_t *comp, uint8_t success,
                                      gravity_comp_calib_failure_e fail_reason)
{
    if (success == 0U && pitch_gravity_calib.state == PITCH_GRAVITY_CALIB_SCAN)
    {
        pitch_gravity_calib_trace_capture(comp, 0U, fail_reason, 0U);
    }
    memset(&pitch_gravity_calib, 0, sizeof(pitch_gravity_calib));
    comp->calib_enable = 0U;
    comp->calib_success = success;
    comp->calib_fail_reason = (uint8_t)fail_reason;
}

static float pitch_gravity_calib_point(uint16_t index)
{
    return pitch_gravity_calib.lower_rad +
        (pitch_gravity_calib.upper_rad - pitch_gravity_calib.lower_rad) *
        (float)index / (float)(pitch_gravity_calib.point_count - 1U);
}

static uint8_t pitch_gravity_calib_finish(gimbal_control_t *control)
{
    gravity_comp_t *comp = &control->gimbal_pitch_gravity_comp;
    float direction_spread_sum = 0.0f;
    float speed_spread_sum = 0.0f;
    float max_torque = 0.0f;
    float pass_speed_sum[PITCH_GRAVITY_CALIB_PASS_COUNT] = {0.0f};
    uint32_t pass_sample_total[PITCH_GRAVITY_CALIB_PASS_COUNT] = {0U};
    float slow_speed_mean;
    float fast_speed_mean;
    float slow_speed_sum = 0.0f;
    float fast_speed_sum = 0.0f;
    uint16_t valid_count = 0U;
    uint16_t table_count = 0U;
    uint16_t duplicate_count = 1U;
    uint16_t i;

    for (i = 0U; i < pitch_gravity_calib.point_count; i++)
    {
        float torque[PITCH_GRAVITY_CALIB_PASS_COUNT];
        float slow_torque_sum = 0.0f;
        float fast_torque_sum = 0.0f;
        float angle_sum = 0.0f;
        uint8_t pass;
        for (pass = 0U; pass < PITCH_GRAVITY_CALIB_PASS_COUNT; pass++)
        {
            if (pitch_gravity_calib.sample_count[pass][i] < PITCH_GRAVITY_CALIB_MIN_SAMPLES_PER_BIN) break;
            torque[pass] = pitch_gravity_calib.torque_sum[pass][i] /
                           (float)pitch_gravity_calib.sample_count[pass][i];
            angle_sum += pitch_gravity_calib.angle_sum[pass][i] /
                         (float)pitch_gravity_calib.sample_count[pass][i];
            if ((pass % 4U) < 2U)
            {
                slow_torque_sum += torque[pass];
            }
            else
            {
                fast_torque_sum += torque[pass];
            }
        }
        if (pass != PITCH_GRAVITY_CALIB_PASS_COUNT) continue;

        {
            const float pair_count = (float)(2U * PITCH_GRAVITY_CALIB_CYCLE_COUNT);
            const float slow_mean = slow_torque_sum / pair_count;
            const float fast_mean = fast_torque_sum / pair_count;
            const float angle = angle_sum / (float)PITCH_GRAVITY_CALIB_PASS_COUNT;
            const float torque_mean = 0.5f * (slow_mean + fast_mean);
            if (!isfinite(angle) || !isfinite(torque_mean) ||
                fabsf(torque_mean) > comp->output_limit)
            {
                comp->calib_fail_reason = GRAVITY_COMP_CALIB_FAILURE_TORQUE_LIMIT;
                return 0U;
            }
            for (pass = 0U; pass < PITCH_GRAVITY_CALIB_PASS_COUNT; pass += 2U)
            {
                const float direction_delta = torque[pass] - torque[pass + 1U];
                direction_spread_sum += direction_delta * direction_delta;
            }
            speed_spread_sum += (slow_mean - fast_mean) * (slow_mean - fast_mean);
            pitch_gravity_calib.target_angle_table[valid_count] = angle;
            pitch_gravity_calib.target_torque_table[valid_count] = torque_mean;
            if (fabsf(torque_mean) > max_torque) max_torque = fabsf(torque_mean);
            valid_count++;
        }
    }

    if (valid_count < 3U)
    {
        comp->calib_fail_reason = GRAVITY_COMP_CALIB_FAILURE_INSUFFICIENT_DATA;
        return 0U;
    }

    for (uint8_t pass = 0U; pass < PITCH_GRAVITY_CALIB_PASS_COUNT; pass++)
    {
        for (i = 0U; i < pitch_gravity_calib.point_count; i++)
        {
            pass_speed_sum[pass] += pitch_gravity_calib.speed_sum[pass][i];
            pass_sample_total[pass] += pitch_gravity_calib.sample_count[pass][i];
        }
        if (pass_sample_total[pass] == 0U)
        {
            comp->calib_fail_reason = GRAVITY_COMP_CALIB_FAILURE_INSUFFICIENT_DATA;
            return 0U;
        }
        if ((pass % 4U) < 2U)
        {
            slow_speed_sum += pass_speed_sum[pass] / (float)pass_sample_total[pass];
        }
        else
        {
            fast_speed_sum += pass_speed_sum[pass] / (float)pass_sample_total[pass];
        }
    }
    slow_speed_mean = slow_speed_sum / (float)(2U * PITCH_GRAVITY_CALIB_CYCLE_COUNT);
    fast_speed_mean = fast_speed_sum / (float)(2U * PITCH_GRAVITY_CALIB_CYCLE_COUNT);
    comp->calib_scan_speed_delta_rad_s = fast_speed_mean - slow_speed_mean;
    if (comp->calib_scan_speed_delta_rad_s < PITCH_GRAVITY_CALIB_MIN_SPEED_DELTA_RAD_S)
    {
        comp->calib_fail_reason = GRAVITY_COMP_CALIB_FAILURE_RESIDUAL;
        return 0U;
    }

    comp->calib_direction_torque_spread_rms_nm =
        sqrtf(direction_spread_sum /
              ((float)valid_count * (float)(2U * PITCH_GRAVITY_CALIB_CYCLE_COUNT)));
    comp->calib_residual_rms_nm = sqrtf(speed_spread_sum / (float)valid_count);
    if (comp->calib_residual_rms_nm > PITCH_GRAVITY_CALIB_SPEED_CONSISTENCY_LIMIT_NM)
    {
        comp->calib_fail_reason = GRAVITY_COMP_CALIB_FAILURE_RESIDUAL;
        return 0U;
    }

    for (i = 1U; i < valid_count; i++)
    {
        const float angle = pitch_gravity_calib.target_angle_table[i];
        const float torque = pitch_gravity_calib.target_torque_table[i];
        uint16_t j = i;
        while (j > 0U && pitch_gravity_calib.target_angle_table[j - 1U] > angle)
        {
            pitch_gravity_calib.target_angle_table[j] = pitch_gravity_calib.target_angle_table[j - 1U];
            pitch_gravity_calib.target_torque_table[j] = pitch_gravity_calib.target_torque_table[j - 1U];
            j--;
        }
        pitch_gravity_calib.target_angle_table[j] = angle;
        pitch_gravity_calib.target_torque_table[j] = torque;
    }

    for (i = 0U; i < valid_count; i++)
    {
        const float angle = pitch_gravity_calib.target_angle_table[i];
        const float torque = pitch_gravity_calib.target_torque_table[i];
        if (table_count > 0U && angle - pitch_gravity_calib.target_angle_table[table_count - 1U] < 0.001f)
        {
            duplicate_count++;
            pitch_gravity_calib.target_torque_table[table_count - 1U] +=
                (torque - pitch_gravity_calib.target_torque_table[table_count - 1U]) / (float)duplicate_count;
            pitch_gravity_calib.target_angle_table[table_count - 1U] +=
                (angle - pitch_gravity_calib.target_angle_table[table_count - 1U]) / (float)duplicate_count;
        }
        else
        {
            pitch_gravity_calib.target_angle_table[table_count] = angle;
            pitch_gravity_calib.target_torque_table[table_count] = torque;
            table_count++;
            duplicate_count = 1U;
        }
    }
    if (table_count < 3U)
    {
        comp->calib_fail_reason = GRAVITY_COMP_CALIB_FAILURE_INSUFFICIENT_DATA;
        return 0U;
    }

    for (i = 0U; i < table_count; i++)
    {
        pitch_gravity_calib.start_torque_table[i] =
            gravity_comp_calc_torque(comp, pitch_gravity_calib.target_angle_table[i]);
    }

    if (gravity_comp_rls_apply(comp) == 0U)
    {
        comp->calib_fail_reason = GRAVITY_COMP_CALIB_FAILURE_SINGULAR_FIT;
        return 0U;
    }

    comp->calib_torque_amplitude_nm = max_torque;
    comp->calib_torque_bias_nm = 0.0f;
    comp->table_count = table_count;
    for (i = 0U; i < table_count; i++)
    {
        comp->angle_table_rad[i] = pitch_gravity_calib.target_angle_table[i];
        comp->torque_table_nm[i] = pitch_gravity_calib.start_torque_table[i];
    }

    pitch_gravity_calib_trace_capture(comp, 1U,
        GRAVITY_COMP_CALIB_FAILURE_NONE, table_count);
    if (gravity_comp_calib_trace_save_pending() == 0U)
    {
        comp->calib_fail_reason = GRAVITY_COMP_CALIB_FAILURE_INSUFFICIENT_DATA;
        return 0U;
    }
    pitch_gravity_calib.blend_start_tick = HAL_GetTick();
    pitch_gravity_calib.state = PITCH_GRAVITY_CALIB_BLEND;
    return 1U;
}

static uint8_t pitch_gravity_calib_rls_update_bin(gravity_comp_t *comp, uint8_t pair, uint16_t index)
{
    const uint8_t first_pass = (uint8_t)(pair * 2U);
    const uint16_t first_count = pitch_gravity_calib.sample_count[first_pass][index];
    const uint16_t second_count = pitch_gravity_calib.sample_count[first_pass + 1U][index];
    float first_divisor;
    float second_divisor;
    float angle;
    float torque;

    if (pitch_gravity_calib.rls_pair_updated[pair][index] != 0U ||
        first_count < PITCH_GRAVITY_CALIB_MIN_SAMPLES_PER_BIN ||
        second_count < PITCH_GRAVITY_CALIB_MIN_SAMPLES_PER_BIN)
    {
        return 1U;
    }

    first_divisor = (float)first_count;
    second_divisor = (float)second_count;
    angle = 0.5f *
        (pitch_gravity_calib.angle_sum[first_pass][index] / first_divisor +
         pitch_gravity_calib.angle_sum[first_pass + 1U][index] / second_divisor);
    torque = 0.5f *
        (pitch_gravity_calib.torque_sum[first_pass][index] / first_divisor +
         pitch_gravity_calib.torque_sum[first_pass + 1U][index] / second_divisor);

    if (gravity_comp_rls_update(comp, angle, torque) == 0U)
    {
        return 0U;
    }
    pitch_gravity_calib.rls_pair_updated[pair][index] = 1U;
    return 1U;
}

static uint8_t pitch_gravity_calib_rls_flush(gravity_comp_t *comp, uint8_t pair)
{
    if (pitch_gravity_calib.rls_last_index_valid[pair] == 0U)
    {
        return 1U;
    }

    pitch_gravity_calib.rls_last_index_valid[pair] = 0U;
    return pitch_gravity_calib_rls_update_bin(comp, pair,
        pitch_gravity_calib.rls_last_index[pair]);
}

static uint8_t pitch_gravity_calib_collect(gimbal_motor_t *motor, gravity_comp_t *comp, uint32_t now)
{
    uint32_t feedback_tick;
    float feedback_torque;
    float speed;
    float position;
    float torque;
    float target_angle;
    float pid_torque;
    float static_friction_torque;
    float feedforward_torque;
    float command_torque;
    int feedback_state;
    uint16_t index;
    const float direction = (pitch_gravity_calib.pass & 1U) ? -1.0f : 1.0f;

    if (pitch_gravity_calib.preposition != 0U) return 0U;

    taskENTER_CRITICAL();
    feedback_tick = MIT_MOTOR_MEASURE[GIMBAL_PITCH_MIT_INDEX].fdb.last_fdb_time;
    feedback_torque = MIT_MOTOR_MEASURE[GIMBAL_PITCH_MIT_INDEX].fdb.tor;
    feedback_state = MIT_MOTOR_MEASURE[GIMBAL_PITCH_MIT_INDEX].fdb.state;
    taskEXIT_CRITICAL();
    if (feedback_state != 1 || feedback_tick == pitch_gravity_calib.last_feedback_tick ||
        (uint32_t)(now - feedback_tick) > GIMBAL_MIT_FEEDBACK_TIMEOUT_MS)
        return 0U;
    pitch_gravity_calib.last_feedback_tick = feedback_tick;

    speed = motor->relative_speed;
    position = motor->relative_angle;
    if (!isfinite(speed) || !isfinite(position) || !isfinite(feedback_torque) ||
        direction * speed < PITCH_GRAVITY_CALIB_MIN_MOVING_SPEED_RAD_S ||
        fabsf(speed) > PITCH_GRAVITY_CALIB_MAX_MOVING_SPEED_RAD_S ||
        position < pitch_gravity_calib.lower_rad || position > pitch_gravity_calib.upper_rad)
        return 0U;

    torque = PITCH_FEEDBACK_SIGN * feedback_torque;
    target_angle = motor->relative_angle_set;
    pid_torque = motor->pid_torque;
    static_friction_torque = motor->static_friction_comp;
    feedforward_torque = motor->ff_torque;
    command_torque = motor->given_current;
    if (!isfinite(torque) || !isfinite(target_angle) || !isfinite(pid_torque) ||
        !isfinite(static_friction_torque) || !isfinite(feedforward_torque) ||
        !isfinite(command_torque))
    {
        return 0U;
    }

    index = (uint16_t)(((position - pitch_gravity_calib.lower_rad) /
        (pitch_gravity_calib.upper_rad - pitch_gravity_calib.lower_rad)) *
        (float)(pitch_gravity_calib.point_count - 1U) + 0.5f);
    if (index >= pitch_gravity_calib.point_count) index = pitch_gravity_calib.point_count - 1U;

    if ((pitch_gravity_calib.pass & 1U) != 0U)
    {
        const uint8_t pair = (uint8_t)(pitch_gravity_calib.pass / 2U);
        if (pitch_gravity_calib.rls_last_index_valid[pair] == 0U)
        {
            pitch_gravity_calib.rls_last_index[pair] = index;
            pitch_gravity_calib.rls_last_index_valid[pair] = 1U;
        }
        else if (index < pitch_gravity_calib.rls_last_index[pair])
        {
            uint16_t completed_index = pitch_gravity_calib.rls_last_index[pair];
            while (completed_index > index)
            {
                if (pitch_gravity_calib_rls_update_bin(comp, pair, completed_index) == 0U)
                {
                    return 2U;
                }
                completed_index--;
            }
            pitch_gravity_calib.rls_last_index[pair] = index;
        }
        else if (index > pitch_gravity_calib.rls_last_index[pair])
        {
            pitch_gravity_calib.rls_last_index[pair] = index;
        }
    }

    pitch_gravity_calib.angle_sum[pitch_gravity_calib.pass][index] += position;
    pitch_gravity_calib.torque_sum[pitch_gravity_calib.pass][index] += torque;
    pitch_gravity_calib.torque_square_sum[pitch_gravity_calib.pass][index] += torque * torque;
    pitch_gravity_calib.target_angle_sum[pitch_gravity_calib.pass][index] += target_angle;
    pitch_gravity_calib.position_error_sum[pitch_gravity_calib.pass][index] += target_angle - position;
    pitch_gravity_calib.pid_torque_sum[pitch_gravity_calib.pass][index] += pid_torque;
    pitch_gravity_calib.static_friction_torque_sum[pitch_gravity_calib.pass][index] += static_friction_torque;
    pitch_gravity_calib.feedforward_torque_sum[pitch_gravity_calib.pass][index] += feedforward_torque;
    pitch_gravity_calib.command_torque_sum[pitch_gravity_calib.pass][index] += command_torque;
    pitch_gravity_calib.speed_sum[pitch_gravity_calib.pass][index] += fabsf(speed);
    if (pitch_gravity_calib.sample_count[pitch_gravity_calib.pass][index] < UINT16_MAX)
        pitch_gravity_calib.sample_count[pitch_gravity_calib.pass][index]++;

    return 1U;
}

static void pitch_gravity_calib_sample_update(gimbal_control_t *control)
{
    gimbal_motor_t *motor = &control->gimbal_pitch_motor;
    gravity_comp_t *comp = &control->gimbal_pitch_gravity_comp;

    if (pitch_gravity_calib.state != PITCH_GRAVITY_CALIB_SCAN)
    {
        return;
    }

    if (pitch_gravity_calib_collect(motor, comp, HAL_GetTick()) == 2U)
    {
        pitch_gravity_calib_abort(comp, 0U, GRAVITY_COMP_CALIB_FAILURE_SINGULAR_FIT);
        return;
    }
    if (fabsf(motor->current_set) >= T_MAX - 0.01f)
    {
        pitch_gravity_calib_abort(comp, 0U, GRAVITY_COMP_CALIB_FAILURE_TORQUE_LIMIT);
    }
}

static void pitch_gravity_calib_update(gimbal_control_t *control)
{
    gimbal_motor_t *motor = &control->gimbal_pitch_motor;
    gravity_comp_t *comp = &control->gimbal_pitch_gravity_comp;
    const uint32_t now = HAL_GetTick();
    float lower;
    float upper;

    if (pitch_gravity_calib.state == PITCH_GRAVITY_CALIB_BLEND)
    {
        float blend = (float)(now - pitch_gravity_calib.blend_start_tick) /
                      (float)PITCH_GRAVITY_CALIB_BLEND_MS;
        blend = fp32_constrain(blend, 0.0f, 1.0f);
        for (uint16_t i = 0U; i < comp->table_count; i++)
            comp->torque_table_nm[i] = pitch_gravity_calib.start_torque_table[i] +
                blend * (pitch_gravity_calib.target_torque_table[i] - pitch_gravity_calib.start_torque_table[i]);
        motor->relative_angle_set = pitch_gravity_calib.target_rad;
        motor->absolute_angle_set = pitch_gravity_calib.target_rad;
        if (blend >= 1.0f)
        {
            motor->rc_relative_angle_set = pitch_gravity_calib.target_rad;
            motor->auto_relative_angle_set = pitch_gravity_calib.target_rad;
            gimbal_feedforward_clear(motor);
            pitch_gravity_calib_abort(comp, 1U, GRAVITY_COMP_CALIB_FAILURE_NONE);
        }
        return;
    }

    if (comp->calib_enable == 0U)
    {
        if (pitch_gravity_calib.state != PITCH_GRAVITY_CALIB_IDLE)
            pitch_gravity_calib_abort(comp, 0U, GRAVITY_COMP_CALIB_FAILURE_DISABLED);
        return;
    }

    if (motor->control_allowed == 0U || motor->feedback_ready == 0U ||
        motor->mode != GIMBAL_MOTOR_ENCODE || toe_is_error(DBUS_TOE))
    {
        pitch_gravity_calib_abort(comp, 0U, GRAVITY_COMP_CALIB_FAILURE_CONTROL_UNAVAILABLE);
        return;
    }

    lower = motor->min_relative_angle + PITCH_GRAVITY_CALIB_MARGIN_RAD;
    upper = motor->max_relative_angle - PITCH_GRAVITY_CALIB_MARGIN_RAD;
    if (upper <= lower || comp->output_limit <= 0.0f)
    {
        pitch_gravity_calib_abort(comp, 0U, GRAVITY_COMP_CALIB_FAILURE_INVALID_CONFIG);
        return;
    }

    if (pitch_gravity_calib.state == PITCH_GRAVITY_CALIB_IDLE &&
        gravity_comp_calib_trace_save_pending() != 0U)
    {
        return;
    }

    motor->rc_control_enable = 0U;
    motor->auto_control_enable = 0U;
    motor->ref_vel = 0.0f;
    motor->ref_accel = 0.0f;

    if (pitch_gravity_calib.state == PITCH_GRAVITY_CALIB_IDLE)
    {
        memset(&pitch_gravity_calib, 0, sizeof(pitch_gravity_calib));
        pitch_gravity_calib.lower_rad = lower;
        pitch_gravity_calib.upper_rad = upper;
        pitch_gravity_calib.point_count = (uint16_t)ceilf((upper - lower) /
            PITCH_GRAVITY_CALIB_ANGLE_STEP_RAD) + 1U;
        if (pitch_gravity_calib.point_count < 3U ||
            pitch_gravity_calib.point_count > PITCH_GRAVITY_CALIB_MAX_POINTS)
        {
            pitch_gravity_calib_abort(comp, 0U, GRAVITY_COMP_CALIB_FAILURE_INVALID_CONFIG);
            return;
        }
        comp->calib_success = 0U;
        comp->calib_fail_reason = GRAVITY_COMP_CALIB_FAILURE_NONE;
        comp->calib_residual_rms_nm = 0.0f;
        comp->calib_scan_speed_delta_rad_s = 0.0f;
        comp->calib_torque_bias_nm = 0.0f;
        comp->calib_torque_amplitude_nm = 0.0f;
        comp->calib_direction_torque_spread_rms_nm = 0.0f;
        gravity_comp_rls_begin(comp);
        pitch_gravity_calib.target_rad = motor->relative_angle;
        pitch_gravity_calib.point_index = 0U;
        pitch_gravity_calib.preposition = 1U;
        pitch_gravity_calib.scan_start_tick = now;
        pitch_gravity_calib.state = PITCH_GRAVITY_CALIB_SCAN;
    }

    if ((uint32_t)(now - pitch_gravity_calib.scan_start_tick) > PITCH_GRAVITY_CALIB_TIMEOUT_MS)
    {
        pitch_gravity_calib_abort(comp, 0U, GRAVITY_COMP_CALIB_FAILURE_POINT_TIMEOUT);
        return;
    }

    {
        const float nominal_speed = ((pitch_gravity_calib.pass % 4U) < 2U) ?
            PITCH_GRAVITY_CALIB_SLOW_SPEED_RAD_S : PITCH_GRAVITY_CALIB_FAST_SPEED_RAD_S;
        const float step = nominal_speed * (float)GIMBAL_CONTROL_TIME * 0.001f;
        const float goal = pitch_gravity_calib_point(pitch_gravity_calib.point_index);
        const float error = goal - pitch_gravity_calib.target_rad;
        pitch_gravity_calib.target_rad += fp32_constrain(error, -step, step);
        if (fabsf(goal - pitch_gravity_calib.target_rad) <= step)
        {
            pitch_gravity_calib.target_rad = goal;
            if (pitch_gravity_calib.preposition != 0U)
            {
                pitch_gravity_calib.preposition = 0U;
                pitch_gravity_calib.pass = 0U;
                pitch_gravity_calib.point_index = 1U;
            }
            else if ((pitch_gravity_calib.pass % 4U) == 0U &&
                     pitch_gravity_calib.point_index + 1U < pitch_gravity_calib.point_count)
                pitch_gravity_calib.point_index++;
            else if ((pitch_gravity_calib.pass % 4U) == 0U)
            {
                pitch_gravity_calib.pass++;
                pitch_gravity_calib.point_index = pitch_gravity_calib.point_count - 2U;
            }
            else if ((pitch_gravity_calib.pass % 4U) == 1U && pitch_gravity_calib.point_index > 0U)
                pitch_gravity_calib.point_index--;
            else if ((pitch_gravity_calib.pass % 4U) == 1U)
            {
                if (pitch_gravity_calib_rls_flush(comp,
                    (uint8_t)(pitch_gravity_calib.pass / 2U)) == 0U)
                {
                    pitch_gravity_calib_abort(comp, 0U, GRAVITY_COMP_CALIB_FAILURE_SINGULAR_FIT);
                    return;
                }
                pitch_gravity_calib.pass++;
                pitch_gravity_calib.point_index = 1U;
            }
            else if ((pitch_gravity_calib.pass % 4U) == 2U &&
                     pitch_gravity_calib.point_index + 1U < pitch_gravity_calib.point_count)
                pitch_gravity_calib.point_index++;
            else if ((pitch_gravity_calib.pass % 4U) == 2U)
            {
                pitch_gravity_calib.pass++;
                pitch_gravity_calib.point_index = pitch_gravity_calib.point_count - 2U;
            }
            else if (pitch_gravity_calib.point_index > 0U)
                pitch_gravity_calib.point_index--;
            else if (pitch_gravity_calib_rls_flush(comp,
                (uint8_t)(pitch_gravity_calib.pass / 2U)) == 0U)
            {
                pitch_gravity_calib_abort(comp, 0U, GRAVITY_COMP_CALIB_FAILURE_SINGULAR_FIT);
                return;
            }
            else if (pitch_gravity_calib.pass + 1U < PITCH_GRAVITY_CALIB_PASS_COUNT)
            {
                pitch_gravity_calib.pass++;
                pitch_gravity_calib.point_index = 1U;
            }
            else if (pitch_gravity_calib_finish(control) == 0U)
            {
                pitch_gravity_calib_abort(comp, 0U,
                    (gravity_comp_calib_failure_e)comp->calib_fail_reason);
                return;
            }
        }
    }

    motor->relative_angle_set = pitch_gravity_calib.target_rad;
    motor->absolute_angle_set = pitch_gravity_calib.target_rad;
}

__attribute__((used)) void gimbal_init(gimbal_control_t *control)
{
    gravity_comp_param_t gravity_comp_param;
    gimbal_motor_t *motors[4];
    uint8_t i;

    if (control == 0)
    {
        return;
    }

    memset(control, 0, sizeof(*control));
    memset(&pitch_gravity_calib, 0, sizeof(pitch_gravity_calib));
    motors[0] = &control->gimbal_yaw_motor;
    motors[1] = &control->small_yaw.motor;
    motors[2] = &control->gimbal_pitch_motor;
    motors[3] = &control->roll;
    for (i = 0U; i < 4U; i++)
    {
        motors[i]->axis = (gimbal_axis_e)i;
    }

    control->gimbal_rc_ctrl = get_remote_control_point();
	control->gimbal_INT_angle_point = imu_get_angle_point();
	control->gimbal_INT_gyro_point = imu_get_gyro_point();

    control->gimbal_yaw_motor.mode = GIMBAL_MOTOR_RAW;
    control->gimbal_yaw_motor.last_mode = GIMBAL_MOTOR_RAW;
    control->gimbal_pitch_motor.mode = GIMBAL_MOTOR_RAW;
    control->gimbal_pitch_motor.last_mode = GIMBAL_MOTOR_RAW;
    control->small_yaw.can_send_status = 1U;

    gimbal_pid_init(&control->gimbal_yaw_motor.absolute_angle_pid, YAW_GYRO_ABSOLUTE_PID_KP, YAW_GYRO_ABSOLUTE_PID_KI, YAW_GYRO_ABSOLUTE_PID_KD, YAW_GYRO_ABSOLUTE_PID_MAX_OUT, YAW_GYRO_ABSOLUTE_PID_MAX_IOUT);
    gimbal_pid_init(&control->gimbal_yaw_motor.relative_angle_pid, YAW_ENCODE_RELATIVE_PID_KP, YAW_ENCODE_RELATIVE_PID_KI, YAW_ENCODE_RELATIVE_PID_KD, YAW_ENCODE_RELATIVE_PID_MAX_OUT, YAW_ENCODE_RELATIVE_PID_MAX_IOUT);

    gimbal_pid_init(&control->gimbal_pitch_motor.relative_angle_pid, PITCH_ENCODE_RELATIVE_PID_KP, PITCH_ENCODE_RELATIVE_PID_KI, PITCH_ENCODE_RELATIVE_PID_KD, PITCH_ENCODE_RELATIVE_PID_MAX_OUT, PITCH_ENCODE_RELATIVE_PID_MAX_IOUT);

    control->gimbal_pitch_motor.max_relative_angle = 0.0f;
    control->gimbal_pitch_motor.min_relative_angle = 0.0f;
    control->gimbal_yaw_motor.inertia_kgm2 = YAW_INERTIA_KGM2;
    control->gimbal_pitch_motor.inertia_kgm2 = PITCH_INERTIA_KGM2;

    gimbal_pid_init(&control->small_yaw.motor.relative_angle_pid, SMALL_YAW_ANGLE_PID_KP, SMALL_YAW_ANGLE_PID_KI, SMALL_YAW_ANGLE_PID_KD, SMALL_YAW_ANGLE_PID_MAX_OUT, 0.0f);
    gimbal_pid_init(&control->small_yaw.motor.speed_pid, SMALL_YAW_SPEED_PID_KP, SMALL_YAW_SPEED_PID_KI, SMALL_YAW_SPEED_PID_KD, SMALL_YAW_SPEED_PID_MAX_OUT, SMALL_YAW_SPEED_PID_MAX_IOUT);
    memset(gimbal_mit_lifecycle, 0, sizeof(gimbal_mit_lifecycle));
    for (i = 0U; i < 3U; i++)
    {
        gimbal_mit_rearm_start(i, HAL_GetTick());
    }

    gimbal_feedback_update(control);

    for (i = 0U; i < 4U; i++)
    {
        gimbal_motor_target_reset(motors[i]);
    }

    gravity_comp_param.mass_kg = PITCH_GRAVITY_COMP_MASS_KG;
    gravity_comp_param.com_forward_m = PITCH_GRAVITY_COMP_COM_FORWARD_M;
    gravity_comp_param.com_up_m = PITCH_GRAVITY_COMP_COM_UP_M;
    gravity_comp_param.gravity_mps2 = GRAVITY_COMP_DEFAULT_GRAVITY;
    control->gimbal_pitch_gravity_comp.output_limit = PITCH_GRAVITY_COMP_OUTPUT_LIMIT;
    gravity_comp_init(&control->gimbal_pitch_gravity_comp, &gravity_comp_param);
}

/** @brief 设置四轴模式与本周期执行许可。 */
__attribute__((used)) void gimbal_set_mode(gimbal_control_t *control)
{
    const imu_data_t *imu = imu_get_data();
    uint8_t remote_ready;
    uint8_t roll_hold;
    if (control == NULL)
    {
        return;
    }
    gimbal_mit_lifecycle_update();
    gimbal_behaviour_mode_set(control);
    remote_ready = (uint8_t)!toe_is_error(DBUS_TOE);
    roll_hold = (uint8_t)(gimbal_roll_control_is_allowed() && (gimbal_roll_motion_is_active() || !gimbal_roll_is_lifted()));

    control->gimbal_yaw_motor.control_allowed = (uint8_t)(remote_ready && gimbal_mit_lifecycle_ready(GIMBAL_AXIS_YAW) && gimbal_feedback_ready(GIMBAL_AXIS_YAW) && imu->ready != 0U);

    control->small_yaw.motor.control_allowed = (uint8_t)(remote_ready && gimbal_small_yaw_control_is_allowed() && gimbal_feedback_ready(GIMBAL_AXIS_SMALL_YAW) && ((control->gimbal_yaw_motor.mode != GIMBAL_MOTOR_RAW && control->gimbal_yaw_motor.control_allowed) || roll_hold));
    control->small_yaw.motor.mode = control->small_yaw.motor.control_allowed ? GIMBAL_MOTOR_ENCODE : GIMBAL_MOTOR_RAW;

    control->gimbal_pitch_motor.control_allowed = (uint8_t)(remote_ready && gimbal_mit_lifecycle_ready(GIMBAL_AXIS_PITCH) && gimbal_feedback_ready(GIMBAL_AXIS_PITCH));
    if ((control->gimbal_pitch_gravity_comp.calib_enable != 0U ||
         PITCH_GRAVITY_COMP_ONLY_MODE != 0U) &&
        control->gimbal_pitch_motor.control_allowed != 0U)
    {
        control->gimbal_pitch_motor.mode = GIMBAL_MOTOR_ENCODE;
    }
    if (!gimbal_feedback_ready(GIMBAL_AXIS_PITCH))
    {
        gimbal_motor_zero_output(&control->gimbal_pitch_motor);
    }

    control->roll.control_allowed = (uint8_t)(remote_ready && gimbal_roll_control_is_allowed() && gimbal_mit_lifecycle_ready(GIMBAL_AXIS_ROLL) && gimbal_feedback_ready(GIMBAL_AXIS_ROLL));
    control->roll.mode = control->roll.control_allowed ? GIMBAL_MOTOR_POSITION_PD : GIMBAL_MOTOR_RAW;
}

/** @brief 依次处理四轴模式切换。 */
__attribute__((used)) void gimbal_mode_change_control_transit(gimbal_control_t *control)
{
    if (control == NULL)
    {
        return;
    }
    gimbal_motor_mode_transit(&control->gimbal_yaw_motor);
    gimbal_motor_mode_transit(&control->small_yaw.motor);
    gimbal_motor_mode_transit(&control->gimbal_pitch_motor);
    gimbal_motor_mode_transit(&control->roll);
}

/** @brief 采集同帧角速度和负载，俯仰轴按控制坐标扣除重力补偿。 */
static void gimbal_identify_axis(gimbal_control_t *control, const gimbal_motor_t *motor)
{
    motor_identification_t *id = &gimbal_identification[motor->axis];
    const MITMeasure_t *measure;
    uint32_t tick;
    float speed, torque, angle;
    int state;

    if (!motor->control_allowed || !motor->feedback_ready || motor->mode == GIMBAL_MOTOR_RAW)
    {
        id->started = 0U;
        return;
    }
    if (motor->axis == GIMBAL_AXIS_SMALL_YAW)
    {
        motor_measure_t sample;
        taskENTER_CRITICAL();
        sample = DJI_MOTOR_MEASURE[GIMBAL_SMALL_YAW_DJI_INDEX];
        taskEXIT_CRITICAL();
        /* GM6020 反馈比例待标定，保留反馈计数。 */
        motor_identification_update(id, MOTOR_ID_SMALL_YAW, sample.last_fdb_time,
                                    sample.speed_rpm * (2.0f * GIMBAL_PI / 60.0f), sample.given_current, 0.0f);
        return;
    }

    measure = &MIT_MOTOR_MEASURE[motor->axis == GIMBAL_AXIS_YAW ? GIMBAL_YAW_MIT_INDEX :
                                (motor->axis == GIMBAL_AXIS_PITCH ? GIMBAL_PITCH_MIT_INDEX : GIMBAL_ROLL_MIT_INDEX)];
    taskENTER_CRITICAL();
    tick = measure->fdb.last_fdb_time;
    speed = measure->fdb.vel;
    torque = measure->fdb.tor;
    angle = measure->fdb.pos;
    state = measure->fdb.state;
    taskEXIT_CRITICAL();
    if (state != 1 || torque <= T_MIN || torque >= T_MAX || speed <= V_MIN || speed >= V_MAX)
    {
        id->started = 0U;
        return;
    }
    if (motor->axis == GIMBAL_AXIS_PITCH)
    {
        gravity_comp_t *comp = &control->gimbal_pitch_gravity_comp;
        angle = PITCH_FEEDBACK_SIGN * angle + PITCH_FEEDBACK_OFFSET_RAD;
        speed *= PITCH_FEEDBACK_SIGN;
        torque = PITCH_FEEDBACK_SIGN * torque - gravity_comp_calc_torque(comp, angle);
    }
    else if (motor->axis == GIMBAL_AXIS_YAW)
    {
        speed *= GIMBAL_YAW_FEEDBACK_SIGN;
        torque *= GIMBAL_YAW_FEEDBACK_SIGN;
    }
    motor_identification_update(id, motor->axis == GIMBAL_AXIS_ROLL ? MOTOR_ID_ROLL : MOTOR_ID_GIMBAL,
                                tick, speed, torque, angle);
}

/** @brief 依次更新四轴反馈，完成零点、方向和单位转换。 */
__attribute__((used)) void gimbal_feedback_update(gimbal_control_t *control)
{
    if (control == NULL)
    {
        return;
    }
    gimbal_motor_feedback_update(&control->gimbal_yaw_motor, control);
    gimbal_motor_feedback_update(&control->small_yaw.motor, control);
    gimbal_motor_feedback_update(&control->gimbal_pitch_motor, control);
    gimbal_motor_feedback_update(&control->roll, control);
    if (gimbal_identification_enable)
    {
        gimbal_identify_axis(control, &control->gimbal_yaw_motor);
        gimbal_identify_axis(control, &control->small_yaw.motor);
        gimbal_identify_axis(control, &control->gimbal_pitch_motor);
        gimbal_identify_axis(control, &control->roll);
    }
}

/** @brief 根据行为输入，按四轴模式设置本周期目标。 */
__attribute__((used)) void gimbal_set_control(gimbal_control_t *control)
{
    gimbal_motor_t *motor;
    float hold_angle;
    if (control == NULL)
    {
        return;
    }
    gimbal_behaviour_control_set(&control->target.add_yaw, &control->target.add_pitch, control);
    control->target.add_yaw *= -GIMBAL_YAW_FEEDBACK_SIGN;
    gimbal_target_transit(control);

    motor = &control->gimbal_yaw_motor;
    if (motor->mode == GIMBAL_MOTOR_RAW)
    {
        gimbal_motor_raw_target(motor, control->target.add_yaw);
    }
    else if (motor->mode == GIMBAL_MOTOR_GYRO)
    {
        gimbal_absolute_angle_limit(motor, control->target.add_yaw);
    }
    else if (motor->mode == GIMBAL_MOTOR_ENCODE)
    {
        hold_angle = (gimbal_roll_safe_yaw_request_is_active() || gimbal_roll_motion_is_active() || !gimbal_roll_is_lifted()) ? GIMBAL_YAW_FEEDBACK_SIGN * rad_format( GIMBAL_ROLL_YAW_SAFE_ANGLE_RAD - GIMBAL_YAW_FOWARD_ANGLE_RAD) : 0.0f;
        gimbal_relative_angle_limit(motor, hold_angle);
    }

    motor = &control->small_yaw.motor;
    hold_angle = (!gimbal_roll_motion_is_active() && gimbal_roll_is_lifted()) ? 0.0f : gimbal_ecd_angle(SMALL_YAW_LOWER_ECD);
    if (motor->mode == GIMBAL_MOTOR_RAW)
    {
        motor->relative_angle_set = hold_angle;
        gimbal_motor_raw_target(motor, 0.0f);
    }
    else if (motor->mode == GIMBAL_MOTOR_ENCODE)
    {
        gimbal_relative_angle_limit(motor, hold_angle);
    }

    motor = &control->gimbal_pitch_motor;
    if (!gimbal_feedback_ready(GIMBAL_AXIS_PITCH))
    {
        gimbal_motor_zero_output(motor);
    }
    else if (motor->mode == GIMBAL_MOTOR_RAW)
    {
        gimbal_motor_raw_target(motor, control->target.add_pitch);
    }
    else if (motor->mode == GIMBAL_MOTOR_ENCODE)
    {
        gimbal_relative_angle_limit(motor, control->target.add_pitch);
    }

    motor = &control->roll;
    if (motor->mode == GIMBAL_MOTOR_RAW)
    {
        gimbal_motor_raw_target(motor, 0.0f);
    }
    else if (motor->mode == GIMBAL_MOTOR_POSITION_PD)
    {
        hold_angle = (gimbal_roll_motion_is_active() ? gimbal_roll_target_is_lifted() : gimbal_roll_is_lifted()) ? GIMBAL_ROLL_LIFT_ANGLE_RAD : GIMBAL_ROLL_LOWER_ANGLE_RAD;
        gimbal_relative_angle_limit(motor, hold_angle);
    }
    gimbal_scan_target_update(control);
    pitch_gravity_calib_update(control);
}

/** @brief 按四轴模式读取目标与反馈，生成最终控制命令。 */
__attribute__((used)) void gimbal_control_loop(gimbal_control_t *control)
{
    gimbal_motor_t *motor;
    if (control == NULL)
    {
        return;
    }
    motor = &control->gimbal_yaw_motor;
    if (motor->mode == GIMBAL_MOTOR_RAW || !motor->control_allowed)
    {
        gimbal_motor_zero_output(motor);
    }
    else if (motor->mode == GIMBAL_MOTOR_GYRO)
    {
        gimbal_motor_absolute_angle_control(motor);
    }
    else if (motor->mode == GIMBAL_MOTOR_ENCODE)
    {
        gimbal_motor_relative_angle_control(motor);
    }

    motor = &control->small_yaw.motor;
    if (motor->mode == GIMBAL_MOTOR_RAW || !motor->control_allowed)
    {
        gimbal_motor_zero_output(motor);
    }
    else if (motor->mode == GIMBAL_MOTOR_ENCODE)
    {
        gimbal_motor_relative_angle_control(motor);
    }

    motor = &control->gimbal_pitch_motor;
    if (motor->mode == GIMBAL_MOTOR_RAW || !motor->control_allowed)
    {
        gimbal_motor_zero_output(motor);
    }
    else if (motor->mode == GIMBAL_MOTOR_ENCODE)
    {
#if PITCH_GRAVITY_COMP_ONLY_MODE
        if (control->gimbal_pitch_gravity_comp.calib_enable != 0U)
        {
            gimbal_motor_relative_angle_control(motor);
        }
#else
        gimbal_motor_relative_angle_control(motor);
#endif
    }

    motor = &control->roll;
    if (motor->mode == GIMBAL_MOTOR_RAW || !motor->control_allowed)
    {
        gimbal_motor_zero_output(motor);
    }
    else if (motor->mode == GIMBAL_MOTOR_POSITION_PD)
    {
        gimbal_motor_position_control(motor);
    }
    gravity_comp_execute(control);
    pitch_gravity_calib_sample_update(control);
}

/**
  * @brief          发送云台电机命令
  * @retval         none
  */
__attribute__((used)) void gimbal_send_cmd(gimbal_control_t *control)
{
    float roll_cmd_torque = 0.0f;
    float yaw_cmd_torque;
    float pitch_cmd_torque;
    uint8_t small_yaw_data[8] = {0};
    int16_t small_yaw_cmd = 0;

    if (control == 0)
    {
        return;
    }

    /* 保留现有顺序，优先发送 CAN2 小 yaw 电流帧。 */
    control->small_yaw.current_cmd_raw = 0;
    if (control->small_yaw.motor.control_allowed != 0U && !toe_is_error(DBUS_TOE) && DJI_MOTOR_MEASURE[GIMBAL_SMALL_YAW_DJI_INDEX].last_fdb_time != 0U && (HAL_GetTick() - DJI_MOTOR_MEASURE[GIMBAL_SMALL_YAW_DJI_INDEX].last_fdb_time) <= 100U)
    {
        small_yaw_cmd = (int16_t)fp32_constrain(control->small_yaw.motor.given_current * (16384.0f / SMALL_YAW_6020_CURRENT_LIMIT_A), -16384.0f, 16384.0f);
        control->small_yaw.current_cmd_raw = small_yaw_cmd;
    }
    small_yaw_data[0] = (uint8_t)((uint16_t)small_yaw_cmd >> 8);
    small_yaw_data[1] = (uint8_t)small_yaw_cmd;
    control->small_yaw.can_send_status = canx_send_data(&hfdcan2, CAN_SMALL_YAW_CURRENT_CMD_ID, small_yaw_data, 8U);

    if ((control->gimbal_yaw_motor.mode == GIMBAL_MOTOR_RAW) || (control->gimbal_yaw_motor.control_allowed == 0U) || (gimbal_feedback_ready(GIMBAL_AXIS_YAW) == 0u) || toe_is_error(DBUS_TOE))
    {
        yaw_can_set_current = 0.0f;
    }
    else
    {
        yaw_can_set_current = control->gimbal_yaw_motor.given_current;
    }

    if ((control->gimbal_pitch_motor.mode == GIMBAL_MOTOR_RAW) || (control->gimbal_pitch_motor.control_allowed == 0U) || (gimbal_feedback_ready(GIMBAL_AXIS_PITCH) == 0u) || toe_is_error(DBUS_TOE))
    {
        pitch_can_set_current = 0.0f;
    }
    else
    {
        pitch_can_set_current = control->gimbal_pitch_motor.given_current;
    }

    yaw_cmd_torque = fp32_constrain(GIMBAL_YAW_FEEDBACK_SIGN * yaw_can_set_current, T_MIN, T_MAX);
    pitch_cmd_torque = fp32_constrain(PITCH_FEEDBACK_SIGN * pitch_can_set_current, T_MIN, T_MAX);

    CAN_cmd_MIT(&hfdcan1, DM_BIG_YAW_CAN_ID, 0.0f, 0.0f, 0.0f, 0.0f, yaw_cmd_torque);
    CAN_cmd_MIT(&hfdcan2, DM_PIT_CAN_ID, 0.0f, 0.0f, 0.0f, 0.0f, pitch_cmd_torque);
    if (control->roll.mode == GIMBAL_MOTOR_POSITION_PD && control->roll.control_allowed &&
        gimbal_feedback_ready(GIMBAL_AXIS_ROLL) && !toe_is_error(DBUS_TOE))
    {
        roll_cmd_torque = control->roll.given_current;
    }
    /* 电机端位置、速度增益均为零，仅执行 STM32 限幅后的总力矩。 */
    CAN_cmd_MIT(&hfdcan2, DM_ROLL_CAN_ID, 0.0f, 0.0f, 0.0f, 0.0f, roll_cmd_torque);
}
#endif
