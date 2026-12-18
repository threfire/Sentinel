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
#include <string.h>

#if (ROBOT_GIMBAL == ROBOT_GIMBAL_YAW_PITCH_DIRECT)

float yaw_can_set_current = 0.0f;
float pitch_can_set_current = 0.0f;
int16_t shoot_can_set_current = 0;
volatile uint8_t gimbal_identification_enable = 0U;
motor_identification_t gimbal_identification[4];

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

/**
  * @brief          初始化云台控制结构体
  * @retval         none
  */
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
    control->gimbal_pitch_gravity_comp.output_scale = OUTPUT_SCALE;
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
    if (!gimbal_feedback_ready(GIMBAL_AXIS_PITCH))
    {
        gimbal_motor_zero_output(&control->gimbal_pitch_motor);
    }

    control->roll.control_allowed = (uint8_t)(remote_ready && gimbal_roll_control_is_allowed() && gimbal_mit_lifecycle_ready(GIMBAL_AXIS_ROLL) && gimbal_feedback_ready(GIMBAL_AXIS_ROLL));
    control->roll.mode = control->roll.control_allowed ? GIMBAL_MOTOR_MIT_POSITION : GIMBAL_MOTOR_RAW;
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
        torque = PITCH_FEEDBACK_SIGN * torque - gravity_comp_calc_torque(comp, angle) * comp->output_scale;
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
    else if (motor->mode == GIMBAL_MOTOR_MIT_POSITION)
    {
        hold_angle = (gimbal_roll_motion_is_active() ? gimbal_roll_target_is_lifted() : gimbal_roll_is_lifted()) ? GIMBAL_ROLL_LIFT_ANGLE_RAD : GIMBAL_ROLL_LOWER_ANGLE_RAD;
        gimbal_relative_angle_limit(motor, hold_angle);
    }
    gimbal_scan_target_update(control);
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
        gimbal_motor_relative_angle_control(motor);
    }

    motor = &control->roll;
    if (motor->mode == GIMBAL_MOTOR_RAW || !motor->control_allowed)
    {
        gimbal_motor_zero_output(motor);
    }
    else if (motor->mode == GIMBAL_MOTOR_MIT_POSITION)
    {
        gimbal_motor_position_control(motor);
    }
    gravity_comp_execute(control);
}

/**
  * @brief          发送云台电机命令
  * @retval         none
  */
__attribute__((used)) void gimbal_send_cmd(gimbal_control_t *control)
{
    const gimbal_position_cmd_t *roll;
    float yaw_cmd_torque;
    float pitch_cmd_torque;
    uint8_t small_yaw_data[8] = {0};
    int16_t small_yaw_cmd = 0;

    if (control == 0)
    {
        return;
    }

    roll = &control->roll.position_cmd;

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
    if (control->roll.control_allowed != 0U)
    {
        CAN_cmd_MIT(&hfdcan2, DM_ROLL_CAN_ID, roll->position_rad, roll->speed_rad_s, roll->kp, roll->kd, roll->torque_nm);
    }
    else
    {
        CAN_cmd_MIT(&hfdcan2, DM_ROLL_CAN_ID, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    }
}
#endif
