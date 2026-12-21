/**
  * @file       shoot.c
  * @brief      M2006/C610 摩擦轮与 MIT 拨弹控制
  * @note       实现摩擦轮 ADRC 控制、掉速前馈、拨弹力矩控制和在线门控。
  */
#include "shoot.h"

#include <math.h>
#include <string.h>

#include "fdcan.h"
#include "gimbal_behaviour.h"
#include "detect_task.h"
#include "FreeRTOS.h"
#include "task.h"

#if (ROBOT_FRICTION == ROBOT_FRICTION_3508)

extern motor_measure_t DJI_MOTOR_MEASURE[8];

shoot_task_control_t shoot_task_control;
volatile uint8_t friction_identification_enable = 0U;
motor_identification_t friction_identification[3];

static void shoot_task_init_control(shoot_task_control_t *control);
static void shoot_task_set_mode(shoot_task_control_t *control);
static void shoot_task_update_feedback(shoot_task_control_t *control);
static bool shoot_task_friction_online(void);
static bool shoot_task_strum_online(void);
static void shoot_task_control_friction(shoot_task_control_t *control);
static void shoot_task_stop_friction(shoot_task_control_t *control);
static void shoot_task_control_strum(shoot_task_control_t *control);
static void shoot_task_update_strum_state(shoot_task_control_t *control);
static void shoot_task_strum_reset(shoot_task_strum_t *strum);
static void shoot_task_strum_update_angle(shoot_task_strum_t *strum,
                                          const MITMeasure_t *measure);
static void shoot_task_send_cmd(shoot_task_control_t *control);
static void shoot_task_send_friction_current(int16_t fric1_current, int16_t fric2_current, int16_t fric3_current);
static void shoot_task_send_strum_mit(float pos, float vel, float kp, float kd, float torque_nm);
static void shoot_task_motor_init(shoot_task_motor_t *motor,
                                  const motor_measure_t *measure,
                                  float direction,
                                  float b0,
                                  float response_time_s,
                                  float observer_ratio,
                                  float output_rate_limit);
static void shoot_task_motor_reset(shoot_task_motor_t *motor);
static void shoot_task_motor_hot_reset(shoot_task_motor_t *motor);
static float shoot_task_motor_calc(shoot_task_motor_t *motor, float target_speed_rpm);
static float shoot_task_limit_current_a(float current_a, float max_current);
static int16_t shoot_task_current_a_to_current_ma(float current_a);
static float shoot_task_current_ma_to_current_a(int16_t current_ma);
static int16_t shoot_task_current_ma_to_esc_cmd(int16_t current_ma);
static float shoot_task_feedback_cmd_to_current_a(int16_t current_cmd);
static float shoot_task_current_a_to_input_torque_nm(float current_a);
static void shoot_task_motor_update_current_physics(shoot_task_motor_t *motor);
static void shoot_task_motor_finalize_current(shoot_task_motor_t *motor);
static bool shoot_task_motor_ready(const shoot_task_motor_t *motor, uint32_t now);
static bool shoot_task_motor_should_trigger_feedforward(const shoot_task_motor_t *motor,
                                                        float trigger_drop_rpm,
                                                        float min_speed_ratio);
static void shoot_task_motor_apply_feedforward(shoot_task_motor_t *motor);
static void shoot_task_update_history(shoot_task_control_t *control);
static void shoot_task_update_bullet_speed_estimate(shoot_task_control_t *control);
static void shoot_task_update_fire_detect(shoot_task_control_t *control);
static void shoot_task_update_heat_model(shoot_task_control_t *control);
static bool shoot_task_should_start_bullet_speed_estimate(const shoot_task_control_t *control);
static void shoot_task_start_bullet_speed_estimate(shoot_task_control_t *control);
static bool shoot_task_should_start_fire_detect(const shoot_task_control_t *control, float *speed_drop_rpm);
static float shoot_task_get_fire_detect_current_a(const shoot_task_control_t *control);
static void shoot_task_set_fire_detected(shoot_task_control_t *control);
static bool shoot_task_fire_heat_would_over_limit(const shoot_task_control_t *control);
static uint16_t shoot_task_ms_to_ticks(uint16_t ms);
static float shoot_task_avg3(float a, float b, float c);
static float shoot_task_max3(float a, float b, float c);
static float shoot_task_min_float(float a, float b);
static adrc_param_t shoot_task_motor_make_adrc_param(const shoot_task_motor_t *motor);
static bool shoot_task_motor_adrc_params_changed(const shoot_task_motor_t *motor);
static void shoot_task_motor_apply_adrc_params(shoot_task_motor_t *motor);
static void shoot_task_motor_update_speed_filter(shoot_task_motor_t *motor);

/**
  * @brief          初始化 M2006/C610 摩擦轮和 MIT 拨弹控制状态
  * @note           发射模块挂在云台任务内运行，初始化函数只建立状态，不做阻塞等待。
  * @retval         none
  */
__attribute__((used)) void shoot_init(void)
{
    shoot_task_init_control(&shoot_task_control);
}

/** @brief 仅用空载反馈辨识，转速和输入轴力矩统一到各轮安装方向。 */
static void shoot_identify_friction(const shoot_task_control_t *control)
{
    const shoot_task_motor_t *motors[] = {&control->fric1, &control->fric2, &control->fric3};
    const bool ready = control->mode == SHOOT_TASK_READY_FRIC && control->friction_online &&
                       control->friction_feedback_ready && !control->fire_detect_active &&
                       !control->fire_detect_latched && !control->bullet_speed_est_active &&
                       MIT_MOTOR_MEASURE[SHOOT_STRUM_MIT_INDEX].set.VEL == 0.0f;
    uint8_t i;

    for (i = 0U; i < 3U; i++)
    {
        const shoot_task_motor_t *motor = motors[i];
        motor_measure_t sample;
        float current_a;
        if (!ready || motor->ff_cooldown_ticks || motor->ff_ticks)
        {
            friction_identification[i].started = 0U;
            continue;
        }
        taskENTER_CRITICAL();
        sample = *motor->measure;
        taskEXIT_CRITICAL();
        current_a = shoot_task_feedback_cmd_to_current_a(sample.given_current) * motor->direction;
        motor_identification_update(&friction_identification[i], MOTOR_ID_FRICTION, sample.last_fdb_time,
                                    sample.speed_rpm * motor->direction * (2.0f * PI / 60.0f),
                                    shoot_task_current_a_to_input_torque_nm(current_a), 0.0f);
    }
}

/**
  * @brief          发射控制周期入口
  * @note           STOP 无力模式直接零输出；READY 模式按在线状态进入摩擦轮和拨弹控制。
  * @retval         none
  */
__attribute__((used)) void shoot_control_loop(void)
{
    shoot_task_set_mode(&shoot_task_control);
    shoot_task_update_feedback(&shoot_task_control);
    shoot_task_update_heat_model(&shoot_task_control);

    if (shoot_task_control.mode == SHOOT_TASK_READY_FRIC)
    {
        shoot_task_control_friction(&shoot_task_control);
    }
    else
    {
        shoot_task_stop_friction(&shoot_task_control);
    }

    shoot_task_control_strum(&shoot_task_control);
    shoot_task_update_strum_state(&shoot_task_control);

    shoot_task_control.last_mode = shoot_task_control.mode;
    shoot_task_send_cmd(&shoot_task_control);
    if (friction_identification_enable) shoot_identify_friction(&shoot_task_control);
}


static void shoot_task_init_control(shoot_task_control_t *control)
{
    if (control == NULL)
    {
        return;
    }

    memset(control, 0, sizeof(*control));

    control->rc = get_remote_control_point();
    control->mode = SHOOT_TASK_STOP;
    control->last_mode = SHOOT_TASK_STOP;
    control->strum.params.direction = SHOOT_STRUM_DIRECTION;
    control->strum.params.speed_rad_s = SHOOT_STRUM_SPEED_RAD_S;
    control->strum.params.position_kp = SHOOT_STRUM_POSITION_PID_KP;
    control->strum.params.position_ki = SHOOT_STRUM_POSITION_PID_KI;
    control->strum.params.position_kd = SHOOT_STRUM_POSITION_PID_KD;
    control->strum.params.position_max_iout = SHOOT_STRUM_POSITION_PID_MAX_IOUT;
    control->strum.params.speed_kp = SHOOT_STRUM_SPEED_PID_KP;
    control->strum.params.speed_ki = SHOOT_STRUM_SPEED_PID_KI;
    control->strum.params.speed_kd = SHOOT_STRUM_SPEED_PID_KD;
    control->strum.params.speed_max_out_nm = SHOOT_STRUM_SPEED_PID_MAX_OUT_NM;
    control->strum.params.speed_max_iout_nm = SHOOT_STRUM_SPEED_PID_MAX_IOUT_NM;
    control->strum.params.torque_ff_nm = SHOOT_STRUM_SPEED_TORQUE_FF_NM;
    {
        const float position_pid[3] = {
            control->strum.params.position_kp,
            control->strum.params.position_ki,
            control->strum.params.position_kd};
        const float speed_pid[3] = {
            control->strum.params.speed_kp,
            control->strum.params.speed_ki,
            control->strum.params.speed_kd};
        PID_init(&control->strum.position_pid, PID_POSITION, position_pid,
                 control->strum.params.speed_rad_s,
                 control->strum.params.position_max_iout);
        PID_init(&control->strum.speed_pid, PID_POSITION, speed_pid,
                 control->strum.params.speed_max_out_nm,
                 control->strum.params.speed_max_iout_nm);
    }

    shoot_task_motor_init(&control->fric1,
                          &DJI_MOTOR_MEASURE[0],
                          SHOOT_FRIC1_DIRECTION,
                          SHOOT_FRIC1_B0,
                          SHOOT_FRIC1_RESPONSE_TIME_S,
                          SHOOT_FRIC1_OBSERVER_RATIO,
                          SHOOT_FRIC1_OUTPUT_RATE_LIMIT);
    shoot_task_motor_init(&control->fric2,
                          &DJI_MOTOR_MEASURE[1],
                          SHOOT_FRIC2_DIRECTION,
                          SHOOT_FRIC2_B0,
                          SHOOT_FRIC2_RESPONSE_TIME_S,
                          SHOOT_FRIC2_OBSERVER_RATIO,
                          SHOOT_FRIC2_OUTPUT_RATE_LIMIT);
    shoot_task_motor_init(&control->fric3,
                          &DJI_MOTOR_MEASURE[2],
                          SHOOT_FRIC3_DIRECTION,
                          SHOOT_FRIC3_B0,
                          SHOOT_FRIC3_RESPONSE_TIME_S,
                          SHOOT_FRIC3_OBSERVER_RATIO,
                          SHOOT_FRIC3_OUTPUT_RATE_LIMIT);

    Motor_ENABLE(&hfdcan2, DM_STRUM_CAN_ID);
}

static void shoot_task_set_mode(shoot_task_control_t *control)
{

    if (control == NULL || control->rc == NULL)
    {
        return;
    }

    control->friction_enable = gimbal_friction_is_enabled();

    if (control->friction_enable)
    {

        control->mode = SHOOT_TASK_READY_FRIC;
    }
    else
    {
        control->mode = SHOOT_TASK_STOP;
    }

    control->friction_control_active = (control->mode == SHOOT_TASK_READY_FRIC);
}

static void shoot_task_update_feedback(shoot_task_control_t *control)
{
    if (control == NULL)
    {
        return;
    }

    if (control->fric1.measure != NULL)
    {
        shoot_task_motor_update_speed_filter(&control->fric1);
        control->fric1.speed_mps = control->fric1.speed_rpm * SHOOT_FRIC_RPM_TO_MPS;
    }

    if (control->fric2.measure != NULL)
    {
        shoot_task_motor_update_speed_filter(&control->fric2);
        control->fric2.speed_mps = control->fric2.speed_rpm * SHOOT_FRIC_RPM_TO_MPS;
    }

    if (control->fric3.measure != NULL)
    {
        shoot_task_motor_update_speed_filter(&control->fric3);
        control->fric3.speed_mps = control->fric3.speed_rpm * SHOOT_FRIC_RPM_TO_MPS;
    }

    shoot_task_motor_update_current_physics(&control->fric1);
    shoot_task_motor_update_current_physics(&control->fric2);
    shoot_task_motor_update_current_physics(&control->fric3);
}

static void shoot_task_motor_update_speed_filter(shoot_task_motor_t *motor)
{
    const uint32_t feedback_time = motor->measure->last_fdb_time;
    const float raw_speed_rpm = (float)motor->measure->speed_rpm * motor->direction;
    float alpha;

    motor->speed_rpm_raw = raw_speed_rpm;
    if (!motor->speed_filter_initialized)
    {
        motor->speed_rpm = raw_speed_rpm;
        motor->speed_filter_initialized = true;
    }
    else if (feedback_time != motor->speed_filter_last_fdb_time)
    {
        alpha = motor->speed_filter_alpha;
        if (alpha < 0.0f) alpha = 0.0f;
        if (alpha > 1.0f) alpha = 1.0f;
        motor->speed_rpm += alpha * (raw_speed_rpm - motor->speed_rpm);
    }
    motor->speed_filter_last_fdb_time = feedback_time;
}

/**
  * @brief          摩擦轮在线状态
  * @retval         true: 三个摩擦轮均在线，false: 任一摩擦轮离线
  */
static bool shoot_task_friction_online(void)
{
    return (toe_is_error(FRIC1_MOTOR_TOE) == 0U) &&
           (toe_is_error(FRIC2_MOTOR_TOE) == 0U) &&
           (toe_is_error(FRIC3_MOTOR_TOE) == 0U);
}

/**
  * @brief          拨弹 MIT 电机在线状态
  * @retval         true: 拨弹电机在线，false: 拨弹电机离线
  */
static bool shoot_task_strum_online(void)
{
    return (toe_is_error(PLUCK_MOTOR_TOE) == 0U);
}

/**
  * @brief          摩擦轮闭环控制
  * @note           三个摩擦轮均在线且 READY 模式有效时进入 ADRC 控制，离线时清零命令和前馈状态。
  * @param[out]     control: 发射控制结构体指针
  * @retval         none
  */
static void shoot_task_control_friction(shoot_task_control_t *control)
{
    uint32_t now;
    bool friction_online;
    bool feedback_ready;

    if (control == NULL)
    {
        return;
    }

    now = HAL_GetTick();
    friction_online = shoot_task_friction_online();
    feedback_ready = shoot_task_motor_ready(&control->fric1, now) &&
                     shoot_task_motor_ready(&control->fric2, now) &&
                     shoot_task_motor_ready(&control->fric3, now);
    control->friction_online = friction_online;
    control->friction_feedback_ready = feedback_ready;
    if (!friction_online || !feedback_ready)
    {
        shoot_task_stop_friction(control);
        return;
    }

    if (control->last_mode != SHOOT_TASK_READY_FRIC)
    {

        shoot_task_motor_hot_reset(&control->fric1);
        shoot_task_motor_hot_reset(&control->fric2);
        shoot_task_motor_hot_reset(&control->fric3);
        control->fric1.ff_ticks = 0U;
        control->fric1.ff_cooldown_ticks = 0U;
        control->fric1.ff_current = 0;
        control->fric2.ff_ticks = 0U;
        control->fric2.ff_cooldown_ticks = 0U;
        control->fric2.ff_current = 0;
        control->fric3.ff_ticks = 0U;
        control->fric3.ff_cooldown_ticks = 0U;
        control->fric3.ff_current = 0;
        shoot_task_update_history(control);
    }

    control->fric1.speed_set_rpm = SHOOT_FRIC_TARGET_SPEED_RPM;
    control->fric2.speed_set_rpm = SHOOT_FRIC_TARGET_SPEED_RPM;
    control->fric3.speed_set_rpm = SHOOT_FRIC_TARGET_SPEED_RPM;

    control->fric1.give_current_a = shoot_task_motor_calc(&control->fric1, control->fric1.speed_set_rpm);
    control->fric2.give_current_a = shoot_task_motor_calc(&control->fric2, control->fric2.speed_set_rpm);
    control->fric3.give_current_a = shoot_task_motor_calc(&control->fric3, control->fric3.speed_set_rpm);

    if ((control->fric1.ff_cooldown_ticks == 0U) &&
        shoot_task_motor_should_trigger_feedforward(&control->fric1,
                                                    SHOOT_FRIC1_FF_TRIGGER_DROP_RPM,
                                                    SHOOT_FRIC1_FF_MIN_SPEED_RATIO))
    {
        control->fric1.ff_current = SHOOT_FRIC1_FF_CURRENT;
        control->fric1.ff_ticks = SHOOT_FRIC1_FF_DURATION_MS;
        control->fric1.ff_cooldown_ticks = SHOOT_FRIC1_FF_COOLDOWN_MS;
    }

    if ((control->fric2.ff_cooldown_ticks == 0U) &&
        shoot_task_motor_should_trigger_feedforward(&control->fric2,
                                                    SHOOT_FRIC2_FF_TRIGGER_DROP_RPM,
                                                    SHOOT_FRIC2_FF_MIN_SPEED_RATIO))
    {
        control->fric2.ff_current = SHOOT_FRIC2_FF_CURRENT;
        control->fric2.ff_ticks = SHOOT_FRIC2_FF_DURATION_MS;
        control->fric2.ff_cooldown_ticks = SHOOT_FRIC2_FF_COOLDOWN_MS;
    }

    if ((control->fric3.ff_cooldown_ticks == 0U) &&
        shoot_task_motor_should_trigger_feedforward(&control->fric3,
                                                    SHOOT_FRIC3_FF_TRIGGER_DROP_RPM,
                                                    SHOOT_FRIC3_FF_MIN_SPEED_RATIO))
    {
        control->fric3.ff_current = SHOOT_FRIC3_FF_CURRENT;
        control->fric3.ff_ticks = SHOOT_FRIC3_FF_DURATION_MS;
        control->fric3.ff_cooldown_ticks = SHOOT_FRIC3_FF_COOLDOWN_MS;
    }

    if (control->fric1.ff_ticks > 0U)
    {
        shoot_task_motor_apply_feedforward(&control->fric1);
        control->fric1.ff_ticks--;
    }
    if (control->fric2.ff_ticks > 0U)
    {
        shoot_task_motor_apply_feedforward(&control->fric2);
        control->fric2.ff_ticks--;
    }
    if (control->fric3.ff_ticks > 0U)
    {
        shoot_task_motor_apply_feedforward(&control->fric3);
        control->fric3.ff_ticks--;
    }

    if (control->fric1.ff_cooldown_ticks > 0U)
    {
        control->fric1.ff_cooldown_ticks--;
    }
    if (control->fric2.ff_cooldown_ticks > 0U)
    {
        control->fric2.ff_cooldown_ticks--;
    }
    if (control->fric3.ff_cooldown_ticks > 0U)
    {
        control->fric3.ff_cooldown_ticks--;
    }

    shoot_task_motor_finalize_current(&control->fric1);
    shoot_task_motor_finalize_current(&control->fric2);
    shoot_task_motor_finalize_current(&control->fric3);

    shoot_task_motor_update_current_physics(&control->fric1);
    shoot_task_motor_update_current_physics(&control->fric2);
    shoot_task_motor_update_current_physics(&control->fric3);

    shoot_task_update_bullet_speed_estimate(control);
    shoot_task_update_fire_detect(control);
    shoot_task_update_history(control);
}

/**
  * @brief          摩擦轮零输出
  * @note           STOP 无力模式调用该函数，清目标、前馈和开火检测，并将电流命令置零。
  * @param[out]     control: 发射控制结构体指针
  * @retval         none
  */
static void shoot_task_stop_friction(shoot_task_control_t *control)
{
    if (control == NULL)
    {
        return;
    }

    control->fric1.speed_set_rpm = 0.0f;
    control->fric2.speed_set_rpm = 0.0f;
    control->fric3.speed_set_rpm = 0.0f;
    control->fric1.give_current = 0;
    control->fric2.give_current = 0;
    control->fric3.give_current = 0;
    control->fric1.give_current_a = 0.0f;
    control->fric2.give_current_a = 0.0f;
    control->fric3.give_current_a = 0.0f;
    shoot_task_motor_update_current_physics(&control->fric1);
    shoot_task_motor_update_current_physics(&control->fric2);
    shoot_task_motor_update_current_physics(&control->fric3);
    control->fric1.ff_ticks = 0U;
    control->fric1.ff_cooldown_ticks = 0U;
    control->fric1.ff_current = 0;
    control->fric2.ff_ticks = 0U;
    control->fric2.ff_cooldown_ticks = 0U;
    control->fric2.ff_current = 0;
    control->fric3.ff_ticks = 0U;
    control->fric3.ff_cooldown_ticks = 0U;
    control->fric3.ff_current = 0;
    control->friction_feedback_ready = false;
    control->bullet_speed_est_active = false;
    control->bullet_speed_est_ticks = 0U;
    control->fire_detect_active = false;
    control->fire_detected = false;
    control->fire_detect_latched = false;
    control->fire_detect_ticks = 0U;
    control->fire_detect_latch_ticks = 0U;
    control->fire_detect_speed_drop_rpm = 0.0f;
    control->fire_detect_current_a = 0.0f;

    if (control->last_mode != SHOOT_TASK_STOP)
    {

        shoot_task_motor_reset(&control->fric1);
        shoot_task_motor_reset(&control->fric2);
        shoot_task_motor_reset(&control->fric3);
    }

}

/**
  * @brief          拨弹控制
  * @note           STOP 无力模式和拨弹离线时生成零力矩命令；摩擦轮就绪后允许速度控制。
  * @param[out]     control: 发射控制结构体指针
  * @retval         none
  */
static void shoot_task_control_strum(shoot_task_control_t *control)
{
    MITMeasure_t *strum_measure;
    shoot_task_strum_t *strum;
    const shoot_task_strum_params_t *params;
    float torque_set_nm;
    uint32_t now;
    bool feedback_ready;
    bool heat_blocked;
    bool press_l;
    bool strum_ready;

    if (control == NULL || control->rc == NULL)
    {
        return;
    }

    params = &control->strum.params;
    strum = &control->strum;
    press_l = (control->rc->mouse.press_l != 0U) || gimbal_strum_is_enabled();
    heat_blocked = shoot_task_fire_heat_would_over_limit(control);
    now = HAL_GetTick();
    strum_ready = (control->mode == SHOOT_TASK_READY_FRIC) &&
                  shoot_task_friction_online() &&
                  shoot_task_motor_ready(&control->fric1, now) &&
                  shoot_task_motor_ready(&control->fric2, now) &&
                  shoot_task_motor_ready(&control->fric3, now);
    control->heat_limit_active = heat_blocked;
    strum_measure = &MIT_MOTOR_MEASURE[SHOOT_STRUM_MIT_INDEX];
    feedback_ready = shoot_task_strum_online() &&
                     (strum_measure->fdb.last_fdb_time != 0U) &&
                     ((now - strum_measure->fdb.last_fdb_time) <= SHOOT_STRUM_FDB_TIMEOUT);
    if (!strum_ready || !feedback_ready)
    {
        shoot_task_strum_reset(strum);
        strum_measure->set.POS = 0.0f;
        strum_measure->set.VEL = 0.0f;
        strum_measure->set.KP = 0.0f;
        strum_measure->set.KD = 0.0f;
        strum_measure->set.TOR = 0.0f;
        /* STOP 无力模式和拨弹离线保护只生成 0 力矩命令。 */
        return;
    }

    if (press_l)
    {
        shoot_task_strum_update_angle(strum, strum_measure);
        if (!strum->angle_set_initialized)
        {
            strum->angle_set_rad = strum->angle_fdb_rad;
            strum->angle_set_initialized = true;
            PID_clear(&strum->position_pid);
            PID_clear(&strum->speed_pid);
        }

        strum->angle_set_rad += params->direction * params->speed_rad_s *
                                (float)SHOOT_CONTROL_TIME * 0.001f;
        strum->position_error_rad = strum->angle_set_rad - strum->angle_fdb_rad;

        strum->position_pid.Kp = params->position_kp;
        strum->position_pid.Ki = params->position_ki;
        strum->position_pid.Kd = params->position_kd;
        strum->position_pid.max_out = fabsf(params->speed_rad_s);
        strum->position_pid.max_iout = params->position_max_iout;
        strum->speed_pid.Kp = params->speed_kp;
        strum->speed_pid.Ki = params->speed_ki;
        strum->speed_pid.Kd = params->speed_kd;
        strum->speed_pid.max_out = params->speed_max_out_nm;
        strum->speed_pid.max_iout = params->speed_max_iout_nm;

        strum->speed_set_rad_s = PID_Calc(&strum->position_pid,
                                          strum->angle_fdb_rad,
                                          strum->angle_set_rad);
        torque_set_nm = PID_Calc(&strum->speed_pid, strum_measure->fdb.vel,
                                 strum->speed_set_rad_s);
        strum_measure->set.POS = 0.0f;
        strum_measure->set.VEL = 0.0f;
        strum_measure->set.KP = 0.0f;
        strum_measure->set.KD = 0.0f;
        torque_set_nm += params->direction * params->torque_ff_nm;
        if (torque_set_nm > T_MAX)
        {
            torque_set_nm = T_MAX;
        }
        else if (torque_set_nm < T_MIN)
        {
            torque_set_nm = T_MIN;
        }
        strum_measure->set.TOR = torque_set_nm;
        return;
    }

    shoot_task_strum_reset(strum);
    strum_measure->set.POS = 0.0f;
    strum_measure->set.VEL = 0.0f;
    strum_measure->set.KP = 0.0f;
    strum_measure->set.KD = 0.0f;
    strum_measure->set.TOR = 0.0f;
}

static void shoot_task_strum_reset(shoot_task_strum_t *strum)
{
    if (strum == NULL)
    {
        return;
    }

    PID_clear(&strum->position_pid);
    PID_clear(&strum->speed_pid);
    strum->speed_set_rad_s = 0.0f;
    strum->position_error_rad = 0.0f;
    strum->angle_set_initialized = false;
    strum->angle_fdb_initialized = false;
    strum->angle_fdb_last_time = 0U;
    strum->angle_fdb_rad = 0.0f;
    strum->last_angle_fdb_wrapped_rad = 0.0f;
}

static void shoot_task_strum_update_angle(shoot_task_strum_t *strum,
                                          const MITMeasure_t *measure)
{
    const float position_range_rad = P_MAX - P_MIN;
    const float angle_wrapped_rad = measure->fdb.pos;

    if (!strum->angle_fdb_initialized)
    {
        strum->angle_fdb_rad = angle_wrapped_rad;
        strum->last_angle_fdb_wrapped_rad = angle_wrapped_rad;
        strum->angle_fdb_last_time = measure->fdb.last_fdb_time;
        strum->angle_fdb_initialized = true;
        return;
    }

    if (measure->fdb.last_fdb_time != strum->angle_fdb_last_time)
    {
        float angle_delta_rad = angle_wrapped_rad - strum->last_angle_fdb_wrapped_rad;

        if (angle_delta_rad > (position_range_rad * 0.5f))
        {
            angle_delta_rad -= position_range_rad;
        }
        else if (angle_delta_rad < -(position_range_rad * 0.5f))
        {
            angle_delta_rad += position_range_rad;
        }

        strum->angle_fdb_rad += angle_delta_rad;
        strum->last_angle_fdb_wrapped_rad = angle_wrapped_rad;
        strum->angle_fdb_last_time = measure->fdb.last_fdb_time;
    }
}

static void shoot_task_update_strum_state(shoot_task_control_t *control)
{
    const MITMeasure_t *measure;
    shoot_task_strum_t *strum;
    const uint32_t now = HAL_GetTick();

    if (control == NULL)
    {
        return;
    }

    measure = &MIT_MOTOR_MEASURE[SHOOT_STRUM_MIT_INDEX];
    strum = &control->strum;
    strum->torque_set_nm = measure->set.TOR;
    strum->feedback_valid = shoot_task_strum_online() &&
                            measure->fdb.last_fdb_time != 0U &&
                            (now - measure->fdb.last_fdb_time) <= SHOOT_STRUM_FDB_TIMEOUT;
    if (strum->feedback_valid)
    {
        strum->speed_rad_s_raw = measure->fdb.vel_raw;
        strum->speed_rad_s = measure->fdb.vel;
        strum->torque_nm = measure->fdb.tor;
    }
    else
    {
        strum->speed_rad_s_raw = 0.0f;
        strum->speed_rad_s = 0.0f;
        strum->torque_nm = 0.0f;
    }
}

/**
 * @brief 发送本周期摩擦轮电流与拨弹 MIT 命令。
 * @param control 发射控制状态和本周期命令。
 */
static void shoot_task_send_cmd(shoot_task_control_t *control)
{
    const MITMeasure_t *strum_measure;

    shoot_task_send_friction_current(control->fric1.give_current,
                                     control->fric2.give_current,
                                     control->fric3.give_current);
    if (control->rc == NULL)
    {
        return;
    }

    strum_measure = &MIT_MOTOR_MEASURE[SHOOT_STRUM_MIT_INDEX];
    shoot_task_send_strum_mit(strum_measure->set.POS,
                              strum_measure->set.VEL,
                              strum_measure->set.KP,
                              strum_measure->set.KD,
                              strum_measure->set.TOR);
}

/**
  * @brief          发送三路摩擦轮电流
  * @param[in]      fric1_current: 摩擦轮 1 电流，单位 mA
  * @param[in]      fric2_current: 摩擦轮 2 电流，单位 mA
  * @param[in]      fric3_current: 摩擦轮 3 电流，单位 mA
  * @retval         none
  */
static void shoot_task_send_friction_current(int16_t fric1_current, int16_t fric2_current, int16_t fric3_current)
{
    uint8_t data[8];
    int16_t fric1_cmd = shoot_task_current_ma_to_esc_cmd(fric1_current);
    int16_t fric2_cmd = shoot_task_current_ma_to_esc_cmd(fric2_current);
    int16_t fric3_cmd = shoot_task_current_ma_to_esc_cmd(fric3_current);

    data[0] = (uint8_t)((uint16_t)fric1_cmd >> 8);
    data[1] = (uint8_t)fric1_cmd;
    data[2] = (uint8_t)((uint16_t)fric2_cmd >> 8);
    data[3] = (uint8_t)fric2_cmd;
    data[4] = (uint8_t)((uint16_t)fric3_cmd >> 8);
    data[5] = (uint8_t)fric3_cmd;
    data[6] = 0U;
    data[7] = 0U;

    shoot_task_control.friction_can_cmd[0] = fric1_cmd;
    shoot_task_control.friction_can_cmd[1] = fric2_cmd;
    shoot_task_control.friction_can_cmd[2] = fric3_cmd;
    shoot_task_control.friction_can_send_status =
        canx_send_data(&hfdcan3, SHOOT_FRICTION_CMD_ID, data, 8U);
}

static void shoot_task_send_strum_mit(float pos, float vel, float kp, float kd, float torque_nm)
{
    CAN_cmd_MIT(&hfdcan2, DM_STRUM_CAN_ID, pos, vel, kp, kd, torque_nm);
}

static void shoot_task_motor_init(shoot_task_motor_t *motor,
                                  const motor_measure_t *measure,
                                  float direction,
                                  float b0,
                                  float response_time_s,
                                  float observer_ratio,
                                  float output_rate_limit)
{
    adrc_param_t param;

    if (motor == NULL)
    {
        return;
    }

    memset(motor, 0, sizeof(*motor));
    motor->measure = measure;
    motor->direction = direction;
    motor->speed_filter_alpha = SHOOT_FRIC_SPEED_FILTER_ALPHA;
    motor->adrc_params.b0 = b0;
    motor->adrc_params.response_time_s = response_time_s;
    motor->adrc_params.observer_bandwidth_ratio = observer_ratio;
    motor->adrc_params.tracking_gain = 0.0f;
    motor->adrc_params.max_current = SHOOT_FRIC_MAX_CURRENT;
    motor->adrc_params.output_rate_limit = output_rate_limit;
    motor->adrc_params.error_linear_zone = SHOOT_FRIC_ERROR_LINEAR_ZONE;
    motor->adrc_params.alpha1 = SHOOT_FRIC_ALPHA1;
    motor->adrc_params.alpha2 = SHOOT_FRIC_ALPHA2;

    param = shoot_task_motor_make_adrc_param(motor);

    ADRC_init(&motor->speed_adrc, &param);
    ADRC_reset(&motor->speed_adrc, 0.0f, 0.0f);
}

static adrc_param_t shoot_task_motor_make_adrc_param(const shoot_task_motor_t *motor)
{
    adrc_param_t param;

    param.sample_time_s = (float)SHOOT_CONTROL_TIME * 0.001f;
    param.b0 = motor->adrc_params.b0;
    param.controller_bandwidth = 5.0f / motor->adrc_params.response_time_s;
    param.observer_bandwidth_ratio = motor->adrc_params.observer_bandwidth_ratio;
    param.tracking_gain = motor->adrc_params.tracking_gain;
    param.max_out = motor->adrc_params.max_current;
    param.output_rate_limit = motor->adrc_params.output_rate_limit;
    param.error_linear_zone = motor->adrc_params.error_linear_zone;
    param.alpha1 = motor->adrc_params.alpha1;
    param.alpha2 = motor->adrc_params.alpha2;
    return param;
}

static bool shoot_task_motor_adrc_params_changed(const shoot_task_motor_t *motor)
{
    const ADRC_Config *active = &motor->speed_adrc.config;
    const adrc_param_t next = shoot_task_motor_make_adrc_param(motor);

    return active->sample_time_s != next.sample_time_s ||
           active->b0 != next.b0 ||
           active->controller_bandwidth != next.controller_bandwidth ||
           active->observer_bandwidth_ratio != next.observer_bandwidth_ratio ||
           active->tracking_gain != next.tracking_gain ||
           active->output_min != -next.max_out ||
           active->output_max != next.max_out ||
           active->output_rate_limit != next.output_rate_limit ||
           active->error_linear_zone != next.error_linear_zone ||
           active->alpha1 != next.alpha1 ||
           active->alpha2 != next.alpha2;
}

static void shoot_task_motor_apply_adrc_params(shoot_task_motor_t *motor)
{
    adrc_param_t param;

    if (motor == NULL || motor->adrc_params.response_time_s <= 0.0f ||
        motor->adrc_params.max_current <= 0.0f || motor->adrc_params.b0 <= 0.0f)
    {
        return;
    }
    if (!shoot_task_motor_adrc_params_changed(motor))
    {
        return;
    }

    param = shoot_task_motor_make_adrc_param(motor);
    ADRC_set_param(&motor->speed_adrc, &param);
}

static void shoot_task_motor_reset(shoot_task_motor_t *motor)
{
    if (motor == NULL)
    {
        return;
    }

    ADRC_reset(&motor->speed_adrc, motor->speed_rpm, 0.0f);
}

static void shoot_task_motor_hot_reset(shoot_task_motor_t *motor)
{
    if (motor == NULL)
    {
        return;
    }

    ADRC_hot_reset(&motor->speed_adrc,
                   motor->speed_rpm,
                   SHOOT_FRIC_TARGET_SPEED_RPM,
                   motor->give_current_a * motor->direction);
}

static float shoot_task_limit_current_a(float current_a, float max_current)
{
    if (current_a > max_current)
    {
        current_a = max_current;
    }
    else if (current_a < -max_current)
    {
        current_a = -max_current;
    }

    return current_a;
}

static int16_t shoot_task_current_a_to_current_ma(float current_a)
{
    float current_ma;

    current_ma = current_a * SHOOT_FRIC_MA_PER_A;
    return (int16_t)((current_ma >= 0.0f) ? (current_ma + 0.5f) : (current_ma - 0.5f));
}

static float shoot_task_current_ma_to_current_a(int16_t current_ma)
{
    return (float)current_ma / SHOOT_FRIC_MA_PER_A;
}

static int16_t shoot_task_current_ma_to_esc_cmd(int16_t current_ma)
{
    const float current_a = shoot_task_current_ma_to_current_a(current_ma);
    const float current_cmd = (current_a / SHOOT_FRIC_CURRENT_FULL_SCALE_A) *
                              SHOOT_FRIC_CURRENT_CMD_FULL_SCALE;

    return (int16_t)((current_cmd >= 0.0f) ? (current_cmd + 0.5f) : (current_cmd - 0.5f));
}

static float shoot_task_feedback_cmd_to_current_a(int16_t current_cmd)
{
    return ((float)current_cmd / SHOOT_FRIC_CURRENT_CMD_FULL_SCALE) * SHOOT_FRIC_CURRENT_FULL_SCALE_A;
}

static float shoot_task_current_a_to_input_torque_nm(float current_a)
{
    const float output_torque_nm = current_a * SHOOT_FRIC_OUTPUT_TORQUE_CONSTANT_NM_PER_A;

    return output_torque_nm / SHOOT_FRIC_REDUCTION_RATIO;
}

static void shoot_task_motor_update_current_physics(shoot_task_motor_t *motor)
{
    int16_t given_current = 0;

    if (motor == NULL)
    {
        return;
    }

    if (motor->measure != NULL)
    {
        given_current = motor->measure->given_current;
    }

    motor->given_current = given_current;
    motor->given_current_a = shoot_task_feedback_cmd_to_current_a(given_current);
    motor->give_input_torque_nm = shoot_task_current_a_to_input_torque_nm(motor->give_current_a);
    motor->given_input_torque_nm = shoot_task_current_a_to_input_torque_nm(motor->given_current_a);
}

static void shoot_task_motor_finalize_current(shoot_task_motor_t *motor)
{
    if (motor == NULL)
    {
        return;
    }

    motor->give_current_a = shoot_task_limit_current_a(motor->give_current_a,
                                                        motor->adrc_params.max_current);
    motor->give_current = shoot_task_current_a_to_current_ma(motor->give_current_a);
}

static float shoot_task_motor_calc(shoot_task_motor_t *motor, float target_speed_rpm)
{
    float current_output_a;

    if (motor == NULL)
    {
        return 0;
    }

    shoot_task_motor_apply_adrc_params(motor);
    current_output_a = ADRC_Calc(&motor->speed_adrc, motor->speed_rpm, target_speed_rpm);
    current_output_a *= motor->direction;

    return current_output_a;
}

static bool shoot_task_motor_should_trigger_feedforward(const shoot_task_motor_t *motor,
                                                        float trigger_drop_rpm,
                                                        float min_speed_ratio)
{
#if (SHOOT_FRIC_FF_ENABLE == 0)
    (void)motor;
    (void)trigger_drop_rpm;
    (void)min_speed_ratio;
    return false;
#else
    float min_speed;
    float speed_drop;

    if (motor == NULL)
    {
        return false;
    }

    min_speed = SHOOT_FRIC_TARGET_SPEED_RPM * min_speed_ratio;
    speed_drop = motor->prev_speed_rpm - motor->speed_rpm;

    return ((motor->prev_speed_rpm >= min_speed) &&
            (speed_drop >= trigger_drop_rpm));
#endif
}

static void shoot_task_motor_apply_feedforward(shoot_task_motor_t *motor)
{
#if (SHOOT_FRIC_FF_ENABLE != 0)
    if (motor == NULL)
    {
        return;
    }

    {
        motor->give_current_a += (float)motor->ff_current * motor->direction;
        motor->give_current_a = shoot_task_limit_current_a(motor->give_current_a,
                                                            motor->adrc_params.max_current);
    }
#else
    (void)motor;
#endif
}

static void shoot_task_update_history(shoot_task_control_t *control)
{
    if (control == NULL)
    {
        return;
    }

    control->fric1.prev_speed_rpm = control->fric1.last_speed_rpm;
    control->fric2.prev_speed_rpm = control->fric2.last_speed_rpm;
    control->fric3.prev_speed_rpm = control->fric3.last_speed_rpm;
    control->fric1.last_speed_rpm = control->fric1.speed_rpm;
    control->fric2.last_speed_rpm = control->fric2.speed_rpm;
    control->fric3.last_speed_rpm = control->fric3.speed_rpm;
}

static void shoot_task_update_bullet_speed_estimate(shoot_task_control_t *control)
{
    if (control == NULL)
    {
        return;
    }

    if (!control->bullet_speed_est_active &&
        shoot_task_should_start_bullet_speed_estimate(control))
    {
        shoot_task_start_bullet_speed_estimate(control);
    }

    if (!control->bullet_speed_est_active)
    {
        return;
    }

    control->bullet_speed_min_fric1_rpm =
        shoot_task_min_float(control->bullet_speed_min_fric1_rpm,
                             control->fric1.speed_rpm);
    control->bullet_speed_min_fric2_rpm =
        shoot_task_min_float(control->bullet_speed_min_fric2_rpm,
                             control->fric2.speed_rpm);
    control->bullet_speed_min_fric3_rpm =
        shoot_task_min_float(control->bullet_speed_min_fric3_rpm,
                             control->fric3.speed_rpm);

    if (control->bullet_speed_est_ticks > 0U)
    {
        control->bullet_speed_est_ticks--;
    }

    if (control->bullet_speed_est_ticks == 0U)
    {
        float speed_drop_rpm;

        control->bullet_speed_min_avg_rpm =
            shoot_task_avg3(control->bullet_speed_min_fric1_rpm,
                            control->bullet_speed_min_fric2_rpm,
                            control->bullet_speed_min_fric3_rpm);
        speed_drop_rpm =
            control->bullet_speed_start_avg_rpm -
            control->bullet_speed_min_avg_rpm;
        if (speed_drop_rpm < 0.0f)
        {
            speed_drop_rpm = 0.0f;
        }

        control->estimated_bullet_speed_mps =
            speed_drop_rpm * SHOOT_BULLET_SPEED_EST_COEFF_MPS_PER_RPM;
        control->bullet_speed_est_active = false;
    }
}

static bool shoot_task_should_start_bullet_speed_estimate(const shoot_task_control_t *control)
{
    float stable_speed_avg_rpm;

    if (control == NULL)
    {
        return false;
    }

    stable_speed_avg_rpm =
        shoot_task_avg3(control->fric1.last_speed_rpm,
                        control->fric2.last_speed_rpm,
                        control->fric3.last_speed_rpm);
    if (stable_speed_avg_rpm <
        SHOOT_FRIC_TARGET_SPEED_RPM * SHOOT_BULLET_SPEED_EST_MIN_SPEED_RATIO)
    {
        return false;
    }

    return (((control->fric1.last_speed_rpm - control->fric1.speed_rpm) >=
             SHOOT_BULLET_SPEED_EST_TRIGGER_DROP_RPM) ||
            ((control->fric2.last_speed_rpm - control->fric2.speed_rpm) >=
             SHOOT_BULLET_SPEED_EST_TRIGGER_DROP_RPM) ||
            ((control->fric3.last_speed_rpm - control->fric3.speed_rpm) >=
             SHOOT_BULLET_SPEED_EST_TRIGGER_DROP_RPM));
}

static void shoot_task_start_bullet_speed_estimate(shoot_task_control_t *control)
{
    if (control == NULL)
    {
        return;
    }

    control->bullet_speed_est_active = true;
    control->bullet_speed_est_ticks =
        shoot_task_ms_to_ticks(SHOOT_BULLET_SPEED_EST_WINDOW_MS);
    control->bullet_speed_start_avg_rpm =
        shoot_task_avg3(control->fric1.last_speed_rpm,
                        control->fric2.last_speed_rpm,
                        control->fric3.last_speed_rpm);
    control->bullet_speed_min_fric1_rpm = control->fric1.speed_rpm;
    control->bullet_speed_min_fric2_rpm = control->fric2.speed_rpm;
    control->bullet_speed_min_fric3_rpm = control->fric3.speed_rpm;
    control->bullet_speed_min_avg_rpm =
        shoot_task_avg3(control->bullet_speed_min_fric1_rpm,
                        control->bullet_speed_min_fric2_rpm,
                        control->bullet_speed_min_fric3_rpm);
}

static void shoot_task_update_fire_detect(shoot_task_control_t *control)
{
    float speed_drop_rpm = 0.0f;

    if (control == NULL)
    {
        return;
    }

    control->fire_detected = false;

    if (control->fire_detect_latch_ticks > 0U)
    {
        control->fire_detect_latch_ticks--;
        if (control->fire_detect_latch_ticks == 0U)
        {
            control->fire_detect_latched = false;
        }
    }

    if (!control->fire_detect_latched &&
        !control->fire_detect_active &&
        shoot_task_should_start_fire_detect(control, &speed_drop_rpm))
    {
        control->fire_detect_active = true;
        control->fire_detect_ticks =
            shoot_task_ms_to_ticks(SHOOT_FIRE_DETECT_WINDOW_MS);
        control->fire_detect_speed_drop_rpm = speed_drop_rpm;
        control->fire_detect_current_a = 0.0f;
    }

    if (!control->fire_detect_active)
    {
        return;
    }

    control->fire_detect_current_a =
        shoot_task_max3(control->fire_detect_current_a,
                        shoot_task_get_fire_detect_current_a(control),
                        0.0f);

    if (control->fire_detect_current_a >= SHOOT_FIRE_DETECT_CURRENT_A)
    {
        shoot_task_set_fire_detected(control);
        return;
    }

    if (control->fire_detect_ticks > 0U)
    {
        control->fire_detect_ticks--;
    }

    if (control->fire_detect_ticks == 0U)
    {
        control->fire_detect_active = false;
    }
}

/**
  * @brief          更新发射热量自然冷却和禁发状态
  * @note           热量每 50 ms 下降 1，对应每秒下降 20；预测下一发达到上限时置位禁发。
  * @retval         none
  */
static void shoot_task_update_heat_model(shoot_task_control_t *control)
{
    uint16_t decay_ticks;

    if (control == NULL)
    {
        return;
    }

    decay_ticks = shoot_task_ms_to_ticks(SHOOT_HEAT_DECAY_INTERVAL_MS);
    if (control->heat > 0U)
    {
        if (control->heat_cool_ticks < decay_ticks)
        {
            control->heat_cool_ticks++;
        }
        else
        {
            control->heat--;
            control->heat_cool_ticks = 0U;
        }
    }
    else
    {
        control->heat_cool_ticks = 0U;
    }

    control->heat_limit_active = shoot_task_fire_heat_would_over_limit(control);
}

static uint16_t shoot_task_ms_to_ticks(uint16_t ms)
{
    uint16_t ticks;

    ticks = (uint16_t)((ms + SHOOT_CONTROL_TIME - 1U) / SHOOT_CONTROL_TIME);
    if (ticks == 0U)
    {
        ticks = 1U;
    }

    return ticks;
}

static float shoot_task_avg3(float a, float b, float c)
{
    return (a + b + c) / 3.0f;
}

static float shoot_task_max3(float a, float b, float c)
{
    float max_value = a;

    if (b > max_value)
    {
        max_value = b;
    }

    if (c > max_value)
    {
        max_value = c;
    }

    return max_value;
}

static bool shoot_task_should_start_fire_detect(const shoot_task_control_t *control, float *speed_drop_rpm)
{
    float stable_speed_avg_rpm;
    float max_speed_drop_rpm;

    if (control == NULL)
    {
        return false;
    }

    stable_speed_avg_rpm =
        shoot_task_avg3(control->fric1.last_speed_rpm,
                        control->fric2.last_speed_rpm,
                        control->fric3.last_speed_rpm);
    if (stable_speed_avg_rpm <
        SHOOT_FRIC_TARGET_SPEED_RPM * SHOOT_FIRE_DETECT_MIN_SPEED_RATIO)
    {
        return false;
    }

    max_speed_drop_rpm =
        shoot_task_max3(control->fric1.last_speed_rpm - control->fric1.speed_rpm,
                        control->fric2.last_speed_rpm - control->fric2.speed_rpm,
                        control->fric3.last_speed_rpm - control->fric3.speed_rpm);
    if (speed_drop_rpm != NULL)
    {
        *speed_drop_rpm = max_speed_drop_rpm;
    }

    return (max_speed_drop_rpm >= SHOOT_FIRE_DETECT_TRIGGER_DROP_RPM);
}

static float shoot_task_get_fire_detect_current_a(const shoot_task_control_t *control)
{
    if (control == NULL)
    {
        return 0.0f;
    }

    return shoot_task_max3(fabsf(control->fric1.given_current_a),
                           fabsf(control->fric2.given_current_a),
                           fabsf(control->fric3.given_current_a));
}

static void shoot_task_set_fire_detected(shoot_task_control_t *control)
{
    if (control == NULL)
    {
        return;
    }

    control->fire_detected = true;
    control->fire_detect_latched = true;
    control->fire_detect_latch_ticks =
        shoot_task_ms_to_ticks(SHOOT_FIRE_DETECT_LATCH_MS);
    control->fired_bullet_count++;
    if ((uint32_t)control->heat + SHOOT_HEAT_PER_BULLET >= SHOOT_HEAT_LIMIT)
    {
        control->heat = SHOOT_HEAT_LIMIT;
    }
    else
    {
        control->heat = (uint16_t)(control->heat + SHOOT_HEAT_PER_BULLET);
    }
    control->heat_limit_active = shoot_task_fire_heat_would_over_limit(control);
    control->fire_detect_active = false;
    control->fire_detect_ticks = 0U;
}

/**
  * @brief          预测下一发是否会触发热量禁发
  * @retval         true 表示下一发会达到或超过热量上限
  */
static bool shoot_task_fire_heat_would_over_limit(const shoot_task_control_t *control)
{
    if (control == NULL)
    {
        return true;
    }

    return ((uint32_t)control->heat + SHOOT_HEAT_PER_BULLET) >= SHOOT_HEAT_LIMIT;
}

static float shoot_task_min_float(float a, float b)
{
    return (a < b) ? a : b;
}

static bool shoot_task_motor_ready(const shoot_task_motor_t *motor, uint32_t now)
{
    if (motor == NULL || motor->measure == NULL)
    {
        return false;
    }

    if ((now - motor->measure->last_fdb_time) > SHOOT_FRIC_FDB_TIMEOUT)
    {
        return false;
    }

    if (motor->measure->temperate >= SHOOT_FRIC_TEMP_LIMIT)
    {
        return false;
    }

    return true;
}
#endif
