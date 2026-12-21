/**
  * @file       shoot_task.h
  * @brief      发射控制状态与接口声明
  * @note       定义发射模式和状态结构体，控制参数统一由 robot_param.h 引入。
  */
#ifndef SHOOT_TASK_H
#define SHOOT_TASK_H

#include <stdbool.h>
#include <stdint.h>

#include "adrc.h"
#include "bsp_fdcan.h"
#include "pid.h"
#include "robot_param.h"
#include "remote_control.h"

typedef enum
{
    SHOOT_TASK_STOP = 0,
    SHOOT_TASK_READY_FRIC,
} shoot_task_mode_e;

/** @brief 每路摩擦轮的在线 ADRC 参数；修改后控制周期自动应用。 */
typedef struct
{
    float b0;
    float response_time_s;
    float observer_bandwidth_ratio;
    float tracking_gain;
    float max_current;
    float output_rate_limit;
    float error_linear_zone;
    float alpha1;
    float alpha2;
} shoot_task_adrc_params_t;

typedef struct
{
    float direction;
    float speed_rad_s;
    float position_kp;
    float position_ki;
    float position_kd;
    float position_max_iout;
    float speed_kp;
    float speed_ki;
    float speed_kd;
    float speed_max_out_nm;
    float speed_max_iout_nm;
    float torque_ff_nm;
} shoot_task_strum_params_t;

typedef struct
{
    shoot_task_strum_params_t params;
    pid_type_def position_pid;
    pid_type_def speed_pid;
    float angle_set_rad;
    float angle_fdb_rad;
    float last_angle_fdb_wrapped_rad;
    float position_error_rad;
    uint32_t angle_fdb_last_time;
    float speed_rad_s_raw;
    float speed_rad_s;
    float speed_set_rad_s;
    float torque_nm;
    float torque_set_nm;
    bool angle_set_initialized;
    bool angle_fdb_initialized;
    bool feedback_valid;
} shoot_task_strum_t;

typedef struct
{
    const motor_measure_t *measure;
    adrc_type_def speed_adrc;
    shoot_task_adrc_params_t adrc_params;
    float speed_rpm_raw;
    float speed_rpm;
    float speed_mps;
    float speed_filter_alpha;
    float speed_set_rpm;
    uint32_t speed_filter_last_fdb_time;
    bool speed_filter_initialized;
    float last_speed_rpm;
    float prev_speed_rpm;
    float direction;
    uint16_t ff_ticks;
    uint16_t ff_cooldown_ticks;
    float ff_current;
    int16_t give_current;
    int16_t given_current;
    float give_current_a;
    float given_current_a;
    float give_input_torque_nm;
    float given_input_torque_nm;
} shoot_task_motor_t;

typedef struct
{
    shoot_task_mode_e mode;
    shoot_task_mode_e last_mode;
    const RC_ctrl_t *rc;
    bool friction_enable;
    shoot_task_strum_t strum;
    shoot_task_motor_t fric1;
    shoot_task_motor_t fric2;
    shoot_task_motor_t fric3;
    bool bullet_speed_est_active;
    uint16_t bullet_speed_est_ticks;
    float bullet_speed_start_avg_rpm;
    float bullet_speed_min_fric1_rpm;
    float bullet_speed_min_fric2_rpm;
    float bullet_speed_min_fric3_rpm;
    float bullet_speed_min_avg_rpm;
    float estimated_bullet_speed_mps;
    bool fire_detect_active;
    bool fire_detected;
    bool fire_detect_latched;
    uint16_t fire_detect_ticks;
    uint16_t fire_detect_latch_ticks;
    uint32_t fired_bullet_count;
    float fire_detect_speed_drop_rpm;
    float fire_detect_current_a;
    uint16_t heat;
    uint16_t heat_cool_ticks;
    bool heat_limit_active;
    bool friction_control_active;
    bool friction_online;
    bool friction_feedback_ready;
    uint8_t friction_can_send_status;
    int16_t friction_can_cmd[3];
} shoot_task_control_t;

extern shoot_task_control_t shoot_task_control;

void shoot_init(void);
void shoot_control_loop(void);
void shoot_task_init(void);
void shoot_task_loop(void);

#endif
