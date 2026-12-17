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
#include "robot_param.h"
#include "remote_control.h"

typedef enum
{
    SHOOT_TASK_STOP = 0,
    SHOOT_TASK_READY_FRIC,
} shoot_task_mode_e;

typedef struct
{
    const motor_measure_t *measure;
    adrc_type_def speed_adrc;
    float speed_rpm;
    float speed_mps;
    float speed_set_rpm;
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
