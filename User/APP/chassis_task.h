/**
  * @file       chassis_task.h
  * @brief      底盘任务数据结构与接口声明
  * @note       定义底盘模式、电机状态、规划速度、前馈和制动补偿字段。
  */
#ifndef CHASSIS_TASK_H
#define CHASSIS_TASK_H

#include "bsp_fdcan.h"
#include "gimbal_task.h"
#include "hwt_imu.h"
#include "pid.h"
#include "robot_param.h"
#include "remote_control.h"
#include "struct_typedef.h"
#include "user_lib.h"

#define rc_deadband_limit(input, output, dealine)       \
{                                                       \
    if ((input) > (dealine) || (input) < -(dealine))    \
    {                                                   \
        (output) = (input);                             \
    }                                                   \
    else                                                \
    {                                                   \
        (output) = 0;                                   \
    }                                                   \
}

typedef enum
{
    CHASSIS_VECTOR_NO_MOVE = 0,
    CHASSIS_VECTOR_FOLLOW_GIMBAL_YAW,
    CHASSIS_VECTOR_YAW_HOLD,
    CHASSIS_VECTOR_SPIN,
    CHASSIS_VECTOR_TRANSLATE, /**< 按云台航向平移，旋转目标为零。 */
    CHASSIS_VECTOR_NAVIGATION, /**< 按里程计世界坐标目标执行定位导航。 */
} chassis_mode_e;

typedef struct
{
    const motor_measure_t *chassis_motor_measure;
    fp32 speed;
    fp32 speed_filtered;
    fp32 speed_rad_s;
    fp32 speed_set;
    int16_t give_current;
    fp32 given_current_a;
} chassis_motor_t;

typedef struct
{
    volatile uint32_t update_sequence;
    fp32 x_mm;
    fp32 y_mm;
    fp32 yaw_deg;
    fp32 gyro_dps;
    fp32 vx_mps;
    fp32 vy_mps;
    uint16_t can_id;
    uint8_t data_len;
    uint8_t valid;
    uint32_t last_update_tick;
    uint8_t raw[48];
} chassis_odometer_t;

typedef struct
{
    fp32 x_mm;
    fp32 y_mm;
} chassis_nav_point_t;

typedef struct
{
    volatile uint32_t target_sequence;
    volatile uint32_t pose_sequence;
    uint32_t planned_target_sequence;
    uint32_t applied_pose_sequence;
    fp32 target_x_mm;       // 导航目标世界坐标 x，单位 mm
    fp32 target_y_mm;       // 导航目标世界坐标 y，单位 mm
    fp32 target_yaw_deg;    // 导航目标航向，逆时针为正，单位 deg
    fp32 requested_x_mm;    // 待标定的机器人地图 x 坐标，单位 mm
    fp32 requested_y_mm;    // 待标定的机器人地图 y 坐标，单位 mm
    fp32 requested_yaw_deg; // 待标定的机器人地图航向，单位 deg
    fp32 odom_origin_x_mm;  // 标定时里程计 x 坐标，单位 mm
    fp32 odom_origin_y_mm;  // 标定时里程计 y 坐标，单位 mm
    fp32 map_origin_x_mm;   // 标定时地图 x 坐标，单位 mm
    fp32 map_origin_y_mm;   // 标定时地图 y 坐标，单位 mm
    fp32 yaw_offset_deg;    // 里程计航向到地图航向的旋转偏置，单位 deg
    fp32 map_x_mm;          // 当前机器人地图 x 坐标，单位 mm
    fp32 map_y_mm;          // 当前机器人地图 y 坐标，单位 mm
    fp32 map_yaw_deg;       // 当前机器人地图航向，单位 deg
    fp32 error_x_mm;        // 当前世界坐标 x 误差，单位 mm
    fp32 error_y_mm;        // 当前世界坐标 y 误差，单位 mm
    fp32 error_yaw_deg;     // 当前最短航向误差，单位 deg
    fp32 distance_mm;       // 当前平面位置误差，单位 mm
    chassis_nav_point_t path[CHASSIS_NAV_MAX_WAYPOINTS];
    uint8_t active;         // 导航目标是否生效
    uint8_t arrived;        // 位置和航向是否均已到达
    uint8_t odometer_online; // 里程计数据是否在有效时限内
    uint8_t pose_valid;     // 里程计到地图坐标的标定是否有效
    uint8_t plan_valid;     // 当前静态地图路径是否有效
    uint8_t path_length;    // 当前路径点数量
    uint8_t path_index;     // 当前跟踪的路径点索引
    uint8_t replan_required; // 是否需要从当前位置重新规划
} chassis_navigation_t;

typedef struct
{
    uint32_t spin_start_tick;              // 小陀螺正弦变速的起始时刻，单位 ms
    uint8_t spin_wave_active;              // 小陀螺正弦变速是否已启动
    uint8_t spin_exit_transition_active;   // 小陀螺退出时的平滑减速标志
} chassis_spin_t;

typedef struct
{
    fp32 last_vx_plan_ff;    // 前馈计算使用的上一周期规划纵向速度
    fp32 last_vy_plan_ff;    // 前馈计算使用的上一周期规划横向速度
    fp32 last_wz_plan_ff;    // 前馈计算使用的上一周期规划旋转角速度
    fp32 body_ff_ax;         // 车体纵向加速度前馈量
    fp32 body_ff_ay;         // 车体横向加速度前馈量
    fp32 body_ff_alpha;      // 车体旋转角加速度前馈量
    fp32 body_ff_current[4]; // 分配到各驱动电机的前馈电流
    uint8_t body_ff_init;    // 车体前馈历史量是否已初始化
} chassis_feedforward_t;

typedef struct
{
    fp32 vx;                                           // 反馈的底盘纵向速度
    fp32 vy;                                           // 反馈的底盘横向速度
    fp32 wz;                                           // 反馈的底盘旋转角速度，单位 rad/s
    fp32 chassis_relative_angle;                       // 底盘相对云台的反馈角度
    fp32 chassis_relative_angle_vel;                   // 底盘相对云台的反馈角速度
    fp32 chassis_yaw_rate;                             // 底盘航向反馈角速度，单位 rad/s
    fp32 chassis_yaw;                                  // 底盘航向反馈角度
    fp32 chassis_pitch;                                // 底盘俯仰反馈角度
    fp32 chassis_roll;                                 // 底盘横滚反馈角度
    fp32 chassis_yaw_rate_filtered;                    // 滤波后的底盘航向角速度
    first_order_filter_type_t chassis_yaw_rate_filter; // 底盘航向角速度反馈滤波器
} chassis_feedback_t;

typedef struct
{
    fp32 model_3508_out[4];             // 各电机模型控制计算的电流输出
    fp32 model_accel[4];                // 各电机模型使用的目标加速度
    fp32 model_last_speed_set[4];       // 各电机模型上一周期的目标转速
    uint8_t stop_brake_active[4];       // 各电机停车制动是否生效
    fp32 motor_current_limit_a[4];      // 各电机当前电流限值，单位 A
    fp32 last_motor_current_limit_a[4]; // 各电机上一周期的电流限值，单位 A
} chassis_motor_control_t;

typedef struct
{
    fp32 vx_set;        // 底盘纵向速度目标
    fp32 vy_set;        // 底盘横向速度目标
    fp32 wz_set;        // 底盘旋转角速度目标，单位 rad/s
    fp32 vx_plan;       // 规划后的底盘纵向速度
    fp32 vy_plan;       // 规划后的底盘横向速度
    fp32 wz_plan;       // 速度修正前的规划旋转角速度，单位 rad/s
    fp32 vx_plan_accel; // 规划纵向加速度
    fp32 vy_plan_accel; // 规划横向加速度
    fp32 wz_plan_accel; // 规划旋转角加速度
    fp32 vx_max_speed;  // 纵向速度上限
    fp32 vx_min_speed;  // 纵向速度下限
    fp32 vy_max_speed;  // 横向速度上限
    fp32 vy_min_speed;  // 横向速度下限
    fp32 wz_control;    // 叠加车体速度修正后用于车轮逆解的角速度，单位 rad/s
} chassis_motion_t;

typedef struct
{
    fp32 chassis_relative_angle_target;  // 底盘相对云台的原始目标角度
    fp32 chassis_relative_angle_set;     // 底盘相对云台的控制设定角度
    fp32 chassis_relative_angle_set_vel; // 底盘相对云台的设定角速度
    fp32 chassis_yaw_target;             // 底盘航向的原始目标角度
    fp32 chassis_yaw_set;                // 底盘航向的控制设定角度
    fp32 chassis_yaw_set_vel;            // 底盘航向设定角速度
    fp32 chassis_yaw_set_vel_filtered;   // 滤波后的底盘航向设定角速度
    fp32 wz_speed_pi_iout;               // 旋转角速度 PI 控制的积分输出
} chassis_heading_t;

typedef struct
{
    fp32 body_vel_brake_error_vx;   // 车体纵向速度制动误差
    fp32 body_vel_brake_error_vy;   // 车体横向速度制动误差
    fp32 body_vel_brake_error_wz;   // 车体旋转角速度制动误差
    fp32 body_vel_brake_current[4]; // 分配到各驱动电机的制动补偿电流
} chassis_brake_t;

typedef struct
{
    const RC_ctrl_t *chassis_RC;                       // 遥控器输入数据
    const gimbal_motor_t *chassis_yaw_motor;           // 云台yaw电机状态，用于底盘跟随
    chassis_mode_e chassis_mode;                       // 底盘运动模式
    chassis_mode_e last_chassis_mode;                  // 上一周期的底盘运动模式
    chassis_motor_t chassis_3508[4];                   // 底盘电机（3508）数据
    chassis_odometer_t odometer;                       // 里程计接收和解析状态
    chassis_navigation_t navigation;                   // 自动哨兵定位导航状态
    chassis_feedback_t feedback;                       // 车体速度、姿态和航向反馈
    pid_type_def chassis_angle_pid;                    // 底盘航向角控制器
    pid_type_def motor_speed_pid[4];                   // 四个底盘电机速度 PID
    chassis_spin_t chassis_spin;                       // 底盘小陀螺控制器
	first_order_filter_type_t chassis_cmd_slow_set_vx;  // 遥控器纵向速度指令的平滑滤波器
    first_order_filter_type_t chassis_cmd_slow_set_vy;  // 遥控器横向速度指令的平滑滤波器
    first_order_filter_type_t chassis_yaw_set_vel_filter; // 底盘航向设定角速度滤波器
    first_order_filter_type_t wheel_speed_filter[4];    // 各驱动电机的速度反馈滤波器
	chassis_feedforward_t feedforward;                  // 车体加速度前馈控制状态

	chassis_motor_control_t motor_control; // 底盘轮端模型与电流限制状态
    chassis_motion_t motion;              // 底盘速度目标与规划状态
    chassis_heading_t heading;            // 航向目标与角速度闭环状态
    chassis_brake_t brake;                // 车体速度制动补偿状态

} chassis_move_t;

/**
  * @brief          底盘任务入口
  * @retval         none
  */
extern void chassis_task(void *pvParameters);

void chassis_odometer_can_rx(uint16_t can_id, const uint8_t *data, uint8_t len);

extern chassis_move_t chassis_move;

#endif
