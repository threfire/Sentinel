/**
  * @file       chassis_navigation.h
  * @brief      自动哨兵静态地图定位导航接口
  * @note       提供里程计地图标定、目标设置、静态路径规划和路径跟踪。
  */
#ifndef CHASSIS_NAVIGATION_H
#define CHASSIS_NAVIGATION_H

#include "chassis_task.h"

/** @brief 初始化自动哨兵导航状态和默认起点、目标点。 */
void chassis_navigation_init(chassis_move_t *chassis_move_nav);
/** @brief 刷新里程计到地图坐标的定位结果。 */
void chassis_navigation_update(chassis_move_t *chassis_move_nav);
/** @brief 设置目标地图坐标，位置单位 m，航向单位 deg。 */
uint8_t chassis_navigation_set_target(fp32 target_x_m, fp32 target_y_m, fp32 target_yaw_deg);
/** @brief 将当前里程计位置标定为指定地图坐标，位置单位 m，航向单位 deg。 */
uint8_t chassis_navigation_set_pose(fp32 current_x_m, fp32 current_y_m, fp32 current_yaw_deg);
/** @brief 停止当前导航目标。 */
void chassis_navigation_stop(void);
/** @brief 进入导航模式时请求从当前位置重新规划。 */
void chassis_navigation_mode_enter(chassis_move_t *chassis_move_nav);
/** @brief 计算当前周期车体坐标速度，平移单位 m/s，旋转单位 rad/s。 */
void chassis_navigation_control(fp32 *vx_body, fp32 *vy_body, fp32 *wz_set, chassis_move_t *chassis_move_nav);

#endif
