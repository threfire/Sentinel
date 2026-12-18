/**
  * @file       shoot.h
  * @brief      M2006/C610 摩擦轮发射控制接口声明
  * @note       声明发射模块初始化和周期控制接口。
  */
#ifndef SHOOT_H
#define SHOOT_H

#include "shoot_task.h"
#include "motor_identification.h"

/** @brief 置 1 观察摩擦轮现有运动，置 0 暂停辨识。 */
extern volatile uint8_t friction_identification_enable;
/** @brief fric1 至 fric3 电机输入轴的辨识结果。 */
extern motor_identification_t friction_identification[3];

void shoot_init(void);
void shoot_control_loop(void);

#endif
