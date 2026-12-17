/**
  * @file       shoot.h
  * @brief      M2006/C610 摩擦轮发射控制接口声明
  * @note       声明发射模块初始化和周期控制接口。
  */
#ifndef SHOOT_H
#define SHOOT_H

#include "shoot_task.h"

void shoot_init(void);
void shoot_control_loop(void);

#endif
