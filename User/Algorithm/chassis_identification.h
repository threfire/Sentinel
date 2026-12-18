#ifndef CHASSIS_IDENTIFICATION_H
#define CHASSIS_IDENTIFICATION_H

#include "struct_typedef.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
	fp32 accel_gain[4];	// 轮加速度前馈系数，单位 电流命令计数/(m/s^2)
	fp32 speed_gain[4];	// 轮速度前馈系数，单位 电流命令计数/(m/s)
	fp32 friction[4];	// 等效摩擦前馈电流，单位 电流命令计数
	uint8_t valid;			// 参数是否经过有效辨识或从 Flash 恢复
} chassis_identification_params_t;

extern volatile uint8_t chassis_identification_enable;
extern chassis_identification_params_t chassis_identification_params;

void chassis_identification_init(void);
/** @brief 输入单轮目标和实测速度（m/s）、反馈电流计数及反馈接收时间（ms）。 */
void chassis_identification_update(uint8_t motor, fp32 speed_set, fp32 speed_fdb,
                                   fp32 current_fdb, uint32_t tick_ms);
fp32 chassis_identification_excitation(uint32_t tick_ms);
void chassis_identification_service(void);

#ifdef __cplusplus
}
#endif

#endif
