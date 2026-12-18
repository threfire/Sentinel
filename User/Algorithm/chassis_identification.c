/**
 * @file chassis_identification.c
 * @brief 四轮反馈积分辨识和双扇区参数存储。
 * @note 估计器和窗口方法来自 LYHrmer/gimbal-lqr-eso 的 experimental/online_rls
 *       （22d8d3a），许可见 rls_shadow.LICENSE。估计值只供观察和保存。
 */
#include "chassis_identification.h"
#include "rls_shadow.h"
#include "w25q64.h"
#include "robot_param.h"
#include "FreeRTOS.h"
#include "task.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

/* W25Q64 末尾两个独立扇区用于辨识参数双记录存储。 */
#define CHASSIS_ID_SLOT0_ADDR       0x7FE000U
#define CHASSIS_ID_SLOT1_ADDR       0x7FF000U
#define CHASSIS_ID_MAGIC            0x43494431U
#define CHASSIS_ID_VERSION          1U
#define CHASSIS_ID_WINDOW_MS        20U     /* 单个积分窗口时长 */
#define CHASSIS_ID_HISTORY          100U    /* 激励检查使用的最近窗口数 */
#define CHASSIS_ID_PUBLISH_COUNT    50U     /* 各轮累计接受约 1 s 数据 */
#define CHASSIS_ID_CURRENT_SCALE    1000.0f /* 电流计数归一化基准 */
#define CHASSIS_ID_GAIN_SCALE       10000.0f /* 速度和加速度基准分别为 0.1 m/s、0.1 m/s² */
#define CHASSIS_ID_EXCITATION_SPEED 0.12f
#define CHASSIS_ID_EXCITATION_PERIOD_MS 5000U
#define CHASSIS_ID_SAVE_INTERVAL_MS 30000U

typedef struct
{
	uint32_t magic;
	uint32_t version;
	uint32_t sequence;
	chassis_identification_params_t params;
	uint32_t crc;
} chassis_id_record_t;

typedef struct
{
	RlsShadow estimator;
	fp32 history[CHASSIS_ID_HISTORY][3];
	uint8_t index;
	uint8_t count;
	uint8_t accepted;
	uint8_t started;
	uint32_t last_tick;
	uint32_t elapsed_ms;
	fp32 start_speed;
	fp32 last[3];     /* 上一帧速度、摩擦方向、反馈电流 */
	fp32 integral[3]; /* 三项按毫秒做梯形积分 */
} chassis_id_rls_t;

volatile uint8_t chassis_identification_enable = 0U;
chassis_identification_params_t chassis_identification_params;

static chassis_id_rls_t rls[4];
static volatile uint8_t save_pending;
static chassis_identification_params_t saved_params;
static uint8_t saved_params_valid;
static uint32_t last_save_tick;
static uint32_t record_sequence;
static uint32_t active_slot = CHASSIS_ID_SLOT0_ADDR;

static uint32_t chassis_id_crc32(const uint8_t *data, uint32_t length)
{
	uint32_t crc = 0xFFFFFFFFU;
	uint32_t i;
	uint8_t bit;

	for (i = 0U; i < length; i++)
	{
		crc ^= data[i];
		for (bit = 0U; bit < 8U; bit++)
		{
			crc = (crc & 1U) ? ((crc >> 1U) ^ 0xEDB88320U) : (crc >> 1U);
		}
	}
	return ~crc;
}

static uint8_t chassis_id_record_valid(const chassis_id_record_t *record)
{
	uint8_t i;
	if ((record->magic != CHASSIS_ID_MAGIC) || (record->version != CHASSIS_ID_VERSION) ||
		(record->crc != chassis_id_crc32((const uint8_t *)record, (uint32_t)offsetof(chassis_id_record_t, crc))) ||
		(record->params.valid == 0U))
	{
		return 0U;
	}
	for (i = 0U; i < 4U; i++)
	{
		if (!isfinite(record->params.accel_gain[i]) || !isfinite(record->params.speed_gain[i]) ||
			!isfinite(record->params.friction[i]) || fabsf(record->params.accel_gain[i]) > 20000.0f ||
			fabsf(record->params.speed_gain[i]) > 20000.0f || fabsf(record->params.friction[i]) > 16000.0f)
		{
			return 0U;
		}
	}
	return 1U;
}

static uint8_t chassis_id_params_changed(const chassis_identification_params_t *params)
{
	uint8_t i;
	if (saved_params_valid == 0U) return 1U;
	for (i = 0U; i < 4U; i++)
	{
		if ((fabsf(params->accel_gain[i] - saved_params.accel_gain[i]) > 2.0f) ||
			(fabsf(params->speed_gain[i] - saved_params.speed_gain[i]) > 5.0f) ||
			(fabsf(params->friction[i] - saved_params.friction[i]) > 2.0f))
		{
			return 1U;
		}
	}
	return 0U;
}

static uint8_t chassis_id_read_record(uint32_t address, chassis_id_record_t *record)
{
	if (OSPI_W25Qxx_ReadBuffer((uint8_t *)record, address, sizeof(*record)) != OSPI_W25Qxx_OK)
	{
		return 0U;
	}
	return chassis_id_record_valid(record);
}

void chassis_identification_init(void)
{
	chassis_id_record_t record0;
	chassis_id_record_t record1;
	uint8_t valid0;
	uint8_t valid1;
	uint8_t i;

	memset(&chassis_identification_params, 0, sizeof(chassis_identification_params));
	memset(rls, 0, sizeof(rls));
	memset(&saved_params, 0, sizeof(saved_params));
	saved_params_valid = 0U;
	save_pending = 0U;
	chassis_identification_enable = 0U;
	valid0 = chassis_id_read_record(CHASSIS_ID_SLOT0_ADDR, &record0);
	valid1 = chassis_id_read_record(CHASSIS_ID_SLOT1_ADDR, &record1);
	if (valid0 || valid1)
	{
		const chassis_id_record_t *selected;
		if (valid0 && valid1)
		{
			selected = ((int32_t)(record1.sequence - record0.sequence) > 0) ? &record1 : &record0;
		}
		else
		{
			selected = valid1 ? &record1 : &record0;
		}
		chassis_identification_params = selected->params;
		saved_params = selected->params;
		saved_params_valid = 1U;
		record_sequence = selected->sequence;
		active_slot = (selected == &record0) ? CHASSIS_ID_SLOT0_ADDR : CHASSIS_ID_SLOT1_ADDR;
	}
	for (i = 0U; i < 4U; i++)
	{
		/* 归一化后参数限值仍对应原存储格式的 ±20000、±20000、±16000。 */
		RlsShadowConfig config = {
			.dimension = 3U,
			.forgetting_factor = 0.99005f, /* 原每毫秒 0.9995，折算到 20 ms */
			.covariance_initial = 1000.0f,
			.covariance_max = 1.0e6f,
			.innovation_limit = 12.0f,
			.theta_initial = {100.0f / CHASSIS_ID_GAIN_SCALE, CHASSIS_FF_VISCOUS_GAIN / CHASSIS_ID_GAIN_SCALE,
			                  CHASSIS_FF_STATIC_CURRENT / CHASSIS_ID_CURRENT_SCALE},
			.theta_min = {-2.0f, -2.0f, -16.0f},
			.theta_max = { 2.0f,  2.0f,  16.0f}
		};
		if (saved_params_valid != 0U)
		{
			config.theta_initial[0] = saved_params.accel_gain[i] / CHASSIS_ID_GAIN_SCALE;
			config.theta_initial[1] = saved_params.speed_gain[i] / CHASSIS_ID_GAIN_SCALE;
			config.theta_initial[2] = saved_params.friction[i] / CHASSIS_ID_CURRENT_SCALE;
		}
		rls_shadow_init(&rls[i].estimator, &config);
	}
	last_save_tick = HAL_GetTick();
}

/** @brief 检查近期加速度、速度和摩擦方向能否独立辨识三个系数。 */
static uint8_t chassis_id_excited(chassis_id_rls_t *state, const fp32 phi[3])
{
	fp32 aa = 0.0f, av = 0.0f, af = 0.0f, vv = 0.0f, vf = 0.0f, ff = 0.0f;
	fp32 threshold;
	uint8_t i;

	memcpy(state->history[state->index], phi, sizeof(state->history[0]));
	state->index = (state->index + 1U) % CHASSIS_ID_HISTORY;
	if (state->count < CHASSIS_ID_HISTORY) state->count++;
	if (state->count < CHASSIS_ID_HISTORY) return 0U;

	/* 每窗重算对称信息矩阵，避免长期滚动加减积累舍入误差。 */
	for (i = 0U; i < CHASSIS_ID_HISTORY; i++)
	{
		const fp32 *x = state->history[i];
		aa += x[0] * x[0];
		av += x[0] * x[1];
		af += x[0] * x[2];
		vv += x[1] * x[1];
		vf += x[1] * x[2];
		ff += x[2] * x[2];
	}
	/* 用迹约束最大特征值，检查扣除阈值后的三个顺序主子式均为正。 */
	threshold = fmaxf(0.002f * CHASSIS_ID_HISTORY, (aa + vv + ff) * 0.0001f);
	aa -= threshold;
	vv -= threshold;
	ff -= threshold;
	return (aa > 0.0f) && (aa * vv > av * av) &&
	       (aa * (vv * ff - vf * vf) - av * (av * ff - af * vf) + af * (av * vf - af * vv) > 0.0f);
}

/** @brief 四轮均有足够新样本时，按原电流计数单位发布一组参数。 */
static void chassis_id_publish(void)
{
	uint8_t i;

	for (i = 0U; i < 4U; i++)
	{
		if (rls[i].accepted < CHASSIS_ID_PUBLISH_COUNT) return;
	}
	taskENTER_CRITICAL();
	for (i = 0U; i < 4U; i++)
	{
		const fp32 *theta = rls[i].estimator.theta;
		chassis_identification_params.accel_gain[i] = theta[0] * CHASSIS_ID_GAIN_SCALE;
		chassis_identification_params.speed_gain[i] = theta[1] * CHASSIS_ID_GAIN_SCALE;
		chassis_identification_params.friction[i] = theta[2] * CHASSIS_ID_CURRENT_SCALE;
		rls[i].accepted = 0U;
	}
	chassis_identification_params.valid = 1U;
	save_pending = chassis_id_params_changed(&chassis_identification_params);
	taskEXIT_CRITICAL();
}

void chassis_identification_update(uint8_t motor, fp32 speed_set, fp32 speed_fdb,
                                   fp32 current_fdb, uint32_t tick_ms)
{
	chassis_id_rls_t *state;
	fp32 sample[3], phi[3], current, accel;
	uint32_t dt;
	uint8_t i;

	if ((chassis_identification_enable == 0U) || (motor >= 4U)) return;
	state = &rls[motor];
	dt = tick_ms - state->last_tick;
	if ((state->started != 0U) && (dt == 0U)) return;
	if (!isfinite(speed_set) || !isfinite(speed_fdb) || !isfinite(current_fdb) ||
	    (fabsf(speed_set - speed_fdb) > 0.04f) || (fabsf(current_fdb) > 12000.0f))
	{
		state->started = 0U;
		return;
	}

	sample[0] = speed_fdb;
	sample[1] = tanhf(speed_fdb / CHASSIS_FF_STATIC_SPEED_EPS);
	sample[2] = current_fdb;
	state->last_tick = tick_ms;
	/* 反馈间隔超过两个控制周期时重新起窗，长时间中断后重新检查激励。 */
	if ((state->started == 0U) || (dt > 2U * CHASSIS_CONTROL_TIME_MS))
	{
		if (dt > CHASSIS_ID_WINDOW_MS)
		{
			state->count = 0U;
			state->accepted = 0U;
		}
		state->started = 1U;
		state->start_speed = speed_fdb;
		state->elapsed_ms = 0U;
		memset(state->integral, 0, sizeof(state->integral));
		memcpy(state->last, sample, sizeof(sample));
		return;
	}
	for (i = 0U; i < 3U; i++)
	{
		state->integral[i] += 0.5f * (state->last[i] + sample[i]) * (fp32)dt;
		state->last[i] = sample[i];
	}
	state->elapsed_ms += dt;
	if (state->elapsed_ms < CHASSIS_ID_WINDOW_MS) return;

	/* 对电流模型积分后除以窗口时长，速度差按毫秒换算为 m/s²。 */
	accel = (speed_fdb - state->start_speed) * 1000.0f / (fp32)state->elapsed_ms;
	phi[0] = accel * (CHASSIS_ID_GAIN_SCALE / CHASSIS_ID_CURRENT_SCALE);
	phi[1] = state->integral[0] / (fp32)state->elapsed_ms * (CHASSIS_ID_GAIN_SCALE / CHASSIS_ID_CURRENT_SCALE);
	phi[2] = state->integral[1] / (fp32)state->elapsed_ms;
	current = state->integral[2] / (fp32)state->elapsed_ms / CHASSIS_ID_CURRENT_SCALE;
	state->start_speed = speed_fdb;
	state->elapsed_ms = 0U;
	memset(state->integral, 0, sizeof(state->integral));

	if (fabsf(accel) > 20.0f) return;
	if (rls_shadow_update(&state->estimator, phi, current, 1, chassis_id_excited(state, phi)) != RLS_SHADOW_OK) return;
	if (state->accepted < CHASSIS_ID_PUBLISH_COUNT) state->accepted++;
	chassis_id_publish();
}

fp32 chassis_identification_excitation(uint32_t tick_ms)
{
	const fp32 phase = (fp32)(tick_ms % CHASSIS_ID_EXCITATION_PERIOD_MS) * (2.0f * PI / (fp32)CHASSIS_ID_EXCITATION_PERIOD_MS);
	return CHASSIS_ID_EXCITATION_SPEED * sinf(phase);
}

void chassis_identification_service(void)
{
	chassis_id_record_t record;
	chassis_id_record_t verify;
	uint32_t target_slot;
	uint32_t now = HAL_GetTick();

	if ((save_pending == 0U) || ((uint32_t)(now - last_save_tick) < CHASSIS_ID_SAVE_INTERVAL_MS)) return;
	taskENTER_CRITICAL();
	record.params = chassis_identification_params;
	save_pending = 0U;
	taskEXIT_CRITICAL();
	if (record.params.valid == 0U) return;
	record.magic = CHASSIS_ID_MAGIC;
	record.version = CHASSIS_ID_VERSION;
	record.sequence = record_sequence + 1U;
	record.crc = chassis_id_crc32((const uint8_t *)&record, (uint32_t)offsetof(chassis_id_record_t, crc));
	target_slot = (active_slot == CHASSIS_ID_SLOT0_ADDR) ? CHASSIS_ID_SLOT1_ADDR : CHASSIS_ID_SLOT0_ADDR;
	if (OSPI_W25Qxx_SectorErase(target_slot) != OSPI_W25Qxx_OK)
	{
		last_save_tick = now;
		save_pending = 1U;
		return;
	}
	if (OSPI_W25Qxx_WriteBuffer((uint8_t *)&record, target_slot, sizeof(record)) != OSPI_W25Qxx_OK)
	{
		last_save_tick = now;
		save_pending = 1U;
		return;
	}
	if ((OSPI_W25Qxx_ReadBuffer((uint8_t *)&verify, target_slot, sizeof(verify)) != OSPI_W25Qxx_OK) ||
		(chassis_id_record_valid(&verify) == 0U) || (verify.sequence != record.sequence))
	{
		last_save_tick = now;
		save_pending = 1U;
		return;
	}
	active_slot = target_slot;
	record_sequence = record.sequence;
	taskENTER_CRITICAL();
	saved_params = record.params;
	saved_params_valid = 1U;
	taskEXIT_CRITICAL();
	last_save_tick = now;
}
