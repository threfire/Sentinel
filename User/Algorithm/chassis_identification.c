#include "chassis_identification.h"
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
#define CHASSIS_ID_LAMBDA           0.9995f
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
	fp32 theta[3];
	fp32 covariance[3][3];
	fp32 last_speed;
	uint16_t samples;
	uint8_t initialized;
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
		for (i = 0U; i < 4U; i++)
		{
			rls[i].theta[0] = selected->params.accel_gain[i];
			rls[i].theta[1] = selected->params.speed_gain[i];
			rls[i].theta[2] = selected->params.friction[i];
		}
	}
	else
	{
		for (i = 0U; i < 4U; i++)
		{
			rls[i].theta[0] = 100.0f;
			rls[i].theta[1] = 0.1f;
			rls[i].theta[2] = 40.0f;
		}
	}
	last_save_tick = HAL_GetTick();
}

static void chassis_id_rls_update(chassis_id_rls_t *state, const fp32 x[3], fp32 y)
{
	fp32 px[3] = {0.0f};
	fp32 denominator = CHASSIS_ID_LAMBDA;
	fp32 gain[3];
	fp32 error;
	fp32 next_covariance[3][3];
	uint8_t i;
	uint8_t j;
	uint8_t k;

	for (i = 0U; i < 3U; i++)
	{
		for (j = 0U; j < 3U; j++) px[i] += state->covariance[i][j] * x[j];
		denominator += x[i] * px[i];
	}
	if (denominator < 0.000001f) return;
	for (i = 0U; i < 3U; i++) gain[i] = px[i] / denominator;
	error = y - (state->theta[0] * x[0] + state->theta[1] * x[1] + state->theta[2] * x[2]);
	for (i = 0U; i < 3U; i++) state->theta[i] += gain[i] * error;
	for (i = 0U; i < 3U; i++)
	{
		for (j = 0U; j < 3U; j++)
		{
			fp32 value = state->covariance[i][j];
			for (k = 0U; k < 3U; k++) value -= gain[i] * x[k] * state->covariance[k][j];
			next_covariance[i][j] = value / CHASSIS_ID_LAMBDA;
		}
	}
	memcpy(state->covariance, next_covariance, sizeof(next_covariance));
}

void chassis_identification_update(uint8_t motor, fp32 speed_set, fp32 speed_fdb, fp32 current_cmd)
{
	chassis_id_rls_t *state;
	fp32 accel;
	fp32 regressor[3];

	if ((chassis_identification_enable == 0U) || (motor >= 4U)) return;
	state = &rls[motor];
	if (state->initialized == 0U)
	{
		uint8_t i;
		uint8_t j;
		for (i = 0U; i < 3U; i++)
		{
			for (j = 0U; j < 3U; j++) state->covariance[i][j] = (i == j) ? 1000.0f : 0.0f;
		}
		state->last_speed = speed_set;
		state->initialized = 1U;
		return;
	}
	accel = (speed_set - state->last_speed) / CHASSIS_CONTROL_TIME;
	state->last_speed = speed_set;
	if ((fabsf(speed_set) < 0.04f) || (fabsf(speed_set - speed_fdb) > 0.04f) ||
		(fabsf(accel) > 20.0f) || (fabsf(current_cmd) > 12000.0f)) return;
	regressor[0] = accel;
	regressor[1] = speed_set;
	regressor[2] = tanhf(speed_set / 0.05f);
	chassis_id_rls_update(state, regressor, current_cmd);
	if (state->samples < 65535U) state->samples++;
	if (state->samples >= 1000U)
	{
		uint8_t i;
		for (i = 0U; i < 4U; i++)
		{
			if (rls[i].samples < 1000U) return;
		}
		for (i = 0U; i < 4U; i++)
		{
			if ((fabsf(rls[i].theta[0]) > 20000.0f) || (fabsf(rls[i].theta[1]) > 20000.0f) ||
				(fabsf(rls[i].theta[2]) > 16000.0f)) return;
		}
		taskENTER_CRITICAL();
		for (i = 0U; i < 4U; i++)
		{
			chassis_identification_params.accel_gain[i] = rls[i].theta[0];
			chassis_identification_params.speed_gain[i] = rls[i].theta[1];
			chassis_identification_params.friction[i] = rls[i].theta[2];
		}
		chassis_identification_params.valid = 1U;
		if (chassis_id_params_changed(&chassis_identification_params) != 0U) save_pending = 1U;
		taskEXIT_CRITICAL();
	}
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
	uint8_t i;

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
	for (i = 0U; i < 4U; i++) rls[i].samples = 0U;
}
