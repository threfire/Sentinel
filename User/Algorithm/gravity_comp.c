#include "gravity_comp.h"
#include "gimbal_task.h"
#include "robot_param.h"
#include "w25q64.h"
#include "FreeRTOS.h"
#include "task.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#define GRAVITY_COMP_FLASH_SLOT0_ADDR  0x7FC000U
#define GRAVITY_COMP_FLASH_SLOT1_ADDR  0x7FD000U
#define GRAVITY_COMP_FLASH_MAGIC       0x50475231U
#define GRAVITY_COMP_FLASH_VERSION     2U
#define GRAVITY_COMP_FLASH_LEGACY_VERSION 1U
/* W25Q64 内两份逐方向日志槽，和末尾的参数槽分开保存。 */
#define GRAVITY_COMP_TRACE_SLOT0_ADDR  0x780000U
#define GRAVITY_COMP_TRACE_SLOT1_ADDR  0x798000U
#define GRAVITY_COMP_TRACE_SLOT_SIZE   0x18000U
#define GRAVITY_COMP_TRACE_MAGIC       0x50475431U
#define GRAVITY_COMP_TRACE_VERSION     1U
#define GRAVITY_COMP_FLASH_SECTOR_SIZE 0x1000U

typedef struct
{
    uint32_t magic;
    uint32_t version;
    uint32_t sequence;
    float a;
    float b;
    float c;
    uint32_t crc;
} gravity_comp_flash_record_t;

typedef struct
{
    float theta[3];
    float covariance[3][3];
    uint16_t sample_count;
} gravity_comp_rls_t;

static gravity_comp_rls_t gravity_comp_rls;
static gravity_comp_calib_trace_t gravity_comp_trace_scratch;
static volatile uint8_t gravity_comp_flash_save_pending;
static volatile uint8_t gravity_comp_trace_save_pending;
static uint32_t gravity_comp_flash_active_slot = GRAVITY_COMP_FLASH_SLOT0_ADDR;
static uint32_t gravity_comp_flash_sequence;
static uint32_t gravity_comp_trace_active_slot = GRAVITY_COMP_TRACE_SLOT0_ADDR;
static uint32_t gravity_comp_trace_sequence;

typedef char gravity_comp_trace_slot_size_check[
    (sizeof(gravity_comp_calib_trace_t) <= GRAVITY_COMP_TRACE_SLOT_SIZE) ? 1 : -1];
typedef char gravity_comp_trace_flash_range_check[
    ((GRAVITY_COMP_TRACE_SLOT0_ADDR + GRAVITY_COMP_TRACE_SLOT_SIZE <=
      GRAVITY_COMP_TRACE_SLOT1_ADDR) &&
     (GRAVITY_COMP_TRACE_SLOT1_ADDR + GRAVITY_COMP_TRACE_SLOT_SIZE <=
      GRAVITY_COMP_FLASH_SLOT0_ADDR) &&
     (GRAVITY_COMP_TRACE_SLOT1_ADDR + GRAVITY_COMP_TRACE_SLOT_SIZE <= W25Qxx_FlashSize) &&
     (GRAVITY_COMP_TRACE_SLOT_SIZE % GRAVITY_COMP_FLASH_SECTOR_SIZE == 0U)) ? 1 : -1];

static uint32_t gravity_comp_crc32(const uint8_t *data, uint32_t length)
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

static uint8_t gravity_comp_flash_record_valid(const gravity_comp_flash_record_t *record)
{
    return (uint8_t)(record->magic == GRAVITY_COMP_FLASH_MAGIC &&
                     (record->version == GRAVITY_COMP_FLASH_VERSION ||
                      record->version == GRAVITY_COMP_FLASH_LEGACY_VERSION) &&
                     record->crc == gravity_comp_crc32((const uint8_t *)record,
                         (uint32_t)offsetof(gravity_comp_flash_record_t, crc)) &&
                     isfinite(record->a) && isfinite(record->b) && isfinite(record->c) &&
                     fabsf(record->a) < 100.0f && fabsf(record->b) < 100.0f &&
                     fabsf(record->c) < 100.0f);
}

static uint8_t gravity_comp_flash_read(uint32_t address, gravity_comp_flash_record_t *record)
{
    if (OSPI_W25Qxx_ReadBuffer((uint8_t *)record, address, sizeof(*record)) != OSPI_W25Qxx_OK)
    {
        return 0U;
    }
    return gravity_comp_flash_record_valid(record);
}

static uint8_t gravity_comp_trace_valid(const gravity_comp_calib_trace_t *trace)
{
    uint16_t pass;
    uint16_t point;

    if (trace->magic != GRAVITY_COMP_TRACE_MAGIC ||
        trace->version != GRAVITY_COMP_TRACE_VERSION ||
        trace->pass_count == 0U || trace->pass_count > GRAVITY_COMP_CALIB_TRACE_MAX_PASSES ||
        trace->point_count < 3U || trace->point_count > GRAVITY_COMP_TABLE_MAX_POINTS ||
        trace->table_count > GRAVITY_COMP_TABLE_MAX_POINTS ||
        trace->calib_success > 1U ||
        trace->fail_reason > GRAVITY_COMP_CALIB_FAILURE_RESIDUAL ||
        (trace->calib_success != 0U &&
         (trace->table_count < 3U || trace->fail_reason != GRAVITY_COMP_CALIB_FAILURE_NONE)) ||
        (trace->calib_success == 0U && trace->fail_reason == GRAVITY_COMP_CALIB_FAILURE_NONE) ||
        !isfinite(trace->fit_a) || !isfinite(trace->fit_b) || !isfinite(trace->fit_c) ||
        trace->crc != gravity_comp_crc32((const uint8_t *)trace,
            (uint32_t)offsetof(gravity_comp_calib_trace_t, crc)))
    {
        return 0U;
    }

    for (pass = 0U; pass < trace->pass_count; pass++)
    {
        for (point = 0U; point < trace->point_count; point++)
        {
            const gravity_comp_calib_trace_point_t *sample = &trace->pass[pass][point];
            if (sample->sample_count > 0U &&
                (!isfinite(sample->angle_rad) || !isfinite(sample->torque_nm) ||
                 !isfinite(sample->speed_rad_s) || !isfinite(sample->torque_stddev_nm) ||
                 !isfinite(sample->target_angle_rad) || !isfinite(sample->position_error_rad) ||
                 !isfinite(sample->pid_torque_nm) || !isfinite(sample->static_friction_torque_nm) ||
                 !isfinite(sample->feedforward_torque_nm) || !isfinite(sample->command_torque_nm)))
            {
                return 0U;
            }
        }
    }
    return 1U;
}

static uint8_t gravity_comp_trace_read(uint32_t address, gravity_comp_calib_trace_t *trace)
{
    if (OSPI_W25Qxx_ReadBuffer((uint8_t *)trace, address, sizeof(*trace)) != OSPI_W25Qxx_OK)
    {
        return 0U;
    }
    return gravity_comp_trace_valid(trace);
}

static void gravity_comp_trace_load(gravity_comp_t *comp)
{
    uint32_t sequence0 = 0U;
    uint32_t sequence1 = 0U;
    uint8_t valid0 = gravity_comp_trace_read(GRAVITY_COMP_TRACE_SLOT0_ADDR,
        &gravity_comp_trace_scratch);

    if (valid0 != 0U)
    {
        sequence0 = gravity_comp_trace_scratch.sequence;
    }
    {
        const uint8_t valid1 = gravity_comp_trace_read(GRAVITY_COMP_TRACE_SLOT1_ADDR,
            &gravity_comp_trace_scratch);
        if (valid1 != 0U)
        {
            sequence1 = gravity_comp_trace_scratch.sequence;
        }
        if (valid1 != 0U && (valid0 == 0U || (int32_t)(sequence1 - sequence0) > 0))
        {
            gravity_comp_trace_active_slot = GRAVITY_COMP_TRACE_SLOT1_ADDR;
            gravity_comp_trace_sequence = sequence1;
            memcpy(&comp->calib_trace, &gravity_comp_trace_scratch, sizeof(comp->calib_trace));
            comp->calib_success = comp->calib_trace.calib_success;
            comp->calib_fail_reason = comp->calib_trace.fail_reason;
            comp->calib_residual_rms_nm = comp->calib_trace.residual_rms_nm;
            comp->calib_direction_torque_spread_rms_nm =
                comp->calib_trace.direction_torque_spread_rms_nm;
            comp->calib_scan_speed_delta_rad_s = comp->calib_trace.scan_speed_delta_rad_s;
            comp->rls_a = comp->calib_trace.fit_a;
            comp->rls_b = comp->calib_trace.fit_b;
            comp->rls_c = comp->calib_trace.fit_c;
            comp->rls_sample_count = comp->calib_trace.rls_sample_count;
            return;
        }
    }
    if (valid0 != 0U)
    {
        if (gravity_comp_trace_read(GRAVITY_COMP_TRACE_SLOT0_ADDR,
            &gravity_comp_trace_scratch) != 0U)
        {
            gravity_comp_trace_active_slot = GRAVITY_COMP_TRACE_SLOT0_ADDR;
            gravity_comp_trace_sequence = sequence0;
            memcpy(&comp->calib_trace, &gravity_comp_trace_scratch, sizeof(comp->calib_trace));
            comp->calib_success = comp->calib_trace.calib_success;
            comp->calib_fail_reason = comp->calib_trace.fail_reason;
            comp->calib_residual_rms_nm = comp->calib_trace.residual_rms_nm;
            comp->calib_direction_torque_spread_rms_nm =
                comp->calib_trace.direction_torque_spread_rms_nm;
            comp->calib_scan_speed_delta_rad_s = comp->calib_trace.scan_speed_delta_rad_s;
            comp->rls_a = comp->calib_trace.fit_a;
            comp->rls_b = comp->calib_trace.fit_b;
            comp->rls_c = comp->calib_trace.fit_c;
            comp->rls_sample_count = comp->calib_trace.rls_sample_count;
            return;
        }
    }
    gravity_comp_trace_active_slot = GRAVITY_COMP_TRACE_SLOT0_ADDR;
    gravity_comp_trace_sequence = 0U;
    comp->calib_trace.magic = 0U;
    comp->calib_trace.pass_count = 0U;
    comp->calib_trace.point_count = 0U;
}

static void gravity_comp_flash_load(gravity_comp_t *comp)
{
    gravity_comp_flash_record_t record0;
    gravity_comp_flash_record_t record1;
    uint8_t valid0 = gravity_comp_flash_read(GRAVITY_COMP_FLASH_SLOT0_ADDR, &record0);
    uint8_t valid1 = gravity_comp_flash_read(GRAVITY_COMP_FLASH_SLOT1_ADDR, &record1);
    const gravity_comp_flash_record_t *record;

    gravity_comp_flash_active_slot = GRAVITY_COMP_FLASH_SLOT0_ADDR;
    gravity_comp_flash_sequence = 0U;
    if (valid0 == 0U && valid1 == 0U)
    {
        return;
    }
    if (valid0 != 0U && valid1 != 0U)
    {
        record = ((int32_t)(record1.sequence - record0.sequence) > 0) ? &record1 : &record0;
        gravity_comp_flash_active_slot = (record == &record0) ?
            GRAVITY_COMP_FLASH_SLOT0_ADDR : GRAVITY_COMP_FLASH_SLOT1_ADDR;
    }
    else
    {
        record = (valid0 != 0U) ? &record0 : &record1;
        gravity_comp_flash_active_slot = (valid0 != 0U) ?
            GRAVITY_COMP_FLASH_SLOT0_ADDR : GRAVITY_COMP_FLASH_SLOT1_ADDR;
    }
    if (record->version == GRAVITY_COMP_FLASH_LEGACY_VERSION)
    {
        const float cos_zero = cosf(PITCH_GRAVITY_MODEL_HORIZONTAL_ANGLE_RAD);
        const float sin_zero = sinf(PITCH_GRAVITY_MODEL_HORIZONTAL_ANGLE_RAD);
        comp->fit_a = record->a * cos_zero + record->b * sin_zero;
        comp->fit_b = -record->a * sin_zero + record->b * cos_zero;
    }
    else
    {
        comp->fit_a = record->a;
        comp->fit_b = record->b;
    }
    comp->fit_c = record->c;
    comp->fit_valid = 1U;
    gravity_comp_flash_sequence = record->sequence;
}

static float gravity_comp_clamp(float value, float min_value, float max_value)
{
    if (value > max_value)
    {
        return max_value;
    }
    if (value < min_value)
    {
        return min_value;
    }
    return value;
}

/* 使用外部给定参数初始化重力补偿模块。 */
void gravity_comp_init(gravity_comp_t *comp, const gravity_comp_param_t *param)
{
    if (comp == 0 || param == 0)
    {
        return;
    }

    memcpy(&comp->param, param, sizeof(comp->param));
    if (comp->param.gravity_mps2 <= 0.0f)
    {
        comp->param.gravity_mps2 = GRAVITY_COMP_DEFAULT_GRAVITY;
    }

    if (comp->output_limit <= 0.0f)
    {
        comp->output_limit = T_MAX;
    }

    comp->table_count = 0U;
    comp->fit_a = 0.0f;
    comp->fit_b = 0.0f;
    comp->fit_c = 0.0f;
    comp->fit_valid = 0U;
    comp->rls_a = 0.0f;
    comp->rls_b = 0.0f;
    comp->rls_c = 0.0f;
    comp->rls_sample_count = 0U;
    comp->calib_enable = 0U;
    comp->calib_success = 0U;
    comp->calib_fail_reason = GRAVITY_COMP_CALIB_FAILURE_NONE;
    comp->calib_residual_rms_nm = 0.0f;
    comp->calib_scan_speed_delta_rad_s = 0.0f;
    comp->calib_torque_bias_nm = 0.0f;
    comp->calib_torque_amplitude_nm = 0.0f;
    comp->calib_direction_torque_spread_rms_nm = 0.0f;
    memset(&comp->calib_trace, 0, sizeof(comp->calib_trace));
    gravity_comp_flash_save_pending = 0U;
    gravity_comp_trace_save_pending = 0U;
    gravity_comp_flash_load(comp);
    gravity_comp_trace_load(comp);
}

/* 使用一组默认参数初始化模块，便于快速联调。 */
void gravity_comp_init_default(gravity_comp_t *comp)
{
    gravity_comp_param_t param;

    if (comp == 0)
    {
        return;
    }

    param.mass_kg = 1.5f;
    param.com_forward_m = 0.04f;
    param.com_up_m = 0.02f;
    param.gravity_mps2 = GRAVITY_COMP_DEFAULT_GRAVITY;

    comp->output_limit = T_MAX/10;

    gravity_comp_init(comp, &param);
}

/* 使用对象内部保存的参数计算当前俯仰角下的补偿力矩。 */
float gravity_comp_calc_torque(gravity_comp_t *comp, float pitch_rad)
{
    uint16_t low;
    uint16_t high;

    if (comp == 0)
    {
        return 0.0f;
    }

#if PITCH_GRAVITY_COMP_USE_FLASH_RLS
    if (comp->fit_valid != 0U)
    {
        const float model_angle = pitch_rad - PITCH_GRAVITY_MODEL_HORIZONTAL_ANGLE_RAD;
        return comp->fit_a * cosf(model_angle) + comp->fit_b * sinf(model_angle) + comp->fit_c;
    }
#endif
    if (comp->table_count > 0U && comp->table_count <= GRAVITY_COMP_TABLE_MAX_POINTS)
    {
        if (pitch_rad <= comp->angle_table_rad[0]) return comp->torque_table_nm[0];
        if (pitch_rad >= comp->angle_table_rad[comp->table_count - 1U])
            return comp->torque_table_nm[comp->table_count - 1U];

        low = 0U;
        high = comp->table_count - 1U;
        while (high - low > 1U)
        {
            const uint16_t mid = low + (high - low) / 2U;
            if (pitch_rad < comp->angle_table_rad[mid]) high = mid;
            else low = mid;
        }
        return comp->torque_table_nm[low] +
            (comp->torque_table_nm[high] - comp->torque_table_nm[low]) *
            (pitch_rad - comp->angle_table_rad[low]) /
            (comp->angle_table_rad[high] - comp->angle_table_rad[low]);
    }
    return gravity_comp_calc_torque_with_param(&comp->param, pitch_rad);
}

void gravity_comp_rls_begin(gravity_comp_t *comp)
{
    uint8_t i;

    if (comp == 0)
    {
        return;
    }

    memset(&gravity_comp_rls, 0, sizeof(gravity_comp_rls));
    for (i = 0U; i < 3U; i++)
    {
        gravity_comp_rls.covariance[i][i] = 10000.0f;
    }
    comp->rls_a = 0.0f;
    comp->rls_b = 0.0f;
    comp->rls_c = 0.0f;
    comp->rls_sample_count = 0U;
}

uint8_t gravity_comp_rls_update(gravity_comp_t *comp, float pitch_rad, float torque_nm)
{
    const float model_angle = pitch_rad - PITCH_GRAVITY_MODEL_HORIZONTAL_ANGLE_RAD;
    const float phi[3] = {cosf(model_angle), sinf(model_angle), 1.0f};
    const float forgetting_factor = PITCH_GRAVITY_RLS_FORGETTING_FACTOR;
    float p_phi[3];
    float denominator = forgetting_factor;
    float error;
    uint8_t i;
    uint8_t j;

    if (comp == 0 || !isfinite(pitch_rad) || !isfinite(torque_nm) ||
        forgetting_factor <= 0.0f || forgetting_factor > 1.0f)
    {
        return 0U;
    }
    for (i = 0U; i < 3U; i++)
    {
        p_phi[i] = 0.0f;
        for (j = 0U; j < 3U; j++)
        {
            p_phi[i] += gravity_comp_rls.covariance[i][j] * phi[j];
        }
        denominator += phi[i] * p_phi[i];
    }
    if (!isfinite(denominator) || denominator <= 0.0f)
    {
        return 0U;
    }

    error = torque_nm;
    for (i = 0U; i < 3U; i++)
    {
        error -= phi[i] * gravity_comp_rls.theta[i];
    }
    for (i = 0U; i < 3U; i++)
    {
        gravity_comp_rls.theta[i] += (p_phi[i] / denominator) * error;
        for (j = 0U; j < 3U; j++)
        {
            gravity_comp_rls.covariance[i][j] =
                (gravity_comp_rls.covariance[i][j] - p_phi[i] * p_phi[j] / denominator) /
                forgetting_factor;
        }
        if (!isfinite(gravity_comp_rls.theta[i]))
        {
            return 0U;
        }
    }
    if (gravity_comp_rls.sample_count < UINT16_MAX)
    {
        gravity_comp_rls.sample_count++;
    }
    comp->rls_a = gravity_comp_rls.theta[0];
    comp->rls_b = gravity_comp_rls.theta[1];
    comp->rls_c = gravity_comp_rls.theta[2];
    comp->rls_sample_count = gravity_comp_rls.sample_count;
    return 1U;
}

uint8_t gravity_comp_rls_apply(gravity_comp_t *comp)
{
    if (comp == 0 || gravity_comp_rls.sample_count < 3U ||
        !isfinite(gravity_comp_rls.theta[0]) || !isfinite(gravity_comp_rls.theta[1]) ||
        !isfinite(gravity_comp_rls.theta[2]) ||
        fabsf(gravity_comp_rls.theta[0]) >= 100.0f ||
        fabsf(gravity_comp_rls.theta[1]) >= 100.0f ||
        fabsf(gravity_comp_rls.theta[2]) >= 100.0f)
    {
        return 0U;
    }

    comp->fit_a = gravity_comp_rls.theta[0];
    comp->fit_b = gravity_comp_rls.theta[1];
    comp->fit_c = gravity_comp_rls.theta[2];
    comp->fit_valid = 1U;
    gravity_comp_flash_save_pending = 1U;
    return 1U;
}

uint8_t gravity_comp_calib_trace_request_save(gravity_comp_t *comp)
{
    if (comp == 0 || comp->calib_trace.pass_count == 0U ||
        comp->calib_trace.pass_count > GRAVITY_COMP_CALIB_TRACE_MAX_PASSES ||
        comp->calib_trace.point_count < 3U ||
        comp->calib_trace.point_count > GRAVITY_COMP_TABLE_MAX_POINTS ||
        gravity_comp_trace_save_pending != 0U)
    {
        return 0U;
    }

    gravity_comp_trace_save_pending = 1U;
    return 1U;
}

uint8_t gravity_comp_calib_trace_save_pending(void)
{
    return gravity_comp_trace_save_pending;
}

void gravity_comp_service(gravity_comp_t *comp)
{
    gravity_comp_flash_record_t record;
    gravity_comp_flash_record_t verify;
    uint32_t target_slot;

    if (comp == 0)
    {
        return;
    }

    if (gravity_comp_flash_save_pending != 0U)
    {
        taskENTER_CRITICAL();
        record.a = comp->fit_a;
        record.b = comp->fit_b;
        record.c = comp->fit_c;
        gravity_comp_flash_save_pending = 0U;
        taskEXIT_CRITICAL();

        record.magic = GRAVITY_COMP_FLASH_MAGIC;
        record.version = GRAVITY_COMP_FLASH_VERSION;
        record.sequence = gravity_comp_flash_sequence + 1U;
        record.crc = gravity_comp_crc32((const uint8_t *)&record,
            (uint32_t)offsetof(gravity_comp_flash_record_t, crc));
        target_slot = (gravity_comp_flash_active_slot == GRAVITY_COMP_FLASH_SLOT0_ADDR) ?
            GRAVITY_COMP_FLASH_SLOT1_ADDR : GRAVITY_COMP_FLASH_SLOT0_ADDR;

        if (OSPI_W25Qxx_SectorErase(target_slot) != OSPI_W25Qxx_OK ||
            OSPI_W25Qxx_WriteBuffer((uint8_t *)&record, target_slot, sizeof(record)) != OSPI_W25Qxx_OK ||
            OSPI_W25Qxx_ReadBuffer((uint8_t *)&verify, target_slot, sizeof(verify)) != OSPI_W25Qxx_OK ||
            gravity_comp_flash_record_valid(&verify) == 0U || verify.sequence != record.sequence)
        {
            gravity_comp_flash_save_pending = 1U;
        }
        else
        {
            gravity_comp_flash_active_slot = target_slot;
            gravity_comp_flash_sequence = record.sequence;
        }
    }

    if (gravity_comp_trace_save_pending != 0U)
    {
        uint32_t address;

        comp->calib_trace.magic = GRAVITY_COMP_TRACE_MAGIC;
        comp->calib_trace.version = GRAVITY_COMP_TRACE_VERSION;
        comp->calib_trace.sequence = gravity_comp_trace_sequence + 1U;
        comp->calib_trace.crc = gravity_comp_crc32((const uint8_t *)&comp->calib_trace,
            (uint32_t)offsetof(gravity_comp_calib_trace_t, crc));
        target_slot = (gravity_comp_trace_active_slot == GRAVITY_COMP_TRACE_SLOT0_ADDR) ?
            GRAVITY_COMP_TRACE_SLOT1_ADDR : GRAVITY_COMP_TRACE_SLOT0_ADDR;

        for (address = target_slot; address < target_slot + GRAVITY_COMP_TRACE_SLOT_SIZE;
             address += GRAVITY_COMP_FLASH_SECTOR_SIZE)
        {
            if (OSPI_W25Qxx_SectorErase(address) != OSPI_W25Qxx_OK)
            {
                gravity_comp_trace_save_pending = 1U;
                return;
            }
        }
        if (OSPI_W25Qxx_WriteBuffer((uint8_t *)&comp->calib_trace, target_slot,
            sizeof(comp->calib_trace)) != OSPI_W25Qxx_OK ||
            gravity_comp_trace_read(target_slot, &gravity_comp_trace_scratch) == 0U ||
            gravity_comp_trace_scratch.sequence != comp->calib_trace.sequence)
        {
            gravity_comp_trace_save_pending = 1U;
            return;
        }

        gravity_comp_trace_active_slot = target_slot;
        gravity_comp_trace_sequence = comp->calib_trace.sequence;
        gravity_comp_trace_save_pending = 0U;
    }
}

/* 根据给定参数直接计算重力补偿力矩。 */
float gravity_comp_calc_torque_with_param(const gravity_comp_param_t *param, float pitch_rad)
{
    float gravity;
    float horizontal_distance;

    if (param == 0 || param->mass_kg <= 0.0f)
    {
        return 0.0f;
    }

    gravity = (param->gravity_mps2 > 0.0f) ? param->gravity_mps2 : GRAVITY_COMP_DEFAULT_GRAVITY;

    {
        const float model_angle = pitch_rad - PITCH_GRAVITY_MODEL_HORIZONTAL_ANGLE_RAD;
        horizontal_distance = param->com_forward_m * cosf(model_angle) +
                              param->com_up_m * sinf(model_angle);
    }

    return -param->mass_kg * gravity * horizontal_distance;
}

/* 将重力补偿作为前馈量叠加到控制输出。 */
void gravity_comp_execute(gimbal_control_t *control)
{
    gravity_comp_t *comp;
    gimbal_motor_t *motor;
    float gravity_feedforward;
    float command_output;

    if (control == 0)
    {
        return;
    }

//    if (control->gimbal_pitch_motor.mode == GIMBAL_MOTOR_RAW)
//    {
//        return;
//    }

    comp = &control->gimbal_pitch_gravity_comp;
    motor = &control->gimbal_pitch_motor;

    gravity_feedforward = gravity_comp_calc_torque(comp, motor->absolute_angle);
#if PITCH_GRAVITY_COMP_ONLY_MODE
    if (motor->control_allowed == 0U || motor->mode != GIMBAL_MOTOR_ENCODE)
    {
        motor->current_set = 0.0f;
        motor->output = 0.0f;
        motor->given_current = 0.0f;
        return;
    }
    if (comp->calib_enable == 0U)
    {
        motor->current_set = gravity_feedforward;
    }
    else
    {
        motor->current_set += gravity_feedforward;
    }
#else
    motor->current_set += gravity_feedforward;
#endif
    command_output = gravity_comp_clamp(motor->current_set, -comp->output_limit, comp->output_limit);
    motor->output = command_output;
    motor->given_current = command_output;
}
