#ifndef GRAVITY_COMP_H
#define GRAVITY_COMP_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define GRAVITY_COMP_TABLE_MAX_POINTS 128U
#define GRAVITY_COMP_CALIB_TRACE_MAX_PASSES 12U

struct gimbal_control_t;

typedef enum
{
    GRAVITY_COMP_CALIB_FAILURE_NONE = 0,
    GRAVITY_COMP_CALIB_FAILURE_DISABLED = 1,
    GRAVITY_COMP_CALIB_FAILURE_CONTROL_UNAVAILABLE = 2,
    GRAVITY_COMP_CALIB_FAILURE_INVALID_CONFIG = 3,
    GRAVITY_COMP_CALIB_FAILURE_POINT_TIMEOUT = 4,
    GRAVITY_COMP_CALIB_FAILURE_INSUFFICIENT_DATA = 5,
    GRAVITY_COMP_CALIB_FAILURE_SINGULAR_FIT = 6,
    GRAVITY_COMP_CALIB_FAILURE_TORQUE_LIMIT = 7,
    GRAVITY_COMP_CALIB_FAILURE_RESIDUAL = 8,
} gravity_comp_calib_failure_e;

typedef struct
{
    /* 被补偿机构的总等效质量。 */
    float mass_kg;
    /* 悬臂梁水平时，质心沿梁方向相对 pitch 轴的偏移量。 */
    float com_forward_m;
    /* 悬臂梁水平时，质心沿竖直方向相对 pitch 轴的偏移量。 */
    float com_up_m;
    /* 重力加速度，传入非正值时回退到默认值。 */
    float gravity_mps2;
} gravity_comp_param_t;

typedef struct
{
    /* 该区间内的平均 Pitch 统一角度，单位 rad。 */
    float angle_rad;
    /* 该方向在该区间内的 MIT 反馈力矩均值，已统一符号，单位 N*m。 */
    float torque_nm;
    /* 该区间内的平均绝对角速度，单位 rad/s。 */
    float speed_rad_s;
    /* 该区间内的反馈力矩标准差，单位 N*m。 */
    float torque_stddev_nm;
    /* 该区间内的平均 Pitch 目标角，单位 rad。 */
    float target_angle_rad;
    /* 平均目标角减实际角的误差，单位 rad。 */
    float position_error_rad;
    /* 位置环输出力矩均值，包含静摩擦抑制项，单位 N*m。 */
    float pid_torque_nm;
    /* 静摩擦抑制输出均值，单位 N*m。 */
    float static_friction_torque_nm;
    /* 速度与惯性前馈力矩均值，单位 N*m。 */
    float feedforward_torque_nm;
    /* 发给电机的总力矩命令均值，单位 N*m。 */
    float command_torque_nm;
    /* 该方向在该区间内接受的反馈帧数。 */
    uint16_t sample_count;
    uint16_t reserved;
} gravity_comp_calib_trace_point_t;

typedef struct
{
    uint32_t magic;
    uint32_t version;
    uint32_t sequence;
    uint16_t pass_count;
    uint16_t point_count;
    uint16_t table_count;
    uint16_t rls_sample_count;
    uint8_t calib_success;
    uint8_t fail_reason;
    uint16_t reserved;
    uint32_t scan_duration_ms;
    float lower_angle_rad;
    float upper_angle_rad;
    float fit_a;
    float fit_b;
    float fit_c;
    float residual_rms_nm;
    float direction_torque_spread_rms_nm;
    float scan_speed_delta_rad_s;
    float table_angle_rad[GRAVITY_COMP_TABLE_MAX_POINTS];
    float table_torque_nm[GRAVITY_COMP_TABLE_MAX_POINTS];
    /* 每周期依次为慢速上行、慢速下行、快速上行、快速下行。 */
    gravity_comp_calib_trace_point_t pass[GRAVITY_COMP_CALIB_TRACE_MAX_PASSES][GRAVITY_COMP_TABLE_MAX_POINTS];
    uint32_t crc;
} gravity_comp_calib_trace_t;

typedef struct
{
    /* 当前使用的重力补偿参数。 */
    gravity_comp_param_t param;
    /* RLS 拟合得到的 tau = A*cos(theta_beam) + B*sin(theta_beam) + C 参数。 */
    float fit_a;
    float fit_b;
    float fit_c;
    uint8_t fit_valid;
    /* 标定过程中的 RLS 在线估计值。 */
    volatile float rls_a;
    volatile float rls_b;
    volatile float rls_c;
    volatile uint16_t rls_sample_count;
    /* 输出命令限幅。 */
    float output_limit;
    /* 标定生成的角度与力矩查表数据，按角度递增排列。 */
    uint16_t table_count;
    float angle_table_rad[GRAVITY_COMP_TABLE_MAX_POINTS];
    float torque_table_nm[GRAVITY_COMP_TABLE_MAX_POINTS];
    /* 置 1 后执行一次主动扫角标定，完成或中止后自动清零。 */
    volatile uint8_t calib_enable;
    /* 标定结果，开始新一轮时清零，成功应用后置 1。 */
    volatile uint8_t calib_success;
    /* 失败类型，对应 gravity_comp_calib_failure_e。 */
    volatile uint8_t calib_fail_reason;
    /* 两档扫描得到的重力力矩差均方根，单位 N*m。 */
    volatile float calib_residual_rms_nm;
    /* 快档与慢档实测平均角速度差，单位 rad/s。 */
    volatile float calib_scan_speed_delta_rad_s;
    /* 查表标定保留的诊断字段，查表结果不计算力矩零偏。 */
    volatile float calib_torque_bias_nm;
    /* 查表中的最大绝对力矩，单位 N*m。 */
    volatile float calib_torque_amplitude_nm;
    /* 同一角度上行与下行力矩差值的均方根，单位 N*m。 */
    volatile float calib_direction_torque_spread_rms_nm;
    /* 最近一次标定的逐方向、逐角度区间诊断记录。 */
    gravity_comp_calib_trace_t calib_trace;
} gravity_comp_t;

#define GRAVITY_COMP_DEFAULT_GRAVITY 9.80665f

/* 使用指定参数初始化重力补偿模块。 */
void gravity_comp_init(gravity_comp_t *comp, const gravity_comp_param_t *param);

/* 使用默认参数初始化重力补偿模块。 */
void gravity_comp_init_default(gravity_comp_t *comp);

/* 返回当前查表或默认模型实际施加的重力补偿力矩。 */
float gravity_comp_calc_torque(gravity_comp_t *comp, float pitch_rad);

/* 基于传入参数直接计算重力补偿力矩。 */
float gravity_comp_calc_torque_with_param(const gravity_comp_param_t *param, float pitch_rad);

/* 重置在线 RLS 估计器并清空当前标定估计值。 */
void gravity_comp_rls_begin(gravity_comp_t *comp);
/* 递归加入一个角度与力矩样本并更新 RAM 中的 A、B、C。 */
uint8_t gravity_comp_rls_update(gravity_comp_t *comp, float pitch_rad, float torque_nm);
/* 应用最终估计值并请求保存到外部 Flash。 */
uint8_t gravity_comp_rls_apply(gravity_comp_t *comp);
/* 请求将最近一次逐方向标定曲线保存到外部 Flash。 */
uint8_t gravity_comp_calib_trace_request_save(gravity_comp_t *comp);
/* 查询上一份逐方向标定曲线是否仍在写入 Flash。 */
uint8_t gravity_comp_calib_trace_save_pending(void);
void gravity_comp_service(gravity_comp_t *comp);

/* 将重力补偿作为前馈量叠加到电机输出。 */
void gravity_comp_execute(struct gimbal_control_t *control);

#ifdef __cplusplus
}
#endif

#endif
