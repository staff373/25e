#include "app_turn.h"

#include "app_imu.h"
#include "app_motion.h"
#include "pid_core.h"

#include <float.h>
#include <stdio.h>
#include <string.h>

#define APP_TURN_UPDATE_PERIOD_MS  (10U)
#define APP_TURN_DONE_DEG          (2.5f)   /* 距离目标角度还剩多少度时判定转弯完成 */
#define APP_TURN_RATE_POINT_STEP_DEG  (15.0f)
#define APP_TURN_RATE_POINT_COUNT     (7U)
#define APP_TURN_RATE_POINT_LAST      (APP_TURN_RATE_POINT_COUNT - 1U)
#define APP_TURN_SETTLE_MAX_MS        (250U)

#define APP_TURN_DEFAULT_OUT_DUTY  (55.0f)  /* 外侧轮前进 duty，越大转得越快 */
#define APP_TURN_DEFAULT_IN_DUTY   (-4.0f)  /* 内侧轮反转 duty，越负越像原地甩弯 */
#define APP_TURN_DEFAULT_ANGLE_DEG (88.0f)  /* JY61P yaw 目标角度，决定转多少 */
#define APP_TURN_DEFAULT_MAX_MS    (90000U)   /* 转弯超时保护，防止 IMU/轮子异常一直转 */
#define APP_TURN_DEFAULT_RAMP_DUTY (3.0f)   /* 每 10ms 最大 duty 改变量，降低输出台阶 */
#define APP_TURN_DEFAULT_RATE_SCALE (0.60f) /* 角速度曲线整体倍率，>1 更快，<1 更稳 */
#define APP_TURN_DEFAULT_RATE_KP   (0.0100f) /* 超过角速度限制后 duty 收缩强度 */
#define APP_TURN_DEFAULT_STOP_RATE (25.0f)  /* settle 阶段认为车身基本停稳的 gyro_z 阈值 */
#define APP_TURN_DEFAULT_RATE_ENABLE (1U)
#define APP_TURN_DEFAULT_RATE_KI   (0.0000f)
#define APP_TURN_DEFAULT_RATE_KD   (0.0000f)
#define APP_TURN_DEFAULT_RATE_MIN_SCALE (0.75f)
#define APP_TURN_DEFAULT_RATE_MAX_SCALE (1.15f)
#define APP_TURN_DEFAULT_RATE_I_LIMIT (600.0f)
#define APP_TURN_DEFAULT_RATE_FILTER (0.30f)
#define APP_TURN_PARAM_TIME_MS_MAX (4294967040.0f)
#define APP_TURN_PARAM_RATE_MAX    (720.0f)
#define APP_TURN_PARAM_RATE_SCALE_MAX (3.0f)
#define APP_TURN_PARAM_RATE_GAIN_MAX  (0.10f)
#define APP_TURN_PARAM_RATE_I_LIMIT_MAX (100000.0f)
#define APP_TURN_RATE_DELTA_MIN_DEG (0.05f)
#define APP_TURN_RATE_STALE_MS      (80U)

typedef enum
{
    TURN_PHASE_IDLE = 0,
    TURN_PHASE_DRIVE,
    TURN_PHASE_SETTLE
} Turn_Phase_t;

typedef struct
{
    float out_duty;
    float in_duty;
    float angle_deg;
    uint32_t max_turn_ms;
    float ramp_duty;
    float rate_scale;
    float rate_kp;
    uint8_t rate_enable;
    float rate_ki;
    float rate_kd;
    float rate_min_scale;
    float rate_max_scale;
    float rate_i_limit;
    float rate_filter;
    float stop_rate_dps;
    float rate_curve_dps[APP_TURN_RATE_POINT_COUNT];
} Turn_Tuning_t;

static uint8_t g_turn_initialized = 0U;
static uint8_t g_turn_active = 0U;
static uint8_t g_turn_last_timeout = 0U;
static Turn_Phase_t g_turn_phase = TURN_PHASE_IDLE;
static int8_t g_turn_direction = TURN_DIR_NONE;
static Turn_Profile_t g_turn_profile = TURN_PROFILE_NORMAL;
static uint32_t g_turn_last_update_ms = 0U;
static uint32_t g_turn_start_ms = 0U;
static uint32_t g_turn_settle_start_ms = 0U;
static float g_turn_start_yaw_deg = 0.0f;
static float g_turn_progress_deg = 0.0f;
static float g_turn_remaining_deg = 0.0f;
static float g_turn_current_yaw_deg = 0.0f;
static float g_turn_current_gyro_z_dps = 0.0f;
static Turn_Tuning_t g_turn_normal_tuning;
static Turn_Tuning_t g_turn_adv_tuning;
static Turn_Tuning_t g_turn_active_tuning;
static float g_turn_rate_limit_dps = 0.0f;
static float g_turn_rate_measured_dps = 0.0f;
static float g_turn_rate_error_dps = 0.0f;
static float g_turn_rate_pid_output = 0.0f;
static float g_turn_rate_last_progress_deg = 0.0f;
static uint32_t g_turn_rate_last_sample_ms = 0U;
static float g_turn_output_scale = 1.0f;
static float g_turn_applied_out_duty = 0.0f;
static float g_turn_applied_in_duty = 0.0f;
static PID_Handle_t g_turn_rate_pid;

static float Turn_NormalizeAngle180(float angle_deg);
static float Turn_Clamp(float value, float min_value, float max_value);
static float Turn_Abs(float value);
static float Turn_RampToward(float current, float target, float step);
static void Turn_LoadDefaultTuning(Turn_Tuning_t *tuning);
static void Turn_LoadAdvDefaultTuning(Turn_Tuning_t *tuning);
static void Turn_CopyTuning(Turn_Tuning_t *target, const Turn_Tuning_t *source);
static void Turn_LoadProfileTuning(Turn_Profile_t profile);
static void Turn_ReloadProfileIfSelected(Turn_Profile_t profile);
static const char *Turn_GetPhaseName(void);
static void Turn_UpdateMeasurements(void);
static void Turn_EnterSettle(void);
static uint8_t Turn_IsSettled(uint32_t now_ms);
static float Turn_LookupRateLimitDps(float remaining_deg);
static float Turn_CalculateOutputScale(float gyro_abs_dps, float rate_limit_dps);
static void Turn_UpdateMeasuredRate(uint32_t now_ms);
static float Turn_CalculateClosedLoopScale(float target_rate_dps, float measured_rate_dps);
static void Turn_ApplyRatePidParams(void);
static void Turn_LoadInitialAppliedOutput(void);
static void Turn_ApplyCurrentOutput(void);
static void Turn_ApplyTargetOutput(float target_out_duty, float target_in_duty);
static uint8_t Turn_SetTuningParam(Turn_Tuning_t *tuning, const char *key, float value);
static uint8_t Turn_GetTuningParam(const Turn_Tuning_t *tuning, const char *key, float *value);
static uint8_t Turn_GetRatePointIndex(const char *name, const char *prefix, uint32_t *index);

void Turn_Init(void)
{
    g_turn_initialized = 1U;
    g_turn_active = 0U;
    g_turn_last_timeout = 0U;
    g_turn_phase = TURN_PHASE_IDLE;
    g_turn_direction = TURN_DIR_NONE;
    g_turn_last_update_ms = HAL_GetTick();
    g_turn_start_ms = 0U;
    g_turn_settle_start_ms = 0U;
    g_turn_start_yaw_deg = 0.0f;
    g_turn_progress_deg = 0.0f;
    g_turn_remaining_deg = 0.0f;
    g_turn_current_yaw_deg = 0.0f;
    g_turn_current_gyro_z_dps = 0.0f;
    Turn_LoadDefaultTuning(&g_turn_normal_tuning);
    /* ADV_TURN_* 只在 ADV_TURN_SCOPE 命中的弯使用，默认按进阶题第 3 弯标定值加载。 */
    Turn_LoadAdvDefaultTuning(&g_turn_adv_tuning);
    Turn_LoadProfileTuning(TURN_PROFILE_NORMAL);
    g_turn_rate_limit_dps = 0.0f;
    g_turn_rate_measured_dps = 0.0f;
    g_turn_rate_error_dps = 0.0f;
    g_turn_rate_pid_output = 0.0f;
    g_turn_rate_last_progress_deg = 0.0f;
    g_turn_rate_last_sample_ms = 0U;
    g_turn_output_scale = 1.0f;
    g_turn_applied_out_duty = 0.0f;
    g_turn_applied_in_duty = 0.0f;
    Turn_ApplyRatePidParams();
    PID_Core_Reset(&g_turn_rate_pid);
}

void Turn_Poll(void)
{
    uint32_t now_ms;
    uint32_t elapsed_ms;
    float gyro_abs_dps;
    float target_out_duty;
    float target_in_duty;

    if ((g_turn_initialized == 0U) || (g_turn_active == 0U))
    {
        return;
    }

    now_ms = HAL_GetTick();
    if ((uint32_t)(now_ms - g_turn_last_update_ms) < APP_TURN_UPDATE_PERIOD_MS)
    {
        return;
    }

    g_turn_last_update_ms = now_ms;
    if (Imu_IsOnline() == 0U)
    {
        g_turn_last_timeout = 1U;
        Turn_Stop();
        return;
    }

    Turn_UpdateMeasurements();
    Turn_UpdateMeasuredRate(now_ms);
    elapsed_ms = (uint32_t)(now_ms - g_turn_start_ms);

    if (elapsed_ms >= g_turn_active_tuning.max_turn_ms)
    {
        g_turn_last_timeout = 1U;
        Turn_Stop();
        return;
    }

    if (g_turn_phase == TURN_PHASE_DRIVE)
    {
        if (g_turn_remaining_deg <= APP_TURN_DONE_DEG)
        {
            g_turn_last_timeout = 0U;
            Turn_EnterSettle();
            Turn_ApplyTargetOutput(0.0f, 0.0f);
            return;
        }

        gyro_abs_dps = Turn_Abs(g_turn_rate_measured_dps);
        g_turn_rate_limit_dps = Turn_LookupRateLimitDps(g_turn_remaining_deg);
        g_turn_rate_error_dps = g_turn_rate_limit_dps - g_turn_rate_measured_dps;
        if (g_turn_active_tuning.rate_enable != 0U)
        {
            g_turn_output_scale = Turn_CalculateClosedLoopScale(g_turn_rate_limit_dps,
                                                                g_turn_rate_measured_dps);
        }
        else
        {
            g_turn_rate_pid_output = 0.0f;
            g_turn_output_scale = Turn_CalculateOutputScale(gyro_abs_dps, g_turn_rate_limit_dps);
        }
        target_out_duty = Turn_Clamp(g_turn_active_tuning.out_duty * g_turn_output_scale, 0.0f, 100.0f);
        target_in_duty = Turn_Clamp(g_turn_active_tuning.in_duty * g_turn_output_scale, -100.0f, 0.0f);
        Turn_ApplyTargetOutput(target_out_duty, target_in_duty);
        return;
    }

    if (g_turn_phase == TURN_PHASE_SETTLE)
    {
        Turn_ApplyTargetOutput(0.0f, 0.0f);
        if (Turn_IsSettled(now_ms) != 0U)
        {
            Turn_Stop();
        }
    }
}

uint8_t Turn_Start(int8_t direction)
{
    return Turn_StartWithProfile(direction, TURN_PROFILE_NORMAL);
}

uint8_t Turn_StartWithProfile(int8_t direction, Turn_Profile_t profile)
{
    if ((g_turn_initialized == 0U) || (Imu_IsOnline() == 0U))
    {
        return 0U;
    }

    if ((direction != TURN_DIR_LEFT) && (direction != TURN_DIR_RIGHT))
    {
        return 0U;
    }

    Turn_LoadProfileTuning(profile);
    g_turn_last_timeout = 0U;
    g_turn_active = 1U;
    g_turn_phase = TURN_PHASE_DRIVE;
    g_turn_direction = direction;
    g_turn_start_ms = HAL_GetTick();
    g_turn_settle_start_ms = 0U;
    g_turn_last_update_ms = g_turn_start_ms;
    g_turn_start_yaw_deg = Imu_GetYawDeg();
    g_turn_current_yaw_deg = g_turn_start_yaw_deg;
    g_turn_current_gyro_z_dps = Imu_GetGyroZDps();
    g_turn_progress_deg = 0.0f;
    g_turn_remaining_deg = g_turn_active_tuning.angle_deg;
    g_turn_rate_limit_dps = Turn_LookupRateLimitDps(g_turn_remaining_deg);
    g_turn_rate_measured_dps = 0.0f;
    g_turn_rate_error_dps = g_turn_rate_limit_dps - g_turn_rate_measured_dps;
    g_turn_rate_pid_output = 0.0f;
    g_turn_rate_last_progress_deg = g_turn_progress_deg;
    g_turn_rate_last_sample_ms = g_turn_start_ms;
    g_turn_output_scale = 1.0f;
    PID_Core_Reset(&g_turn_rate_pid);
    Turn_LoadInitialAppliedOutput();
    Turn_ApplyCurrentOutput();
    return 1U;
}

void Turn_Stop(void)
{
    g_turn_active = 0U;
    g_turn_phase = TURN_PHASE_IDLE;
    g_turn_direction = TURN_DIR_NONE;
    g_turn_settle_start_ms = 0U;
    g_turn_applied_out_duty = 0.0f;
    g_turn_applied_in_duty = 0.0f;
    g_turn_rate_measured_dps = 0.0f;
    g_turn_rate_error_dps = 0.0f;
    g_turn_rate_pid_output = 0.0f;
    g_turn_rate_last_progress_deg = 0.0f;
    g_turn_rate_last_sample_ms = 0U;
    g_turn_output_scale = 1.0f;
    PID_Core_Reset(&g_turn_rate_pid);
    Motion_Stop();
}

uint8_t Turn_IsActive(void)
{
    return g_turn_active;
}

uint8_t Turn_WasLastTimeout(void)
{
    return g_turn_last_timeout;
}

int8_t Turn_GetDirection(void)
{
    return g_turn_direction;
}

Turn_Profile_t Turn_GetProfile(void)
{
    return g_turn_profile;
}

const char *Turn_GetProfileName(void)
{
    if (g_turn_profile == TURN_PROFILE_ADV_SPECIAL)
    {
        return "ADV_TURN";
    }

    return "TURN";
}

float Turn_GetProgressDeg(void)
{
    return g_turn_progress_deg;
}

float Turn_GetTargetAngleDeg(void)
{
    return g_turn_active_tuning.angle_deg;
}

uint8_t Turn_SetParam(const char *name, float value)
{
    if (name == (const char *)0)
    {
        return 0U;
    }

    if (strcmp(name, "ADV_TURN_COPY") == 0)
    {
        if (value >= 0.5f)
        {
            Turn_CopyTuning(&g_turn_adv_tuning, &g_turn_normal_tuning);
            Turn_ReloadProfileIfSelected(TURN_PROFILE_ADV_SPECIAL);
        }
        return 1U;
    }

    if (strcmp(name, "MAX_TURN_MS") == 0)
    {
        if (Turn_SetTuningParam(&g_turn_normal_tuning, "MAX_TURN_MS", value) != 0U)
        {
            Turn_ReloadProfileIfSelected(TURN_PROFILE_NORMAL);
            return 1U;
        }
    }

    if ((strcmp(name, "ADV_MAX_TURN_MS") == 0) ||
        (strcmp(name, "ADV_TURN_MAX_MS") == 0))
    {
        if (Turn_SetTuningParam(&g_turn_adv_tuning, "MAX_TURN_MS", value) != 0U)
        {
            Turn_ReloadProfileIfSelected(TURN_PROFILE_ADV_SPECIAL);
            return 1U;
        }
    }

    if (strncmp(name, "TURN_", 5U) == 0)
    {
        if (Turn_SetTuningParam(&g_turn_normal_tuning, &name[5], value) != 0U)
        {
            Turn_ReloadProfileIfSelected(TURN_PROFILE_NORMAL);
            return 1U;
        }
    }

    if (strncmp(name, "ADV_TURN_", 9U) == 0)
    {
        if (Turn_SetTuningParam(&g_turn_adv_tuning, &name[9], value) != 0U)
        {
            Turn_ReloadProfileIfSelected(TURN_PROFILE_ADV_SPECIAL);
            return 1U;
        }
    }

    return 0U;
}

uint8_t Turn_GetParam(const char *name, float *value)
{
    if ((name == (const char *)0) || (value == (float *)0))
    {
        return 0U;
    }

    if (strcmp(name, "MAX_TURN_MS") == 0)
    {
        return Turn_GetTuningParam(&g_turn_normal_tuning, "MAX_TURN_MS", value);
    }

    if ((strcmp(name, "ADV_MAX_TURN_MS") == 0) ||
        (strcmp(name, "ADV_TURN_MAX_MS") == 0))
    {
        return Turn_GetTuningParam(&g_turn_adv_tuning, "MAX_TURN_MS", value);
    }

    if (strncmp(name, "TURN_", 5U) == 0)
    {
        return Turn_GetTuningParam(&g_turn_normal_tuning, &name[5], value);
    }

    if (strncmp(name, "ADV_TURN_", 9U) == 0)
    {
        return Turn_GetTuningParam(&g_turn_adv_tuning, &name[9], value);
    }

    return 0U;
}

void Turn_FormatStatus(char *buffer, size_t buffer_size, const char *prefix)
{
    const char *dir_text = "N";

    if ((buffer == (char *)0) || (buffer_size == 0U))
    {
        return;
    }

    if (prefix == (const char *)0)
    {
        prefix = "OK";
    }

    if (g_turn_direction == TURN_DIR_LEFT)
    {
        dir_text = "L";
    }
    else if (g_turn_direction == TURN_DIR_RIGHT)
    {
        dir_text = "R";
    }

    (void)snprintf(buffer,
                   buffer_size,
                   "%s TURN active=%u profile=%s phase=%s dir=%s prog=%.1f remain=%.1f target=%.1f gyro_z=%.1f timeout=%u",
                   prefix,
                   (unsigned int)g_turn_active,
                   Turn_GetProfileName(),
                   Turn_GetPhaseName(),
                   dir_text,
                   g_turn_progress_deg,
                   g_turn_remaining_deg,
                   g_turn_active_tuning.angle_deg,
                   g_turn_current_gyro_z_dps,
                   (unsigned int)g_turn_last_timeout);
}

static float Turn_NormalizeAngle180(float angle_deg)
{
    while (angle_deg > 180.0f)
    {
        angle_deg -= 360.0f;
    }

    while (angle_deg < -180.0f)
    {
        angle_deg += 360.0f;
    }

    return angle_deg;
}

static float Turn_Clamp(float value, float min_value, float max_value)
{
    if (value != value)
    {
        return min_value;
    }

    if (value < min_value)
    {
        return min_value;
    }

    if (value > max_value)
    {
        return max_value;
    }

    return value;
}

static float Turn_Abs(float value)
{
    if (value < 0.0f)
    {
        return -value;
    }

    return value;
}

static float Turn_RampToward(float current, float target, float step)
{
    float delta;

    if (step >= 100.0f)
    {
        return target;
    }

    delta = target - current;
    if (delta > step)
    {
        return current + step;
    }

    if (delta < -step)
    {
        return current - step;
    }

    return target;
}

static void Turn_LoadDefaultTuning(Turn_Tuning_t *tuning)
{
    if (tuning == (Turn_Tuning_t *)0)
    {
        return;
    }

    tuning->out_duty = APP_TURN_DEFAULT_OUT_DUTY;
    tuning->in_duty = APP_TURN_DEFAULT_IN_DUTY;
    tuning->angle_deg = APP_TURN_DEFAULT_ANGLE_DEG;
    tuning->max_turn_ms = APP_TURN_DEFAULT_MAX_MS;
    tuning->ramp_duty = APP_TURN_DEFAULT_RAMP_DUTY;
    tuning->rate_scale = APP_TURN_DEFAULT_RATE_SCALE;
    tuning->rate_kp = APP_TURN_DEFAULT_RATE_KP;
    tuning->rate_enable = APP_TURN_DEFAULT_RATE_ENABLE;
    tuning->rate_ki = APP_TURN_DEFAULT_RATE_KI;
    tuning->rate_kd = APP_TURN_DEFAULT_RATE_KD;
    tuning->rate_min_scale = APP_TURN_DEFAULT_RATE_MIN_SCALE;
    tuning->rate_max_scale = APP_TURN_DEFAULT_RATE_MAX_SCALE;
    tuning->rate_i_limit = APP_TURN_DEFAULT_RATE_I_LIMIT;
    tuning->rate_filter = APP_TURN_DEFAULT_RATE_FILTER;
    tuning->stop_rate_dps = APP_TURN_DEFAULT_STOP_RATE;
    tuning->rate_curve_dps[0] = 30.0f;
    tuning->rate_curve_dps[1] = 30.0f;
    tuning->rate_curve_dps[2] = 30.0f;
    tuning->rate_curve_dps[3] = 45.0f;
    tuning->rate_curve_dps[4] = 60.0f;
    tuning->rate_curve_dps[5] = 75.0f;
    tuning->rate_curve_dps[6] = 75.0f;
}

static void Turn_LoadAdvDefaultTuning(Turn_Tuning_t *tuning)
{
    Turn_LoadDefaultTuning(tuning);
    if (tuning == (Turn_Tuning_t *)0)
    {
        return;
    }

    tuning->out_duty = 50.0f;
    tuning->in_duty = -8.0f;
    tuning->angle_deg = 88.0f;
    tuning->ramp_duty = 3.0f;
    tuning->rate_scale = 0.60f;
    tuning->rate_kp = 0.0100f;
    tuning->rate_enable = 1U;
    tuning->rate_ki = 0.0000f;
    tuning->rate_kd = 0.0000f;
    tuning->rate_min_scale = 0.75f;
    tuning->rate_max_scale = 1.15f;
    tuning->rate_i_limit = 600.0f;
    tuning->rate_filter = 0.30f;
    tuning->rate_curve_dps[0] = 60.0f;
    tuning->rate_curve_dps[1] = 60.0f;
    tuning->rate_curve_dps[2] = 60.0f;
    tuning->rate_curve_dps[3] = 60.0f;
    tuning->rate_curve_dps[4] = 60.0f;
    tuning->rate_curve_dps[5] = 75.0f;
    tuning->rate_curve_dps[6] = 90.0f;
}

static void Turn_CopyTuning(Turn_Tuning_t *target, const Turn_Tuning_t *source)
{
    if ((target == (Turn_Tuning_t *)0) || (source == (const Turn_Tuning_t *)0))
    {
        return;
    }

    *target = *source;
}

static void Turn_LoadProfileTuning(Turn_Profile_t profile)
{
    if (profile == TURN_PROFILE_ADV_SPECIAL)
    {
        Turn_CopyTuning(&g_turn_active_tuning, &g_turn_adv_tuning);
        g_turn_profile = TURN_PROFILE_ADV_SPECIAL;
    }
    else
    {
        Turn_CopyTuning(&g_turn_active_tuning, &g_turn_normal_tuning);
        g_turn_profile = TURN_PROFILE_NORMAL;
    }

    Turn_ApplyRatePidParams();
    PID_Core_Reset(&g_turn_rate_pid);
}

static void Turn_ReloadProfileIfSelected(Turn_Profile_t profile)
{
    if ((g_turn_active == 0U) && (g_turn_profile == profile))
    {
        Turn_LoadProfileTuning(profile);
    }
}

static const char *Turn_GetPhaseName(void)
{
    switch (g_turn_phase)
    {
    case TURN_PHASE_IDLE:
        return "IDLE";
    case TURN_PHASE_DRIVE:
        return "DRIVE";
    case TURN_PHASE_SETTLE:
        return "SETTLE";
    default:
        return "UNKNOWN";
    }
}

static void Turn_UpdateMeasurements(void)
{
    g_turn_current_yaw_deg = Imu_GetYawDeg();
    g_turn_current_gyro_z_dps = Imu_GetGyroZDps();
    if (g_turn_direction == TURN_DIR_RIGHT)
    {
        g_turn_progress_deg = Turn_NormalizeAngle180(g_turn_start_yaw_deg - g_turn_current_yaw_deg);
    }
    else
    {
        g_turn_progress_deg = Turn_NormalizeAngle180(g_turn_current_yaw_deg - g_turn_start_yaw_deg);
    }

    g_turn_remaining_deg = g_turn_active_tuning.angle_deg - g_turn_progress_deg;
    if (g_turn_remaining_deg < 0.0f)
    {
        g_turn_remaining_deg = 0.0f;
    }
}

static void Turn_EnterSettle(void)
{
    g_turn_phase = TURN_PHASE_SETTLE;
    g_turn_settle_start_ms = HAL_GetTick();
    g_turn_rate_limit_dps = g_turn_active_tuning.stop_rate_dps;
    g_turn_rate_error_dps = 0.0f;
    g_turn_rate_pid_output = 0.0f;
    g_turn_output_scale = 0.0f;
    PID_Core_Reset(&g_turn_rate_pid);
}

static uint8_t Turn_IsSettled(uint32_t now_ms)
{
    if ((Turn_Abs(g_turn_applied_out_duty) <= 0.01f) &&
        (Turn_Abs(g_turn_applied_in_duty) <= 0.01f) &&
        ((Turn_Abs(g_turn_rate_measured_dps) <= g_turn_active_tuning.stop_rate_dps) ||
         ((uint32_t)(now_ms - g_turn_settle_start_ms) >= APP_TURN_SETTLE_MAX_MS)))
    {
        return 1U;
    }

    return 0U;
}

static float Turn_LookupRateLimitDps(float remaining_deg)
{
    uint32_t lower_index;
    float lower_deg;
    float fraction;
    float lower_rate;
    float upper_rate;
    float rate_limit;

    if (remaining_deg <= 0.0f)
    {
        return Turn_Clamp(g_turn_active_tuning.rate_curve_dps[0] * g_turn_active_tuning.rate_scale,
                          1.0f,
                          APP_TURN_PARAM_RATE_MAX);
    }

    lower_index = (uint32_t)(remaining_deg / APP_TURN_RATE_POINT_STEP_DEG);
    if (lower_index >= APP_TURN_RATE_POINT_LAST)
    {
        return Turn_Clamp(g_turn_active_tuning.rate_curve_dps[APP_TURN_RATE_POINT_LAST] *
                              g_turn_active_tuning.rate_scale,
                          1.0f,
                          APP_TURN_PARAM_RATE_MAX);
    }

    lower_deg = (float)lower_index * APP_TURN_RATE_POINT_STEP_DEG;
    fraction = (remaining_deg - lower_deg) / APP_TURN_RATE_POINT_STEP_DEG;
    lower_rate = g_turn_active_tuning.rate_curve_dps[lower_index];
    upper_rate = g_turn_active_tuning.rate_curve_dps[lower_index + 1U];
    rate_limit = lower_rate + ((upper_rate - lower_rate) * fraction);
    return Turn_Clamp(rate_limit * g_turn_active_tuning.rate_scale, 1.0f, APP_TURN_PARAM_RATE_MAX);
}

static float Turn_CalculateOutputScale(float gyro_abs_dps, float rate_limit_dps)
{
    float over_dps;
    float scale;

    over_dps = gyro_abs_dps - rate_limit_dps;
    if ((over_dps <= 0.0f) || (g_turn_active_tuning.rate_kp <= 0.0f))
    {
        return 1.0f;
    }

    scale = 1.0f - (over_dps * g_turn_active_tuning.rate_kp);
    return Turn_Clamp(scale, Turn_Clamp(g_turn_active_tuning.rate_min_scale, 0.0f, 1.0f), 1.0f);
}

static void Turn_UpdateMeasuredRate(uint32_t now_ms)
{
    uint32_t dt_ms;
    float progress_delta_deg;
    float filter;
    float rate_dps;

    if (g_turn_rate_last_sample_ms == 0U)
    {
        g_turn_rate_last_sample_ms = now_ms;
        g_turn_rate_last_progress_deg = g_turn_progress_deg;
        g_turn_rate_measured_dps = 0.0f;
        return;
    }

    dt_ms = (uint32_t)(now_ms - g_turn_rate_last_sample_ms);
    if (dt_ms == 0U)
    {
        return;
    }

    progress_delta_deg = g_turn_progress_deg - g_turn_rate_last_progress_deg;
    filter = Turn_Clamp(g_turn_active_tuning.rate_filter, 0.05f, 1.0f);
    if (Turn_Abs(progress_delta_deg) < APP_TURN_RATE_DELTA_MIN_DEG)
    {
        if (dt_ms >= APP_TURN_RATE_STALE_MS)
        {
            g_turn_rate_measured_dps += (0.0f - g_turn_rate_measured_dps) * filter;
        }
        return;
    }

    rate_dps = (progress_delta_deg * 1000.0f) / (float)dt_ms;
    rate_dps = Turn_Clamp(rate_dps, -APP_TURN_PARAM_RATE_MAX, APP_TURN_PARAM_RATE_MAX);
    g_turn_rate_measured_dps += (rate_dps - g_turn_rate_measured_dps) * filter;
    g_turn_rate_last_progress_deg = g_turn_progress_deg;
    g_turn_rate_last_sample_ms = now_ms;
}

static float Turn_CalculateClosedLoopScale(float target_rate_dps, float measured_rate_dps)
{
    g_turn_rate_pid_output = PID_Core_Calculate(&g_turn_rate_pid,
                                                target_rate_dps,
                                                measured_rate_dps,
                                                0.0f);
    return Turn_Clamp(1.0f + g_turn_rate_pid_output,
                      g_turn_active_tuning.rate_min_scale,
                      g_turn_active_tuning.rate_max_scale);
}

static void Turn_ApplyRatePidParams(void)
{
    PID_Params_t params;

    (void)memset(&params, 0, sizeof(params));
    params.kp = g_turn_active_tuning.rate_kp;
    params.ki = g_turn_active_tuning.rate_ki;
    params.kd = g_turn_active_tuning.rate_kd;
    params.integral_min = -g_turn_active_tuning.rate_i_limit;
    params.integral_max = g_turn_active_tuning.rate_i_limit;
    params.output_min = g_turn_active_tuning.rate_min_scale - 1.0f;
    params.output_max = g_turn_active_tuning.rate_max_scale - 1.0f;
    params.deadband = 0.0f;
    params.deadband_mode = PID_DEADBAND_MODE_CLEAR;
    g_turn_rate_pid.params = params;
}

static void Turn_LoadInitialAppliedOutput(void)
{
    if (g_turn_direction == TURN_DIR_LEFT)
    {
        g_turn_applied_out_duty = Turn_Clamp((Motion_GetDuty(MOTION_WHEEL_RF) + Motion_GetDuty(MOTION_WHEEL_RB)) * 0.5f,
                                             0.0f,
                                             100.0f);
    }
    else
    {
        g_turn_applied_out_duty = Turn_Clamp((Motion_GetDuty(MOTION_WHEEL_LF) + Motion_GetDuty(MOTION_WHEEL_LB)) * 0.5f,
                                             0.0f,
                                             100.0f);
    }

    g_turn_applied_in_duty = 0.0f;
}

static void Turn_ApplyCurrentOutput(void)
{
    if (g_turn_direction == TURN_DIR_LEFT)
    {
        Motion_SetDuty4(g_turn_applied_in_duty,
                        g_turn_applied_out_duty,
                        g_turn_applied_in_duty,
                        g_turn_applied_out_duty);
    }
    else if (g_turn_direction == TURN_DIR_RIGHT)
    {
        Motion_SetDuty4(g_turn_applied_out_duty,
                        g_turn_applied_in_duty,
                        g_turn_applied_out_duty,
                        g_turn_applied_in_duty);
    }
}

static void Turn_ApplyTargetOutput(float target_out_duty, float target_in_duty)
{
    g_turn_applied_out_duty = Turn_RampToward(g_turn_applied_out_duty,
                                              Turn_Clamp(target_out_duty, 0.0f, 100.0f),
                                              g_turn_active_tuning.ramp_duty);
    g_turn_applied_in_duty = Turn_RampToward(g_turn_applied_in_duty,
                                             Turn_Clamp(target_in_duty, -100.0f, 0.0f),
                                             g_turn_active_tuning.ramp_duty);
    Turn_ApplyCurrentOutput();
}

static uint8_t Turn_SetTuningParam(Turn_Tuning_t *tuning, const char *key, float value)
{
    uint32_t index;

    if ((tuning == (Turn_Tuning_t *)0) || (key == (const char *)0))
    {
        return 0U;
    }

    if (strcmp(key, "OUT") == 0)
    {
        tuning->out_duty = Turn_Clamp(value, 0.0f, 100.0f); /* 外侧轮速度，越大转得越快 */
        return 1U;
    }

    if (strcmp(key, "IN") == 0)
    {
        tuning->in_duty = Turn_Clamp(value, -100.0f, 0.0f); /* 内侧轮反转强度，越负越利索 */
        return 1U;
    }

    if (strcmp(key, "ANGLE") == 0)
    {
        tuning->angle_deg = Turn_Clamp(value, 45.0f, 180.0f); /* 目标 yaw 角度，偏大多转、偏小早停 */
        return 1U;
    }

    if (strcmp(key, "MAX_TURN_MS") == 0)
    {
        tuning->max_turn_ms = (uint32_t)Turn_Clamp(value,
                                                   100.0f,
                                                   APP_TURN_PARAM_TIME_MS_MAX); /* 转弯保护超时，调试时先放宽 */
        return 1U;
    }

    if (strcmp(key, "RAMP") == 0)
    {
        tuning->ramp_duty = Turn_Clamp(value, 0.1f, 100.0f); /* 每 10ms 最大 duty 变化，小了更柔但更慢 */
        return 1U;
    }

    if (strcmp(key, "RATE_SCALE") == 0)
    {
        tuning->rate_scale = Turn_Clamp(value,
                                        0.20f,
                                        APP_TURN_PARAM_RATE_SCALE_MAX); /* 角速度曲线整体倍率，越大越激进 */
        return 1U;
    }

    if (strcmp(key, "RATE_KP") == 0)
    {
        tuning->rate_kp = Turn_Clamp(value,
                                     0.0f,
                                     APP_TURN_PARAM_RATE_GAIN_MAX); /* 角速度闭环比例，超速时压低 duty */
        return 1U;
    }

    if (strcmp(key, "RATE_ENABLE") == 0)
    {
        tuning->rate_enable = (uint8_t)(Turn_Clamp(value, 0.0f, 1.0f) >= 0.5f);
        return 1U;
    }

    if (strcmp(key, "RATE_KI") == 0)
    {
        tuning->rate_ki = Turn_Clamp(value, 0.0f, APP_TURN_PARAM_RATE_GAIN_MAX);
        return 1U;
    }

    if (strcmp(key, "RATE_KD") == 0)
    {
        tuning->rate_kd = Turn_Clamp(value, 0.0f, APP_TURN_PARAM_RATE_GAIN_MAX);
        return 1U;
    }

    if (strcmp(key, "RATE_MIN_SCALE") == 0)
    {
        tuning->rate_min_scale = Turn_Clamp(value, 0.0f, tuning->rate_max_scale);
        return 1U;
    }

    if (strcmp(key, "RATE_MAX_SCALE") == 0)
    {
        tuning->rate_max_scale = Turn_Clamp(value,
                                            tuning->rate_min_scale,
                                            APP_TURN_PARAM_RATE_SCALE_MAX);
        return 1U;
    }

    if (strcmp(key, "RATE_I_LIMIT") == 0)
    {
        tuning->rate_i_limit = Turn_Clamp(value, 0.0f, APP_TURN_PARAM_RATE_I_LIMIT_MAX);
        return 1U;
    }

    if (strcmp(key, "RATE_FILTER") == 0)
    {
        tuning->rate_filter = Turn_Clamp(value, 0.05f, 1.0f); /* gyro/yaw 推算角速度滤波，越大响应越快 */
        return 1U;
    }

    if (strcmp(key, "STOP_RATE") == 0)
    {
        tuning->stop_rate_dps = Turn_Clamp(value,
                                           1.0f,
                                           APP_TURN_PARAM_RATE_MAX); /* settle 放行角速度阈值 */
        return 1U;
    }

    if (Turn_GetRatePointIndex(key, "R", &index) != 0U)
    {
        tuning->rate_curve_dps[index] = Turn_Clamp(value, 1.0f, APP_TURN_PARAM_RATE_MAX);
        return 1U;
    }

    return 0U;
}

static uint8_t Turn_GetTuningParam(const Turn_Tuning_t *tuning, const char *key, float *value)
{
    uint32_t index;

    if ((tuning == (const Turn_Tuning_t *)0) ||
        (key == (const char *)0) ||
        (value == (float *)0))
    {
        return 0U;
    }

    if (strcmp(key, "OUT") == 0)
    {
        *value = tuning->out_duty;
        return 1U;
    }

    if (strcmp(key, "IN") == 0)
    {
        *value = tuning->in_duty;
        return 1U;
    }

    if (strcmp(key, "ANGLE") == 0)
    {
        *value = tuning->angle_deg;
        return 1U;
    }

    if (strcmp(key, "MAX_TURN_MS") == 0)
    {
        *value = (float)tuning->max_turn_ms;
        return 1U;
    }

    if (strcmp(key, "RAMP") == 0)
    {
        *value = tuning->ramp_duty;
        return 1U;
    }

    if (strcmp(key, "RATE_SCALE") == 0)
    {
        *value = tuning->rate_scale;
        return 1U;
    }

    if (strcmp(key, "RATE_KP") == 0)
    {
        *value = tuning->rate_kp;
        return 1U;
    }

    if (strcmp(key, "RATE_ENABLE") == 0)
    {
        *value = (float)tuning->rate_enable;
        return 1U;
    }

    if (strcmp(key, "RATE_KI") == 0)
    {
        *value = tuning->rate_ki;
        return 1U;
    }

    if (strcmp(key, "RATE_KD") == 0)
    {
        *value = tuning->rate_kd;
        return 1U;
    }

    if (strcmp(key, "RATE_MIN_SCALE") == 0)
    {
        *value = tuning->rate_min_scale;
        return 1U;
    }

    if (strcmp(key, "RATE_MAX_SCALE") == 0)
    {
        *value = tuning->rate_max_scale;
        return 1U;
    }

    if (strcmp(key, "RATE_I_LIMIT") == 0)
    {
        *value = tuning->rate_i_limit;
        return 1U;
    }

    if (strcmp(key, "RATE_FILTER") == 0)
    {
        *value = tuning->rate_filter;
        return 1U;
    }

    if (strcmp(key, "STOP_RATE") == 0)
    {
        *value = tuning->stop_rate_dps;
        return 1U;
    }

    if (Turn_GetRatePointIndex(key, "R", &index) != 0U)
    {
        *value = tuning->rate_curve_dps[index];
        return 1U;
    }

    return 0U;
}

static uint8_t Turn_GetRatePointIndex(const char *name, const char *prefix, uint32_t *index)
{
    const char *suffix;
    size_t prefix_len;

    if ((name == (const char *)0) ||
        (prefix == (const char *)0) ||
        (index == (uint32_t *)0))
    {
        return 0U;
    }

    prefix_len = strlen(prefix);
    if (strncmp(name, prefix, prefix_len) != 0)
    {
        return 0U;
    }

    suffix = &name[prefix_len];
    if (strcmp(suffix, "0") == 0)
    {
        *index = 0U;
        return 1U;
    }
    if (strcmp(suffix, "15") == 0)
    {
        *index = 1U;
        return 1U;
    }
    if (strcmp(suffix, "30") == 0)
    {
        *index = 2U;
        return 1U;
    }
    if (strcmp(suffix, "45") == 0)
    {
        *index = 3U;
        return 1U;
    }
    if (strcmp(suffix, "60") == 0)
    {
        *index = 4U;
        return 1U;
    }
    if (strcmp(suffix, "75") == 0)
    {
        *index = 5U;
        return 1U;
    }
    if (strcmp(suffix, "90") == 0)
    {
        *index = 6U;
        return 1U;
    }

    return 0U;
}
