/**
 * @file temp_reg.c
 * @brief Regulation core: active profile, PID/PWM control, and fault latching.
 *
 * Thread safety: module state is guarded by s_reg_lock (non-recursive mutex).
 */

#include <string.h>
#include <stdbool.h>
#include <stdint.h>
#include <inttypes.h>
#include <stdio.h>
#include <math.h>
#include <stdatomic.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "esp_timer.h"

#include "temp_reg.h"
#include "config_store.h"
#include "nvm_param.h"
#ifdef CONFIG_LED_ENABLE
    #include "led_control.h"
#endif
#include "relay_control.h"
#include "pid_controller.h"
#include "pid_autotune.h"
#include "profile_engine.h" /* pure sanitise/interpolation/PWM math (host-tested) */
#include "temp_measurement.h"
#include "pid_log.h"

static const char *TAG = "TEMP_REG";

/* Utility: current uptime in milliseconds (wraps at 32-bit, wrap-safe math). */
static inline uint32_t ticks_ms(void)
{
    return (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
}

/* ------------------------------------------------------------------ */
/* Locking design (non-recursive mutex + internal unlocked helpers)    */
/* ------------------------------------------------------------------ */
/* One non-recursive FreeRTOS mutex guards ALL temp_reg state. We chose
 * non-recursive + "_locked" helpers over a recursive mutex so that lock
 * scope stays explicit and auditable: a public function takes the lock
 * once and calls only *_locked helpers; helpers never lock and never call
 * back into the public API. Deadlock is therefore impossible by
 * construction - there is no second temp_reg lock to order against, and
 * regulation_tick() (the only caller that used to chain public getters)
 * takes the lock exactly once per tick.
 *
 * Slow/foreign calls are made WITHOUT the lock whenever the value can be
 * pre-fetched into a local first: sensor snapshots
 * (temp_measurement_get_snapshot) and config_store accesses (its own
 * mutex; the RAM mirror calls here are persist=false) both happen outside
 * s_reg_lock, so s_reg_lock is never held while acquiring another module
 * lock in the hot paths. The two deliberate exceptions are the rare
 * start/stop/FAULT transitions, which call leaf services while locked
 * (nvm fault save/clear, LED driver, relay GPIO, ESP_LOG):
 *  - those services never call back into temp_reg, so no lock cycle can
 *    form;
 *  - fault clear/save must be atomic with the state change they belong
 *    to, otherwise a concurrent start could clear a just-latched fault
 *    (or a deferred save could resurrect a cleared one) in NVS.
 * Those transitions happen at most on user start/stop/fault, never per
 * tick, so the extra hold time is negligible. Per-tick logging and
 * pid_log_capture() are deferred until after unlock (see regulation_tick).
 *
 * The relay is the one deliberate exception to lock discipline: the
 * watchdog emergency-off path calls relay_set_state(false) without (and
 * must never wait for) this mutex - a stalled reg_task holding s_reg_lock
 * must not block emergency OFF. relay_state is _Atomic for exactly this.
 *
 * The lock helpers tolerate s_reg_lock == NULL (before init_points(), or
 * if mutex creation failed): calls then proceed unlocked, degrading to
 * the pre-mutex behaviour instead of crashing at boot. In app_main,
 * init_points() runs before any task that calls this module, so in
 * practice the mutex always exists. Task context only - never call these
 * APIs from an ISR (a blocking mutex take is not ISR-safe). */
static SemaphoreHandle_t s_reg_lock = NULL;

static void reg_lock(void)
{
    if (s_reg_lock != NULL)
    {
        xSemaphoreTake(s_reg_lock, portMAX_DELAY);
    }
}

static void reg_unlock(void)
{
    if (s_reg_lock != NULL)
    {
        xSemaphoreGive(s_reg_lock);
    }
}

/* Active (running) profile - distinct from the saved curve in config_store.
 * All globals in this block are protected by s_reg_lock. */
static regulation_point_t points[MAX_POINTS];
static bool regulating = false;
static bool step_test_active = false;
static bool autotune_active = false;
static bool autotune_auto_save = false;
static uint8_t step_test_duty = 0;
static float step_test_max_temp_c = 0.0f;
static uint32_t step_test_max_sec = 0;
static pid_autotune_t s_autotune;
static TickType_t start_tick;
static uint32_t session_id = 0;
static uint32_t next_session_id = 1;
static uint32_t last_elapsed_sec = 0;

/* Soak-wait tracking */
static bool soak_wait_enabled = false;
static uint32_t soak_elapsed_ms = 0;
static uint32_t last_tick_ms = 0;

/* Safety parameters and detectors */
static float safety_max_temp_c = CFG_MAX_TEMP_DEFAULT_C;
static bool runaway_tracking = false;
static uint32_t runaway_start_ms = 0;
static float runaway_start_temp_c = 0.0f;
static bool heater_fault_tracking = false;
static uint32_t heater_fault_start_ms = 0;
static float heater_fault_start_temp_c = 0.0f;

#define RUNAWAY_WINDOW_MS      60000u
#define RUNAWAY_RISE_THRESH_C  5.0f
#define HEATER_FAULT_WINDOW_MS 120000u
#define HEATER_FAULT_MIN_RISE  1.0f
#define HEATER_FAULT_MIN_ERR_C 5.0f
#define SOAK_BAND_C            2.0f
#define PID_DERIV_TAU_S        1.0f

/* PWM cycle parameters (1% resolution driven by 20 ms esp_timer = 1 full 50 Hz cycle) */
#define PWM_TIMER_PERIOD_US 20000u
static uint32_t pwm_cycle_ms = CFG_PWM_CYCLE_DEFAULT_SEC * 1000u;
static uint32_t pwm_cycle_start_ms = 0;
static uint8_t current_pwm_duty = 0;
static bool first_pid_applied = false;
static esp_timer_handle_t s_pwm_timer = NULL;

/* Lock-free state read by the 20 ms PWM esp_timer callback */
static _Atomic bool s_pwm_enabled = false;
static _Atomic uint8_t s_pwm_duty_out = 0;
static _Atomic uint32_t s_pwm_cycle_ms_out = CFG_PWM_CYCLE_DEFAULT_SEC * 1000u;
static _Atomic uint32_t s_pwm_cycle_start_ms_out = 0;

/* Sensor-sample-driven real-dt tracking */
static uint32_t s_last_sensor_success_count = 0;
static bool s_have_pid_sample = false;
static uint32_t s_last_pid_time_ms = 0;

#define PID_LOG_INTERVAL_TICKS 10 /* log every 10 ticks = 1 s */
static uint32_t pid_tick_counter = 0;

static PID_Controller_t pid_controller;
static uint8_t last_pwm_output = 0;

/* Latched fault (survives until explicit stop or next successful start). */
static bool fault_latched = false;
static const char *fault_code = NULL;
static int fault_error_code = 0;
/* Fault persisted in NVS across reboot (e.g. watchdog restart), loaded at init. */
static char persisted_fault_code[32] = {0};
static int32_t persisted_fault_error_code = 0;
/* Scratch copy backing the legacy get_system_error() pointer return: copying
 * the (possibly internal-buffer) error string under the lock means a later
 * clear_fault() cannot mutate a string a caller is about to read. The
 * pointer is still only valid until the next temp_reg status call - new
 * code should use regulation_get_status_snapshot() instead. */
static char system_error_copy[32] = {0};

/* ------------------------------------------------------------------ */
/* Sensor snapshot helper (own module lock; no s_reg_lock needed)      */
/* ------------------------------------------------------------------ */
static bool get_valid_snapshot(temp_snapshot_t *out)
{
    return temp_measurement_get_snapshot(out) && out->valid;
}

static bool sensor_is_valid(void)
{
    temp_snapshot_t snapshot;
    return get_valid_snapshot(&snapshot);
}

/* ------------------------------------------------------------------ */
/* Profile validation (the set_points choke point)                     */
/* ------------------------------------------------------------------ */
/* Sanitise a caller-supplied profile copy before it is installed ACTIVE
 * (and, for set_points(), mirrored into config_store). Every entry is:
 *  - enabled normalised to 0/1;
 *  - start/end temps clamped to [CFG_TEMP_MIN_C, CFG_TEMP_MAX_C];
 *  - time_min clamped to CFG_CURVE_TIME_MAX_MIN (time_min is unsigned, so
 *    the >= 0 half of the range check is structural);
 *  - an ENABLED point with time_min == 0 is treated as DISABLED (choice:
 *    a zero-duration segment contributes nothing to total time or
 *    interpolation, so disabling it keeps previews/counts honest instead
 *    of carrying a phantom segment; start_regulation() already refuses a
 *    profile whose enabled total is 0).
 * Clamping (not rejecting) matches config_store_set_points(), whose
 * sanitise is idempotent on an already-sanitised copy - so the ACTIVE
 * profile installed here and the config_store mirror can never disagree.
 * Operates on a caller-owned copy; takes no lock. */
/* Sanitising itself lives in profile_engine.c (pure, host-tested);
 * call sites below use profile_sanitise_points() directly. The rules
 * documented above are unchanged. */

/* ------------------------------------------------------------------ */
/* Time / interpolation helpers (caller must hold s_reg_lock)          */
/* ------------------------------------------------------------------ */
/* Live elapsed while regulating (respecting soak_wait), frozen last-run elapsed otherwise. */
static uint32_t elapsed_sec_locked(void)
{
    if (!regulating)
    {
        return last_elapsed_sec;
    }
    if (soak_wait_enabled && !step_test_active && !autotune_active)
    {
        return soak_elapsed_ms / 1000u;
    }
    return (uint32_t)(((xTaskGetTickCount() - start_tick) * portTICK_PERIOD_MS) / 1000);
}

static bool is_soak_segment_at_locked(uint32_t elapsed_sec)
{
    uint32_t cumulative_sec = 0;
    for (uint8_t i = 0; i < MAX_POINTS; i++)
    {
        if (!points[i].enabled)
        {
            continue;
        }
        uint32_t seg_sec = points[i].time_min * 60u;
        uint32_t seg_end = cumulative_sec + seg_sec;
        if (elapsed_sec < seg_end)
        {
            return (points[i].start_temp_c == points[i].end_temp_c);
        }
        cumulative_sec = seg_end;
    }
    return false;
}

static uint32_t total_min_locked(void)
{
    return profile_total_time_min(points);
}

/* Interpolated setpoint at a given elapsed time (piecewise-linear over the
 * enabled segments; holds the last end temp past the profile end; 20.0f
 * when no point is enabled - same fallbacks as the original getter). */
static float requested_temp_at_locked(uint32_t elapsed_sec)
{
    return profile_temp_at_sec(points, elapsed_sec);
}

static float requested_temp_locked(void)
{
    return requested_temp_at_locked(elapsed_sec_locked());
}

/* Freeze the final elapsed value as the run ends (stop/fault). No-op value
 * change when already stopped (elapsed_sec_locked() then returns the frozen
 * value itself). */
static void freeze_elapsed_locked(void)
{
    last_elapsed_sec = elapsed_sec_locked();
}

/* ------------------------------------------------------------------ */
/* Fault handling (caller must hold s_reg_lock)                        */
/* ------------------------------------------------------------------ */
/* sensor_valid is pre-fetched by the caller BEFORE taking s_reg_lock
 * (see locking design above); the fault-latch half is read under lock. */
static bool sensor_error_locked(bool sensor_valid)
{
    if (fault_latched && fault_code != NULL && strcmp(fault_code, "SENSOR_FAULT") == 0)
    {
        return true;
    }
    return !sensor_valid;
}

/* Internal pointer (literal, fault_code, or persisted buffer) - only valid
 * while the lock is held; public wrappers copy it out (system_error_copy /
 * snapshot system_error_str) before unlocking. */
static const char *system_error_locked(bool sensor_valid)
{
    if (fault_latched)
    {
        return fault_code;
    }
    if (!sensor_valid)
    {
        return "SENSOR_FAULT";
    }
    if (persisted_fault_code[0] != '\0')
    {
        return persisted_fault_code;
    }
    return NULL;
}

static int error_code_locked(bool sensor_valid)
{
    const char *code = system_error_locked(sensor_valid);
    if (code == NULL)
    {
        return 0;
    }
    if (fault_latched)
    {
        return fault_error_code;
    }
    if (strcmp(code, "SENSOR_FAULT") == 0)
    {
        return 1;
    }
    return (int)persisted_fault_error_code;
}

static void enter_fault_locked(const char *code, int error_code)
{
    if (fault_latched)
    {
        return;
    }
    freeze_elapsed_locked();
    fault_latched = true;
    fault_code = code;
    fault_error_code = error_code;

    regulating = false;
    step_test_active = false;
    if (autotune_active)
    {
        pid_autotune_stop(&s_autotune, code);
        autotune_active = false;
    }
    pid_controller_reset(&pid_controller);
    last_pwm_output = 0;
    current_pwm_duty = 0;
    runaway_tracking = false;
    heater_fault_tracking = false;
    atomic_store(&s_pwm_enabled, false);
    atomic_store(&s_pwm_duty_out, 0);
    relay_set_state(false);
    pwm_cycle_start_ms = ticks_ms();
    atomic_store(&s_pwm_cycle_start_ms_out, pwm_cycle_start_ms);

    /* NVS persist + LED + log while locked: rare one-shot transition, and
     * atomicity vs. a concurrent clear_fault() matters (see lock design). */
    if (nvm_save_system_fault(code, error_code) != ESP_OK)
    {
        ESP_LOGW(TAG, "Failed to persist fault %s", code);
    }
    ESP_LOGE(TAG, "FAULT latched: %s (code %d) - relay OFF, regulation stopped", code, error_code);

#ifdef CONFIG_LED_ENABLE
    led_rgb_set_color(0, 255, 0);
    led_pwm_off();
#endif
}

static void clear_fault_locked(void)
{
    fault_latched = false;
    fault_code = NULL;
    fault_error_code = 0;
    persisted_fault_code[0] = '\0';
    persisted_fault_error_code = 0;
    nvm_clear_system_fault();
}

/* ------------------------------------------------------------------ */
/* Fault accessors (public)                                            */
/* ------------------------------------------------------------------ */
bool get_sensor_error(void)
{
    bool sensor_valid = sensor_is_valid();
    reg_lock();
    bool result = sensor_error_locked(sensor_valid);
    reg_unlock();
    return result;
}

const char *get_system_error(void)
{
    bool sensor_valid = sensor_is_valid();
    reg_lock();
    const char *code = system_error_locked(sensor_valid);
    bool has_error = (code != NULL);
    if (has_error)
    {
        snprintf(system_error_copy, sizeof(system_error_copy), "%s", code);
    }
    else
    {
        system_error_copy[0] = '\0';
    }
    reg_unlock();
    /* has_error is this call's own result captured under lock; the string
     * behind the pointer may still be refreshed by a later status call. */
    return has_error ? system_error_copy : NULL;
}

int get_error_code(void)
{
    bool sensor_valid = sensor_is_valid();
    reg_lock();
    int result = error_code_locked(sensor_valid);
    reg_unlock();
    return result;
}

/* ------------------------------------------------------------------ */
/* PWM output (20 ms esp_timer, 1% resolution, SSR zero-crossing ready)*/
/* ------------------------------------------------------------------ */
static void pwm_timer_cb(void *arg)
{
    (void)arg;
    if (!atomic_load(&s_pwm_enabled))
    {
        return;
    }
    uint32_t now_ms = ticks_ms();
    uint32_t cycle_ms = atomic_load(&s_pwm_cycle_ms_out);
    uint32_t start_ms = atomic_load(&s_pwm_cycle_start_ms_out);
    uint8_t duty = atomic_load(&s_pwm_duty_out);
    if (cycle_ms == 0)
    {
        relay_set_state(false);
        return;
    }
    uint32_t elapsed = pwm_elapsed_ms(now_ms, start_ms);
    if (elapsed >= cycle_ms)
    {
        elapsed %= cycle_ms;
    }
    relay_set_state(pwm_relay_active_for_duty(duty, cycle_ms, elapsed));
}

static void pwm_timer_ensure_started(void)
{
    if (s_pwm_timer != NULL)
    {
        return;
    }
    const esp_timer_create_args_t args = {
        .callback = &pwm_timer_cb,
        .arg = NULL,
        .dispatch_method = ESP_TIMER_TASK,
        .name = "pid_pwm_20ms",
    };
    if (esp_timer_create(&args, &s_pwm_timer) == ESP_OK)
    {
        esp_timer_start_periodic(s_pwm_timer, PWM_TIMER_PERIOD_US);
        ESP_LOGI(TAG, "Exact 20 ms PWM timer started (1%% resolution @ 50 Hz SSR)");
    }
    else
    {
        ESP_LOGE(TAG, "Failed to create 20 ms PWM timer");
    }
}

static void apply_output_locked(uint8_t raw_out, uint32_t now_ms)
{
    uint8_t out = (raw_out > 100) ? 100 : raw_out;
    last_pwm_output = out;

    /* Unsigned subtraction is wrap-safe across the 32-bit ms wrap. */
    uint32_t time_in_cycle = pwm_elapsed_ms(now_ms, pwm_cycle_start_ms);
    bool apply_immediately = !first_pid_applied;

    if (time_in_cycle >= pwm_cycle_ms || apply_immediately)
    {
        pwm_cycle_start_ms = now_ms;
        time_in_cycle = 0;
        current_pwm_duty = out;
        atomic_store(&s_pwm_cycle_start_ms_out, pwm_cycle_start_ms);
        atomic_store(&s_pwm_cycle_ms_out, pwm_cycle_ms);
        atomic_store(&s_pwm_duty_out, current_pwm_duty);
        atomic_store(&s_pwm_enabled, true);
        if (apply_immediately)
        {
            first_pid_applied = true;
            ESP_LOGI(TAG, "First PWM applied immediately: duty=%u%%", current_pwm_duty);
        }
        else
        {
            ESP_LOGD(TAG, "New PWM cycle: duty=%u%%", current_pwm_duty);
        }
    }

    bool pwm_active = pwm_relay_active_for_duty(current_pwm_duty, pwm_cycle_ms, time_in_cycle);
    relay_set_state(pwm_active);
}

/* ------------------------------------------------------------------ */
/* PID / PWM / safety parameter setters (runtime + config_store RAM)   */
/* ------------------------------------------------------------------ */
void set_pid_gains(float kp, float ki, float kd)
{
    if (config_store_set_pid(kp, ki, kd, false) != ESP_OK)
    {
        ESP_LOGW(
            TAG, "Rejected invalid PID gains %.3f/%.3f/%.3f", (double)kp, (double)ki, (double)kd);
        return;
    }
    reg_lock();
    pid_controller_set_gains(&pid_controller, kp, ki, kd);
    reg_unlock();
}

void get_pid_gains(float *kp, float *ki, float *kd)
{
    reg_lock();
    pid_controller_get_gains(&pid_controller, kp, ki, kd);
    reg_unlock();
}

void set_pwm_cycle(uint32_t cycle_sec)
{
    if (cycle_sec < CFG_PWM_CYCLE_MIN_SEC)
    {
        cycle_sec = CFG_PWM_CYCLE_MIN_SEC;
    }
    if (cycle_sec > CFG_PWM_CYCLE_MAX_SEC)
    {
        cycle_sec = CFG_PWM_CYCLE_MAX_SEC;
    }
    config_store_set_pwm_cycle(cycle_sec, false);
    reg_lock();
    pwm_cycle_ms = cycle_sec * 1000u;
    atomic_store(&s_pwm_cycle_ms_out, pwm_cycle_ms);
    reg_unlock();
    ESP_LOGI(TAG, "PWM cycle set: %u sec (1%% resolution @ 20 ms timer)", (unsigned)cycle_sec);
}

uint32_t get_pwm_cycle(void)
{
    reg_lock();
    uint32_t cycle = pwm_cycle_ms / 1000u;
    reg_unlock();
    return cycle;
}

void set_max_temp_c(float max_temp_c)
{
    if (config_store_set_max_temp_c(max_temp_c, false) != ESP_OK)
    {
        return;
    }
    reg_lock();
    safety_max_temp_c = max_temp_c;
    reg_unlock();
}

float get_max_temp_c(void)
{
    reg_lock();
    float v = safety_max_temp_c;
    reg_unlock();
    return v;
}

void set_integral_zone_c(float zone_c)
{
    if (config_store_set_integral_zone_c(zone_c, false) != ESP_OK)
    {
        return;
    }
    reg_lock();
    pid_controller.integral_zone_c = zone_c;
    reg_unlock();
}

float get_integral_zone_c(void)
{
    reg_lock();
    float v = pid_controller.integral_zone_c;
    reg_unlock();
    return v;
}

void set_soak_wait(bool enabled)
{
    config_store_set_soak_wait(enabled, false);
    reg_lock();
    soak_wait_enabled = enabled;
    reg_unlock();
}

bool get_soak_wait(void)
{
    reg_lock();
    bool v = soak_wait_enabled;
    reg_unlock();
    return v;
}

uint8_t get_current_pwm_duty(void)
{
    reg_lock();
    uint8_t result = current_pwm_duty;
    reg_unlock();
    return result;
}

uint8_t get_last_pwm_output(void)
{
    reg_lock();
    uint8_t result = last_pwm_output;
    reg_unlock();
    return result;
}

/* ------------------------------------------------------------------ */
/* Initialisation                                                      */
/* ------------------------------------------------------------------ */
void init_points(void)
{
    if (s_reg_lock == NULL)
    {
        s_reg_lock = xSemaphoreCreateMutex();
        if (s_reg_lock == NULL)
        {
            ESP_LOGE(TAG, "Failed to create regulation mutex - continuing unlocked (degraded)");
        }
    }

    pid_controller_init(&pid_controller);
    pid_controller.dt = 0.25f;
    pid_controller.deriv_tau_s = PID_DERIV_TAU_S;
    pid_controller.integral_zone_c = CFG_INTEGRAL_ZONE_DEFAULT_C;
    pid_autotune_init(&s_autotune);

    esp_err_t err = config_store_init();
    if (err != ESP_OK)
    {
        ESP_LOGW(TAG, "config_store_init: %s (using defaults)", esp_err_to_name(err));
    }

    regulation_point_t loaded[MAX_POINTS];
    config_store_get_points(loaded);
    profile_sanitise_points(loaded);

    float kp, ki, kd;
    config_store_get_pid(&kp, &ki, &kd);

    uint32_t cycle_sec = config_store_get_pwm_cycle();
    float max_temp = config_store_get_max_temp_c();
    float izone = config_store_get_integral_zone_c();
    bool soak_w = config_store_get_soak_wait();

    char loaded_fault_code[sizeof(persisted_fault_code)] = {0};
    int32_t loaded_fault_code_value = 0;
    bool has_persisted_fault =
        (nvm_load_system_fault(
             loaded_fault_code, sizeof(loaded_fault_code), &loaded_fault_code_value) == ESP_OK);

    reg_lock();
    memcpy(points, loaded, sizeof(regulation_point_t) * MAX_POINTS);
    regulating = false;
    last_elapsed_sec = 0;
    pid_controller_set_gains(&pid_controller, kp, ki, kd);
    pid_controller.integral_zone_c = izone;
    pwm_cycle_ms = cycle_sec * 1000u;
    atomic_store(&s_pwm_cycle_ms_out, pwm_cycle_ms);
    safety_max_temp_c = max_temp;
    soak_wait_enabled = soak_w;
    if (has_persisted_fault)
    {
        memcpy(persisted_fault_code, loaded_fault_code, sizeof(persisted_fault_code));
        persisted_fault_error_code = loaded_fault_code_value;
    }
    reg_unlock();

    pwm_timer_ensure_started();

    if (has_persisted_fault)
    {
        ESP_LOGW(TAG,
                 "Previous fault restored from NVS: %s (code %ld)",
                 loaded_fault_code,
                 (long)loaded_fault_code_value);
    }

    ESP_LOGI(TAG,
             "Regulation initialized: pid=%.2f/%.4f/%.2f pwm=%lus/1%% max=%.1fC izone=%.1fC "
             "soak_wait=%u",
             (double)kp,
             (double)ki,
             (double)kd,
             (unsigned long)cycle_sec,
             (double)max_temp,
             (double)izone,
             soak_w ? 1u : 0u);
}

bool init_temp_measurement(void)
{
    bool ok = temp_measurement_init();
    if (!ok)
    {
        ESP_LOGW(TAG, "Temperature measurement init failed - regulation will refuse to start");
    }
    return ok;
}

/* ------------------------------------------------------------------ */
/* Profile access                                                      */
/* ------------------------------------------------------------------ */
void get_points(regulation_point_t dest[MAX_POINTS])
{
    if (dest == NULL)
    {
        return;
    }
    reg_lock();
    memcpy(dest, points, sizeof(regulation_point_t) * MAX_POINTS);
    reg_unlock();
}

void set_points(const regulation_point_t new_points[MAX_POINTS])
{
    if (new_points == NULL)
    {
        return;
    }
    /* Validate on a copy (no lock needed), install atomically, then mirror
     * the SAME sanitised copy into config_store RAM (outside s_reg_lock)
     * so the ACTIVE profile and saved views always agree. Callers get
     * clamping, never rejection - see profile_sanitise_points().
     * Point-mode activation deliberately does NOT use this function. */
    regulation_point_t sanitised[MAX_POINTS];
    memcpy(sanitised, new_points, sizeof(sanitised));
    profile_sanitise_points(sanitised);

    reg_lock();
    memcpy(points, sanitised, sizeof(regulation_point_t) * MAX_POINTS);
    reg_unlock();

    config_store_set_points(sanitised, false);
}

/* ------------------------------------------------------------------ */
/* Start / stop (caller-visible state transitions)                     */
/* ------------------------------------------------------------------ */
/* Preconditions already checked by the caller under the same lock hold:
 * total > 0, not regulating, sensor valid. */
static void start_locked(void)
{
    clear_fault_locked();
    regulating = true;
    step_test_active = false;
    autotune_active = false;
    start_tick = xTaskGetTickCount();
    last_tick_ms = ticks_ms();
    soak_elapsed_ms = 0;
    last_elapsed_sec = 0;
    session_id = next_session_id++;
    pid_controller_reset(&pid_controller);
    s_have_pid_sample = false;
    pid_tick_counter = 0;
    runaway_tracking = false;
    heater_fault_tracking = false;
    pwm_cycle_start_ms = last_tick_ms;
    current_pwm_duty = 0;
    first_pid_applied = false;
    atomic_store(&s_pwm_cycle_start_ms_out, pwm_cycle_start_ms);
    atomic_store(&s_pwm_cycle_ms_out, pwm_cycle_ms);
    atomic_store(&s_pwm_duty_out, 0);
    atomic_store(&s_pwm_enabled, true);

    ESP_LOGI(TAG, "Regulation started - session_id=%lu", (unsigned long)session_id);

#ifdef CONFIG_LED_ENABLE
    led_rgb_set_color(1, 0, 0);
#endif
}

static void stop_locked(void)
{
    bool was_fault = fault_latched;
    freeze_elapsed_locked();
    regulating = false;
    step_test_active = false;
    if (autotune_active)
    {
        pid_autotune_stop(&s_autotune, "stopped");
        autotune_active = false;
    }
    step_test_duty = 0;
    step_test_max_temp_c = 0.0f;
    step_test_max_sec = 0;
    if (was_fault)
    {
        clear_fault_locked();
    }
    pid_controller_reset(&pid_controller);
    s_have_pid_sample = false;
    last_pwm_output = 0;
    current_pwm_duty = 0;
    runaway_tracking = false;
    heater_fault_tracking = false;
    atomic_store(&s_pwm_enabled, false);
    atomic_store(&s_pwm_duty_out, 0);
    relay_set_state(false);
    pwm_cycle_start_ms = ticks_ms();
    atomic_store(&s_pwm_cycle_start_ms_out, pwm_cycle_start_ms);
    ESP_LOGI(TAG, "Regulation stopped - PID reset, PWM 0, relay OFF");

#ifdef CONFIG_LED_ENABLE
    led_rgb_set_color(0, 255, 0);
    led_pwm_off();
#endif
}

esp_err_t start_regulation(void)
{
    /* Sensor validity pre-fetched before the lock (see lock design); the
     * original check precedence (no points, then already running, then
     * sensor) is preserved inside the lock. The pre-fetched value is at
     * most one lock wait old, and validity is a 3 s window anyway. */
    bool sensor_valid = sensor_is_valid();

    reg_lock();
    uint32_t total_min = total_min_locked();
    if (total_min == 0)
    {
        reg_unlock();
        ESP_LOGW(TAG, "Cannot start regulation: no points defined");
        return ESP_ERR_NOT_FOUND;
    }
    if (regulating)
    {
        uint32_t current_session = session_id;
        reg_unlock();
        ESP_LOGW(TAG, "Regulation already running (session %lu)", (unsigned long)current_session);
        return ESP_OK;
    }
    if (!sensor_valid)
    {
        reg_unlock();
        ESP_LOGW(TAG, "Cannot start regulation: no valid temperature sample");
        return ESP_ERR_INVALID_STATE;
    }

    start_locked();
    reg_unlock();
    return ESP_OK;
}

esp_err_t regulation_start_step_test(uint8_t duty_percent,
                                     float max_temp_c,
                                     uint32_t max_duration_sec)
{
    if (duty_percent > 100 || !isfinite(max_temp_c) || max_temp_c < (float)CFG_TEMP_MIN_C ||
        max_temp_c > (float)CFG_TEMP_MAX_C || max_duration_sec < 1 || max_duration_sec > 3600)
    {
        return ESP_ERR_INVALID_ARG;
    }

    temp_snapshot_t snapshot;
    bool sensor_valid = get_valid_snapshot(&snapshot);

    reg_lock();
    if (regulating)
    {
        reg_unlock();
        ESP_LOGW(TAG, "Cannot start step test: regulation already running");
        return ESP_ERR_INVALID_STATE;
    }
    if (!sensor_valid)
    {
        reg_unlock();
        ESP_LOGW(TAG, "Cannot start step test: no valid temperature sample");
        return ESP_ERR_INVALID_STATE;
    }
    if (snapshot.temp_c >= max_temp_c)
    {
        reg_unlock();
        ESP_LOGW(TAG,
                 "Cannot start step test: temp %.1f C >= cutoff %.1f C",
                 (double)snapshot.temp_c,
                 (double)max_temp_c);
        return ESP_ERR_INVALID_ARG;
    }

    clear_fault_locked();
    regulating = true;
    step_test_active = true;
    autotune_active = false;
    step_test_duty = duty_percent;
    step_test_max_temp_c = (max_temp_c > safety_max_temp_c) ? safety_max_temp_c : max_temp_c;
    step_test_max_sec = max_duration_sec;
    start_tick = xTaskGetTickCount();
    last_elapsed_sec = 0;
    session_id = next_session_id++;
    pid_controller_reset(&pid_controller);
    s_have_pid_sample = false;
    pid_tick_counter = 0;
    pwm_cycle_start_ms = ticks_ms();
    current_pwm_duty = 0;
    first_pid_applied = false;
    atomic_store(&s_pwm_cycle_start_ms_out, pwm_cycle_start_ms);
    atomic_store(&s_pwm_cycle_ms_out, pwm_cycle_ms);
    atomic_store(&s_pwm_duty_out, 0);
    atomic_store(&s_pwm_enabled, true);
    reg_unlock();

    ESP_LOGI(TAG,
             "Step test started: duty=%u%% max_temp=%.1fC max_sec=%lu session=%lu",
             (unsigned)duty_percent,
             (double)max_temp_c,
             (unsigned long)max_duration_sec,
             (unsigned long)session_id);
#ifdef CONFIG_LED_ENABLE
    led_rgb_set_color(1, 0, 0);
#endif
    return ESP_OK;
}

bool regulation_is_step_test_active(void)
{
    reg_lock();
    bool active = regulating && step_test_active;
    reg_unlock();
    return active;
}

esp_err_t regulation_start_autotune(const pid_autotune_config_t *cfg, bool auto_save)
{
    if (!cfg)
    {
        return ESP_ERR_INVALID_ARG;
    }

    temp_snapshot_t snapshot;
    bool sensor_valid = get_valid_snapshot(&snapshot);
    if (!sensor_valid)
    {
        return ESP_ERR_INVALID_STATE;
    }

    reg_lock();
    if (regulating)
    {
        reg_unlock();
        return ESP_ERR_INVALID_STATE;
    }

    pid_autotune_config_t effective = *cfg;
    if (effective.max_temp_c > safety_max_temp_c)
    {
        effective.max_temp_c = safety_max_temp_c;
    }
    uint32_t now_ms = ticks_ms();
    if (!pid_autotune_start(&s_autotune, &effective, snapshot.temp_c, now_ms))
    {
        reg_unlock();
        return ESP_ERR_INVALID_ARG;
    }

    clear_fault_locked();
    regulating = true;
    step_test_active = false;
    autotune_active = true;
    autotune_auto_save = auto_save;
    start_tick = xTaskGetTickCount();
    last_elapsed_sec = 0;
    session_id = next_session_id++;
    s_last_sensor_success_count = snapshot.success_count;
    s_have_pid_sample = false;
    pwm_cycle_start_ms = now_ms;
    current_pwm_duty = 0;
    first_pid_applied = false;
    atomic_store(&s_pwm_cycle_start_ms_out, pwm_cycle_start_ms);
    atomic_store(&s_pwm_cycle_ms_out, pwm_cycle_ms);
    atomic_store(&s_pwm_duty_out, 0);
    atomic_store(&s_pwm_enabled, true);
    reg_unlock();

    ESP_LOGI(TAG,
             "Autotune started: target=%.1fC hyst=%.1fC out=%u%% max=%.1fC auto_save=%u",
             (double)effective.target_c,
             (double)effective.hysteresis_c,
             (unsigned)effective.output_pct,
             (double)effective.max_temp_c,
             auto_save ? 1u : 0u);
#ifdef CONFIG_LED_ENABLE
    led_rgb_set_color(1, 0, 0);
#endif
    return ESP_OK;
}

bool regulation_is_autotune_active(void)
{
    reg_lock();
    bool active = regulating && autotune_active;
    reg_unlock();
    return active;
}

void regulation_get_autotune_result(pid_autotune_result_t *out)
{
    if (!out)
    {
        return;
    }
    reg_lock();
    pid_autotune_get_result(&s_autotune, out);
    reg_unlock();
}

esp_err_t regulation_start_mode(uint8_t mode)
{
    /* Build the profile into a local first (config_store access outside
     * s_reg_lock), sanitise it at the same choke point as set_points(),
     * then install it atomically. Point mode writes ONLY the ACTIVE
     * profile - the saved curve in config_store is untouched. */
    regulation_point_t profile[MAX_POINTS];
    if (mode == 0)
    {
        /* Point mode: one segment at constant temperature. */
        int point_temp = config_store_get_point_temp();
        int point_time = config_store_get_point_time();
        memset(profile, 0, sizeof(profile));
        profile[0].enabled = 1;
        profile[0].time_min = (uint32_t)point_time;
        profile[0].start_temp_c = (int16_t)point_temp;
        profile[0].end_temp_c = (int16_t)point_temp;
        ESP_LOGI(TAG, "Point profile activated: %dC for %d min", point_temp, point_time);
    }
    else
    {
        config_store_get_points(profile);
        ESP_LOGI(TAG, "Curve profile activated from config_store");
    }
    profile_sanitise_points(profile);

    /* Install + start under ONE lock hold (integrator patch): a concurrent
     * set_points() can no longer swap the profile between install and
     * start. Check precedence mirrors start_regulation(). */
    bool sensor_valid = sensor_is_valid();
    reg_lock();
    memcpy(points, profile, sizeof(regulation_point_t) * MAX_POINTS);
    if (total_min_locked() == 0)
    {
        reg_unlock();
        ESP_LOGW(TAG, "Cannot start regulation: no points defined");
        return ESP_ERR_NOT_FOUND;
    }
    if (regulating)
    {
        uint32_t current_session = session_id;
        reg_unlock();
        ESP_LOGW(TAG, "Regulation already running (session %lu)", (unsigned long)current_session);
        return ESP_OK;
    }
    if (!sensor_valid)
    {
        reg_unlock();
        ESP_LOGW(TAG, "Cannot start regulation: no valid temperature sample");
        return ESP_ERR_INVALID_STATE;
    }
    start_locked();
    reg_unlock();
    return ESP_OK;
}

void stop_regulation(void)
{
    reg_lock();
    stop_locked();
    reg_unlock();
}

bool is_regulation_active(void)
{
    reg_lock();
    bool result = regulating;
    reg_unlock();
    return result;
}

uint32_t get_session_id(void)
{
    reg_lock();
    uint32_t result = session_id;
    reg_unlock();
    return result;
}

/* ------------------------------------------------------------------ */
/* Time helpers (public)                                               */
/* ------------------------------------------------------------------ */
/* Elapsed semantics (consistent across sec/min/remaining/requested):
 * while regulating, elapsed is live ((now - start) since session start);
 * when NOT regulating, elapsed is the LAST run's frozen duration (0 before
 * the first run; reset to 0 at each successful start; frozen by
 * stop_regulation()/FAULT at the final value, and refreshed every tick
 * while running). get_total_* always describes the CURRENT active profile,
 * so after a stop + set_points() the remaining/elapsed pair refers to the
 * new profile's total - remaining simply saturates at 0. */
uint32_t get_elapsed_min(void)
{
    reg_lock();
    uint32_t result = elapsed_sec_locked() / 60;
    reg_unlock();
    return result;
}

uint32_t get_total_min(void)
{
    reg_lock();
    uint32_t result = total_min_locked();
    reg_unlock();
    return result;
}

uint32_t get_remaining_min(void)
{
    reg_lock();
    uint32_t elapsed = elapsed_sec_locked() / 60;
    uint32_t total = total_min_locked();
    uint32_t result = (total > elapsed) ? (total - elapsed) : 0;
    reg_unlock();
    return result;
}

uint32_t get_elapsed_sec(void)
{
    reg_lock();
    uint32_t result = elapsed_sec_locked();
    reg_unlock();
    return result;
}

uint32_t get_total_sec(void)
{
    reg_lock();
    uint32_t result = total_min_locked() * 60u;
    reg_unlock();
    return result;
}

uint32_t get_remaining_sec(void)
{
    reg_lock();
    uint32_t elapsed = elapsed_sec_locked();
    uint32_t total = total_min_locked() * 60u;
    uint32_t result = (total > elapsed) ? (total - elapsed) : 0;
    reg_unlock();
    return result;
}

/* ------------------------------------------------------------------ */
/* Setpoint / measured                                                 */
/* ------------------------------------------------------------------ */
float get_requested_temp(void)
{
    /* At the current elapsed position: live while regulating; when stopped,
     * the frozen position of the last run (profile start before the first
     * run) - consistent with get_elapsed_sec()/get_remaining_sec(). */
    reg_lock();
    float result = requested_temp_locked();
    reg_unlock();
    return result;
}

float get_measured_temp(void)
{
    /* Sensor snapshot has its own lock; no s_reg_lock needed (or taken). */
    temp_snapshot_t snapshot;
    if (!temp_measurement_get_snapshot(&snapshot))
    {
        return NAN;
    }
    return snapshot.temp_c;
}

/* ------------------------------------------------------------------ */
/* Unified status snapshot                                             */
/* ------------------------------------------------------------------ */
bool regulation_get_status_snapshot(regulation_status_snapshot_t *out)
{
    if (out == NULL)
    {
        return false;
    }

    /* Sensor half pre-fetched before the lock (see lock design); all
     * regulation-state fields are then read under one lock hold, so the
     * snapshot can never tear across a start/stop/fault transition. */
    temp_snapshot_t snapshot;
    bool sensor_valid = get_valid_snapshot(&snapshot);

    reg_lock();
    memset(out, 0, sizeof(*out));
    uint32_t elapsed = elapsed_sec_locked();
    uint32_t total = total_min_locked() * 60u;

    out->regulating = regulating;
    out->fault_latched = fault_latched;
    const char *code = system_error_locked(sensor_valid);
    snprintf(
        out->system_error_str, sizeof(out->system_error_str), "%s", (code != NULL) ? code : "");
    out->error_code = error_code_locked(sensor_valid);
    out->sensor_error = sensor_error_locked(sensor_valid);
    out->measured_c = sensor_valid ? snapshot.temp_c : NAN;
    out->target_c = requested_temp_at_locked(elapsed);
    out->elapsed_sec = elapsed;
    out->total_sec = total;
    out->remaining_sec = (total > elapsed) ? (total - elapsed) : 0;
    out->session_id = session_id;
    out->pwm_duty = current_pwm_duty;
    reg_unlock();
    return true;
}

/* ------------------------------------------------------------------ */
/* Control tick                                                        */
/* ------------------------------------------------------------------ */
/* Per-tick values captured under the lock and consumed after unlock
 * (deferred ESP_LOGD and pid_log_capture must not extend the hold). */
typedef struct
{
    float requested_c;
    float measured_c;
    float output_f;
    float error_f;
    float p_term;
    float i_term;
    float d_term;
    uint8_t duty;
    bool log_due;
    bool profile_done;
    bool is_step_test;
    bool is_autotune;
    bool autotune_save;
    float autotune_kp;
    float autotune_ki;
    float autotune_kd;
    bool step_cutoff_temp;
    bool step_cutoff_time;
    const char *fault_name;
} pid_tick_outcome_t;

/* One regulating tick with a valid sensor sample. Caller holds s_reg_lock. */
static void pid_step_locked(const temp_snapshot_t *snapshot,
                            uint32_t now_ms,
                            pid_tick_outcome_t *outcome)
{
    /* Advance soak_elapsed_ms (pauses on flat soak segments if outside +-SOAK_BAND_C). */
    uint32_t tick_delta_ms = now_ms - last_tick_ms;
    last_tick_ms = now_ms;
    if (tick_delta_ms > 5000u)
    {
        tick_delta_ms = 0;
    }

    uint32_t cur_elapsed_sec = soak_wait_enabled ? (soak_elapsed_ms / 1000u) : elapsed_sec_locked();
    float target_c = requested_temp_at_locked(cur_elapsed_sec);
    if (soak_wait_enabled)
    {
        bool hold_timer = is_soak_segment_at_locked(cur_elapsed_sec) &&
                          (fabsf(snapshot->temp_c - target_c) > SOAK_BAND_C);
        if (!hold_timer)
        {
            soak_elapsed_ms += tick_delta_ms;
        }
        cur_elapsed_sec = soak_elapsed_ms / 1000u;
        target_c = requested_temp_at_locked(cur_elapsed_sec);
    }

    last_elapsed_sec = elapsed_sec_locked();
    outcome->requested_c = target_c;
    outcome->measured_c = snapshot->temp_c;
    outcome->error_f = target_c - snapshot->temp_c;

    /* Run PID with real elapsed dt whenever a NEW sensor reading arrives. */
    bool new_sample =
        (!s_have_pid_sample) || (snapshot->success_count != s_last_sensor_success_count);
    if (new_sample)
    {
        float dt_s = pid_controller.dt;
        if (s_have_pid_sample)
        {
            dt_s = (float)(now_ms - s_last_pid_time_ms) / 1000.0f;
            if (dt_s < 0.05f)
            {
                dt_s = 0.05f;
            }
            else if (dt_s > 10.0f)
            {
                dt_s = 10.0f;
            }
        }
        s_last_sensor_success_count = snapshot->success_count;
        s_last_pid_time_ms = now_ms;
        s_have_pid_sample = true;

        outcome->output_f =
            pid_controller_compute_dt(&pid_controller, target_c, snapshot->temp_c, dt_s);
        last_pwm_output = pwm_quantize_duty_1pct(outcome->output_f);
    }
    else
    {
        outcome->output_f = (float)last_pwm_output;
    }

    apply_output_locked(last_pwm_output, now_ms);
    outcome->duty = current_pwm_duty;

    /* Oven safety: thermal runaway / SSR stuck-short (duty==0, temp rising). */
    if (current_pwm_duty == 0)
    {
        if (!runaway_tracking)
        {
            runaway_tracking = true;
            runaway_start_ms = now_ms;
            runaway_start_temp_c = snapshot->temp_c;
        }
        else if ((now_ms - runaway_start_ms) >= RUNAWAY_WINDOW_MS)
        {
            if ((snapshot->temp_c - runaway_start_temp_c) >= RUNAWAY_RISE_THRESH_C)
            {
                enter_fault_locked("THERMAL_RUNAWAY", 3);
                outcome->fault_name = "THERMAL_RUNAWAY";
                return;
            }
            runaway_start_ms = now_ms;
            runaway_start_temp_c = snapshot->temp_c;
        }
    }
    else
    {
        runaway_tracking = false;
    }

    /* Oven safety: open heater / SSR open (duty>=95%, error>5C, no rise). */
    if (current_pwm_duty >= 95 && outcome->error_f > HEATER_FAULT_MIN_ERR_C)
    {
        if (!heater_fault_tracking)
        {
            heater_fault_tracking = true;
            heater_fault_start_ms = now_ms;
            heater_fault_start_temp_c = snapshot->temp_c;
        }
        else if ((now_ms - heater_fault_start_ms) >= HEATER_FAULT_WINDOW_MS)
        {
            if ((snapshot->temp_c - heater_fault_start_temp_c) < HEATER_FAULT_MIN_RISE)
            {
                enter_fault_locked("HEATER_FAULT", 4);
                outcome->fault_name = "HEATER_FAULT";
                return;
            }
            heater_fault_start_ms = now_ms;
            heater_fault_start_temp_c = snapshot->temp_c;
        }
    }
    else
    {
        heater_fault_tracking = false;
    }

    pid_tick_counter++;
    outcome->log_due = (pid_tick_counter % PID_LOG_INTERVAL_TICKS == 0);
    outcome->p_term = 0.0f;
    outcome->i_term = 0.0f;
    outcome->d_term = 0.0f;
    if (outcome->log_due)
    {
        pid_controller_get_components(&pid_controller,
                                      outcome->error_f,
                                      &outcome->p_term,
                                      &outcome->i_term,
                                      &outcome->d_term);
    }

    uint32_t total_sec = total_min_locked() * 60u;
    outcome->profile_done = (total_sec > 0 && last_elapsed_sec >= total_sec);
    if (outcome->profile_done)
    {
        stop_locked();
    }
}

void regulation_tick(void)
{
    temp_snapshot_t snapshot;
    bool have_snapshot = temp_measurement_get_snapshot(&snapshot);
    bool sensor_valid = have_snapshot && snapshot.valid;
    uint32_t now_ms = ticks_ms();

    pid_tick_outcome_t outcome = {0};
    bool ran_pid = false;
    bool faulted = false;
    bool idle_sample = false;
    float idle_requested_c = 0.0f;

    reg_lock();
    if (!regulating)
    {
        if (sensor_valid)
        {
            idle_requested_c = requested_temp_locked();
            idle_sample = true;
        }
    }
    else if (!sensor_valid)
    {
        enter_fault_locked("SENSOR_FAULT", 1);
        faulted = true;
    }
    else if (snapshot.temp_c >= safety_max_temp_c)
    {
        enter_fault_locked("OVER_TEMP", 2);
        faulted = true;
    }
    else if (autotune_active)
    {
        last_elapsed_sec = elapsed_sec_locked();
        outcome.is_autotune = true;
        outcome.measured_c = snapshot.temp_c;
        outcome.requested_c = s_autotune.cfg.target_c;
        uint8_t at_duty = s_autotune.relay_on ? s_autotune.cfg.output_pct : 0;
        bool new_sample = (snapshot.success_count != s_last_sensor_success_count);
        if (new_sample)
        {
            s_last_sensor_success_count = snapshot.success_count;
            pid_autotune_state_t st =
                pid_autotune_step(&s_autotune, snapshot.temp_c, now_ms, &at_duty);
            if (st == AUTOTUNE_DONE)
            {
                outcome.autotune_save = autotune_auto_save;
                outcome.autotune_kp = s_autotune.result.kp;
                outcome.autotune_ki = s_autotune.result.ki;
                outcome.autotune_kd = s_autotune.result.kd;
                stop_locked();
                outcome.duty = 0;
            }
            else if (st == AUTOTUNE_ABORTED)
            {
                stop_locked();
                outcome.duty = 0;
            }
            else
            {
                apply_output_locked(at_duty, now_ms);
                outcome.duty = current_pwm_duty;
            }
        }
        else
        {
            apply_output_locked(at_duty, now_ms);
            outcome.duty = current_pwm_duty;
        }
        ran_pid = true;
    }
    else if (step_test_active)
    {
        last_elapsed_sec = elapsed_sec_locked();
        outcome.is_step_test = true;
        outcome.measured_c = snapshot.temp_c;
        outcome.requested_c = step_test_max_temp_c;
        outcome.step_cutoff_temp = (snapshot.temp_c >= step_test_max_temp_c);
        outcome.step_cutoff_time = (last_elapsed_sec >= step_test_max_sec);
        if (outcome.step_cutoff_temp || outcome.step_cutoff_time)
        {
            stop_locked();
            outcome.duty = 0;
        }
        else
        {
            apply_output_locked(step_test_duty, now_ms);
            outcome.duty = current_pwm_duty;
        }
        ran_pid = true;
    }
    else
    {
        pid_step_locked(&snapshot, now_ms, &outcome);
        if (outcome.fault_name != NULL)
        {
            faulted = true;
        }
        else
        {
            ran_pid = true;
        }
    }
    reg_unlock();

    if (faulted)
    {
        return;
    }
    if (outcome.autotune_save)
    {
        set_pid_gains(outcome.autotune_kp, outcome.autotune_ki, outcome.autotune_kd);
        config_store_save_all();
        ESP_LOGI(TAG,
                 "Autotune auto-saved PID: %.4f / %.6f / %.4f",
                 (double)outcome.autotune_kp,
                 (double)outcome.autotune_ki,
                 (double)outcome.autotune_kd);
    }
    if (idle_sample)
    {
        pid_log_raw_sample_t raw_sample = {
            .measured_c = snapshot.temp_c,
            .regulating = false,
            .step_test = false,
            .duty_percent = 0,
            .setpoint_c = idle_requested_c,
        };
        pid_log_capture(&raw_sample);
        return;
    }
    if (ran_pid)
    {
        if (!outcome.is_step_test && !outcome.is_autotune && outcome.log_due)
        {
            ESP_LOGD(TAG,
                     "PID: tgt=%.1f meas=%.1f err=%+.1f P=%.2f I=%.2f D=%.2f out=%.0f%% duty=%u%%",
                     (double)outcome.requested_c,
                     (double)outcome.measured_c,
                     (double)outcome.error_f,
                     (double)outcome.p_term,
                     (double)outcome.i_term,
                     (double)outcome.d_term,
                     (double)outcome.output_f,
                     outcome.duty);
        }

        pid_log_raw_sample_t raw_sample = {
            .measured_c = outcome.measured_c,
            .regulating = true,
            .step_test = outcome.is_step_test,
            .duty_percent = outcome.duty,
            .setpoint_c = outcome.requested_c,
        };
        pid_log_capture(&raw_sample);

        if (outcome.step_cutoff_temp)
        {
            ESP_LOGI(TAG,
                     "Step test stopped: safety temperature cutoff reached (%.1f C)",
                     (double)outcome.measured_c);
        }
        else if (outcome.step_cutoff_time)
        {
            ESP_LOGI(TAG, "Step test stopped: max duration reached");
        }
        else if (outcome.profile_done)
        {
            ESP_LOGI(TAG, "Regulation stopped: profile elapsed");
        }
    }
}
