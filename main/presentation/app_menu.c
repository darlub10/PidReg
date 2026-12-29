/**
 * @file app_menu.c
 * @brief Table-driven SH1106 OLED menu (21 chars x 4 lines) with EC11 encoder
 *        and hooks ready for future dedicated CONF / BACK buttons.
 *
 * Every formatted line is designed to fit within the SH1106 21-character width
 * (128 px / 6 px font) so text is never silently clipped.
 *
 * Navigation:
 * - SCREEN_STATUS       : live PV/SP/PWM/IP readout; press opens menu
 * - SCREEN_MENU         : Control / Config / Wi-Fi / Info / Exit
 * - SCREEN_CONTROL      : Start Point / Start Curve / Stop / Back
 * - SCREEN_CONFIG       : Point Temp / Point Time / Back
 * - SCREEN_CONFIG_EDIT  : adjust Temp or Time (Confirm saves, Back cancels)
 * - SCREEN_WIFI         : active mode + IP, Reset to AP, Back
 * - SCREEN_WIFI_CONFIRM : confirm Reset to AP (non-blocking reboot)
 * - SCREEN_INFO         : 2 paged read-only screens (Network, Login/FW)
 *
 * Wi-Fi SSID/password setup is intentionally handled on the /wifi web page
 * rather than typed with a rotary encoder.
 */

#include "EC11_EncoderDriver.h"
#include "EC11_EncoderDriver_config.h"
#include "app_menu.h"
#include "config_store.h"
#include "temp_reg.h"
#include "wifi.h"
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "MENU";

#define SW_VERSION              "1.0.0"
#define OLED_COLS               21
#define ENCODER_STEPS_PER_ITEM  2
#define ENCODER_STEPS_PER_VALUE 2
#define FEEDBACK_DURATION_MS    2500

#define POINT_TEMP_MIN_C (-50)
#define POINT_TEMP_MAX_C 1000
#define POINT_TIME_MIN   0
#define POINT_TIME_MAX   9999

typedef enum
{
    SCREEN_STATUS = 0,
    SCREEN_MENU,
    SCREEN_CONTROL,
    SCREEN_CONFIG,
    SCREEN_CONFIG_EDIT,
    SCREEN_WIFI,
    SCREEN_WIFI_CONFIRM,
    SCREEN_INFO,
    SCREEN_COUNT
} menu_screen_id_t;

typedef enum
{
    TOP_CONTROL = 0,
    TOP_CONFIG,
    TOP_WIFI,
    TOP_INFO,
    TOP_EXIT,
    TOP_COUNT
} menu_top_item_t;

typedef enum
{
    CFG_TEMP = 0,
    CFG_TIME,
    CFG_BACK,
    CFG_COUNT
} config_item_t;

typedef enum
{
    WIFI_RESET_AP = 0,
    WIFI_BACK,
    WIFI_ITEM_COUNT
} wifi_item_t;

typedef enum
{
    CONFIRM_CANCEL = 0,
    CONFIRM_YES,
    CONFIRM_COUNT
} confirm_item_t;

typedef enum
{
    INFO_PAGE_NETWORK = 0,
    INFO_PAGE_ACCESS,
    INFO_PAGE_COUNT
} info_page_t;

typedef struct
{
    bool is_active;
    float actual_temp;
    float target_temp;
    int pwm_percent;
    int time_to_end_min;
} menu_status_t;

static struct
{
    menu_screen_id_t screen;
    int32_t encoder_accumulator;
    menu_top_item_t menu_item;
    int control_item;
    config_item_t config_item;
    int edit_backup_value;
    wifi_item_t wifi_item;
    confirm_item_t confirm_item;
    info_page_t info_page;
    menu_control_mode_t mode;
    int temp_setpoint;
    int time_minutes;
    char wifi_mode[16];
    char wifi_connection_status[16];
    char wifi_ssid[33];
    char wifi_ip[16];
    char wifi_ap_password[64];
    char feedback[MENU_LINE_MAX];
    TickType_t feedback_until;
} s_menu = {
    .screen = SCREEN_STATUS,
    .menu_item = TOP_CONTROL,
    .config_item = CFG_TEMP,
    .wifi_item = WIFI_RESET_AP,
    .confirm_item = CONFIRM_CANCEL,
    .info_page = INFO_PAGE_NETWORK,
    .mode = MENU_CONTROL_AUTO,
    .temp_setpoint = 25,
    .time_minutes = 0,
    .wifi_mode = "AP",
    .wifi_connection_status = "AP READY",
    .wifi_ssid = "ESP32C6-AP",
    .wifi_ip = "Connecting",
    .wifi_ap_password = "",
};

static menu_status_t s_status_info = {
    .is_active = false,
    .actual_temp = NAN,
    .target_temp = 25.0f,
    .pwm_percent = 0,
    .time_to_end_min = 0,
};

static void set_feedback(const char *msg)
{
    snprintf(s_menu.feedback, sizeof(s_menu.feedback), "%s", msg ? msg : "");
    s_menu.feedback_until = xTaskGetTickCount() + pdMS_TO_TICKS(FEEDBACK_DURATION_MS);
}

static bool has_feedback(void)
{
    if (s_menu.feedback[0] == '\0')
    {
        return false;
    }
    if ((int32_t)(xTaskGetTickCount() - s_menu.feedback_until) >= 0)
    {
        s_menu.feedback[0] = '\0';
        return false;
    }
    return true;
}

static void clear_feedback(void)
{
    s_menu.feedback[0] = '\0';
}

static void enter_screen(menu_screen_id_t next)
{
    s_menu.screen = next;
    s_menu.encoder_accumulator = 0;
}

static int consume_steps(int32_t delta, int steps_per_unit)
{
    s_menu.encoder_accumulator += delta;
    int units = s_menu.encoder_accumulator / steps_per_unit;
    if (units != 0)
    {
        s_menu.encoder_accumulator -= units * steps_per_unit;
    }
    return units;
}

static void rotate_clamped(int32_t delta, int *value, int min_val, int max_val, int steps_per_unit)
{
    int units = consume_steps(delta, steps_per_unit);
    if (units == 0)
    {
        return;
    }
    int next = *value + units;
    if (next < min_val)
    {
        next = min_val;
    }
    else if (next > max_val)
    {
        next = max_val;
    }
    *value = next;
}

static void format_header(char *out, const char *title, int index_1based, int total)
{
    char counter[10];
    snprintf(counter, sizeof(counter), "%d/%d", index_1based, total);
    int c_len = (int)strlen(counter);
    int t_max = OLED_COLS - 1 - c_len;
    if (t_max < 1)
    {
        t_max = 1;
    }
    snprintf(out, MENU_LINE_MAX, "%-*.*s %s", t_max, t_max, title, counter);
}

static void format_list_window(char *line2,
                               char *line3,
                               char *line4,
                               const char *const *items,
                               int count,
                               int selected)
{
    char *lines[3] = {line2, line3, line4};
    int start = 0;
    if (count > 3)
    {
        start = selected - 1;
        if (start < 0)
        {
            start = 0;
        }
        if (start > count - 3)
        {
            start = count - 3;
        }
    }
    for (int row = 0; row < 3; ++row)
    {
        int idx = start + row;
        if (idx < count)
        {
            snprintf(
                lines[row], MENU_LINE_MAX, "%c %.19s", (idx == selected) ? '>' : ' ', items[idx]);
        }
        else
        {
            lines[row][0] = '\0';
        }
    }
}

/* ------------------------------------------------------------------ */
/* SCREEN_STATUS                                                       */
/* ------------------------------------------------------------------ */
static void draw_status(char *line1, char *line2, char *line3, char *line4)
{
    bool running = s_status_info.is_active;
    const char *state = running ? "RUN" : "IDLE";
    const char *mode = (s_menu.mode == MENU_CONTROL_AUTO) ? "Curve" : "Point";
    const char *wifi = s_menu.wifi_connection_status;
    if (strcmp(wifi, "AP FALLBACK") == 0)
    {
        wifi = "AP MODE";
    }
    else if (strcmp(wifi, "CONNECTED") == 0)
    {
        wifi = "WIFI OK";
    }
    else if (strcmp(wifi, "CONNECTING") == 0)
    {
        wifi = "WIFI...";
    }
    else if (strcmp(wifi, "RETRYING") == 0)
    {
        wifi = "RETRY..";
    }
    else if (strcmp(wifi, "AP READY") == 0)
    {
        wifi = "AP ON";
    }

    /* 4 + 1 + 5 + 1 + 10 = 21 max */
    snprintf(line1, MENU_LINE_MAX, "%-4s %-5s %10.10s", state, mode, wifi);

    if (isnan(s_status_info.actual_temp))
    {
        snprintf(line2, MENU_LINE_MAX, "PV: --.-C SP:%5.1fC", (double)s_status_info.target_temp);
    }
    else
    {
        snprintf(line2,
                 MENU_LINE_MAX,
                 "PV:%5.1fC SP:%5.1fC",
                 (double)s_status_info.actual_temp,
                 (double)s_status_info.target_temp);
    }

    if (running)
    {
        snprintf(line3,
                 MENU_LINE_MAX,
                 "PWM:%3d%%  Left:%4dm",
                 s_status_info.pwm_percent,
                 s_status_info.time_to_end_min);
    }
    else
    {
        snprintf(line3, MENU_LINE_MAX, "PWM: OFF  Set:%5dm", s_status_info.time_to_end_min);
    }

    if (has_feedback())
    {
        snprintf(line4, MENU_LINE_MAX, "%.21s", s_menu.feedback);
    }
    else if (get_error_code() != 0)
    {
        snprintf(line4, MENU_LINE_MAX, "FAULT! [OK]=Menu");
    }
    else
    {
        snprintf(line4, MENU_LINE_MAX, "%-16.16s Menu", s_menu.wifi_ip);
    }
}

static void on_press_status(void)
{
    clear_feedback();
    s_menu.menu_item = TOP_CONTROL;
    enter_screen(SCREEN_MENU);
}

/* ------------------------------------------------------------------ */
/* SCREEN_MENU                                                         */
/* ------------------------------------------------------------------ */
static const char *const k_top_items[TOP_COUNT] = {
    "Run / Stop",
    "Config Point",
    "Wi-Fi",
    "Info",
    "Exit",
};

static void draw_menu(char *line1, char *line2, char *line3, char *line4)
{
    format_header(line1, "MENU", (int)s_menu.menu_item + 1, TOP_COUNT);
    format_list_window(line2, line3, line4, k_top_items, TOP_COUNT, (int)s_menu.menu_item);
}

static void on_rotate_menu(int32_t delta)
{
    int item = (int)s_menu.menu_item;
    rotate_clamped(delta, &item, 0, TOP_COUNT - 1, ENCODER_STEPS_PER_ITEM);
    s_menu.menu_item = (menu_top_item_t)item;
}

static void on_press_menu(void)
{
    clear_feedback();
    switch (s_menu.menu_item)
    {
        case TOP_CONTROL:
            s_menu.control_item = 0;
            enter_screen(SCREEN_CONTROL);
            break;
        case TOP_CONFIG:
            s_menu.config_item = CFG_TEMP;
            enter_screen(SCREEN_CONFIG);
            break;
        case TOP_WIFI:
            s_menu.wifi_item = WIFI_RESET_AP;
            enter_screen(SCREEN_WIFI);
            break;
        case TOP_INFO:
            s_menu.info_page = INFO_PAGE_NETWORK;
            enter_screen(SCREEN_INFO);
            break;
        case TOP_EXIT:
        default:
            enter_screen(SCREEN_STATUS);
            break;
    }
}

static void on_back_menu(void)
{
    clear_feedback();
    enter_screen(SCREEN_STATUS);
}

/* ------------------------------------------------------------------ */
/* SCREEN_CONTROL                                                      */
/* ------------------------------------------------------------------ */
static int control_item_count(void)
{
    return s_status_info.is_active ? 2 : 3;
}

static void draw_control(char *line1, char *line2, char *line3, char *line4)
{
    bool running = s_status_info.is_active;
    static const char *const k_idle_items[3] = {"Start Point", "Start Curve", "Back"};
    static const char *const k_run_items[2] = {"Stop Heater", "Back"};
    const char *const *items = running ? k_run_items : k_idle_items;
    int count = running ? 2 : 3;
    if (s_menu.control_item >= count)
    {
        s_menu.control_item = count - 1;
    }
    format_header(line1, running ? "CONTROL (RUN)" : "CONTROL", s_menu.control_item + 1, count);
    format_list_window(line2, line3, line4, items, count, s_menu.control_item);
    if (has_feedback())
    {
        snprintf(line4, MENU_LINE_MAX, "%.21s", s_menu.feedback);
    }
}

static void on_rotate_control(int32_t delta)
{
    rotate_clamped(
        delta, &s_menu.control_item, 0, control_item_count() - 1, ENCODER_STEPS_PER_ITEM);
}

static void on_press_control(void)
{
    bool running = s_status_info.is_active;
    if (running)
    {
        if (s_menu.control_item == 0)
        {
            stop_regulation();
            set_feedback("Stopped");
            enter_screen(SCREEN_STATUS);
        }
        else
        {
            enter_screen(SCREEN_MENU);
        }
        return;
    }

    if (s_menu.control_item == 0 || s_menu.control_item == 1)
    {
        uint8_t mode = (s_menu.control_item == 0) ? 0 : 1;
        esp_err_t err = regulation_start_mode(mode);
        if (err == ESP_OK)
        {
            config_store_set_mode(mode, true);
            s_menu.mode = (mode == 0) ? MENU_CONTROL_MANUAL : MENU_CONTROL_AUTO;
            set_feedback(mode == 0 ? "Point started" : "Curve started");
            enter_screen(SCREEN_STATUS);
        }
        else if (err == ESP_ERR_NOT_FOUND)
        {
            set_feedback("Err: No profile/time");
        }
        else if (err == ESP_ERR_INVALID_STATE)
        {
            set_feedback("Err: Check sensor");
        }
        else
        {
            set_feedback("Err: Start failed");
        }
    }
    else
    {
        enter_screen(SCREEN_MENU);
    }
}

static void on_back_control(void)
{
    clear_feedback();
    enter_screen(SCREEN_MENU);
}

/* ------------------------------------------------------------------ */
/* SCREEN_CONFIG / SCREEN_CONFIG_EDIT                                  */
/* ------------------------------------------------------------------ */
static void draw_config(char *line1, char *line2, char *line3, char *line4)
{
    format_header(line1, "CONFIG POINT", (int)s_menu.config_item + 1, CFG_COUNT);
    snprintf(line2,
             MENU_LINE_MAX,
             "%c Temp: %6d C",
             s_menu.config_item == CFG_TEMP ? '>' : ' ',
             s_menu.temp_setpoint);
    snprintf(line3,
             MENU_LINE_MAX,
             "%c Time: %5d min",
             s_menu.config_item == CFG_TIME ? '>' : ' ',
             s_menu.time_minutes);
    if (has_feedback())
    {
        snprintf(line4, MENU_LINE_MAX, "%.21s", s_menu.feedback);
    }
    else
    {
        snprintf(line4, MENU_LINE_MAX, "%c Back", s_menu.config_item == CFG_BACK ? '>' : ' ');
    }
}

static void on_rotate_config(int32_t delta)
{
    int item = (int)s_menu.config_item;
    rotate_clamped(delta, &item, 0, CFG_COUNT - 1, ENCODER_STEPS_PER_ITEM);
    s_menu.config_item = (config_item_t)item;
}

static void on_press_config(void)
{
    clear_feedback();
    if (s_menu.config_item == CFG_TEMP)
    {
        s_menu.edit_backup_value = s_menu.temp_setpoint;
        enter_screen(SCREEN_CONFIG_EDIT);
    }
    else if (s_menu.config_item == CFG_TIME)
    {
        s_menu.edit_backup_value = s_menu.time_minutes;
        enter_screen(SCREEN_CONFIG_EDIT);
    }
    else
    {
        enter_screen(SCREEN_MENU);
    }
}

static void on_back_config(void)
{
    clear_feedback();
    enter_screen(SCREEN_MENU);
}

static void draw_config_edit(char *line1, char *line2, char *line3, char *line4)
{
    if (s_menu.config_item == CFG_TEMP)
    {
        snprintf(line1, MENU_LINE_MAX, "EDIT POINT TEMP");
        snprintf(line2, MENU_LINE_MAX, "  [ %d C ]", s_menu.temp_setpoint);
        snprintf(line3, MENU_LINE_MAX, "Range: %d..%d C", POINT_TEMP_MIN_C, POINT_TEMP_MAX_C);
    }
    else
    {
        snprintf(line1, MENU_LINE_MAX, "EDIT POINT TIME");
        snprintf(line2, MENU_LINE_MAX, "  [ %d min ]", s_menu.time_minutes);
        snprintf(line3, MENU_LINE_MAX, "Range: %d..%d m", POINT_TIME_MIN, POINT_TIME_MAX);
    }
    snprintf(line4, MENU_LINE_MAX, "Turn=val  Press=Save");
}

static void on_rotate_config_edit(int32_t delta)
{
    if (s_menu.config_item == CFG_TEMP)
    {
        rotate_clamped(delta,
                       &s_menu.temp_setpoint,
                       POINT_TEMP_MIN_C,
                       POINT_TEMP_MAX_C,
                       ENCODER_STEPS_PER_VALUE);
    }
    else
    {
        rotate_clamped(
            delta, &s_menu.time_minutes, POINT_TIME_MIN, POINT_TIME_MAX, ENCODER_STEPS_PER_VALUE);
    }
}

static void on_press_config_edit(void)
{
    esp_err_t err = config_store_set_point_params(s_menu.temp_setpoint, s_menu.time_minutes, true);
    if (err == ESP_OK)
    {
        set_feedback("Saved");
    }
    else
    {
        set_feedback("Err: Save failed");
        ESP_LOGE(TAG, "Failed to save point params: %s", esp_err_to_name(err));
    }
    enter_screen(SCREEN_CONFIG);
}

static void on_back_config_edit(void)
{
    if (s_menu.config_item == CFG_TEMP)
    {
        s_menu.temp_setpoint = s_menu.edit_backup_value;
    }
    else
    {
        s_menu.time_minutes = s_menu.edit_backup_value;
    }
    set_feedback("Cancelled");
    enter_screen(SCREEN_CONFIG);
}

/* ------------------------------------------------------------------ */
/* SCREEN_WIFI / SCREEN_WIFI_CONFIRM                                   */
/* ------------------------------------------------------------------ */
static void draw_wifi(char *line1, char *line2, char *line3, char *line4)
{
    snprintf(line1,
             MENU_LINE_MAX,
             "WI-FI: %-3.3s %-10.10s",
             s_menu.wifi_mode,
             s_menu.wifi_connection_status);
    snprintf(line2, MENU_LINE_MAX, "IP: %.17s", s_menu.wifi_ip);
    snprintf(line3, MENU_LINE_MAX, "%c Reset to AP", s_menu.wifi_item == WIFI_RESET_AP ? '>' : ' ');
    if (has_feedback())
    {
        snprintf(line4, MENU_LINE_MAX, "%.21s", s_menu.feedback);
    }
    else
    {
        snprintf(line4,
                 MENU_LINE_MAX,
                 "%c Back  (web:/wifi)",
                 s_menu.wifi_item == WIFI_BACK ? '>' : ' ');
    }
}

static void on_rotate_wifi(int32_t delta)
{
    int item = (int)s_menu.wifi_item;
    rotate_clamped(delta, &item, 0, WIFI_ITEM_COUNT - 1, ENCODER_STEPS_PER_ITEM);
    s_menu.wifi_item = (wifi_item_t)item;
}

static void on_press_wifi(void)
{
    clear_feedback();
    if (s_menu.wifi_item == WIFI_RESET_AP)
    {
        if (is_regulation_active())
        {
            set_feedback("Stop heater first!");
            return;
        }
        s_menu.confirm_item = CONFIRM_CANCEL;
        enter_screen(SCREEN_WIFI_CONFIRM);
    }
    else
    {
        enter_screen(SCREEN_MENU);
    }
}

static void on_back_wifi(void)
{
    clear_feedback();
    enter_screen(SCREEN_MENU);
}

static void draw_wifi_confirm(char *line1, char *line2, char *line3, char *line4)
{
    snprintf(line1, MENU_LINE_MAX, "RESET TO AP MODE?");
    snprintf(line2, MENU_LINE_MAX, "Setup: 192.168.4.1");
    snprintf(line3, MENU_LINE_MAX, "%c Cancel", s_menu.confirm_item == CONFIRM_CANCEL ? '>' : ' ');
    if (has_feedback())
    {
        snprintf(line4, MENU_LINE_MAX, "%.21s", s_menu.feedback);
    }
    else
    {
        snprintf(line4,
                 MENU_LINE_MAX,
                 "%c Confirm Reset",
                 s_menu.confirm_item == CONFIRM_YES ? '>' : ' ');
    }
}

static void on_rotate_wifi_confirm(int32_t delta)
{
    int item = (int)s_menu.confirm_item;
    rotate_clamped(delta, &item, 0, CONFIRM_COUNT - 1, ENCODER_STEPS_PER_ITEM);
    s_menu.confirm_item = (confirm_item_t)item;
}

static void on_press_wifi_confirm(void)
{
    if (s_menu.confirm_item == CONFIRM_CANCEL)
    {
        enter_screen(SCREEN_WIFI);
        return;
    }
    if (is_regulation_active())
    {
        set_feedback("Stop heater first!");
        return;
    }
    esp_err_t err = wifi_reset_to_ap();
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to reset Wi-Fi to AP: %s", esp_err_to_name(err));
        set_feedback("Err: Reset failed");
        return;
    }
    set_feedback("Rebooting to AP...");
}

static void on_back_wifi_confirm(void)
{
    clear_feedback();
    enter_screen(SCREEN_WIFI);
}

/* ------------------------------------------------------------------ */
/* SCREEN_INFO                                                         */
/* ------------------------------------------------------------------ */
static void draw_info(char *line1, char *line2, char *line3, char *line4)
{
    format_header(line1, "INFO", (int)s_menu.info_page + 1, INFO_PAGE_COUNT);
    if (s_menu.info_page == INFO_PAGE_NETWORK)
    {
        snprintf(line2,
                 MENU_LINE_MAX,
                 "Mode:%-3.3s %.12s",
                 s_menu.wifi_mode,
                 s_menu.wifi_connection_status);
        snprintf(line3, MENU_LINE_MAX, "IP:  %.16s", s_menu.wifi_ip);
        snprintf(line4, MENU_LINE_MAX, "SSID:%.16s", s_menu.wifi_ssid);
    }
    else
    {
        if (strcmp(s_menu.wifi_mode, "AP") == 0)
        {
            size_t pass_len = strlen(s_menu.wifi_ap_password);
            if (pass_len == 0)
            {
                snprintf(line2, MENU_LINE_MAX, "AP Pass: (open)");
                snprintf(line3, MENU_LINE_MAX, "Web: 192.168.4.1/wifi");
            }
            else
            {
                const size_t chunk_size = OLED_COLS;
                size_t chunk_count = (pass_len + chunk_size - 1) / chunk_size;
                size_t chunk = (xTaskGetTickCount() / pdMS_TO_TICKS(2000)) % chunk_count;
                size_t offset = chunk * chunk_size;
                size_t remaining = pass_len - offset;
                int shown = (int)(remaining < chunk_size ? remaining : chunk_size);
                snprintf(line2,
                         MENU_LINE_MAX,
                         "AP Pass (%u/%u):",
                         (unsigned)(chunk + 1),
                         (unsigned)chunk_count);
                snprintf(line3, MENU_LINE_MAX, "%.*s", shown, s_menu.wifi_ap_password + offset);
            }
        }
        else
        {
            snprintf(line2, MENU_LINE_MAX, "Setup: http://<IP>");
            snprintf(line3, MENU_LINE_MAX, "       /wifi");
        }
        snprintf(line4, MENU_LINE_MAX, "FW: v%s  [OK]=Back", SW_VERSION);
    }
}

static void on_rotate_info(int32_t delta)
{
    int page = (int)s_menu.info_page;
    rotate_clamped(delta, &page, 0, INFO_PAGE_COUNT - 1, ENCODER_STEPS_PER_ITEM);
    s_menu.info_page = (info_page_t)page;
}

static void on_press_info(void)
{
    enter_screen(SCREEN_MENU);
}

static void on_back_info(void)
{
    enter_screen(SCREEN_MENU);
}

/* ------------------------------------------------------------------ */
/* Screen descriptor table                                             */
/* ------------------------------------------------------------------ */
typedef struct
{
    void (*draw)(char *line1, char *line2, char *line3, char *line4);
    void (*on_rotate)(int32_t delta);
    void (*on_press)(void);
    void (*on_back)(void);
} menu_screen_desc_t;

static const menu_screen_desc_t s_screens[SCREEN_COUNT] = {
    [SCREEN_STATUS] = {.draw = draw_status,
                       .on_rotate = NULL,
                       .on_press = on_press_status,
                       .on_back = NULL},
    [SCREEN_MENU] = {.draw = draw_menu,
                     .on_rotate = on_rotate_menu,
                     .on_press = on_press_menu,
                     .on_back = on_back_menu},
    [SCREEN_CONTROL] = {.draw = draw_control,
                        .on_rotate = on_rotate_control,
                        .on_press = on_press_control,
                        .on_back = on_back_control},
    [SCREEN_CONFIG] = {.draw = draw_config,
                       .on_rotate = on_rotate_config,
                       .on_press = on_press_config,
                       .on_back = on_back_config},
    [SCREEN_CONFIG_EDIT] = {.draw = draw_config_edit,
                            .on_rotate = on_rotate_config_edit,
                            .on_press = on_press_config_edit,
                            .on_back = on_back_config_edit},
    [SCREEN_WIFI] = {.draw = draw_wifi,
                     .on_rotate = on_rotate_wifi,
                     .on_press = on_press_wifi,
                     .on_back = on_back_wifi},
    [SCREEN_WIFI_CONFIRM] = {.draw = draw_wifi_confirm,
                             .on_rotate = on_rotate_wifi_confirm,
                             .on_press = on_press_wifi_confirm,
                             .on_back = on_back_wifi_confirm},
    [SCREEN_INFO] = {.draw = draw_info,
                     .on_rotate = on_rotate_info,
                     .on_press = on_press_info,
                     .on_back = on_back_info},
};

static int32_t s_last_encoder_position = 0;
static bool s_last_button_state = false;

static void menu_reload_from_nvm_internal(void)
{
    s_menu.temp_setpoint = config_store_get_point_temp();
    s_menu.time_minutes = config_store_get_point_time();
    s_menu.mode = (config_store_get_mode() == 0) ? MENU_CONTROL_MANUAL : MENU_CONTROL_AUTO;
}

esp_err_t menu_init(void)
{
    esp_err_t ret = ec11_init_from_config();
    if (ret != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to initialize encoder: %s", esp_err_to_name(ret));
        return ret;
    }
    s_last_encoder_position = 0;
    s_last_button_state = false;
    menu_reload_from_nvm_internal();
    ESP_LOGI(TAG, "Menu initialized (21x4 layout, CONF/BACK hooks ready)");
    return ESP_OK;
}

void menu_on_confirm(void)
{
    if (s_screens[s_menu.screen].on_press != NULL)
    {
        s_screens[s_menu.screen].on_press();
    }
}

void menu_on_back(void)
{
    if (s_screens[s_menu.screen].on_back != NULL)
    {
        s_screens[s_menu.screen].on_back();
    }
}

void menu_poll(void)
{
    int32_t current_position = ec11_get_position();
    int32_t delta = current_position - s_last_encoder_position;
    if (delta != 0)
    {
        if (s_screens[s_menu.screen].on_rotate != NULL)
        {
            s_screens[s_menu.screen].on_rotate(delta);
        }
        s_last_encoder_position = current_position;
    }

    bool button_pressed = ec11_get_button_state();
    if (button_pressed && !s_last_button_state)
    {
        menu_on_confirm();
    }
    s_last_button_state = button_pressed;
}

void menu_get_display_lines(char *line1, char *line2, char *line3, char *line4)
{
    s_screens[s_menu.screen].draw(line1, line2, line3, line4);
}

void menu_set_status(bool is_active,
                     menu_control_mode_t mode,
                     float actual_temp,
                     float target_temp,
                     int pwm_percent,
                     int time_to_end_min)
{
    (void)mode;
    s_status_info.is_active = is_active;
    s_status_info.actual_temp = actual_temp;
    s_status_info.target_temp = target_temp;
    s_status_info.pwm_percent = pwm_percent;
    s_status_info.time_to_end_min = time_to_end_min;
}

void menu_set_wifi_details(const char *mode,
                           const char *ssid,
                           const char *ip,
                           const char *ap_password,
                           const char *connection_status)
{
    if (mode != NULL)
    {
        snprintf(s_menu.wifi_mode, sizeof(s_menu.wifi_mode), "%s", mode);
    }
    if (ssid != NULL)
    {
        snprintf(s_menu.wifi_ssid, sizeof(s_menu.wifi_ssid), "%s", ssid);
    }
    if (ip != NULL)
    {
        snprintf(s_menu.wifi_ip, sizeof(s_menu.wifi_ip), "%s", ip);
    }
    if (ap_password != NULL)
    {
        snprintf(s_menu.wifi_ap_password, sizeof(s_menu.wifi_ap_password), "%s", ap_password);
    }
    if (connection_status != NULL)
    {
        snprintf(s_menu.wifi_connection_status,
                 sizeof(s_menu.wifi_connection_status),
                 "%s",
                 connection_status);
    }
}

void menu_reload_from_nvm(void)
{
    menu_reload_from_nvm_internal();
}

bool menu_is_in_menu_mode(void)
{
    return s_menu.screen != SCREEN_STATUS;
}

bool menu_is_editing(void)
{
    return s_menu.screen != SCREEN_STATUS;
}

menu_control_mode_t menu_get_mode(void)
{
    return s_menu.mode;
}

int menu_get_setpoint(void)
{
    return s_menu.temp_setpoint;
}

int menu_get_point_time(void)
{
    return s_menu.time_minutes;
}
