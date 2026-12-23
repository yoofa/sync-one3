/**
 * @file app.c
 * @brief sync-one3 Audio/Video Sync Analyzer core firmware.
 *
 * Hardware mapping (frozen v3.1 PCB, STM32F103C8T6 @ 72 MHz):
 *   - TIM1_CH1 (PA8)  : LIGHT_TRIG rising-edge input capture (1 MHz = 1 us)
 *   - TIM1_CH4 (PA11) : AUDIO_TRIG rising-edge input capture (1 MHz = 1 us)
 *   - TIM3_CH1 (PA6)  : PWM_LIGHT_TH (72 kHz PWM-DAC -> 10k+100nF -> COS3202SR)
 *   - TIM3_CH2 (PA7)  : PWM_AUDIO_TH (72 kHz PWM-DAC -> 10k+100nF -> COS3202SR)
 *   - ADC1 DMA        : IN0 (PA0 LIGHT_ANA), IN1 (PA1 MIC_ANA), IN3 (PA3 VBAT/2)
 *   - I2C1 (PB6/PB7)  : HS96L03W2C03 0.96" SSD1315 OLED (400 kHz, addr 0x3C)
 *   - USART1 (PA9/10) : CH340C host JSON line protocol (115200 8N1)
 *   - GPIO LEDs       : PB0 LED_LIGHT (Y), PB1 LED_AUDIO (G), PC13 LED_STATUS (B), active-low
 *   - GPIO Keys       : PB12 KEY_UP, PB13 KEY_DOWN, PB14 KEY_OK, PB15 KEY_MENU, active-low
 *   - GPIO Charge     : PB8 CHG_STAT, PB9 STDBY_STAT, active-low open-drain
 */

#include "app.h"

#include <ctype.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "adc.h"
#include "i2c.h"
#include "main.h"
#include "oled_ssd1315.h"
#include "tim.h"
#include "usart.h"

/* -------------------------------------------------------------------------- */
/* Configuration constants                                                    */
/* -------------------------------------------------------------------------- */

#define VDDA_MV 3300U
#define ADC_MAX_COUNTS 4095U
#define AUDIO_MID_MV 1650U

#define DEFAULT_TH_LIGHT_MV 1000U
#define DEFAULT_TH_AUDIO_MV 2050U
#define TH_LIGHT_MIN_MV 100U
#define TH_LIGHT_MAX_MV 3200U
#define TH_AUDIO_MIN_MV 1700U
#define TH_AUDIO_MAX_MV 3200U
#define TH_STEP_MV 50U

#define PAIR_WINDOW_US 450000LL /* +/- 450 ms pairing window */
#define SYNC_TOLERANCE_US 2000  /* +/- 2.0 ms displayed as IN SYNC */

#define LED_PULSE_MS 80U
#define KEY_DEBOUNCE_MS 25U
#define KEY_LONG_MS 650U
#define KEY_REPEAT_MS 150U
#define OLED_REFRESH_MS 66U /* ~15 FPS UI refresh */
#define CAL_DURATION_MS 2000U
#define TOAST_DURATION_MS 1000U

#define UART_RX_BUF_SIZE 128U
#define UART_TX_TIMEOUT_MS 50U

static const uint8_t kFpsTable[] = {24U, 25U, 30U, 50U, 60U};
#define FPS_COUNT (sizeof(kFpsTable) / sizeof(kFpsTable[0]))

static const uint16_t kDeadtimeTableMs[] = {150U, 250U, 400U};
#define DEADTIME_COUNT (sizeof(kDeadtimeTableMs) / sizeof(kDeadtimeTableMs[0]))

/* -------------------------------------------------------------------------- */
/* Types & state                                                              */
/* -------------------------------------------------------------------------- */

typedef enum { VIEW_MAIN = 0, VIEW_STATS, VIEW_LEVELS, VIEW_COUNT } AppView;

typedef enum {
    MENU_FPS = 0,
    MENU_TH_LIGHT,
    MENU_TH_AUDIO,
    MENU_AUTO_CAL,
    MENU_DEADTIME,
    MENU_STREAM,
    MENU_RESET_STATS,
    MENU_ITEM_COUNT
} MenuItem;

typedef enum { KEY_ID_UP = 0, KEY_ID_DOWN, KEY_ID_OK, KEY_ID_MENU, KEY_ID_COUNT } KeyId;

typedef enum { KEY_EVT_NONE = 0, KEY_EVT_SHORT, KEY_EVT_LONG, KEY_EVT_REPEAT } KeyEvent;

typedef struct {
    GPIO_TypeDef *port;
    uint16_t pin;
    bool stable_pressed;
    bool raw_pressed;
    bool long_fired;
    uint32_t debounce_tick;
    uint32_t press_tick;
    uint32_t repeat_tick;
} KeyState;

typedef struct {
    bool has_value;
    int32_t last_dt_us;
    int32_t min_dt_us;
    int32_t max_dt_us;
    int64_t sum_dt_us;
    uint32_t count;
} SyncStats;

typedef struct {
    uint8_t fps_idx;
    uint8_t deadtime_idx;
    uint16_t th_light_mv;
    uint16_t th_audio_mv;
    bool stream_enabled;
    bool hold_enabled;
    AppView view;
    bool in_menu;
    uint8_t menu_cursor;
    bool menu_editing;
} AppConfig;

typedef struct {
    bool active;
    uint32_t start_tick;
    uint16_t light_min_mv;
    uint16_t light_max_mv;
    uint16_t audio_max_mv;
} CalState;

/* -------------------------------------------------------------------------- */
/* Static variables (ISR-shared marked volatile)                              */
/* -------------------------------------------------------------------------- */

/* TIM1 64-bit microsecond clock and edge capture latches */
static volatile uint32_t s_tim1_ovf = 0U;
static volatile uint32_t s_deadtime_us = 250000U;

static volatile uint64_t s_last_light_isr_us = 0ULL;
static volatile uint64_t s_last_audio_isr_us = 0ULL;
static volatile uint64_t s_isr_light_ts = 0ULL;
static volatile uint64_t s_isr_audio_ts = 0ULL;
static volatile bool s_isr_light_flag = false;
static volatile bool s_isr_audio_flag = false;

static volatile uint32_t s_led_light_off_tick = 0U;
static volatile uint32_t s_led_audio_off_tick = 0U;

/* Pending unpaired edges in main loop */
static bool s_pend_light_valid = false;
static uint64_t s_pend_light_ts = 0ULL;
static bool s_pend_audio_valid = false;
static uint64_t s_pend_audio_ts = 0ULL;

/* ADC1 DMA circular buffer: [0]=PA0 LIGHT_ANA, [1]=PA1 MIC_ANA, [2]=PA3 VBAT_ADC */
static volatile uint16_t s_adc_dma[3] = {0U, 2048U, 2400U};
static uint16_t s_light_mv = 0U;
static uint16_t s_light_peak_mv = 0U;
static uint16_t s_audio_mv = AUDIO_MID_MV;
static uint16_t s_audio_peak_mv = AUDIO_MID_MV;
static uint16_t s_vbat_mv = 3700U;
static uint32_t s_vbat_filt_mv_x16 = 3700U * 16U;
static uint32_t s_peak_reset_tick = 0U;
static uint32_t s_adc_sample_tick = 0U;

/* UART1 RX line buffer */
static uint8_t s_uart_rx_byte = 0U;
static char s_uart_rx_buf[UART_RX_BUF_SIZE];
static volatile uint16_t s_uart_rx_len = 0U;
static char s_uart_cmd_line[UART_RX_BUF_SIZE];
static volatile bool s_uart_cmd_ready = false;

/* App state */
static AppConfig s_cfg;
static SyncStats s_stats;
static CalState s_cal;
static uint32_t s_oled_tick = 0U;
static uint32_t s_toast_until_tick = 0U;
static char s_toast_msg[24];

static KeyState s_keys[KEY_ID_COUNT] = {
    {KEY_UP_GPIO_Port, KEY_UP_Pin, false, false, false, 0U, 0U, 0U},
    {KEY_DOWN_GPIO_Port, KEY_DOWN_Pin, false, false, false, 0U, 0U, 0U},
    {KEY_OK_GPIO_Port, KEY_OK_Pin, false, false, false, 0U, 0U, 0U},
    {KEY_MENU_GPIO_Port, KEY_MENU_Pin, false, false, false, 0U, 0U, 0U},
};

/* -------------------------------------------------------------------------- */
/* Low-level helpers                                                          */
/* -------------------------------------------------------------------------- */

static uint16_t clamp_u16(int32_t val, uint16_t lo, uint16_t hi) {
    if (val < (int32_t)lo) {
        return lo;
    }
    if (val > (int32_t)hi) {
        return hi;
    }
    return (uint16_t)val;
}

static void led_set(GPIO_TypeDef *port, uint16_t pin, bool on) {
    /* All onboard LEDs are active-low. */
    HAL_GPIO_WritePin(port, pin, on ? GPIO_PIN_RESET : GPIO_PIN_SET);
}

static uint8_t charge_state_read(void) {
    /* TP4056 open-drain active-low status pins: 0=idle/discharging, 1=charging, 2=full. */
    bool chg = (HAL_GPIO_ReadPin(CHG_STAT_GPIO_Port, CHG_STAT_Pin) == GPIO_PIN_RESET);
    bool stdby = (HAL_GPIO_ReadPin(STDBY_STAT_GPIO_Port, STDBY_STAT_Pin) == GPIO_PIN_RESET);
    if (chg) {
        return 1U;
    }
    if (stdby) {
        return 2U;
    }
    return 0U;
}

static uint8_t battery_percent(uint16_t vbat_mv) {
    if (vbat_mv <= 3300U) {
        return 0U;
    }
    if (vbat_mv >= 4200U) {
        return 100U;
    }
    return (uint8_t)(((uint32_t)(vbat_mv - 3300U) * 100U) / 900U);
}

static uint64_t tim1_now_us(void) {
    uint32_t hi1, hi2;
    uint16_t cnt;
    do {
        hi1 = s_tim1_ovf;
        cnt = (uint16_t)__HAL_TIM_GET_COUNTER(&htim1);
        hi2 = s_tim1_ovf;
    } while (hi1 != hi2);
    return ((uint64_t)hi1 << 16) | (uint64_t)cnt;
}

static void pwm_apply_thresholds(void) {
    /* TIM3 ARR = 999 (period = 1000 ticks), VDDA = 3300 mV. */
    uint32_t ccr_l = ((uint32_t)s_cfg.th_light_mv * 1000U + (VDDA_MV / 2U)) / VDDA_MV;
    uint32_t ccr_a = ((uint32_t)s_cfg.th_audio_mv * 1000U + (VDDA_MV / 2U)) / VDDA_MV;
    if (ccr_l > 999U) {
        ccr_l = 999U;
    }
    if (ccr_a > 999U) {
        ccr_a = 999U;
    }
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, ccr_l);
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, ccr_a);
}

static void show_toast(const char *msg) {
    snprintf(s_toast_msg, sizeof(s_toast_msg), "%s", msg);
    s_toast_until_tick = HAL_GetTick() + TOAST_DURATION_MS;
}

static void stats_reset(void) {
    memset(&s_stats, 0, sizeof(s_stats));
    s_pend_light_valid = false;
    s_pend_audio_valid = false;
}

static int32_t dt_us_to_ms_x100(int32_t dt_us) {
    /* Round microseconds to 0.01 ms units. */
    if (dt_us >= 0) {
        return (dt_us + 5) / 10;
    }
    return (dt_us - 5) / 10;
}

static int32_t dt_us_to_ms_x10(int32_t dt_us) {
    /* Round microseconds to 0.1 ms units. */
    if (dt_us >= 0) {
        return (dt_us + 50) / 100;
    }
    return (dt_us - 50) / 100;
}

static int32_t dt_us_to_frames_x100(int32_t dt_us, uint8_t fps) {
    int64_t num = (int64_t)dt_us * (int64_t)fps;
    if (num >= 0) {
        return (int32_t)((num + 5000LL) / 10000LL);
    }
    return (int32_t)((num - 5000LL) / 10000LL);
}

static void fmt_fixed_x100(char *buf, size_t size, int32_t val_x100, bool force_plus) {
    bool neg = (val_x100 < 0);
    uint32_t abs_v = (uint32_t)(neg ? -val_x100 : val_x100);
    const char *sign = neg ? "-" : (force_plus ? "+" : "");
    snprintf(buf, size, "%s%lu.%02lu", sign, (unsigned long)(abs_v / 100U),
             (unsigned long)(abs_v % 100U));
}

static void fmt_fixed_x10(char *buf, size_t size, int32_t val_x10, bool force_plus) {
    bool neg = (val_x10 < 0);
    uint32_t abs_v = (uint32_t)(neg ? -val_x10 : val_x10);
    const char *sign = neg ? "-" : (force_plus ? "+" : "");
    snprintf(buf, size, "%s%lu.%lu", sign, (unsigned long)(abs_v / 10U),
             (unsigned long)(abs_v % 10U));
}

/* -------------------------------------------------------------------------- */
/* UART1 JSON output & command parser                                         */
/* -------------------------------------------------------------------------- */

static void uart_send_str(const char *str) {
    size_t len = strlen(str);
    if (len > 0U) {
        (void)HAL_UART_Transmit(&huart1, (uint8_t *)str, (uint16_t)len, UART_TX_TIMEOUT_MS);
    }
}

static void uart_emit_measurement(int32_t dt_us) {
    if (!s_cfg.stream_enabled) {
        return;
    }
    uint8_t fps = kFpsTable[s_cfg.fps_idx];
    char dt_str[16];
    char frm_str[16];
    fmt_fixed_x100(dt_str, sizeof(dt_str), dt_us_to_ms_x100(dt_us), false);
    fmt_fixed_x100(frm_str, sizeof(frm_str), dt_us_to_frames_x100(dt_us, fps), false);

    char line[160];
    snprintf(line, sizeof(line),
             "{\"dt_ms\":%s,\"fps\":%u,\"frames\":%s,\"light_mv\":%u,\"audio_mv\":%u,"
             "\"vbat_mv\":%u,\"chg\":%u}\n",
             dt_str, (unsigned)fps, frm_str, (unsigned)s_light_peak_mv, (unsigned)s_audio_peak_mv,
             (unsigned)s_vbat_mv, (unsigned)charge_state_read());
    uart_send_str(line);
}

static void uart_emit_status(void) {
    uint8_t fps = kFpsTable[s_cfg.fps_idx];
    int32_t avg_us = s_stats.count > 0U ? (int32_t)(s_stats.sum_dt_us / (int64_t)s_stats.count) : 0;

    char last_s[16], avg_s[16], min_s[16], max_s[16];
    fmt_fixed_x100(last_s, sizeof(last_s), dt_us_to_ms_x100(s_stats.last_dt_us), false);
    fmt_fixed_x100(avg_s, sizeof(avg_s), dt_us_to_ms_x100(avg_us), false);
    fmt_fixed_x100(min_s, sizeof(min_s), dt_us_to_ms_x100(s_stats.min_dt_us), false);
    fmt_fixed_x100(max_s, sizeof(max_s), dt_us_to_ms_x100(s_stats.max_dt_us), false);

    char line[336];
    snprintf(line, sizeof(line),
             "{\"fw\":\"%s\",\"fps\":%u,\"th_light_mv\":%u,\"th_audio_mv\":%u,"
             "\"deadtime_ms\":%u,\"stream\":%u,\"hold\":%u,\"count\":%lu,"
             "\"last_dt_ms\":%s,\"avg_dt_ms\":%s,\"min_dt_ms\":%s,\"max_dt_ms\":%s,"
             "\"light_mv\":%u,\"audio_mv\":%u,\"vbat_mv\":%u,\"chg\":%u}\n",
             APP_FW_VERSION, (unsigned)fps, (unsigned)s_cfg.th_light_mv,
             (unsigned)s_cfg.th_audio_mv, (unsigned)kDeadtimeTableMs[s_cfg.deadtime_idx],
             s_cfg.stream_enabled ? 1U : 0U, s_cfg.hold_enabled ? 1U : 0U,
             (unsigned long)s_stats.count, last_s, avg_s, min_s, max_s, (unsigned)s_light_mv,
             (unsigned)s_audio_mv, (unsigned)s_vbat_mv, (unsigned)charge_state_read());
    uart_send_str(line);
}

static void cal_start(void) {
    s_cal.active = true;
    s_cal.start_tick = HAL_GetTick();
    s_cal.light_min_mv = VDDA_MV;
    s_cal.light_max_mv = 0U;
    s_cal.audio_max_mv = AUDIO_MID_MV;
    s_cfg.in_menu = false;
    s_cfg.menu_editing = false;
}

static bool str_ieq(const char *a, const char *b) {
    while (*a != '\0' && *b != '\0') {
        if (toupper((unsigned char)*a) != toupper((unsigned char)*b)) {
            return false;
        }
        ++a;
        ++b;
    }
    return (*a == '\0' && *b == '\0');
}

static void uart_process_command(char *line) {
    /* Strip leading/trailing whitespace. */
    while (*line != '\0' && isspace((unsigned char)*line)) {
        ++line;
    }
    size_t len = strlen(line);
    while (len > 0U && isspace((unsigned char)line[len - 1U])) {
        line[--len] = '\0';
    }
    if (len == 0U) {
        return;
    }

    char *arg = NULL;
    for (char *p = line; *p != '\0'; ++p) {
        if (isspace((unsigned char)*p)) {
            *p = '\0';
            arg = p + 1;
            while (*arg != '\0' && isspace((unsigned char)*arg)) {
                ++arg;
            }
            break;
        }
    }

    char resp[128];
    if (str_ieq(line, "GET_STATUS")) {
        uart_emit_status();
    } else if (str_ieq(line, "SET_FPS") && arg != NULL) {
        int fps = atoi(arg);
        bool found = false;
        for (uint8_t i = 0U; i < FPS_COUNT; ++i) {
            if ((int)kFpsTable[i] == fps) {
                s_cfg.fps_idx = i;
                found = true;
                break;
            }
        }
        if (found) {
            snprintf(resp, sizeof(resp), "{\"ok\":\"SET_FPS\",\"fps\":%u}\n",
                     (unsigned)kFpsTable[s_cfg.fps_idx]);
            uart_send_str(resp);
            snprintf(resp, sizeof(resp), "FPS -> %u", (unsigned)kFpsTable[s_cfg.fps_idx]);
            show_toast(resp);
        } else {
            uart_send_str("{\"err\":\"INVALID_FPS\",\"allowed\":[24,25,30,50,60]}\n");
        }
    } else if (str_ieq(line, "SET_TH_L") && arg != NULL) {
        s_cfg.th_light_mv = clamp_u16(atoi(arg), TH_LIGHT_MIN_MV, TH_LIGHT_MAX_MV);
        pwm_apply_thresholds();
        snprintf(resp, sizeof(resp), "{\"ok\":\"SET_TH_L\",\"th_light_mv\":%u}\n",
                 (unsigned)s_cfg.th_light_mv);
        uart_send_str(resp);
        snprintf(resp, sizeof(resp), "TH_L -> %umV", (unsigned)s_cfg.th_light_mv);
        show_toast(resp);
    } else if (str_ieq(line, "SET_TH_A") && arg != NULL) {
        s_cfg.th_audio_mv = clamp_u16(atoi(arg), TH_AUDIO_MIN_MV, TH_AUDIO_MAX_MV);
        pwm_apply_thresholds();
        snprintf(resp, sizeof(resp), "{\"ok\":\"SET_TH_A\",\"th_audio_mv\":%u}\n",
                 (unsigned)s_cfg.th_audio_mv);
        uart_send_str(resp);
        snprintf(resp, sizeof(resp), "TH_A -> %umV", (unsigned)s_cfg.th_audio_mv);
        show_toast(resp);
    } else if (str_ieq(line, "AUTO_CAL")) {
        cal_start();
        uart_send_str("{\"ok\":\"AUTO_CAL\",\"status\":\"started\"}\n");
    } else if (str_ieq(line, "RESET_STATS")) {
        stats_reset();
        show_toast("STATS CLEARED");
        uart_send_str("{\"ok\":\"RESET_STATS\"}\n");
    } else if (str_ieq(line, "STREAM") && arg != NULL) {
        s_cfg.stream_enabled = (atoi(arg) != 0);
        snprintf(resp, sizeof(resp), "{\"ok\":\"STREAM\",\"stream\":%u}\n",
                 s_cfg.stream_enabled ? 1U : 0U);
        uart_send_str(resp);
    } else if (str_ieq(line, "HOLD") && arg != NULL) {
        s_cfg.hold_enabled = (atoi(arg) != 0);
        snprintf(resp, sizeof(resp), "{\"ok\":\"HOLD\",\"hold\":%u}\n",
                 s_cfg.hold_enabled ? 1U : 0U);
        uart_send_str(resp);
    } else if (str_ieq(line, "HELP")) {
        uart_send_str(
            "{\"cmds\":[\"GET_STATUS\",\"SET_FPS <24|25|30|50|60>\","
            "\"SET_TH_L <mv>\",\"SET_TH_A <mv>\",\"AUTO_CAL\","
            "\"RESET_STATS\",\"STREAM <0|1>\",\"HOLD <0|1>\"]}\n");
    } else {
        uart_send_str("{\"err\":\"UNKNOWN_CMD\"}\n");
    }
}

/* -------------------------------------------------------------------------- */
/* Measurement pairing, ADC sampling, and auto-calibration                    */
/* -------------------------------------------------------------------------- */

static void record_sync_pair(int32_t dt_us) {
    if (s_cfg.hold_enabled) {
        return;
    }

    if (!s_stats.has_value) {
        s_stats.has_value = true;
        s_stats.min_dt_us = dt_us;
        s_stats.max_dt_us = dt_us;
    } else {
        if (dt_us < s_stats.min_dt_us) {
            s_stats.min_dt_us = dt_us;
        }
        if (dt_us > s_stats.max_dt_us) {
            s_stats.max_dt_us = dt_us;
        }
    }

    s_stats.last_dt_us = dt_us;
    s_stats.sum_dt_us += (int64_t)dt_us;
    s_stats.count++;

    uart_emit_measurement(dt_us);
}

static void capture_process(void) {
    bool got_light = false;
    bool got_audio = false;
    uint64_t light_ts = 0ULL;
    uint64_t audio_ts = 0ULL;

    __disable_irq();
    if (s_isr_light_flag) {
        got_light = true;
        light_ts = s_isr_light_ts;
        s_isr_light_flag = false;
    }
    if (s_isr_audio_flag) {
        got_audio = true;
        audio_ts = s_isr_audio_ts;
        s_isr_audio_flag = false;
    }
    __enable_irq();

    /* If both arrived before this loop pass, pair them directly if within window. */
    if (got_light && got_audio) {
        int64_t dt = (int64_t)audio_ts - (int64_t)light_ts;
        if (dt >= -PAIR_WINDOW_US && dt <= PAIR_WINDOW_US) {
            s_pend_light_valid = false;
            s_pend_audio_valid = false;
            record_sync_pair((int32_t)dt);
            return;
        }
    }

    if (got_light) {
        if (s_pend_audio_valid) {
            int64_t dt = (int64_t)s_pend_audio_ts - (int64_t)light_ts;
            if (dt >= -PAIR_WINDOW_US && dt <= PAIR_WINDOW_US) {
                s_pend_audio_valid = false;
                s_pend_light_valid = false;
                record_sync_pair((int32_t)dt);
            } else {
                s_pend_light_valid = true;
                s_pend_light_ts = light_ts;
            }
        } else {
            s_pend_light_valid = true;
            s_pend_light_ts = light_ts;
        }
    }

    if (got_audio) {
        if (s_pend_light_valid) {
            int64_t dt = (int64_t)audio_ts - (int64_t)s_pend_light_ts;
            if (dt >= -PAIR_WINDOW_US && dt <= PAIR_WINDOW_US) {
                s_pend_light_valid = false;
                s_pend_audio_valid = false;
                record_sync_pair((int32_t)dt);
            } else {
                s_pend_audio_valid = true;
                s_pend_audio_ts = audio_ts;
            }
        } else {
            s_pend_audio_valid = true;
            s_pend_audio_ts = audio_ts;
        }
    }

    /* Expire stale unpaired edges. */
    uint64_t now_us = tim1_now_us();
    if (s_pend_light_valid && (now_us > s_pend_light_ts) &&
        ((int64_t)(now_us - s_pend_light_ts) > PAIR_WINDOW_US)) {
        s_pend_light_valid = false;
    }
    if (s_pend_audio_valid && (now_us > s_pend_audio_ts) &&
        ((int64_t)(now_us - s_pend_audio_ts) > PAIR_WINDOW_US)) {
        s_pend_audio_valid = false;
    }
}

static void adc_process(uint32_t now_tick) {
    uint16_t raw_l = s_adc_dma[0];
    uint16_t raw_a = s_adc_dma[1];
    uint16_t raw_b = s_adc_dma[2];

    uint16_t l_mv = (uint16_t)(((uint32_t)raw_l * VDDA_MV) / ADC_MAX_COUNTS);
    uint16_t a_mv = (uint16_t)(((uint32_t)raw_a * VDDA_MV) / ADC_MAX_COUNTS);
    /* VBAT passes through 1/2 resistor divider -> Vbat = 2 * Vadc. */
    uint16_t b_mv = (uint16_t)(((uint32_t)raw_b * VDDA_MV * 2U) / ADC_MAX_COUNTS);

    s_light_mv = l_mv;
    s_audio_mv = a_mv;

    if (l_mv > s_light_peak_mv) {
        s_light_peak_mv = l_mv;
    }
    if (a_mv > s_audio_peak_mv) {
        s_audio_peak_mv = a_mv;
    }

    if ((now_tick - s_adc_sample_tick) >= 20U) {
        s_adc_sample_tick = now_tick;
        /* Exponential moving average (alpha = 1/16) for stable battery voltage. */
        s_vbat_filt_mv_x16 = s_vbat_filt_mv_x16 - (s_vbat_filt_mv_x16 >> 4) + b_mv;
        s_vbat_mv = (uint16_t)(s_vbat_filt_mv_x16 >> 4);
    }

    /* Decay live peak hold every 150 ms so bar graphs respond cleanly to short pulses. */
    if ((now_tick - s_peak_reset_tick) >= 150U) {
        s_peak_reset_tick = now_tick;
        s_light_peak_mv = l_mv;
        s_audio_peak_mv = (a_mv > AUDIO_MID_MV) ? a_mv : AUDIO_MID_MV;
    }

    /* Auto-calibration envelope tracking. */
    if (s_cal.active) {
        if (l_mv < s_cal.light_min_mv) {
            s_cal.light_min_mv = l_mv;
        }
        if (l_mv > s_cal.light_max_mv) {
            s_cal.light_max_mv = l_mv;
        }
        if (a_mv > s_cal.audio_max_mv) {
            s_cal.audio_max_mv = a_mv;
        }

        if ((now_tick - s_cal.start_tick) >= CAL_DURATION_MS) {
            s_cal.active = false;

            /* Smart threshold calculation: works both on live test pattern and quiet ambient. */
            if (s_cal.light_max_mv >= (uint16_t)(s_cal.light_min_mv + 300U)) {
                s_cfg.th_light_mv =
                    (uint16_t)(((uint32_t)s_cal.light_min_mv + (uint32_t)s_cal.light_max_mv) / 2U);
            } else {
                s_cfg.th_light_mv = clamp_u16((int32_t)s_cal.light_max_mv + 250, 350U, 2900U);
            }

            if (s_cal.audio_max_mv >= (uint16_t)(AUDIO_MID_MV + 600U)) {
                s_cfg.th_audio_mv =
                    (uint16_t)(AUDIO_MID_MV + ((s_cal.audio_max_mv - AUDIO_MID_MV) / 2U));
            } else {
                s_cfg.th_audio_mv = clamp_u16((int32_t)s_cal.audio_max_mv + 200, 1800U, 3000U);
            }

            /* Round thresholds to neat 10 mV increments. */
            s_cfg.th_light_mv = (uint16_t)(((s_cfg.th_light_mv + 5U) / 10U) * 10U);
            s_cfg.th_audio_mv = (uint16_t)(((s_cfg.th_audio_mv + 5U) / 10U) * 10U);
            pwm_apply_thresholds();
            show_toast("CAL DONE!");

            char msg[96];
            snprintf(msg, sizeof(msg),
                     "{\"event\":\"cal_done\",\"th_light_mv\":%u,\"th_audio_mv\":%u}\n",
                     (unsigned)s_cfg.th_light_mv, (unsigned)s_cfg.th_audio_mv);
            uart_send_str(msg);
        }
    }
}

/* -------------------------------------------------------------------------- */
/* 2x2 button scanning and UI navigation                                      */
/* -------------------------------------------------------------------------- */

static KeyEvent key_poll(KeyState *k, uint32_t now_tick) {
    bool raw = (HAL_GPIO_ReadPin(k->port, k->pin) == GPIO_PIN_RESET);
    if (raw != k->raw_pressed) {
        k->raw_pressed = raw;
        k->debounce_tick = now_tick;
    }

    if ((now_tick - k->debounce_tick) >= KEY_DEBOUNCE_MS) {
        if (k->raw_pressed != k->stable_pressed) {
            k->stable_pressed = k->raw_pressed;
            if (k->stable_pressed) {
                k->press_tick = now_tick;
                k->repeat_tick = now_tick;
                k->long_fired = false;
            } else {
                if (!k->long_fired) {
                    return KEY_EVT_SHORT;
                }
            }
        } else if (k->stable_pressed) {
            if (!k->long_fired && (now_tick - k->press_tick) >= KEY_LONG_MS) {
                k->long_fired = true;
                k->repeat_tick = now_tick;
                return KEY_EVT_LONG;
            }
            if (k->long_fired && (now_tick - k->repeat_tick) >= KEY_REPEAT_MS) {
                k->repeat_tick = now_tick;
                return KEY_EVT_REPEAT;
            }
        }
    }
    return KEY_EVT_NONE;
}

static void menu_adjust_value(int8_t dir) {
    switch ((MenuItem)s_cfg.menu_cursor) {
        case MENU_FPS:
            if (dir > 0) {
                s_cfg.fps_idx = (uint8_t)((s_cfg.fps_idx + 1U) % FPS_COUNT);
            } else {
                s_cfg.fps_idx = (uint8_t)((s_cfg.fps_idx + FPS_COUNT - 1U) % FPS_COUNT);
            }
            break;
        case MENU_TH_LIGHT:
            s_cfg.th_light_mv = clamp_u16((int32_t)s_cfg.th_light_mv + (int32_t)dir * TH_STEP_MV,
                                          TH_LIGHT_MIN_MV, TH_LIGHT_MAX_MV);
            pwm_apply_thresholds();
            break;
        case MENU_TH_AUDIO:
            s_cfg.th_audio_mv = clamp_u16((int32_t)s_cfg.th_audio_mv + (int32_t)dir * TH_STEP_MV,
                                          TH_AUDIO_MIN_MV, TH_AUDIO_MAX_MV);
            pwm_apply_thresholds();
            break;
        case MENU_DEADTIME:
            if (dir > 0) {
                s_cfg.deadtime_idx = (uint8_t)((s_cfg.deadtime_idx + 1U) % DEADTIME_COUNT);
            } else {
                s_cfg.deadtime_idx =
                    (uint8_t)((s_cfg.deadtime_idx + DEADTIME_COUNT - 1U) % DEADTIME_COUNT);
            }
            s_deadtime_us = (uint32_t)kDeadtimeTableMs[s_cfg.deadtime_idx] * 1000U;
            break;
        case MENU_STREAM:
            s_cfg.stream_enabled = !s_cfg.stream_enabled;
            break;
        default:
            break;
    }
}

static void handle_key_event(KeyId id, KeyEvent evt) {
    if (evt == KEY_EVT_NONE) {
        return;
    }

    /* Cancel active auto-calibration if MENU is pressed. */
    if (s_cal.active) {
        if (id == KEY_ID_MENU && evt == KEY_EVT_SHORT) {
            s_cal.active = false;
            show_toast("CAL CANCELED");
        }
        return;
    }

    char msg[24];
    if (s_cfg.in_menu) {
        switch (id) {
            case KEY_ID_UP:
                if (s_cfg.menu_editing) {
                    if (evt == KEY_EVT_SHORT || evt == KEY_EVT_LONG || evt == KEY_EVT_REPEAT) {
                        menu_adjust_value(+1);
                    }
                } else if (evt == KEY_EVT_SHORT || evt == KEY_EVT_REPEAT) {
                    s_cfg.menu_cursor =
                        (uint8_t)((s_cfg.menu_cursor + MENU_ITEM_COUNT - 1U) % MENU_ITEM_COUNT);
                }
                break;

            case KEY_ID_DOWN:
                if (s_cfg.menu_editing) {
                    if (evt == KEY_EVT_SHORT || evt == KEY_EVT_LONG || evt == KEY_EVT_REPEAT) {
                        menu_adjust_value(-1);
                    }
                } else if (evt == KEY_EVT_SHORT || evt == KEY_EVT_REPEAT) {
                    s_cfg.menu_cursor = (uint8_t)((s_cfg.menu_cursor + 1U) % MENU_ITEM_COUNT);
                }
                break;

            case KEY_ID_OK:
                if (evt == KEY_EVT_SHORT) {
                    if (s_cfg.menu_cursor == MENU_AUTO_CAL) {
                        cal_start();
                    } else if (s_cfg.menu_cursor == MENU_RESET_STATS) {
                        stats_reset();
                        s_cfg.in_menu = false;
                        show_toast("STATS CLEARED");
                    } else if (s_cfg.menu_cursor == MENU_STREAM) {
                        s_cfg.stream_enabled = !s_cfg.stream_enabled;
                    } else {
                        s_cfg.menu_editing = !s_cfg.menu_editing;
                    }
                }
                break;

            case KEY_ID_MENU:
                if (evt == KEY_EVT_SHORT || evt == KEY_EVT_LONG) {
                    if (s_cfg.menu_editing) {
                        s_cfg.menu_editing = false;
                    } else {
                        s_cfg.in_menu = false;
                    }
                }
                break;

            default:
                break;
        }
        return;
    }

    /* Main measurement screen key bindings (per AGENTS.md Section 3). */
    switch (id) {
        case KEY_ID_UP:
            if (evt == KEY_EVT_SHORT) {
                s_cfg.fps_idx = (uint8_t)((s_cfg.fps_idx + 1U) % FPS_COUNT);
                snprintf(msg, sizeof(msg), "FPS -> %u", (unsigned)kFpsTable[s_cfg.fps_idx]);
                show_toast(msg);
            } else if (evt == KEY_EVT_LONG || evt == KEY_EVT_REPEAT) {
                s_cfg.th_light_mv = clamp_u16((int32_t)s_cfg.th_light_mv + TH_STEP_MV,
                                              TH_LIGHT_MIN_MV, TH_LIGHT_MAX_MV);
                s_cfg.th_audio_mv = clamp_u16((int32_t)s_cfg.th_audio_mv + TH_STEP_MV,
                                              TH_AUDIO_MIN_MV, TH_AUDIO_MAX_MV);
                pwm_apply_thresholds();
                snprintf(msg, sizeof(msg), "TH L:%u A:%u", (unsigned)s_cfg.th_light_mv,
                         (unsigned)s_cfg.th_audio_mv);
                show_toast(msg);
            }
            break;

        case KEY_ID_DOWN:
            if (evt == KEY_EVT_SHORT) {
                s_cfg.fps_idx = (uint8_t)((s_cfg.fps_idx + FPS_COUNT - 1U) % FPS_COUNT);
                snprintf(msg, sizeof(msg), "FPS -> %u", (unsigned)kFpsTable[s_cfg.fps_idx]);
                show_toast(msg);
            } else if (evt == KEY_EVT_LONG || evt == KEY_EVT_REPEAT) {
                s_cfg.th_light_mv = clamp_u16((int32_t)s_cfg.th_light_mv - TH_STEP_MV,
                                              TH_LIGHT_MIN_MV, TH_LIGHT_MAX_MV);
                s_cfg.th_audio_mv = clamp_u16((int32_t)s_cfg.th_audio_mv - TH_STEP_MV,
                                              TH_AUDIO_MIN_MV, TH_AUDIO_MAX_MV);
                pwm_apply_thresholds();
                snprintf(msg, sizeof(msg), "TH L:%u A:%u", (unsigned)s_cfg.th_light_mv,
                         (unsigned)s_cfg.th_audio_mv);
                show_toast(msg);
            }
            break;

        case KEY_ID_OK:
            if (evt == KEY_EVT_SHORT) {
                stats_reset();
                show_toast("STATS CLEARED");
            } else if (evt == KEY_EVT_LONG) {
                s_cfg.hold_enabled = !s_cfg.hold_enabled;
                show_toast(s_cfg.hold_enabled ? "HOLD ON" : "HOLD OFF");
            }
            break;

        case KEY_ID_MENU:
            if (evt == KEY_EVT_SHORT) {
                s_cfg.view = (AppView)(((uint8_t)s_cfg.view + 1U) % (uint8_t)VIEW_COUNT);
            } else if (evt == KEY_EVT_LONG) {
                s_cfg.in_menu = true;
                s_cfg.menu_editing = false;
            }
            break;

        default:
            break;
    }
}

static void keys_process(uint32_t now_tick) {
    for (uint8_t i = 0U; i < KEY_ID_COUNT; ++i) {
        KeyEvent evt = key_poll(&s_keys[i], now_tick);
        if (evt != KEY_EVT_NONE) {
            handle_key_event((KeyId)i, evt);
        }
    }
}

/* -------------------------------------------------------------------------- */
/* LED heartbeat & pulse decay                                                */
/* -------------------------------------------------------------------------- */

static void leds_process(uint32_t now_tick) {
    if (s_led_light_off_tick != 0U && (int32_t)(now_tick - s_led_light_off_tick) >= 0) {
        led_set(LED_LIGHT_GPIO_Port, LED_LIGHT_Pin, false);
        s_led_light_off_tick = 0U;
    }
    if (s_led_audio_off_tick != 0U && (int32_t)(now_tick - s_led_audio_off_tick) >= 0) {
        led_set(LED_AUDIO_GPIO_Port, LED_AUDIO_Pin, false);
        s_led_audio_off_tick = 0U;
    }

    /* Status blue LED: fast blink in CAL, double-blink in HOLD, gentle 1 Hz pulse normally. */
    uint32_t phase = now_tick % 1000U;
    bool status_on = false;
    if (s_cal.active) {
        status_on = ((now_tick / 100U) % 2U == 0U);
    } else if (s_cfg.hold_enabled) {
        status_on = (phase < 60U) || (phase >= 140U && phase < 200U);
    } else {
        status_on = (phase < 50U);
    }
    led_set(LED_STATUS_GPIO_Port, LED_STATUS_Pin, status_on);
}

/* -------------------------------------------------------------------------- */
/* OLED UI rendering                                                          */
/* -------------------------------------------------------------------------- */

static void ui_draw_top_bar(uint32_t now_tick) {
    char buf[16];
    uint8_t fps = kFpsTable[s_cfg.fps_idx];
    uint8_t chg = charge_state_read();
    uint8_t pct = battery_percent(s_vbat_mv);

    snprintf(buf, sizeof(buf), "%2ufps", (unsigned)fps);
    OLED_DrawString(0, 0, buf, 1U, false);

    if (s_cfg.hold_enabled) {
        OLED_DrawString(38, 0, " HOLD ", 1U, true);
    } else {
        /* Tiny L/A trigger indicators */
        bool l_on = (s_led_light_off_tick != 0U && (int32_t)(s_led_light_off_tick - now_tick) > 0);
        bool a_on = (s_led_audio_off_tick != 0U && (int32_t)(s_led_audio_off_tick - now_tick) > 0);
        OLED_DrawString(42, 0, "L", 1U, l_on);
        OLED_DrawString(52, 0, "A", 1U, a_on);
    }

    if (chg == 1U) {
        OLED_DrawString(86, 0, "CHG", 1U, false);
    } else if (chg == 2U) {
        OLED_DrawString(84, 0, "FULL", 1U, false);
    } else {
        snprintf(buf, sizeof(buf), "%3u%%", (unsigned)pct);
        OLED_DrawString(84, 0, buf, 1U, false);
    }
    OLED_DrawBattery(113, 0, pct, (chg == 1U));
    OLED_DrawHLine(0, 9, OLED_WIDTH, true);
}

static void ui_draw_view_main(uint32_t now_tick) {
    ui_draw_top_bar(now_tick);

    char num_buf[16];
    char sub_buf[24];
    uint8_t fps = kFpsTable[s_cfg.fps_idx];

    if (s_stats.has_value) {
        int32_t dt_us = s_stats.last_dt_us;
        fmt_fixed_x10(num_buf, sizeof(num_buf), dt_us_to_ms_x10(dt_us), true);
        size_t nlen = strlen(num_buf);
        if (nlen <= 5U) {
            OLED_DrawString(2, 13, num_buf, 3U, false);
            OLED_DrawString(98, 21, "ms", 2U, false);
        } else {
            OLED_DrawString(0, 13, num_buf, 3U, false);
            OLED_DrawString(114, 29, "ms", 1U, false);
        }

        char frm_s[12];
        fmt_fixed_x100(frm_s, sizeof(frm_s), dt_us_to_frames_x100(dt_us, fps), true);
        const char *tag = "IN SYNC";
        if (dt_us > SYNC_TOLERANCE_US) {
            tag = "A-LAG";
        } else if (dt_us < -SYNC_TOLERANCE_US) {
            tag = "A-LEAD";
        }
        snprintf(sub_buf, sizeof(sub_buf), "%sf  %s", frm_s, tag);
        OLED_DrawString(4, 41, sub_buf, 1U, false);
    } else {
        OLED_DrawString(6, 13, "---.-", 3U, false);
        OLED_DrawString(102, 21, "ms", 2U, false);
        OLED_DrawString(10, 41, "WAITING SIGNAL...", 1U, false);
    }

    OLED_DrawHLine(0, 52, OLED_WIDTH, true);
    if (s_stats.count > 0U) {
        int32_t avg_us = (int32_t)(s_stats.sum_dt_us / (int64_t)s_stats.count);
        char avg_s[12];
        fmt_fixed_x10(avg_s, sizeof(avg_s), dt_us_to_ms_x10(avg_us), true);
        snprintf(sub_buf, sizeof(sub_buf), "N:%-3lu AVG:%sms", (unsigned long)s_stats.count, avg_s);
        OLED_DrawString(0, 55, sub_buf, 1U, false);
    } else {
        OLED_DrawString(0, 55, "OK:Clr  MENU:View/Set", 1U, false);
    }
}

static void ui_draw_view_stats(void) {
    char line[32];
    uint8_t fps = kFpsTable[s_cfg.fps_idx];
    snprintf(line, sizeof(line), " STATS %2ufps  N:%-4lu", (unsigned)fps,
             (unsigned long)s_stats.count);
    OLED_FillRect(0, 0, OLED_WIDTH, 9, true);
    OLED_DrawString(0, 1, line, 1U, true);

    if (!s_stats.has_value) {
        OLED_DrawString(12, 28, "No samples yet.", 1U, false);
        OLED_DrawString(6, 44, "Point at sync flash", 1U, false);
        return;
    }

    int32_t avg_us = (int32_t)(s_stats.sum_dt_us / (int64_t)s_stats.count);
    int32_t jit_us = s_stats.max_dt_us - s_stats.min_dt_us;
    char v[12];

    fmt_fixed_x100(v, sizeof(v), dt_us_to_ms_x100(s_stats.last_dt_us), true);
    snprintf(line, sizeof(line), "LAST: %8s ms", v);
    OLED_DrawString(2, 12, line, 1U, false);

    fmt_fixed_x100(v, sizeof(v), dt_us_to_ms_x100(avg_us), true);
    snprintf(line, sizeof(line), "AVG : %8s ms", v);
    OLED_DrawString(2, 22, line, 1U, false);

    fmt_fixed_x100(v, sizeof(v), dt_us_to_ms_x100(s_stats.min_dt_us), true);
    snprintf(line, sizeof(line), "MIN : %8s ms", v);
    OLED_DrawString(2, 32, line, 1U, false);

    fmt_fixed_x100(v, sizeof(v), dt_us_to_ms_x100(s_stats.max_dt_us), true);
    snprintf(line, sizeof(line), "MAX : %8s ms", v);
    OLED_DrawString(2, 42, line, 1U, false);

    char frm_s[10], jit_s[10];
    fmt_fixed_x100(frm_s, sizeof(frm_s), dt_us_to_frames_x100(avg_us, fps), true);
    fmt_fixed_x10(jit_s, sizeof(jit_s), dt_us_to_ms_x10(jit_us), false);
    snprintf(line, sizeof(line), "F:%sf  J:%sms", frm_s, jit_s);
    OLED_DrawString(2, 54, line, 1U, false);
}

static void ui_draw_view_levels(void) {
    char line[24];
    OLED_FillRect(0, 0, OLED_WIDTH, 9, true);
    OLED_DrawString(0, 1, " SENSOR LEVELS (L/A) ", 1U, true);

    snprintf(line, sizeof(line), "L:%4umV  TH:%4umV", (unsigned)s_light_peak_mv,
             (unsigned)s_cfg.th_light_mv);
    OLED_DrawString(0, 11, line, 1U, false);
    uint8_t l_pct = (uint8_t)(((uint32_t)s_light_peak_mv * 100U) / VDDA_MV);
    int8_t l_mk = (int8_t)(((uint32_t)s_cfg.th_light_mv * 100U) / VDDA_MV);
    OLED_DrawBar(0, 20, OLED_WIDTH, 9, l_pct, l_mk);

    snprintf(line, sizeof(line), "A:%4umV  TH:%4umV", (unsigned)s_audio_peak_mv,
             (unsigned)s_cfg.th_audio_mv);
    OLED_DrawString(0, 32, line, 1U, false);
    uint16_t a_above = (s_audio_peak_mv > AUDIO_MID_MV) ? (s_audio_peak_mv - AUDIO_MID_MV) : 0U;
    uint16_t ath_above =
        (s_cfg.th_audio_mv > AUDIO_MID_MV) ? (s_cfg.th_audio_mv - AUDIO_MID_MV) : 0U;
    uint8_t a_pct = (uint8_t)(((uint32_t)a_above * 100U) / (VDDA_MV - AUDIO_MID_MV));
    int8_t a_mk = (int8_t)(((uint32_t)ath_above * 100U) / (VDDA_MV - AUDIO_MID_MV));
    OLED_DrawBar(0, 41, OLED_WIDTH, 9, a_pct, a_mk);

    uint8_t chg = charge_state_read();
    const char *cstr = (chg == 1U) ? "CHG" : ((chg == 2U) ? "FULL" : "BAT");
    snprintf(line, sizeof(line), "%s:%u.%02uV (%u%%)", cstr, (unsigned)(s_vbat_mv / 1000U),
             (unsigned)((s_vbat_mv % 1000U) / 10U), (unsigned)battery_percent(s_vbat_mv));
    OLED_DrawString(0, 54, line, 1U, false);
}

static void ui_draw_cal(uint32_t now_tick) {
    OLED_FillRect(0, 0, OLED_WIDTH, 9, true);
    OLED_DrawString(4, 1, "AUTO CALIBRATING...", 1U, true);

    uint32_t elapsed = now_tick - s_cal.start_tick;
    uint8_t pct =
        (elapsed >= CAL_DURATION_MS) ? 100U : (uint8_t)((elapsed * 100U) / CAL_DURATION_MS);
    OLED_DrawBar(4, 18, 120, 12, pct, -1);

    char line[24];
    snprintf(line, sizeof(line), "L:%4u..%4u mV", (unsigned)s_cal.light_min_mv,
             (unsigned)s_cal.light_max_mv);
    OLED_DrawString(4, 36, line, 1U, false);

    snprintf(line, sizeof(line), "A:pk %4u mV", (unsigned)s_cal.audio_max_mv);
    OLED_DrawString(4, 46, line, 1U, false);
    OLED_DrawString(4, 56, "MENU: Cancel", 1U, false);
}

static void ui_draw_menu(void) {
    static const char *kLabels[MENU_ITEM_COUNT] = {
        "FPS", "Light TH", "Audio TH", "Auto Cal", "Deadtime", "UART Strm", "Reset Stat",
    };

    OLED_FillRect(0, 0, OLED_WIDTH, 9, true);
    OLED_DrawString(0, 1, s_cfg.menu_editing ? " EDIT (UP/DN, OK)    " : " SETTINGS (OK/MENU)  ",
                    1U, true);

    const uint8_t visible = 5U;
    uint8_t first = 0U;
    if (s_cfg.menu_cursor >= visible) {
        first = (uint8_t)(s_cfg.menu_cursor - visible + 1U);
    }

    for (uint8_t row = 0U; row < visible; ++row) {
        uint8_t idx = (uint8_t)(first + row);
        if (idx >= MENU_ITEM_COUNT) {
            break;
        }
        int16_t y = (int16_t)(12 + row * 10);
        bool selected = (idx == s_cfg.menu_cursor);

        char val[12];
        switch ((MenuItem)idx) {
            case MENU_FPS:
                snprintf(val, sizeof(val), "%4u", (unsigned)kFpsTable[s_cfg.fps_idx]);
                break;
            case MENU_TH_LIGHT:
                snprintf(val, sizeof(val), "%4umV", (unsigned)s_cfg.th_light_mv);
                break;
            case MENU_TH_AUDIO:
                snprintf(val, sizeof(val), "%4umV", (unsigned)s_cfg.th_audio_mv);
                break;
            case MENU_AUTO_CAL:
                snprintf(val, sizeof(val), " [RUN]");
                break;
            case MENU_DEADTIME:
                snprintf(val, sizeof(val), "%3ums", (unsigned)kDeadtimeTableMs[s_cfg.deadtime_idx]);
                break;
            case MENU_STREAM:
                snprintf(val, sizeof(val), "%s", s_cfg.stream_enabled ? "    ON" : "   OFF");
                break;
            case MENU_RESET_STATS:
                snprintf(val, sizeof(val), " [CLR]");
                break;
            default:
                val[0] = '\0';
                break;
        }

        OLED_DrawChar(0, y, selected ? '>' : ' ', 1U, false);
        OLED_DrawString(8, y, kLabels[idx], 1U, selected && !s_cfg.menu_editing);
        OLED_DrawString(82, y, val, 1U, selected && s_cfg.menu_editing);
    }
}

static void ui_render(uint32_t now_tick) {
    if (!OLED_IsReady()) {
        return;
    }

    OLED_Clear();

    if (s_cal.active) {
        ui_draw_cal(now_tick);
    } else if (s_cfg.in_menu) {
        ui_draw_menu();
    } else {
        switch (s_cfg.view) {
            case VIEW_MAIN:
                ui_draw_view_main(now_tick);
                break;
            case VIEW_STATS:
                ui_draw_view_stats();
                break;
            case VIEW_LEVELS:
                ui_draw_view_levels();
                break;
            default:
                break;
        }
    }

    /* Brief inverted toast banner at bottom of screen on user actions. */
    if (s_toast_until_tick != 0U && (int32_t)(s_toast_until_tick - now_tick) > 0) {
        OLED_FillRect(0, 53, OLED_WIDTH, 11, true);
        OLED_DrawString(4, 55, s_toast_msg, 1U, true);
    }

    (void)OLED_Flush();
}

/* -------------------------------------------------------------------------- */
/* HAL interrupt callbacks                                                    */
/* -------------------------------------------------------------------------- */

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim) {
    if (htim->Instance == TIM1) {
        s_tim1_ovf++;
    }
}

void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim) {
    if (htim->Instance != TIM1) {
        return;
    }

    uint16_t ccr = 0U;
    bool is_light = false;
    if (htim->Channel == HAL_TIM_ACTIVE_CHANNEL_1) {
        ccr = (uint16_t)HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_1);
        is_light = true;
    } else if (htim->Channel == HAL_TIM_ACTIVE_CHANNEL_4) {
        ccr = (uint16_t)HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_4);
        is_light = false;
    } else {
        return;
    }

    /* Race-free 64-bit microsecond timestamp reconstruction across TIM1 16-bit wrap. */
    uint32_t hi = s_tim1_ovf;
    uint16_t cnt = (uint16_t)__HAL_TIM_GET_COUNTER(htim);
    bool uif = (__HAL_TIM_GET_FLAG(htim, TIM_FLAG_UPDATE) != RESET);
    if (uif && (ccr < 0x8000U)) {
        hi += 1U;
    } else if (!uif && (ccr >= 0xC000U) && (cnt < 0x4000U) && (hi > 0U)) {
        hi -= 1U;
    }
    uint64_t ts_us = ((uint64_t)hi << 16) | (uint64_t)ccr;

    if (is_light) {
        if ((s_last_light_isr_us == 0ULL) || ((ts_us - s_last_light_isr_us) >= s_deadtime_us)) {
            s_last_light_isr_us = ts_us;
            s_isr_light_ts = ts_us;
            s_isr_light_flag = true;
            led_set(LED_LIGHT_GPIO_Port, LED_LIGHT_Pin, true);
            s_led_light_off_tick = HAL_GetTick() + LED_PULSE_MS;
        }
    } else {
        if ((s_last_audio_isr_us == 0ULL) || ((ts_us - s_last_audio_isr_us) >= s_deadtime_us)) {
            s_last_audio_isr_us = ts_us;
            s_isr_audio_ts = ts_us;
            s_isr_audio_flag = true;
            led_set(LED_AUDIO_GPIO_Port, LED_AUDIO_Pin, true);
            s_led_audio_off_tick = HAL_GetTick() + LED_PULSE_MS;
        }
    }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) {
    if (huart->Instance != USART1) {
        return;
    }

    char ch = (char)s_uart_rx_byte;
    if (ch == '\r' || ch == '\n') {
        if (s_uart_rx_len > 0U && !s_uart_cmd_ready) {
            s_uart_rx_buf[s_uart_rx_len] = '\0';
            memcpy(s_uart_cmd_line, s_uart_rx_buf, (size_t)s_uart_rx_len + 1U);
            s_uart_cmd_ready = true;
        }
        s_uart_rx_len = 0U;
    } else if (s_uart_rx_len < (UART_RX_BUF_SIZE - 1U)) {
        s_uart_rx_buf[s_uart_rx_len++] = ch;
    } else {
        /* Overflow line -> discard until next newline. */
        s_uart_rx_len = 0U;
    }

    (void)HAL_UART_Receive_IT(&huart1, &s_uart_rx_byte, 1U);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart) {
    if (huart->Instance == USART1) {
        __HAL_UART_CLEAR_OREFLAG(huart);
        __HAL_UART_CLEAR_FEFLAG(huart);
        __HAL_UART_CLEAR_NEFLAG(huart);
        s_uart_rx_len = 0U;
        (void)HAL_UART_Receive_IT(&huart1, &s_uart_rx_byte, 1U);
    }
}

/* -------------------------------------------------------------------------- */
/* Public lifecycle                                                           */
/* -------------------------------------------------------------------------- */

void App_Init(void) {
    /* Default configuration */
    s_cfg.fps_idx = 0U;      /* 24 fps */
    s_cfg.deadtime_idx = 1U; /* 250 ms */
    s_cfg.th_light_mv = DEFAULT_TH_LIGHT_MV;
    s_cfg.th_audio_mv = DEFAULT_TH_AUDIO_MV;
    s_cfg.stream_enabled = true;
    s_cfg.hold_enabled = false;
    s_cfg.view = VIEW_MAIN;
    s_cfg.in_menu = false;
    s_cfg.menu_cursor = 0U;
    s_cfg.menu_editing = false;
    s_deadtime_us = (uint32_t)kDeadtimeTableMs[s_cfg.deadtime_idx] * 1000U;

    stats_reset();
    memset(&s_cal, 0, sizeof(s_cal));

    /* Ensure all LEDs start OFF. */
    led_set(LED_LIGHT_GPIO_Port, LED_LIGHT_Pin, false);
    led_set(LED_AUDIO_GPIO_Port, LED_AUDIO_Pin, false);
    led_set(LED_STATUS_GPIO_Port, LED_STATUS_Pin, false);

    /* Start TIM3 PWM-DAC thresholds. */
    pwm_apply_thresholds();
    (void)HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
    (void)HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2);

    /* Calibrate and start ADC1 continuous circular DMA (silent, no DMA IRQ storms). */
    (void)HAL_ADCEx_Calibration_Start(&hadc1);
    (void)HAL_ADC_Start_DMA(&hadc1, (uint32_t *)s_adc_dma, 3U);
    if (hadc1.DMA_Handle != NULL) {
        __HAL_DMA_DISABLE_IT(hadc1.DMA_Handle, DMA_IT_HT | DMA_IT_TC);
    }
    HAL_NVIC_DisableIRQ(DMA1_Channel1_IRQn);

    /* Start TIM1 1 us timebase and dual-channel input capture. */
    __HAL_TIM_SET_COUNTER(&htim1, 0U);
    __HAL_TIM_CLEAR_FLAG(&htim1, TIM_FLAG_UPDATE | TIM_FLAG_CC1 | TIM_FLAG_CC4);
    (void)HAL_TIM_Base_Start_IT(&htim1);
    (void)HAL_TIM_IC_Start_IT(&htim1, TIM_CHANNEL_1);
    (void)HAL_TIM_IC_Start_IT(&htim1, TIM_CHANNEL_4);

    /* Start USART1 interrupt-driven command receiver. */
    (void)HAL_UART_Receive_IT(&huart1, &s_uart_rx_byte, 1U);

    /* Initialize 0.96" SSD1315 OLED and show brief splash screen. */
    if (OLED_Init(&hi2c1)) {
        OLED_Clear();
        OLED_DrawString(10, 14, "SYNC-ONE3", 2U, false);
        OLED_DrawString(18, 36, "AV Sync Analyzer", 1U, false);
        OLED_DrawString(34, 48, "FW v" APP_FW_VERSION, 1U, false);
        (void)OLED_Flush();
        HAL_Delay(600U);
    }

    /* Emit boot greeting banner over UART1. */
    uart_send_str("{\"event\":\"boot\",\"device\":\"sync-one3\",\"fw\":\"" APP_FW_VERSION "\"}\n");
}

void App_Loop(void) {
    uint32_t now_tick = HAL_GetTick();

    capture_process();
    adc_process(now_tick);
    keys_process(now_tick);
    leds_process(now_tick);

    if (s_uart_cmd_ready) {
        char cmd_copy[UART_RX_BUF_SIZE];
        __disable_irq();
        memcpy(cmd_copy, s_uart_cmd_line, sizeof(cmd_copy));
        s_uart_cmd_ready = false;
        __enable_irq();
        uart_process_command(cmd_copy);
    }

    if ((now_tick - s_oled_tick) >= OLED_REFRESH_MS) {
        s_oled_tick = now_tick;
        ui_render(now_tick);
    }
}
