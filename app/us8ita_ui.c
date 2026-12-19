#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include "external/printf/printf.h"
#include "app/app.h"
#include "bsp/dp32g030/gpio.h"
#include "driver/bk4819.h"
#include "driver/gpio.h"
#include "driver/keyboard.h"
#include "driver/st7565.h"
#include "driver/system.h"
#include "functions.h"
#include "radio.h"
#include "settings.h"
#include "ui/helper.h"
#include "us8ita_pack.h"

typedef struct {
    uint8_t  band_idx;     // 0..8 (CB 27 .. PMR446)
    uint8_t  preset_idx;   // 0..24 (0 = VHF CALL 145.500, 1..15 = SATCOM)
    uint8_t  show_preset;  // 1 = показывать имя канала в верхней строке
    uint8_t  mod;          // MOD_FM / MOD_AM / MOD_USB (единая для RX и TX)
    uint8_t  step_idx;     // 0..6
    uint8_t  fm_bw_idx;    // 0: 25K, 1: 12.5, 2: 6.25
    uint8_t  sql_level;    // 0..9
    uint8_t  vox_level;    // 0 = OFF, 1..10
    uint8_t  scan_active;  // 0 = стоп, 1 = автопоиск
    uint8_t  tx_policy;    // TX_POLICY_AUTO_FM (1) или TX_POLICY_DSB_EXP (0)
    uint8_t  pwr_idx;      // 0 = LOW, 1 = MID, 2 = HIGH
    uint8_t  spec_mode;    // SPEC_MODE_CENTER (1, симметрично ±SPAN от центра) или SPEC_MODE_BAND (0)
    uint8_t  span_idx;     // 0..4 (±250 кГц .. ±5.0 МГц)
    uint8_t  menu_idx;     // 0..8
    uint32_t freq_10hz;    // Центральная частота RX
    uint32_t tx_freq_10hz; // Частота TX
} SimpleRadioState_t;

static const uint16_t STEP_TABLE_10HZ[7] = { 250, 500, 625, 833, 1000, 1250, 2500 };
static const uint8_t  PWR_BIAS_TABLE[3] = { 42, 85, 135 };
static const char *const PWR_NAMES[3]   = { "LOW", "MID", "HIGH" };
static const char PWR_CHAR[3]           = { 'L', 'M', 'H' };
static const char *const MOD_NAMES[3]   = { "FM", "AM", "USB" };
static const char *const SPAN_LABELS[5] = { "250K", "500K", "1.25M", "2.5M", "5.0M" };

static const char *const SIMPLE_MENU_NAMES[9] = {
    "1 BAND",
    "2 MOD",
    "3 STEP",
    "4 BW",
    "5 SQL",
    "6 VOX",
    "7 SCAN",
    "8 TX MODE",
    "9 PWR"
};

SimpleRadioState_t gRadio = {
    .band_idx     = 2,
    .preset_idx   = 0,
    .show_preset  = 1,
    .mod          = MOD_FM,
    .step_idx     = 5,
    .fm_bw_idx    = FM_BW_12K5,
    .sql_level    = 4,
    .vox_level    = US8ITA_VOX_OFF,
    .scan_active  = 0,
    .tx_policy    = TX_POLICY_AUTO_FM,
    .pwr_idx      = 2,
    .spec_mode    = SPEC_MODE_CENTER,
    .span_idx     = 1,
    .menu_idx     = 0,
    .freq_10hz    = 14550000,
    .tx_freq_10hz = 14550000
};

#define SPEC_BINS       64u
#define SPEC_TOP_Y      22u
#define SPEC_BOT_Y      62u
#define SPEC_HEIGHT     (SPEC_BOT_Y - SPEC_TOP_Y)

static uint16_t s_vox_hold = 0;
static uint16_t rssiHistory[SPEC_BINS];
static uint16_t rssiMin = 40u;
static uint16_t rssiMax = 80u;
static uint16_t s_lock_thr = 0u;
static bool     s_rx_is_open = false;

static const uint8_t FONT5X7[][5] = {
    {0x00,0x00,0x00,0x00,0x00}, // ' ' (32)
    {0x00,0x00,0x5F,0x00,0x00}, // '!'
    {0x00,0x07,0x00,0x07,0x00}, // '"'
    {0x14,0x7F,0x14,0x7F,0x14}, // '#'
    {0x24,0x2A,0x7F,0x2A,0x12}, // '$'
    {0x23,0x13,0x08,0x64,0x62}, // '%'
    {0x36,0x49,0x55,0x22,0x50}, // '&'
    {0x00,0x05,0x03,0x00,0x00}, // '''
    {0x00,0x1C,0x22,0x41,0x00}, // '('
    {0x00,0x41,0x22,0x1C,0x00}, // ')'
    {0x14,0x08,0x3E,0x08,0x14}, // '*'
    {0x08,0x08,0x3E,0x08,0x08}, // '+'
    {0x00,0x50,0x30,0x00,0x00}, // ','
    {0x08,0x08,0x08,0x08,0x08}, // '-'
    {0x00,0x60,0x60,0x00,0x00}, // '.'
    {0x20,0x10,0x08,0x04,0x02}, // '/'
    {0x3E,0x51,0x49,0x45,0x3E}, // '0'
    {0x00,0x42,0x7F,0x40,0x00}, // '1'
    {0x42,0x61,0x51,0x49,0x46}, // '2'
    {0x21,0x41,0x45,0x4B,0x31}, // '3'
    {0x18,0x14,0x12,0x7F,0x10}, // '4'
    {0x27,0x45,0x45,0x45,0x39}, // '5'
    {0x3C,0x4A,0x49,0x49,0x30}, // '6'
    {0x01,0x71,0x09,0x05,0x03}, // '7'
    {0x36,0x49,0x49,0x49,0x36}, // '8'
    {0x06,0x49,0x49,0x29,0x1E}, // '9'
    {0x00,0x36,0x36,0x00,0x00}, // ':'
    {0x00,0x56,0x36,0x00,0x00}, // ';'
    {0x08,0x14,0x22,0x41,0x00}, // '<'
    {0x14,0x14,0x14,0x14,0x14}, // '='
    {0x00,0x41,0x22,0x14,0x08}, // '>'
    {0x02,0x01,0x51,0x09,0x06}, // '?'
    {0x32,0x49,0x79,0x41,0x3E}, // '@'
    {0x7E,0x11,0x11,0x11,0x7E}, // 'A'
    {0x7F,0x49,0x49,0x49,0x36}, // 'B'
    {0x3E,0x41,0x41,0x41,0x22}, // 'C'
    {0x7F,0x41,0x41,0x22,0x1C}, // 'D'
    {0x7F,0x49,0x49,0x49,0x41}, // 'E'
    {0x7F,0x09,0x09,0x09,0x01}, // 'F'
    {0x3E,0x41,0x49,0x49,0x7A}, // 'G'
    {0x7F,0x08,0x08,0x08,0x7F}, // 'H'
    {0x00,0x41,0x7F,0x41,0x00}, // 'I'
    {0x20,0x40,0x41,0x3F,0x01}, // 'J'
    {0x7F,0x08,0x14,0x22,0x41}, // 'K'
    {0x7F,0x40,0x40,0x40,0x40}, // 'L'
    {0x7F,0x02,0x0C,0x02,0x7F}, // 'M'
    {0x7F,0x04,0x08,0x10,0x7F}, // 'N'
    {0x3E,0x41,0x41,0x41,0x3E}, // 'O'
    {0x7F,0x09,0x09,0x09,0x06}, // 'P'
    {0x3E,0x41,0x51,0x21,0x5E}, // 'Q'
    {0x7F,0x09,0x19,0x29,0x46}, // 'R'
    {0x46,0x49,0x49,0x49,0x31}, // 'S'
    {0x01,0x01,0x7F,0x01,0x01}, // 'T'
    {0x3F,0x40,0x40,0x40,0x3F}, // 'U'
    {0x1F,0x20,0x40,0x20,0x1F}, // 'V'
    {0x3F,0x40,0x38,0x40,0x3F}, // 'W'
    {0x63,0x14,0x08,0x14,0x63}, // 'X'
    {0x07,0x08,0x70,0x08,0x07}, // 'Y'
    {0x61,0x51,0x49,0x45,0x43}  // 'Z' (90)
};

static void draw_line_small(const char *text, uint8_t line, bool centered)
{
    if (line >= 8) {
        return;
    }
    size_t n = strlen(text);
    if (n > 21) {
        n = 21;
    }
    uint8_t x = 1;
    if (centered && n > 0) {
        uint8_t w = (uint8_t)(n * 6u - 1u);
        x = (w < 128u) ? (uint8_t)((128u - w) / 2u) : 0u;
    }
    for (size_t i = 0; i < n && x < 128u; i++) {
        uint8_t c = (uint8_t)text[i];
        if (c >= 'a' && c <= 'z') {
            c = (uint8_t)(c - 'a' + 'A');
        }
        if (c < 32u || c > 90u) {
            c = ' ';
        }
        const uint8_t *glyph = FONT5X7[c - 32u];
        for (uint8_t col = 0; col < 5u && x < 128u; col++) {
            gFrameBuffer[line][x++] = glyph[col];
        }
        if (x < 128u) {
            gFrameBuffer[line][x++] = 0x00;
        }
    }
}

static bool is_ptt_pressed(void)
{
    return !GPIO_CheckBit(&GPIOC->DATA, GPIOC_PIN_PTT);
}

static bool is_native_vhf_uhf_tx(uint32_t f)
{
    return (f >= 13600000u && f <= 17400000u) || (f >= 40000000u && f <= 47000000u);
}

static void SetF(uint32_t f)
{
    BK4819_SelectFilter(f);
    BK4819_SetFrequency(f);
    BK4819_RX_TurnOn();
}

static uint16_t GetRssi(void)
{
    SYSTEM_DelayMs(4);
    return BK4819_GetRSSI();
}

static uint8_t Rssi2Y(uint16_t rssi)
{
    uint16_t lo = rssiMin;
    uint16_t hi = rssiMax;
    if (hi < (uint16_t)(lo + 12u)) {
        hi = (uint16_t)(lo + 12u);
    }
    if (rssi <= lo) {
        return (uint8_t)(SPEC_BOT_Y - 3u);
    }
    if (rssi >= hi) {
        return (uint8_t)SPEC_TOP_Y;
    }
    uint32_t usable = (uint32_t)(SPEC_HEIGHT - 3u);
    uint32_t scaled = ((uint32_t)(rssi - lo) * usable) / (uint32_t)(hi - lo);
    return (uint8_t)((SPEC_BOT_Y - 3u) - scaled);
}

static void toggle_rx(bool on)
{
    if (s_rx_is_open == on) {
        return;
    }
    s_rx_is_open = on;
    if (on) {
        bool is_am = (gRadio.mod == MOD_AM || gRadio.mod == MOD_USB);
        BK4819_SetAF(is_am ? BK4819_AF_AM : BK4819_AF_OPEN);
        GPIO_SetBit(&GPIOC->DATA, GPIOC_PIN_AUDIO_PATH);
        BK4819_ToggleGpioOut(BK4819_GPIO6_PIN2_GREEN, true);
    } else {
        GPIO_ClearBit(&GPIOC->DATA, GPIOC_PIN_AUDIO_PATH);
        BK4819_SetAF(BK4819_AF_MUTE);
        BK4819_ToggleGpioOut(BK4819_GPIO6_PIN2_GREEN, false);
    }
}

static void sync_to_native_vfo(void)
{
    uint8_t vfo = gEeprom.TX_VFO;
    VFO_Info_t *info = &gEeprom.VfoInfo[vfo];

    info->ConfigRX.Frequency = gRadio.freq_10hz;
    info->ConfigTX.Frequency = gRadio.tx_freq_10hz ? gRadio.tx_freq_10hz : gRadio.freq_10hz;
    info->pRX = &info->ConfigRX;
    info->pTX = &info->ConfigTX;
    info->IsAM = (gRadio.mod == MOD_AM || gRadio.mod == MOD_USB);
    info->CHANNEL_BANDWIDTH = (gRadio.fm_bw_idx == FM_BW_25K) ? BANDWIDTH_WIDE : BANDWIDTH_NARROW;
    info->OUTPUT_POWER = gRadio.pwr_idx % 3;
    gEeprom.SQUELCH_LEVEL = gRadio.sql_level;

    gCurrentVfo = info;
    RADIO_ConfigureSquelchAndOutputPower(info);
    RADIO_SetupRegisters(true);
    SetF(gRadio.freq_10hz);
}

static int16_t rssi_to_dbm(uint16_t rssi)
{
    return (int16_t)(rssi / 2u) - 160;
}

static uint16_t sql_threshold_rssi(void)
{
    if (gRadio.sql_level == 0) {
        return 0u;
    }
    return (uint16_t)(rssiMin + 24u + (uint16_t)gRadio.sql_level * 14u);
}

static bool is_peak_above_sql(uint16_t rssi, bool already_open)
{
    if (gRadio.sql_level == 0) {
        return false;
    }
    uint16_t thr = sql_threshold_rssi();
    if (already_open && s_lock_thr > thr) {
        thr = s_lock_thr;
    }
    return rssi >= thr;
}

// Автошумодав по шуму (REG_65) и глитчам (REG_63) демодулятора BK4819
static bool is_auto_squelch_open(uint16_t rssi)
{
    if (!is_peak_above_sql(rssi, true)) {
        return false;
    }
    if (gRadio.mod == MOD_FM) {
        uint8_t noise  = (uint8_t)(BK4819_ReadRegister((BK4819_REGISTER_t)0x65) & 0x7Fu);
        uint8_t glitch = (uint8_t)(BK4819_ReadRegister((BK4819_REGISTER_t)0x63) & 0xFFu);
        uint8_t max_noise  = (uint8_t)((gRadio.sql_level >= 9u) ? 18u : (54u - gRadio.sql_level * 4u));
        uint8_t max_glitch = (uint8_t)((gRadio.sql_level >= 9u) ? 10u : (46u - gRadio.sql_level * 4u));
        if (noise > max_noise || glitch > max_glitch) {
            return false;
        }
    }
    return true;
}

static uint32_t fine_tune_peak(uint32_t approx_freq, uint32_t step)
{
    if (step == 0u) {
        return approx_freq;
    }
    uint32_t base   = ((approx_freq + step / 2u) / step) * step;
    uint32_t best_f = base;
    uint16_t best_r = 0;

    for (int8_t d = -4; d <= 4; d++) {
        int32_t cand = (int32_t)base + (int32_t)d * (int32_t)step;
        if (cand < 1800000 || cand > 130000000) {
            continue;
        }
        SetF((uint32_t)cand);
        uint16_t r = GetRssi();
        if (r > best_r) {
            best_r = r;
            best_f = (uint32_t)cand;
        }
    }
    return best_f;
}

static void format_s_meter(uint16_t rssi, char *out, size_t len)
{
    int16_t dbm = rssi_to_dbm(rssi);
    if (dbm < -93) {
        int16_t s = 9 + (dbm + 93) / 6;
        if (s < 0) {
            s = 0;
        }
        snprintf(out, len, "S%d %dDBM", (int)s, (int)dbm);
    } else {
        int16_t over = ((dbm + 93) / 10) * 10;
        if (over > 60) {
            over = 60;
        }
        if (over == 0) {
            snprintf(out, len, "S9 %dDBM", (int)dbm);
        } else {
            snprintf(out, len, "S9+%d %d", (int)over, (int)dbm);
        }
    }
}

static void set_pixel(uint8_t x, uint8_t y)
{
    if (x < 128 && y < 64) {
        gFrameBuffer[y >> 3][x] |= (uint8_t)(1u << (y & 7));
    }
}

static void draw_s_meter_bar(uint16_t rssi)
{
    int16_t dbm = rssi_to_dbm(rssi);
    int16_t px  = ((dbm + 141) * 124) / 108;
    if (px < 0) {
        px = 0;
    }
    if (px > 124) {
        px = 124;
    }
    for (uint8_t x = 2; x < (uint8_t)(2 + px); x++) {
        set_pixel(x, 17);
        set_pixel(x, 18);
    }
    for (uint8_t s = 1; s <= 9; s++) {
        int16_t s_dbm = -141 + (int16_t)(s - 1u) * 6;
        uint8_t tx = (uint8_t)(2 + ((s_dbm + 141) * 124) / 108);
        set_pixel(tx, 19);
    }
}

static void draw_sql_line(void)
{
    uint8_t y = (gRadio.sql_level == 0) ? (uint8_t)(SPEC_BOT_Y - 3u) : Rssi2Y(sql_threshold_rssi());
    for (uint8_t x = 0; x < 128u; x += 4u) {
        set_pixel(x, y);
        set_pixel((uint8_t)(x + 1u), y);
    }
}

static void DrawSpectrum(void)
{
    for (uint8_t i = 0; i < SPEC_BINS; i++) {
        uint8_t y0 = Rssi2Y(rssiHistory[i]);
        uint8_t x  = (uint8_t)(i * 2u);
        for (uint8_t y = y0; y <= SPEC_BOT_Y; y++) {
            set_pixel(x, y);
        }
    }
}

static void draw_tx_overlay(uint8_t tx_mod, bool is_dsb)
{
    memset(gFrameBuffer, 0, sizeof(gFrameBuffer));
    for (uint8_t y = 0; y < 16; y++) {
        for (uint8_t x = 0; x < 32; x++) {
            if (US8ITA_TX_EMBLEM_32x16[y * 4 + (x >> 3)] & (0x80u >> (x & 7))) {
                gFrameBuffer[y >> 3][48 + x] |= (uint8_t)(1u << (y & 7));
            }
        }
    }
    char line[24];
    uint32_t mhz = gRadio.tx_freq_10hz / 100000u;
    uint32_t khz = (gRadio.tx_freq_10hz % 100000u) / 100u;
    snprintf(line, sizeof(line), "TX %s %s",
             is_dsb ? "DSB 6K" : MOD_NAMES[tx_mod % 3],
             PWR_NAMES[gRadio.pwr_idx % 3]);
    draw_line_small(line, 3, true);
    snprintf(line, sizeof(line), "%lu.%03lu MHZ", (unsigned long)mhz, (unsigned long)khz);
    draw_line_small(line, 5, true);
    ST7565_BlitFullScreen();
}

static bool run_direct_freq_input(void)
{
    uint32_t digits_khz = 0;
    uint8_t  digit_cnt  = 0;

    toggle_rx(false);
    SYSTEM_DelayMs(180);

    while (1) {
        char buf[24];
        memset(gFrameBuffer, 0, sizeof(gFrameBuffer));
        draw_line_small("FREQ INPUT (KHZ)", 0, true);
        if (digit_cnt == 0) {
            draw_line_small("------", 3, true);
        } else {
            snprintf(buf, sizeof(buf), "%lu.%03lu MHZ",
                     (unsigned long)(digits_khz / 1000u),
                     (unsigned long)(digits_khz % 1000u));
            draw_line_small(buf, 3, true);
        }
        draw_line_small("0-9:NUM  *:DEL", 5, true);
        draw_line_small("M:OK  EXIT:CANCEL", 6, true);
        ST7565_BlitFullScreen();

        KEY_Code_t k = KEYBOARD_Poll();
        if (k == KEY_EXIT) {
            SYSTEM_DelayMs(180);
            return false;
        } else if (k >= KEY_0 && k <= KEY_9) {
            if (digit_cnt < 7u) {
                digits_khz = digits_khz * 10u + (uint32_t)(k - KEY_0);
                digit_cnt++;
            }
            SYSTEM_DelayMs(150);
        } else if (k == KEY_STAR) {
            if (digit_cnt > 0u) {
                digits_khz /= 10u;
                digit_cnt--;
            }
            SYSTEM_DelayMs(140);
        } else if (k == KEY_MENU) {
            uint32_t new_f = digits_khz * 100u;
            if (new_f >= 1800000u && new_f <= 130000000u) {
                gRadio.freq_10hz    = new_f;
                gRadio.tx_freq_10hz = new_f;
                gRadio.spec_mode    = SPEC_MODE_CENTER;
                gRadio.show_preset  = 0;
                sync_to_native_vfo();
                SYSTEM_DelayMs(180);
                return true;
            }
            SYSTEM_DelayMs(160);
        }
        SYSTEM_DelayMs(20);
    }
}

void SimpleMenu_Adjust(uint8_t item_idx, int8_t delta)
{
    switch (item_idx % 9) {
    case 0: // BAND
        gRadio.band_idx     = (uint8_t)((gRadio.band_idx + US8ITA_BAND_COUNT + delta) % US8ITA_BAND_COUNT);
        gRadio.freq_10hz    = US8ITA_BANDS[gRadio.band_idx].start_10hz;
        gRadio.tx_freq_10hz = gRadio.freq_10hz;
        gRadio.mod          = US8ITA_BANDS[gRadio.band_idx].default_mod;
        gRadio.spec_mode    = SPEC_MODE_BAND;
        gRadio.show_preset  = 0;
        break;
    case 1: // MOD: FM -> AM -> USB (RX и TX)
        gRadio.mod = (uint8_t)((gRadio.mod + 3 + delta) % 3);
        break;
    case 2: // STEP
        gRadio.step_idx = (uint8_t)((gRadio.step_idx + 7 + delta) % 7);
        break;
    case 3: // BW
        if (gRadio.mod == MOD_FM || gRadio.tx_policy == TX_POLICY_AUTO_FM) {
            gRadio.fm_bw_idx = (uint8_t)((gRadio.fm_bw_idx + 3 + delta) % 3);
        }
        break;
    case 4: // SQL: 0..9
        gRadio.sql_level = (uint8_t)((gRadio.sql_level + 10 + delta) % 10);
        break;
    case 5: // VOX: OFF, 1..10
        gRadio.vox_level = (uint8_t)((gRadio.vox_level + 11 + delta) % 11);
        break;
    case 6: // SCAN
        gRadio.scan_active ^= 1u;
        break;
    case 7: // TX MODE: SYNC MOD <-> DSB 6K
        gRadio.tx_policy ^= 1u;
        break;
    case 8: // PWR: LOW / MID / HIGH
        gRadio.pwr_idx = (uint8_t)((gRadio.pwr_idx + 3 + delta) % 3);
        break;
    }
    sync_to_native_vfo();
}

static void format_menu_value(uint8_t idx, char *buf, size_t len)
{
    uint8_t is_dsb = (gRadio.mod != MOD_FM && gRadio.tx_policy == TX_POLICY_DSB_EXP) ? 1u : 0u;
    switch (idx % 9) {
    case 0:
        snprintf(buf, len, "%s", US8ITA_BANDS[gRadio.band_idx % US8ITA_BAND_COUNT].label);
        break;
    case 1:
        snprintf(buf, len, "%s", MOD_NAMES[gRadio.mod % 3]);
        break;
    case 2:
        snprintf(buf, len, "%u.%02uK",
                 (unsigned)(STEP_TABLE_10HZ[gRadio.step_idx % 7] / 100u),
                 (unsigned)(STEP_TABLE_10HZ[gRadio.step_idx % 7] % 100u));
        break;
    case 3:
        snprintf(buf, len, "%s", us8ita_get_bw_label(is_dsb, gRadio.fm_bw_idx));
        break;
    case 4:
        snprintf(buf, len, "%u", (unsigned)gRadio.sql_level);
        break;
    case 5:
        if (gRadio.vox_level == 0) {
            snprintf(buf, len, "OFF");
        } else {
            snprintf(buf, len, "%u", (unsigned)gRadio.vox_level);
        }
        break;
    case 6:
        snprintf(buf, len, "%s", gRadio.scan_active ? "ON" : "OFF");
        break;
    case 7:
        snprintf(buf, len, "%s", gRadio.tx_policy == TX_POLICY_DSB_EXP ? "DSB 6K" : "SYNC MOD");
        break;
    default:
        snprintf(buf, len, "%s", PWR_NAMES[gRadio.pwr_idx % 3]);
        break;
    }
}

void US8ITA_RunSimpleMenu(void)
{
    toggle_rx(false);
    SYSTEM_DelayMs(180);
    while (1) {
        char val[16];
        format_menu_value(gRadio.menu_idx, val, sizeof(val));

        memset(gFrameBuffer, 0, sizeof(gFrameBuffer));
        draw_line_small("MENU (1-9)", 0, true);
        draw_line_small(SIMPLE_MENU_NAMES[gRadio.menu_idx % 9], 2, true);
        draw_line_small(val, 4, true);
        draw_line_small("UP/DN:ITEM  */M:VAL", 6, true);
        ST7565_BlitFullScreen();

        KEY_Code_t k = KEYBOARD_Poll();
        if (k == KEY_EXIT) {
            SYSTEM_DelayMs(180);
            return;
        } else if (k == KEY_UP) {
            gRadio.menu_idx = (uint8_t)((gRadio.menu_idx + 8u) % 9u);
            SYSTEM_DelayMs(150);
        } else if (k == KEY_DOWN) {
            gRadio.menu_idx = (uint8_t)((gRadio.menu_idx + 1u) % 9u);
            SYSTEM_DelayMs(150);
        } else if (k == KEY_STAR || k == KEY_1) {
            SimpleMenu_Adjust(gRadio.menu_idx, -1);
            SYSTEM_DelayMs(150);
        } else if (k == KEY_F || k == KEY_7 || k == KEY_MENU) {
            SimpleMenu_Adjust(gRadio.menu_idx, 1);
            SYSTEM_DelayMs(150);
        }
        SYSTEM_DelayMs(20);
    }
}

static void run_native_tx(void)
{
    uint32_t txf = gRadio.tx_freq_10hz ? gRadio.tx_freq_10hz : gRadio.freq_10hz;
    if (txf < 1800000u || txf > 130000000u || (txf >= 63000000u && txf <= 84000000u)) {
        return;
    }

    toggle_rx(false);

    uint8_t use_dsb = (gRadio.mod != MOD_FM && gRadio.tx_policy == TX_POLICY_DSB_EXP) ? 1u : 0u;
    uint8_t bias    = PWR_BIAS_TABLE[gRadio.pwr_idx % 3];

    sync_to_native_vfo();
    if (is_native_vhf_uhf_tx(txf)) {
        FUNCTION_Select(FUNCTION_TRANSMIT);
        RADIO_SetTxParameters();
        if (use_dsb) {
            bk4819_enter_dsb_tx(gCurrentVfo->TXP_CalculatedSetting, txf);
        }
    } else {
        FUNCTION_Select(FUNCTION_TRANSMIT);
        RADIO_SetTxParameters();
        BK4819_SelectFilter(txf);
        BK4819_SetFrequency(txf);
        BK4819_PrepareTransmit();
        BK4819_ExitTxMute();
        BK4819_TxOn_Beep();
        us8ita_apply_bw(use_dsb, gRadio.fm_bw_idx, 1200u);
        uint16_t reg40 = BK4819_ReadRegister((BK4819_REGISTER_t)0x40);
        if ((reg40 & 0x0FFFu) == 0u) {
            BK4819_WriteRegister((BK4819_REGISTER_t)0x40, (uint16_t)((reg40 & 0xE000u) | 0x14D6u));
        }
        BK4819_ToggleGpioOut(BK4819_GPIO1_PIN29_PA_ENABLE, true);
        BK4819_ToggleGpioOut(BK4819_GPIO5_PIN1_RED, true);
        if (use_dsb) {
            bk4819_enter_dsb_tx(bias, txf);
        } else {
            BK4819_SetupPowerAmplifier(bias, txf);
        }
    }
    draw_tx_overlay(gRadio.mod, use_dsb != 0);

    while (is_ptt_pressed() || us8ita_vox_should_trigger(gRadio.vox_level, &s_vox_hold)) {
        if (use_dsb) {
            bk4819_dsb_envelope_step(txf);
        }
        SYSTEM_DelayMs(10);
    }

    if (use_dsb) {
        bk4819_restore_normal_tx(txf);
    }
    BK4819_ToggleGpioOut(BK4819_GPIO5_PIN1_RED, false);
    BK4819_ToggleGpioOut(BK4819_GPIO1_PIN29_PA_ENABLE, false);
    BK4819_SetupPowerAmplifier(0, 0);
    FUNCTION_Select(FUNCTION_FOREGROUND);
    sync_to_native_vfo();
}

void US8ITA_RunSpectrum(void)
{
    if (gRadio.show_preset) {
        const Us8itaPreset_t *pr = &US8ITA_PRESETS[gRadio.preset_idx % US8ITA_PRESET_COUNT];
        gRadio.freq_10hz    = pr->rx_10hz;
        gRadio.tx_freq_10hz = pr->tx_10hz;
        gRadio.mod          = pr->mod;
    } else if (gCurrentVfo && gCurrentVfo->pRX && gCurrentVfo->pRX->Frequency >= 1800000u) {
        gRadio.freq_10hz    = gCurrentVfo->pRX->Frequency;
        gRadio.tx_freq_10hz = (gCurrentVfo->pTX && gCurrentVfo->pTX->Frequency >= 1800000u)
                                ? gCurrentVfo->pTX->Frequency
                                : gRadio.freq_10hz;
    }
    if (gCurrentVfo) {
        gRadio.pwr_idx = gCurrentVfo->OUTPUT_POWER % 3;
    }
    gRadio.sql_level = gEeprom.SQUELCH_LEVEL % 10;

    uint8_t  peak_idx    = SPEC_BINS / 2u;
    uint8_t  hold_ticks  = 0;
    bool     listening   = false;
    uint32_t listen_freq = gRadio.freq_10hz;

    memset(rssiHistory, 0, sizeof(rssiHistory));
    s_rx_is_open = false;
    s_lock_thr   = 0u;
    sync_to_native_vfo();
    toggle_rx(false);
    SYSTEM_DelayMs(120);

    while (1) {
        uint32_t f_start = 0;
        uint32_t f_end   = 0;
        us8ita_get_spectrum_bounds(
            gRadio.spec_mode,
            gRadio.band_idx,
            gRadio.freq_10hz,
            gRadio.span_idx,
            &f_start,
            &f_end
        );
        if (f_end <= f_start) {
            f_end = f_start + 50000u;
        }

        uint16_t active_rssi = 0;

        if (listening) {
            active_rssi = GetRssi();
            rssiHistory[peak_idx] = active_rssi;
            if (is_auto_squelch_open(active_rssi)) {
                hold_ticks = 4;
            } else if (hold_ticks > 0) {
                hold_ticks--;
            } else {
                rssiHistory[peak_idx] = rssiMin;
                s_lock_thr = 0u;
                listening = false;
                toggle_rx(false);
            }
        } else {
            toggle_rx(false);
            uint32_t span      = f_end - f_start;
            uint16_t peak_rssi = 0;
            uint16_t sweep_min = 0xFFFFu;
            uint32_t peak_freq = gRadio.freq_10hz;
            uint8_t  best_i    = SPEC_BINS / 2u;

            for (uint8_t i = 0; i < SPEC_BINS; i++) {
                uint32_t f = f_start + ((span * i) / (SPEC_BINS - 1u));
                SetF(f);
                uint16_t rssi = GetRssi();
                rssiHistory[i] = rssi;
                if (rssi < sweep_min) {
                    sweep_min = rssi;
                }
                if (rssi > peak_rssi) {
                    peak_rssi = rssi;
                    peak_freq = f;
                    best_i    = i;
                }
            }

            if (sweep_min < 0xFFFFu) {
                rssiMin = (sweep_min > 2u) ? (uint16_t)(sweep_min - 2u) : 0u;
            }
            rssiMax = (peak_rssi > (uint16_t)(rssiMin + 12u))
                ? (uint16_t)(peak_rssi + 2u)
                : (uint16_t)(rssiMin + 12u);

            peak_idx    = best_i;
            active_rssi = peak_rssi;

            if (is_peak_above_sql(peak_rssi, false)) {
                uint16_t thr  = sql_threshold_rssi();
                uint32_t step = STEP_TABLE_10HZ[gRadio.step_idx % 7];
                uint32_t tuned = (gRadio.sql_level == 0)
                    ? gRadio.freq_10hz
                    : fine_tune_peak(peak_freq, step);
                listen_freq = tuned;
                if (!gRadio.show_preset) {
                    gRadio.tx_freq_10hz = tuned;
                }
                SetF(listen_freq);
                active_rssi           = GetRssi();
                rssiHistory[peak_idx] = active_rssi;
                s_lock_thr            = (uint16_t)(((uint32_t)thr + (uint32_t)active_rssi) / 2u);
                if (is_auto_squelch_open(active_rssi)) {
                    listening  = true;
                    hold_ticks = 4;
                    toggle_rx(true);
                } else {
                    rssiHistory[peak_idx] = rssiMin;
                    s_lock_thr = 0u;
                    SetF(gRadio.freq_10hz);
                }
            } else {
                SetF(gRadio.freq_10hz);
            }
        }

        memset(gFrameBuffer, 0, sizeof(gFrameBuffer));

        char top[24];
        const char *tag;
        if (listening) {
            tag = "RX";
        } else if (gRadio.show_preset) {
            tag = US8ITA_PRESETS[gRadio.preset_idx % US8ITA_PRESET_COUNT].name;
        } else {
            tag = "CTR";
        }
        snprintf(top, sizeof(top), "%s %s +-%s %c",
                 tag,
                 MOD_NAMES[gRadio.mod % 3],
                 SPAN_LABELS[gRadio.span_idx % 5],
                 PWR_CHAR[gRadio.pwr_idx % 3]);
        draw_line_small(top, 0, false);

        uint32_t shown_f = listening ? listen_freq : gRadio.freq_10hz;
        char mid[24];
        char sm[14];
        format_s_meter(active_rssi, sm, sizeof(sm));
        uint32_t mhz = shown_f / 100000u;
        uint32_t khz = (shown_f % 100000u) / 100u;
        snprintf(mid, sizeof(mid), "%lu.%03lu %s", (unsigned long)mhz, (unsigned long)khz, sm);
        draw_line_small(mid, 1, false);

        draw_s_meter_bar(active_rssi);
        DrawSpectrum();
        draw_sql_line();

        uint8_t px = (uint8_t)(peak_idx * 2u);
        set_pixel(px, 21);
        if (px > 0u) {
            set_pixel((uint8_t)(px - 1u), 20);
        }
        if (px < 127u) {
            set_pixel((uint8_t)(px + 1u), 20);
        }

        ST7565_BlitFullScreen();

        if (is_ptt_pressed() || us8ita_vox_should_trigger(gRadio.vox_level, &s_vox_hold)) {
            listening  = false;
            s_lock_thr = 0u;
            run_native_tx();
            continue;
        }

        KEY_Code_t k = KEYBOARD_Poll();
        if (k == KEY_F) {
            listening  = false;
            s_lock_thr = 0u;
            if (run_direct_freq_input()) {
                listen_freq = gRadio.freq_10hz;
            }
        } else if (k == KEY_1) {
            if (gRadio.sql_level < 9u) {
                gRadio.sql_level++;
            }
            gEeprom.SQUELCH_LEVEL = gRadio.sql_level;
            s_lock_thr = 0u;
            listening  = false;
            toggle_rx(false);
            SYSTEM_DelayMs(130);
        } else if (k == KEY_7) {
            if (gRadio.sql_level > 0u) {
                gRadio.sql_level--;
            }
            gEeprom.SQUELCH_LEVEL = gRadio.sql_level;
            s_lock_thr = 0u;
            listening  = false;
            toggle_rx(false);
            SYSTEM_DelayMs(130);
        } else if (k == KEY_5) {
            gRadio.pwr_idx = (uint8_t)((gRadio.pwr_idx + 1u) % 3u);
            bool was_open = s_rx_is_open;
            s_rx_is_open = false;
            sync_to_native_vfo();
            if (was_open) {
                toggle_rx(true);
            }
            SYSTEM_DelayMs(150);
        } else if (k == KEY_0) {
            gRadio.mod = (uint8_t)((gRadio.mod + 1u) % 3u);
            bool was_open = s_rx_is_open;
            s_rx_is_open = false;
            sync_to_native_vfo();
            if (was_open) {
                toggle_rx(true);
            }
            SYSTEM_DelayMs(150);
        } else if (k == KEY_4) {
            if (gRadio.span_idx > 0u) {
                gRadio.span_idx--;
            }
            gRadio.spec_mode   = SPEC_MODE_CENTER;
            gRadio.show_preset = 0;
            listening          = false;
            s_lock_thr         = 0u;
            toggle_rx(false);
            SYSTEM_DelayMs(140);
        } else if (k == KEY_6) {
            if (gRadio.span_idx < 4u) {
                gRadio.span_idx++;
            }
            gRadio.spec_mode   = SPEC_MODE_CENTER;
            gRadio.show_preset = 0;
            listening          = false;
            s_lock_thr         = 0u;
            toggle_rx(false);
            SYSTEM_DelayMs(140);
        } else if (k == KEY_MENU) {
            listening  = false;
            s_lock_thr = 0u;
            US8ITA_RunSimpleMenu();
        } else if (k == KEY_UP) {
            uint32_t st = STEP_TABLE_10HZ[gRadio.step_idx % 7];
            if (gRadio.freq_10hz + st <= 130000000u) {
                gRadio.freq_10hz += st;
            }
            gRadio.tx_freq_10hz = gRadio.freq_10hz;
            listen_freq         = gRadio.freq_10hz;
            gRadio.spec_mode    = SPEC_MODE_CENTER;
            gRadio.show_preset  = 0;
            listening           = false;
            s_lock_thr          = 0u;
            toggle_rx(false);
            sync_to_native_vfo();
            SYSTEM_DelayMs(60);
        } else if (k == KEY_DOWN) {
            uint32_t st = STEP_TABLE_10HZ[gRadio.step_idx % 7];
            if (gRadio.freq_10hz > 1800000u + st) {
                gRadio.freq_10hz -= st;
            }
            gRadio.tx_freq_10hz = gRadio.freq_10hz;
            listen_freq         = gRadio.freq_10hz;
            gRadio.spec_mode    = SPEC_MODE_CENTER;
            gRadio.show_preset  = 0;
            listening           = false;
            s_lock_thr          = 0u;
            toggle_rx(false);
            sync_to_native_vfo();
            SYSTEM_DelayMs(60);
        } else if (k == KEY_EXIT) {
            toggle_rx(false);
            sync_to_native_vfo();
            SYSTEM_DelayMs(180);
            return;
        } else if (k == KEY_SIDE1) {
            GPIO_FlipBit(&GPIOC->DATA, GPIOC_PIN_FLASHLIGHT);
            SYSTEM_DelayMs(180);
        } else if (k == KEY_SIDE2) {
            gRadio.preset_idx   = (uint8_t)((gRadio.preset_idx + 1u) % US8ITA_PRESET_COUNT);
            gRadio.freq_10hz    = US8ITA_PRESETS[gRadio.preset_idx].rx_10hz;
            gRadio.tx_freq_10hz = US8ITA_PRESETS[gRadio.preset_idx].tx_10hz;
            gRadio.mod          = US8ITA_PRESETS[gRadio.preset_idx].mod;
            listen_freq         = gRadio.freq_10hz;
            gRadio.spec_mode    = SPEC_MODE_CENTER;
            gRadio.show_preset  = 1;
            listening           = false;
            s_lock_thr          = 0u;
            toggle_rx(false);
            sync_to_native_vfo();
            SYSTEM_DelayMs(160);
        }
        SYSTEM_DelayMs(listening ? 30 : 10);
    }
}
