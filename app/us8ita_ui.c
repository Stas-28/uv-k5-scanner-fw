#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include "external/printf/printf.h"
#include "bsp/dp32g030/gpio.h"
#include "driver/bk1080.h"
#include "driver/bk4819.h"
#include "driver/gpio.h"
#include "driver/keyboard.h"
#include "driver/st7565.h"
#include "driver/system.h"
#include "ui/helper.h"
#include "us8ita_pack.h"

typedef struct {
    uint8_t  band_idx;     // 0..8 (CB 27 .. PMR446)
    uint8_t  preset_idx;   // 0..24 (SATCOM, вызывные, МКС, авиа, морской, LPD/PMR)
    uint8_t  show_preset;  // 1 = показывать имя канала в верхней строке
    uint8_t  mod;          // MOD_FM / MOD_AM / MOD_USB
    uint8_t  step_idx;     // 0..6
    uint8_t  fm_bw_idx;    // 0: 25K, 1: 12.5, 2: 6.25 (для DSB всегда ±3 кГц = 6.0K)
    uint8_t  sql_level;    // 0..9
    uint8_t  vox_level;    // 0 = OFF, 1..10
    uint8_t  scan_active;  // 0 = стоп, 1 = автопоиск
    uint8_t  tx_policy;    // TX_POLICY_DSB_EXP (0, по умолчанию) или TX_POLICY_AUTO_FM (1)
    uint8_t  pwr_idx;      // 0 = LOW, 1 = MID, 2 = HIGH
    uint8_t  spec_mode;    // SPEC_MODE_BAND (0) или SPEC_MODE_CENTER (1)
    uint8_t  span_idx;     // 0..4 (±250 кГц .. ±5.0 МГц)
    uint8_t  menu_idx;     // 0..8
    uint32_t freq_10hz;    // Текущая частота RX (и центр панорамы в режиме CENTER)
    uint32_t tx_freq_10hz; // Частота TX (равна freq_10hz или со сдвигом для SATCOM)
} SimpleRadioState_t;

static const uint16_t STEP_TABLE_10HZ[7] = { 250, 500, 625, 833, 1000, 1250, 2500 };

static const uint8_t PWR_BIAS_TABLE[3] = { 42, 85, 135 };
static const char *const PWR_NAMES[3]  = { "LOW", "MID", "HIGH" };
static const char PWR_CHAR[3]          = { 'L', 'M', 'H' };

static const char *const MOD_NAMES[3] = { "FM", "AM", "USB" };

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
    .band_idx     = 4,
    .preset_idx   = 0,
    .show_preset  = 1,
    .mod          = MOD_FM,
    .step_idx     = 6,
    .fm_bw_idx    = FM_BW_25K,
    .sql_level    = 2,
    .vox_level    = US8ITA_VOX_OFF,
    .scan_active  = 0,
    .tx_policy    = TX_POLICY_DSB_EXP,
    .pwr_idx      = 2,
    .spec_mode    = SPEC_MODE_CENTER,
    .span_idx     = 1,
    .menu_idx     = 0,
    .freq_10hz    = 25555000,
    .tx_freq_10hz = 29655000
};

static uint16_t s_vox_hold = 0;
static uint8_t  s_spec_bars[64];
static uint16_t s_fm_bc_100khz = 1000; // 100.0 МГц по умолчанию для вещательного FM-радио

// Компактный вывод одной строки (ширина символа 6 px, максимум 20 символов без переноса)
static void draw_line_small(const char *text, uint8_t line, bool centered)
{
    char clipped[21];
    strncpy(clipped, text, 20);
    clipped[20] = '\0';
    UI_PrintString(clipped, 0, 127, line, 6, centered);
}

// Боковая кнопка PTT подключена напрямую к GPIOC_PIN_PTT (активный уровень LOW)
static bool is_ptt_pressed(void)
{
    return !GPIO_CheckBit(&GPIOC->DATA, GPIOC_PIN_PTT);
}

bool SimpleRadio_IsTxAllowed(uint32_t freq_10hz)
{
    if (freq_10hz < 1800000u || freq_10hz > 130000000u) {
        return false;
    }
    if (freq_10hz >= 63000000u && freq_10hz <= 84000000u) {
        return false;
    }
    return true;
}

static int16_t rssi_to_dbm(uint16_t rssi)
{
    return (int16_t)(rssi / 2u) - 160;
}

// S-метр IARU R1 для УКВ (S9 = -93 dBm, шаг 6 дБ; выше S9 шаг 10 дБ)
static void format_s_meter(uint16_t rssi, char *out, size_t len)
{
    int16_t dbm = rssi_to_dbm(rssi);
    if (dbm < -93) {
        int16_t s = 9 + (dbm + 93) / 6;
        if (s < 0) {
            s = 0;
        }
        snprintf(out, len, "S%d %d", (int)s, (int)dbm);
    } else {
        int16_t over = ((dbm + 93) / 10) * 10;
        if (over > 60) {
            over = 60;
        }
        if (over == 0) {
            snprintf(out, len, "S9 %d", (int)dbm);
        } else {
            snprintf(out, len, "S9+%d", (int)over);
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
        set_pixel(x, 22);
        set_pixel(x, 23);
    }
    for (uint8_t s = 1; s <= 9; s++) {
        int16_t s_dbm = -141 + (int16_t)(s - 1u) * 6;
        uint8_t tx = (uint8_t)(2 + ((s_dbm + 141) * 124) / 108);
        set_pixel(tx, 24);
    }
}

static void draw_tx_overlay(bool is_dsb)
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
    snprintf(line, sizeof(line), "%s %s",
             is_dsb ? "TX DSB 6K" : "TX FM",
             PWR_NAMES[gRadio.pwr_idx % 3]);
    draw_line_small(line, 3, true);
    snprintf(line, sizeof(line), "%lu.%03lu MHz", (unsigned long)mhz, (unsigned long)khz);
    draw_line_small(line, 5, true);
    ST7565_BlitFullScreen();
}

static void apply_rx_state(void)
{
    uint8_t is_dsb = (gRadio.mod != MOD_FM && gRadio.tx_policy == TX_POLICY_DSB_EXP) ? 1u : 0u;
    BK4819_SetFrequency(gRadio.freq_10hz);
    us8ita_apply_bw(is_dsb, gRadio.fm_bw_idx, 1200u);
    BK4819_RX_TurnOn();
}

// Режим вещательного FM-радио (BK1080) по нижней боковой кнопке SIDE 2
static void run_broadcast_fm_radio(void)
{
    BK1080_Init(s_fm_bc_100khz, true);
    GPIO_SetBit(&GPIOC->DATA, GPIOC_PIN_AUDIO_PATH);
    SYSTEM_DelayMs(200);

    while (1) {
        char buf[24];
        memset(gFrameBuffer, 0, sizeof(gFrameBuffer));
        draw_line_small("FM RADIO 87.5-108", 0, true);
        snprintf(buf, sizeof(buf), "%u.%u MHz",
                 (unsigned)(s_fm_bc_100khz / 10u),
                 (unsigned)(s_fm_bc_100khz % 10u));
        draw_line_small(buf, 3, true);
        draw_line_small("UP/DN:TUNE EXIT:BACK", 6, true);
        ST7565_BlitFullScreen();

        if (is_ptt_pressed()) {
            break;
        }
        KEY_Code_t k = KEYBOARD_Poll();
        if (k == KEY_EXIT || k == KEY_SIDE2) {
            break;
        } else if (k == KEY_UP) {
            s_fm_bc_100khz = (s_fm_bc_100khz < 1080u) ? (uint16_t)(s_fm_bc_100khz + 1u) : 875u;
            BK1080_SetFrequency(s_fm_bc_100khz);
            SYSTEM_DelayMs(120);
        } else if (k == KEY_DOWN) {
            s_fm_bc_100khz = (s_fm_bc_100khz > 875u) ? (uint16_t)(s_fm_bc_100khz - 1u) : 1080u;
            BK1080_SetFrequency(s_fm_bc_100khz);
            SYSTEM_DelayMs(120);
        }
        SYSTEM_DelayMs(20);
    }

    BK1080_Init(0, false);
    GPIO_ClearBit(&GPIOC->DATA, GPIOC_PIN_AUDIO_PATH);
    apply_rx_state();
    SYSTEM_DelayMs(200);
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
    case 1: // MOD: FM -> AM -> USB
        gRadio.mod = (uint8_t)((gRadio.mod + 3 + delta) % 3);
        break;
    case 2: // STEP
        gRadio.step_idx = (uint8_t)((gRadio.step_idx + 7 + delta) % 7);
        break;
    case 3: // BW: переключается только для FM; для DSB фиксировано ±3 кГц (6.0K)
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
    case 7: // TX MODE: DSB EXP <-> AUTO FM
        gRadio.tx_policy ^= 1u;
        break;
    case 8: // PWR: LOW / MID / HIGH
        gRadio.pwr_idx = (uint8_t)((gRadio.pwr_idx + 3 + delta) % 3);
        break;
    }
    apply_rx_state();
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
        snprintf(buf, len, "%s", gRadio.tx_policy == TX_POLICY_DSB_EXP ? "DSB 6K" : "AUTO FM");
        break;
    default:
        snprintf(buf, len, "%s", PWR_NAMES[gRadio.pwr_idx % 3]);
        break;
    }
}

void US8ITA_RunSimpleMenu(void)
{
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

static void run_tx_session(void)
{
    uint32_t txf = gRadio.tx_freq_10hz ? gRadio.tx_freq_10hz : gRadio.freq_10hz;
    if (!SimpleRadio_IsTxAllowed(txf)) {
        return;
    }

    GPIO_ClearBit(&GPIOC->DATA, GPIOC_PIN_AUDIO_PATH);

    uint8_t bias    = PWR_BIAS_TABLE[gRadio.pwr_idx % 3];
    uint8_t use_dsb = 0;
    us8ita_resolve_tx_mod(gRadio.mod, gRadio.tx_policy, &use_dsb);
    BK4819_SetFrequency(txf);
    us8ita_apply_bw(use_dsb, gRadio.fm_bw_idx, 1200u);
    BK4819_PrepareTransmit();
    BK4819_ToggleGpioOut(BK4819_GPIO1_PIN29_PA_ENABLE, true);
    if (use_dsb) {
        bk4819_enter_dsb_tx(bias, txf);
    } else {
        BK4819_SetupPowerAmplifier(bias, txf);
    }
    draw_tx_overlay(use_dsb != 0);

    while (is_ptt_pressed() || us8ita_vox_should_trigger(gRadio.vox_level, &s_vox_hold)) {
        if (use_dsb) {
            bk4819_dsb_envelope_step(txf);
        }
        SYSTEM_DelayMs(10);
    }

    if (use_dsb) {
        bk4819_restore_normal_tx(txf);
    }
    BK4819_ToggleGpioOut(BK4819_GPIO1_PIN29_PA_ENABLE, false);
    BK4819_SetupPowerAmplifier(0, 0);
    apply_rx_state();
}

void US8ITA_RunSpectrum(void)
{
    uint32_t digits_khz = 0;
    uint8_t  digit_cnt  = 0;
    uint8_t  frame_cnt  = 0;
    apply_rx_state();
    SYSTEM_DelayMs(150);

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

        if ((frame_cnt & 3u) == 0u) {
            bool audio_was_on = GPIO_CheckBit(&GPIOC->DATA, GPIOC_PIN_AUDIO_PATH);
            GPIO_ClearBit(&GPIOC->DATA, GPIOC_PIN_AUDIO_PATH);
            uint32_t span = f_end - f_start;
            for (uint8_t i = 0; i < 64; i++) {
                uint32_t f = f_start + ((span * i) / 63u);
                BK4819_SetFrequency(f);
                SYSTEM_DelayMs(1);
                uint16_t rssi = BK4819_GetRSSI();
                uint8_t h = (rssi > 40u) ? (uint8_t)((rssi - 40u) / 4u) : 1u;
                if (h > 36u) {
                    h = 36u;
                }
                s_spec_bars[i] = h;
            }
            BK4819_SetFrequency(gRadio.freq_10hz);
            SYSTEM_DelayMs(2);
            if (audio_was_on) {
                GPIO_SetBit(&GPIOC->DATA, GPIOC_PIN_AUDIO_PATH);
            }
        }
        frame_cnt++;

        uint16_t center_rssi = BK4819_GetRSSI();

        uint16_t sql_thr = (gRadio.sql_level == 0) ? 0u : (uint16_t)(55u + gRadio.sql_level * 14u);
        if (center_rssi >= sql_thr) {
            GPIO_SetBit(&GPIOC->DATA, GPIOC_PIN_AUDIO_PATH);
        } else {
            GPIO_ClearBit(&GPIOC->DATA, GPIOC_PIN_AUDIO_PATH);
        }

        if (gRadio.scan_active && center_rssi < sql_thr) {
            gRadio.freq_10hz += STEP_TABLE_10HZ[gRadio.step_idx % 7];
            if (gRadio.freq_10hz > f_end) {
                gRadio.freq_10hz = f_start;
            }
            gRadio.tx_freq_10hz = gRadio.freq_10hz;
            gRadio.show_preset  = 0;
            BK4819_SetFrequency(gRadio.freq_10hz);
        }

        uint8_t is_dsb = (gRadio.mod != MOD_FM && gRadio.tx_policy == TX_POLICY_DSB_EXP) ? 1u : 0u;
        memset(gFrameBuffer, 0, sizeof(gFrameBuffer));

        // Строка 0: имя сохранённого канала (EXIT) или диапазон + модуляция + полоса + мощность
        char top[24];
        const char *tag;
        if (gRadio.show_preset) {
            tag = US8ITA_PRESETS[gRadio.preset_idx % US8ITA_PRESET_COUNT].name;
        } else if (gRadio.spec_mode == SPEC_MODE_BAND) {
            tag = US8ITA_BANDS[gRadio.band_idx % US8ITA_BAND_COUNT].label;
        } else {
            tag = "CTR";
        }
        snprintf(top, sizeof(top), "%s %s %s %c",
                 tag,
                 MOD_NAMES[gRadio.mod % 3],
                 us8ita_get_bw_label(is_dsb, gRadio.fm_bw_idx),
                 PWR_CHAR[gRadio.pwr_idx % 3]);
        draw_line_small(top, 0, false);

        // Строка 1 (с отступом в 2 страницы от строки 0): частота + S-метр IARU R1
        char mid[24];
        if (digit_cnt > 0) {
            snprintf(mid, sizeof(mid), "IN:%lu kHz M=OK", (unsigned long)digits_khz);
        } else {
            char sm[12];
            format_s_meter(center_rssi, sm, sizeof(sm));
            uint32_t mhz = gRadio.freq_10hz / 100000u;
            uint32_t khz = (gRadio.freq_10hz % 100000u) / 100u;
            snprintf(mid, sizeof(mid), "%lu.%03lu %s", (unsigned long)mhz, (unsigned long)khz, sm);
        }
        draw_line_small(mid, 1, false);

        draw_s_meter_bar(center_rssi);

        for (uint8_t y = 26; y < 62; y += 3) {
            set_pixel(64, y);
        }

        for (uint8_t i = 0; i < 64; i++) {
            uint8_t h = s_spec_bars[i];
            uint8_t x = (uint8_t)(i * 2u);
            for (uint8_t y = (uint8_t)(62u - h); y < 62u; y++) {
                set_pixel(x, y);
            }
        }
        ST7565_BlitFullScreen();

        if (is_ptt_pressed() || us8ita_vox_should_trigger(gRadio.vox_level, &s_vox_hold)) {
            run_tx_session();
            continue;
        }

        KEY_Code_t k = KEYBOARD_Poll();
        if (k >= KEY_0 && k <= KEY_9) {
            if (digit_cnt < 7) {
                digits_khz = digits_khz * 10u + (uint32_t)(k - KEY_0);
                digit_cnt++;
            }
            SYSTEM_DelayMs(150);
        } else if (k == KEY_MENU && digit_cnt > 0) {
            uint32_t new_f = digits_khz * 100u;
            if (new_f >= 1800000u && new_f <= 130000000u) {
                gRadio.freq_10hz    = new_f;
                gRadio.tx_freq_10hz = new_f;
                gRadio.spec_mode    = SPEC_MODE_CENTER;
                gRadio.show_preset  = 0;
                gRadio.scan_active  = 0;
                BK4819_SetFrequency(gRadio.freq_10hz);
            }
            digits_khz = 0;
            digit_cnt  = 0;
            SYSTEM_DelayMs(160);
        } else if (k == KEY_STAR) {
            if (digit_cnt > 0) {
                digits_khz = 0;
                digit_cnt  = 0;
            } else {
                gRadio.span_idx    = (uint8_t)((gRadio.span_idx + 1u) % 5u);
                gRadio.spec_mode   = SPEC_MODE_CENTER;
                gRadio.show_preset = 0;
            }
            SYSTEM_DelayMs(150);
        } else if (k == KEY_EXIT) {
            gRadio.preset_idx   = (uint8_t)((gRadio.preset_idx + 1u) % US8ITA_PRESET_COUNT);
            gRadio.freq_10hz    = US8ITA_PRESETS[gRadio.preset_idx].rx_10hz;
            gRadio.tx_freq_10hz = US8ITA_PRESETS[gRadio.preset_idx].tx_10hz;
            gRadio.mod          = US8ITA_PRESETS[gRadio.preset_idx].mod;
            gRadio.spec_mode    = SPEC_MODE_CENTER;
            gRadio.show_preset  = 1;
            gRadio.scan_active  = 0;
            BK4819_SetFrequency(gRadio.freq_10hz);
            SYSTEM_DelayMs(160);
        } else if (k == KEY_UP) {
            uint32_t st = STEP_TABLE_10HZ[gRadio.step_idx % 7];
            if (gRadio.freq_10hz + st <= 130000000u) {
                gRadio.freq_10hz += st;
            }
            gRadio.tx_freq_10hz = gRadio.freq_10hz;
            gRadio.spec_mode    = SPEC_MODE_CENTER;
            gRadio.show_preset  = 0;
            BK4819_SetFrequency(gRadio.freq_10hz);
            SYSTEM_DelayMs(100);
        } else if (k == KEY_DOWN) {
            uint32_t st = STEP_TABLE_10HZ[gRadio.step_idx % 7];
            if (gRadio.freq_10hz > 1800000u + st) {
                gRadio.freq_10hz -= st;
            }
            gRadio.tx_freq_10hz = gRadio.freq_10hz;
            gRadio.spec_mode    = SPEC_MODE_CENTER;
            gRadio.show_preset  = 0;
            BK4819_SetFrequency(gRadio.freq_10hz);
            SYSTEM_DelayMs(100);
        } else if (k == KEY_SIDE1) {
            GPIO_FlipBit(&GPIOC->DATA, GPIOC_PIN_FLASHLIGHT);
            SYSTEM_DelayMs(180);
        } else if (k == KEY_SIDE2) {
            run_broadcast_fm_radio();
        } else if (k == KEY_F) {
            US8ITA_RunSimpleMenu();
        }
        SYSTEM_DelayMs(20);
    }
}
