#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include "external/printf/printf.h"
#include "bsp/dp32g030/gpio.h"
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
    uint8_t  mod;          // MOD_FM / MOD_AM / MOD_USB
    uint8_t  step_idx;     // 0..6
    uint8_t  fm_bw_idx;    // 0: 25K, 1: 12.5, 2: 6.25 (для DSB всегда ±3 кГц = 6.0K)
    uint8_t  sql_level;    // 0..9
    uint8_t  vox_level;    // 0 = OFF, 1..10
    uint8_t  scan_active;  // 0 = стоп, 1 = автопоиск
    uint8_t  tx_policy;    // TX_POLICY_DSB_EXP (0, по умолчанию) или TX_POLICY_AUTO_FM (1)
    uint8_t  spec_mode;    // SPEC_MODE_BAND (0) или SPEC_MODE_CENTER (1)
    uint8_t  span_idx;     // 0..4 (±250 кГц .. ±5.0 МГц)
    uint8_t  menu_idx;     // 0..7
    uint32_t freq_10hz;    // Текущая частота RX (и центр панорамы в режиме CENTER)
    uint32_t tx_freq_10hz; // Частота TX (равна freq_10hz или со сдвигом для SATCOM)
} SimpleRadioState_t;

static const uint16_t STEP_TABLE_10HZ[7] = { 250, 500, 625, 833, 1000, 1250, 2500 };

static const char *const MOD_NAMES[3] = { "FM", "AM", "USB" };

static const char *const SIMPLE_MENU_NAMES[8] = {
    "1 BAND",
    "2 MOD",
    "3 STEP",
    "4 BW",
    "5 SQL",
    "6 VOX",
    "7 SCAN",
    "8 TX MODE"
};

SimpleRadioState_t gRadio = {
    .band_idx     = 4,
    .preset_idx   = 0,
    .mod          = MOD_FM,
    .step_idx     = 6,
    .fm_bw_idx    = FM_BW_25K,
    .sql_level    = 2,
    .vox_level    = US8ITA_VOX_OFF,
    .scan_active  = 0,
    .tx_policy    = TX_POLICY_DSB_EXP,
    .spec_mode    = SPEC_MODE_CENTER,
    .span_idx     = 1,
    .menu_idx     = 0,
    .freq_10hz    = 25555000,
    .tx_freq_10hz = 29655000
};

static uint16_t s_vox_hold = 0;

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

// Перевод сырого RSSI BK4819 (шаг 0.5 дБ) в дБм
static int16_t rssi_to_dbm(uint16_t rssi)
{
    return (int16_t)(rssi / 2u) - 160;
}

// S-метр IARU Region 1 для УКВ (S9 = -93 dBm, шаг 6 дБ; выше S9 шаг 10 дБ)
static void format_s_meter(uint16_t rssi, char *out, size_t len)
{
    int16_t dbm = rssi_to_dbm(rssi);
    if (dbm < -93) {
        int16_t s = 9 + (dbm + 93) / 6;
        if (s < 0) {
            s = 0;
        }
        snprintf(out, len, "S%d %ddBm", (int)s, (int)dbm);
    } else {
        int16_t over = ((dbm + 93) / 10) * 10;
        if (over > 60) {
            over = 60;
        }
        if (over == 0) {
            snprintf(out, len, "S9 %ddBm", (int)dbm);
        } else {
            snprintf(out, len, "S9+%d %ddBm", (int)over, (int)dbm);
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
        set_pixel(x, 16);
        set_pixel(x, 17);
    }
    for (uint8_t s = 1; s <= 9; s++) {
        int16_t s_dbm = -141 + (int16_t)(s - 1u) * 6;
        uint8_t tx = (uint8_t)(2 + ((s_dbm + 141) * 124) / 108);
        set_pixel(tx, 18);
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
    UI_PrintString(is_dsb ? "TX DSB 6K" : "TX FM", 0, 127, 3, 10, true);
    snprintf(line, sizeof(line), "%lu.%03lu MHz", (unsigned long)mhz, (unsigned long)khz);
    UI_PrintString(line, 0, 127, 5, 10, true);
    ST7565_BlitFullScreen();
}

static void apply_rx_state(void)
{
    uint8_t is_dsb = (gRadio.mod != MOD_FM && gRadio.tx_policy == TX_POLICY_DSB_EXP) ? 1u : 0u;
    BK4819_SetFrequency(gRadio.freq_10hz);
    us8ita_apply_bw(is_dsb, gRadio.fm_bw_idx, 1200u);
    BK4819_RX_TurnOn();
}

void SimpleMenu_Adjust(uint8_t item_idx, int8_t delta)
{
    switch (item_idx % 8) {
    case 0: // BAND
        gRadio.band_idx     = (uint8_t)((gRadio.band_idx + US8ITA_BAND_COUNT + delta) % US8ITA_BAND_COUNT);
        gRadio.freq_10hz    = US8ITA_BANDS[gRadio.band_idx].start_10hz;
        gRadio.tx_freq_10hz = gRadio.freq_10hz;
        gRadio.mod          = US8ITA_BANDS[gRadio.band_idx].default_mod;
        gRadio.spec_mode    = SPEC_MODE_BAND;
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
    }
    apply_rx_state();
}

static void format_menu_value(uint8_t idx, char *buf, size_t len)
{
    uint8_t is_dsb = (gRadio.mod != MOD_FM && gRadio.tx_policy == TX_POLICY_DSB_EXP) ? 1u : 0u;
    switch (idx % 8) {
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
    default:
        snprintf(buf, len, "%s", gRadio.tx_policy == TX_POLICY_DSB_EXP ? "DSB 6K" : "AUTO FM");
        break;
    }
}

void US8ITA_RunSimpleMenu(void)
{
    SYSTEM_DelayMs(200);
    while (1) {
        char val[16];
        format_menu_value(gRadio.menu_idx, val, sizeof(val));

        memset(gFrameBuffer, 0, sizeof(gFrameBuffer));
        UI_PrintString("MENU (1-8)", 0, 127, 0, 10, true);
        UI_PrintString(SIMPLE_MENU_NAMES[gRadio.menu_idx % 8], 0, 127, 2, 10, true);
        UI_PrintString(val, 0, 127, 4, 10, true);
        UI_PrintString("UP/DN:ITEM  */M:VAL", 0, 127, 6, 8, true);
        ST7565_BlitFullScreen();

        KEY_Code_t k = KEYBOARD_Poll();
        if (k == KEY_EXIT) {
            SYSTEM_DelayMs(200);
            return;
        } else if (k == KEY_UP) {
            gRadio.menu_idx = (uint8_t)((gRadio.menu_idx + 7u) % 8u);
            SYSTEM_DelayMs(160);
        } else if (k == KEY_DOWN) {
            gRadio.menu_idx = (uint8_t)((gRadio.menu_idx + 1u) % 8u);
            SYSTEM_DelayMs(160);
        } else if (k == KEY_STAR || k == KEY_1) {
            SimpleMenu_Adjust(gRadio.menu_idx, -1);
            SYSTEM_DelayMs(160);
        } else if (k == KEY_F || k == KEY_7 || k == KEY_MENU) {
            SimpleMenu_Adjust(gRadio.menu_idx, 1);
            SYSTEM_DelayMs(160);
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

    uint8_t use_dsb = 0;
    us8ita_resolve_tx_mod(gRadio.mod, gRadio.tx_policy, &use_dsb);
    BK4819_SetFrequency(txf);
    us8ita_apply_bw(use_dsb, gRadio.fm_bw_idx, 1200u);
    BK4819_PrepareTransmit();
    BK4819_ToggleGpioOut(BK4819_GPIO1_PIN29_PA_ENABLE, true);
    if (use_dsb) {
        bk4819_enter_dsb_tx(120u, txf);
    } else {
        BK4819_SetupPowerAmplifier(120u, txf);
    }
    draw_tx_overlay(use_dsb != 0);

    while (KEYBOARD_Poll() == KEY_PTT || us8ita_vox_should_trigger(gRadio.vox_level, &s_vox_hold)) {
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

        BK4819_SetFrequency(gRadio.freq_10hz);
        SYSTEM_DelayMs(2);
        uint16_t center_rssi = BK4819_GetRSSI();

        // Открытие/закрытие динамика по уровню шумодава SQL (0 = всегда открыт)
        uint16_t sql_thr = (gRadio.sql_level == 0) ? 0u : (uint16_t)(55u + gRadio.sql_level * 14u);
        GPIO_FlipBit(&GPIOC->DATA, GPIOC_PIN_AUDIO_PATH);
        if (center_rssi >= sql_thr) {
            GPIO_SetBit(&GPIOC->DATA, GPIOC_PIN_AUDIO_PATH);
        } else {
            GPIO_ClearBit(&GPIOC->DATA, GPIOC_PIN_AUDIO_PATH);
        }

        if (gRadio.scan_active && center_rssi < sql_thr) {
            gRadio.freq_10hz   += STEP_TABLE_10HZ[gRadio.step_idx % 7];
            if (gRadio.freq_10hz > f_end) {
                gRadio.freq_10hz = f_start;
            }
            gRadio.tx_freq_10hz = gRadio.freq_10hz;
        }

        uint8_t is_dsb = (gRadio.mod != MOD_FM && gRadio.tx_policy == TX_POLICY_DSB_EXP) ? 1u : 0u;
        memset(gFrameBuffer, 0, sizeof(gFrameBuffer));

        // Верхняя строка: диапазон (или CTR) + модуляция + полоса
        char top[28];
        const char *tag = (gRadio.spec_mode == SPEC_MODE_BAND)
            ? US8ITA_BANDS[gRadio.band_idx % US8ITA_BAND_COUNT].label
            : "CTR";
        snprintf(top, sizeof(top), "%s %s %s",
                 tag,
                 MOD_NAMES[gRadio.mod % 3],
                 us8ita_get_bw_label(is_dsb, gRadio.fm_bw_idx));
        UI_PrintString(top, 0, 127, 0, 8, false);

        // Вторая строка: частота по центру и S-метр (IARU R1 УКВ)
        char mid[32];
        if (digit_cnt > 0) {
            snprintf(mid, sizeof(mid), "IN:%lu kHz (M=OK)", (unsigned long)digits_khz);
        } else {
            char sm[16];
            format_s_meter(center_rssi, sm, sizeof(sm));
            uint32_t mhz = gRadio.freq_10hz / 100000u;
            uint32_t khz = (gRadio.freq_10hz % 100000u) / 100u;
            snprintf(mid, sizeof(mid), "%lu.%03lu %s", (unsigned long)mhz, (unsigned long)khz, sm);
        }
        UI_PrintString(mid, 0, 127, 1, 8, false);

        // Горизонтальная шкала S-метра (S1..S9 и плюсы)
        draw_s_meter_bar(center_rssi);

        // Центральный маркер панорамы
        for (uint8_t y = 20; y < 62; y += 3) {
            set_pixel(64, y);
        }

        // Панорама RSSI по 64 точкам (шаг 2 пикселя по ширине 128)
        uint32_t span = f_end - f_start;
        for (uint8_t i = 0; i < 64; i++) {
            uint32_t f = f_start + ((span * i) / 63u);
            BK4819_SetFrequency(f);
            SYSTEM_DelayMs(2);
            uint16_t rssi = BK4819_GetRSSI();
            uint8_t h = (rssi > 40u) ? (uint8_t)((rssi - 40u) / 4u) : 1u;
            if (h > 40u) {
                h = 40u;
            }
            uint8_t x = (uint8_t)(i * 2u);
            for (uint8_t y = (uint8_t)(62u - h); y < 62u; y++) {
                set_pixel(x, y);
            }
        }
        BK4819_SetFrequency(gRadio.freq_10hz);
        ST7565_BlitFullScreen();

        KEY_Code_t k = KEYBOARD_Poll();
        if (k == KEY_PTT || us8ita_vox_should_trigger(gRadio.vox_level, &s_vox_hold)) {
            run_tx_session();
            continue;
        }
        if (k >= KEY_0 && k <= KEY_9) {
            if (digit_cnt < 7) {
                digits_khz = digits_khz * 10u + (uint32_t)(k - KEY_0);
                digit_cnt++;
            }
            SYSTEM_DelayMs(160);
        } else if (k == KEY_MENU && digit_cnt > 0) {
            uint32_t new_f = digits_khz * 100u; // Ввод в кГц: 27200 -> 27.200 МГц, 255550 -> 255.550 МГц
            if (new_f >= 1800000u && new_f <= 130000000u) {
                gRadio.freq_10hz    = new_f;
                gRadio.tx_freq_10hz = new_f;
                gRadio.spec_mode    = SPEC_MODE_CENTER;
                gRadio.scan_active  = 0;
            }
            digits_khz = 0;
            digit_cnt  = 0;
            SYSTEM_DelayMs(180);
        } else if (k == KEY_STAR) {
            if (digit_cnt > 0) {
                digits_khz = 0;
                digit_cnt  = 0;
            } else {
                gRadio.span_idx  = (uint8_t)((gRadio.span_idx + 1u) % 5u);
                gRadio.spec_mode = SPEC_MODE_CENTER;
            }
            SYSTEM_DelayMs(160);
        } else if (k == KEY_EXIT) {
            // Перебор 25 предзаписанных каналов (SATCOM, вызывные, МКС, авиа, морской, LPD/PMR)
            gRadio.preset_idx   = (uint8_t)((gRadio.preset_idx + 1u) % US8ITA_PRESET_COUNT);
            gRadio.freq_10hz    = US8ITA_PRESETS[gRadio.preset_idx].rx_10hz;
            gRadio.tx_freq_10hz = US8ITA_PRESETS[gRadio.preset_idx].tx_10hz;
            gRadio.mod          = US8ITA_PRESETS[gRadio.preset_idx].mod;
            gRadio.spec_mode    = SPEC_MODE_CENTER;
            gRadio.scan_active  = 0;
            SYSTEM_DelayMs(180);
        } else if (k == KEY_UP) {
            uint32_t st = STEP_TABLE_10HZ[gRadio.step_idx % 7];
            if (gRadio.freq_10hz + st <= 130000000u) {
                gRadio.freq_10hz += st;
            }
            gRadio.tx_freq_10hz = gRadio.freq_10hz;
            gRadio.spec_mode    = SPEC_MODE_CENTER;
            SYSTEM_DelayMs(110);
        } else if (k == KEY_DOWN) {
            uint32_t st = STEP_TABLE_10HZ[gRadio.step_idx % 7];
            if (gRadio.freq_10hz > 1800000u + st) {
                gRadio.freq_10hz -= st;
            }
            gRadio.tx_freq_10hz = gRadio.freq_10hz;
            gRadio.spec_mode    = SPEC_MODE_CENTER;
            SYSTEM_DelayMs(110);
        } else if (k == KEY_SIDE1) {
            GPIO_FlipBit(&GPIOC->DATA, GPIOC_PIN_FLASHLIGHT);
            SYSTEM_DelayMs(200);
        } else if (k == KEY_F) {
            US8ITA_RunSimpleMenu();
        }
    }
}
