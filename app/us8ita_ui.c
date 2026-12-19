#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include "driver/bk4819.h"
#include "driver/st7565.h"
#include "us8ita_pack.h"

typedef struct {
    uint8_t  band_idx;     // 0..8 (CB 27 .. PMR446)
    uint8_t  mod;          // MOD_FM / MOD_AM / MOD_USB
    uint8_t  step_idx;     // 0: 2.5k, 1: 5k, 2: 6.25k, 3: 8.33k, 4: 10k, 5: 12.5k, 6: 25k
    uint8_t  fm_bw_idx;    // 0: 25K, 1: 12.5, 2: 6.25 (для DSB всегда ±3 кГц = 6.0K)
    uint8_t  sql_level;    // 0..9
    uint8_t  vox_level;    // 0 = OFF, 1..10
    uint8_t  scan_active;  // 0 = стоп, 1 = сканирование
    uint8_t  tx_policy;    // TX_POLICY_DSB_EXP (0, по умолчанию) или TX_POLICY_AUTO_FM (1)
    uint8_t  spec_mode;    // SPEC_MODE_BAND (0) или SPEC_MODE_CENTER (1)
    uint8_t  span_idx;     // 0..4 (±250 кГц .. ±5.0 МГц)
    uint32_t freq_10hz;    // Текущая частота (и центр панорамы в режиме CENTER)
} SimpleRadioState_t;

static const uint16_t STEP_TABLE_10HZ[7] = { 250, 500, 625, 833, 1000, 1250, 2500 };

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
    .band_idx    = 4,                   // SATCOM по умолчанию
    .mod         = MOD_FM,
    .step_idx    = 6,                   // 25 кГц
    .fm_bw_idx   = FM_BW_25K,
    .sql_level   = 2,
    .vox_level   = US8ITA_VOX_OFF,
    .scan_active = 0,
    .tx_policy   = TX_POLICY_DSB_EXP,   // DSB ±3 кГц по умолчанию при AM/USB
    .spec_mode   = SPEC_MODE_CENTER,    // Любая частота по центру экрана
    .span_idx    = 1,                   // ±500 кГц влево и вправо
    .freq_10hz   = 25555000             // 255.550 МГц
};

// Проверка аппаратной перестройки BK4819 без программного F Lock
bool SimpleRadio_IsTxAllowed(uint32_t freq_10hz)
{
    if (freq_10hz < 1800000u || freq_10hz > 130000000u) {
        return false;
    }
    // Аппаратный провал синтезатора BK4819 (около 630–840 МГц)
    if (freq_10hz >= 63000000u && freq_10hz <= 84000000u) {
        return false;
    }
    return true;
}

// Изменение значения одного из 8 пунктов меню кнопками Вверх (+1) / Вниз (-1)
void SimpleMenu_Adjust(uint8_t item_idx, int8_t delta)
{
    switch (item_idx % 8) {
    case 0: // BAND
        gRadio.band_idx = (uint8_t)((gRadio.band_idx + US8ITA_BAND_COUNT + delta) % US8ITA_BAND_COUNT);
        gRadio.freq_10hz = US8ITA_BANDS[gRadio.band_idx].start_10hz;
        gRadio.mod = US8ITA_BANDS[gRadio.band_idx].default_mod;
        gRadio.spec_mode = SPEC_MODE_BAND;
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
}
