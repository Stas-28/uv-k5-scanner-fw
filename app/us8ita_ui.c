#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include "driver/bk4819.h"
#include "driver/st7565.h"
#include "us8ita_pack.h"

typedef struct {
    uint8_t  band_idx;
    uint8_t  mod;
    uint8_t  step_idx;
    uint8_t  fm_bw_idx;
    uint8_t  sql_level;
    uint8_t  vox_level;
    uint8_t  scan_active;
    uint8_t  tx_policy;
    uint8_t  spec_mode;
    uint8_t  span_idx;
    uint32_t freq_10hz;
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
    .band_idx    = 4,
    .mod         = MOD_FM,
    .step_idx    = 6,
    .fm_bw_idx   = FM_BW_25K,
    .sql_level   = 2,
    .vox_level   = US8ITA_VOX_OFF,
    .scan_active = 0,
    .tx_policy   = TX_POLICY_DSB_EXP,
    .spec_mode   = SPEC_MODE_CENTER,
    .span_idx    = 1,
    .freq_10hz   = 25555000
};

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

void SimpleMenu_Adjust(uint8_t item_idx, int8_t delta)
{
    switch (item_idx % 8) {
    case 0:
        gRadio.band_idx = (uint8_t)((gRadio.band_idx + US8ITA_BAND_COUNT + delta) % US8ITA_BAND_COUNT);
        gRadio.freq_10hz = US8ITA_BANDS[gRadio.band_idx].start_10hz;
        gRadio.mod = US8ITA_BANDS[gRadio.band_idx].default_mod;
        gRadio.spec_mode = SPEC_MODE_BAND;
        break;
    case 1:
        gRadio.mod = (uint8_t)((gRadio.mod + 3 + delta) % 3);
        break;
    case 2:
        gRadio.step_idx = (uint8_t)((gRadio.step_idx + 7 + delta) % 7);
        break;
    case 3:
        if (gRadio.mod == MOD_FM || gRadio.tx_policy == TX_POLICY_AUTO_FM) {
            gRadio.fm_bw_idx = (uint8_t)((gRadio.fm_bw_idx + 3 + delta) % 3);
        }
        break;
    case 4:
        gRadio.sql_level = (uint8_t)((gRadio.sql_level + 10 + delta) % 10);
        break;
    case 5:
        gRadio.vox_level = (uint8_t)((gRadio.vox_level + 11 + delta) % 11);
        break;
    case 6:
        gRadio.scan_active ^= 1u;
        break;
    case 7:
        gRadio.tx_policy ^= 1u;
        break;
    }
}
