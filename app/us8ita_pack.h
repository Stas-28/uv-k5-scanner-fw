#ifndef APP_US8ITA_PACK_H
#define APP_US8ITA_PACK_H

#include <stdint.h>
#include <stdbool.h>
#include "driver/bk4819.h"

#define FW_VERSION_STR "US8ITA v1.0"

typedef enum {
    MOD_FM  = 0,
    MOD_AM  = 1,
    MOD_USB = 2
} Us8itaMod_t;

typedef enum {
    TX_POLICY_DSB_EXP = 0, // По умолчанию: при PTT на AM/USB сразу работает DSB (±3 кГц)
    TX_POLICY_AUTO_FM = 1  // Запасной вариант в меню TX MODE: временный переход в FM
} Us8itaTxPolicy_t;

#define US8ITA_DEFAULT_TX_POLICY  TX_POLICY_DSB_EXP

typedef enum {
    FM_BW_25K  = 0, // Широкая FM (девиация 100% от калибровки)
    FM_BW_12K5 = 1, // Узкая FM (девиация 50%)
    FM_BW_6K25 = 2  // Сверхъузкая FM (девиация 25%)
} FmBwProfile_t;

typedef struct {
    uint8_t rx_bw_enum;   // 0 = WIDE, 1 = NARROW, 2 = NARROWER
    uint8_t dev_percent;  // Множитель к калибровке девиации в BK4819_REG_40<11:0>
    char    label[5];
} BwPreset_t;

typedef struct {
    uint32_t start_10hz;
    uint32_t end_10hz;
    uint16_t step_10hz;
    uint8_t  default_mod;
    char     label[8];
} Us8itaBand_t;

typedef struct {
    uint32_t rx_10hz;
    uint32_t tx_10hz;   // Если равно rx_10hz — симплекс
    uint8_t  mod;
    char     name[10];
} Us8itaPreset_t;

typedef enum {
    SPEC_MODE_BAND   = 0, // Просмотр выбранного из 9 подписанных диапазонов
    SPEC_MODE_CENTER = 1  // Любая введённая частота строго по центру ± SPAN/2
} Us8itaSpecMode_t;

// Эмблема передачи 32x16 (антенна + радиоволны), 1 бит/пиксель, построчно
static const uint8_t US8ITA_TX_EMBLEM_32x16[64] = {
    0x00, 0x01, 0x80, 0x00,  0x00, 0x03, 0xC0, 0x00,
    0x0C, 0x01, 0x80, 0x30,  0x18, 0x01, 0x80, 0x18,
    0x33, 0x01, 0x80, 0xCC,  0x26, 0x01, 0x80, 0x64,
    0x24, 0x07, 0xE0, 0x24,  0x24, 0x01, 0x80, 0x24,
    0x26, 0x03, 0xC0, 0x64,  0x33, 0x03, 0xC0, 0xCC,
    0x18, 0x07, 0xE0, 0x18,  0x0C, 0x07, 0xE0, 0x30,
    0x00, 0x0F, 0xF0, 0x00,  0x00, 0x0F, 0xF0, 0x00,
    0x00, 0x1F, 0xF8, 0x00,  0x00, 0x3F, 0xFC, 0x00
};

// Переключаемые профили только для FM
static const BwPreset_t FM_BW_TABLE[3] = {
    { 0, 100, "25K"  },
    { 1,  50, "12.5" },
    { 2,  25, "6.25" }
};

// Фиксированный профиль DSB: ±3 кГц на каждую боковую (6.0K суммарно)
static const BwPreset_t DSB_FIXED_BW = {
    1,
    8,
    "6.0K"
};

// Подписанные участки для анализатора спектра
static const Us8itaBand_t US8ITA_BANDS[] = {
    {  2696500,  2740500, 1000, MOD_AM,  "CB 27"  },
    { 11800000, 13700000,  833, MOD_AM,  "AIR"    },
    { 14400000, 14600000, 1250, MOD_FM,  "2M HAM" },
    { 15600000, 16202500, 2500, MOD_FM,  "MARINE" },
    { 24300000, 27000000, 2500, MOD_FM,  "SATCOM" },
    { 29000000, 31800000, 2500, MOD_FM,  "SAT UP" },
    { 43000000, 44000000, 1250, MOD_FM,  "70CM"   },
    { 43307500, 43477500, 2500, MOD_FM,  "LPD"    },
    { 44600625, 44619375,  625, MOD_FM,  "PMR446" }
};

// Половины обзора (влево и вправо от центральной частоты, в единицах 10 Гц)
static const uint32_t US8ITA_HALF_SPANS[] = {
     25000, // ±250 кГц
     50000, // ±500 кГц
    125000, // ±1.25 МГц
    250000, // ±2.50 МГц
    500000  // ±5.00 МГц
};

// Предзаписанные каналы памяти (ячейки 0..24 из 200; индекс 0 = VHF CALL 145.500)
static const Us8itaPreset_t US8ITA_PRESETS[] = {
    { 14550000, 14550000, MOD_FM, "VHF CALL"  },
    { 25555000, 29655000, MOD_FM, "SAT 255.5" },
    { 25385000, 29485000, MOD_FM, "SAT 253.8" },
    { 25215000, 29315000, MOD_FM, "SAT 252.1" },
    { 25695000, 29795000, MOD_FM, "SAT 256.9" },
    { 25715000, 29815000, MOD_FM, "SAT 257.1" },
    { 25865000, 29965000, MOD_FM, "SAT 258.6" },
    { 26047500, 30147500, MOD_FM, "SAT 260.4" },
    { 26157500, 30257500, MOD_FM, "SAT 261.5" },
    { 26207500, 30307500, MOD_FM, "SAT 262.0" },
    { 26357500, 30457500, MOD_FM, "SAT 263.5" },
    { 26555000, 30655000, MOD_FM, "SAT 265.5" },
    { 26675000, 30775000, MOD_FM, "SAT 266.7" },
    { 26705000, 30805000, MOD_FM, "SAT 267.0" },
    { 26815000, 30915000, MOD_FM, "SAT 268.1" },
    { 26925000, 31025000, MOD_FM, "SAT 269.2" },
    { 14580000, 14580000, MOD_FM, "ISS RX"    },
    { 14582500, 14582500, MOD_FM, "ISS APRS"  },
    { 43350000, 43350000, MOD_FM, "UHF CALL"  },
    { 43780000, 14599000, MOD_FM, "ISS RPT"   },
    { 44600625, 44600625, MOD_FM, "PMR CH1"   },
    { 44609375, 44609375, MOD_FM, "PMR CH8"   },
    { 43307500, 43307500, MOD_FM, "LPD CH1"   },
    { 12150000, 12150000, MOD_AM, "AIR EMRG"  },
    { 15680000, 15680000, MOD_FM, "MAR CH16"  }
};

#define US8ITA_BAND_COUNT     (sizeof(US8ITA_BANDS) / sizeof(US8ITA_BANDS[0]))
#define US8ITA_PRESET_COUNT   (sizeof(US8ITA_PRESETS) / sizeof(US8ITA_PRESETS[0]))
#define US8ITA_VOX_OFF        0
#define US8ITA_VOX_MAX_LEVEL  10

static uint16_t s_saved_reg40 = 0;
static uint8_t  s_saved_bias  = 0;

static inline uint8_t us8ita_resolve_tx_mod(uint8_t rx_mod, uint8_t policy, uint8_t *use_dsb_flag)
{
    *use_dsb_flag = 0;
    if (rx_mod == MOD_FM) {
        return MOD_FM;
    }
    if (policy == TX_POLICY_DSB_EXP) {
        *use_dsb_flag = 1;
        return MOD_FM;
    }
    return MOD_FM;
}

static inline const char *us8ita_get_bw_label(uint8_t is_dsb, uint8_t fm_bw_idx)
{
    if (is_dsb) {
        return DSB_FIXED_BW.label;
    }
    return FM_BW_TABLE[fm_bw_idx % 3].label;
}

static inline void us8ita_apply_bw(uint8_t is_dsb, uint8_t fm_bw_idx, uint16_t cal_dev)
{
    const BwPreset_t *p = is_dsb ? &DSB_FIXED_BW : &FM_BW_TABLE[fm_bw_idx % 3];
    uint16_t cur        = BK4819_ReadRegister((BK4819_REGISTER_t)0x40);
    uint16_t base_dev   = cal_dev & 0x0FFFu;
    uint16_t tuned_dev  = (uint16_t)(((uint32_t)base_dev * p->dev_percent) / 100u);
    if (tuned_dev > 0x0FFFu) {
        tuned_dev = 0x0FFFu;
    }

    BK4819_SetFilterBandwidth((BK4819_FilterBandwidth_t)p->rx_bw_enum);
    // REG_40<12> (0x1000) включает RF Tx Deviation; <11:0> задаёт уровень девиации
    BK4819_WriteRegister(
        (BK4819_REGISTER_t)0x40,
        (uint16_t)((cur & 0xE000u) | 0x1000u | tuned_dev)
    );
}

static inline void bk4819_enter_dsb_tx(uint8_t normal_bias, uint32_t freq_10hz)
{
    s_saved_reg40 = BK4819_ReadRegister((BK4819_REGISTER_t)0x40);
    s_saved_bias  = normal_bias;
    uint16_t base_dev = s_saved_reg40 & 0x0FFFu;
    uint16_t dsb_dev  = (uint16_t)((base_dev * 8u) / 100u);
    BK4819_WriteRegister(
        (BK4819_REGISTER_t)0x40,
        (uint16_t)((s_saved_reg40 & 0xE000u) | 0x1000u | (dsb_dev & 0x0FFFu))
    );
    BK4819_SetupPowerAmplifier(0, freq_10hz);
}

static inline void bk4819_dsb_envelope_step(uint32_t freq_10hz)
{
    uint16_t mic_amp = 0;
    BK4819_GetVoxAmp(&mic_amp);
    if (mic_amp < 25) {
        BK4819_SetupPowerAmplifier(0, freq_10hz);
        return;
    }
    uint32_t scaled = ((uint32_t)(mic_amp - 25) * s_saved_bias) / 400u;
    if (scaled > s_saved_bias) {
        scaled = s_saved_bias;
    }
    BK4819_SetupPowerAmplifier((uint16_t)scaled, freq_10hz);
}

static inline void bk4819_restore_normal_tx(uint32_t freq_10hz)
{
    BK4819_WriteRegister((BK4819_REGISTER_t)0x40, (uint16_t)(s_saved_reg40 | 0x1000u));
    BK4819_SetupPowerAmplifier(s_saved_bias, freq_10hz);
}

static inline void us8ita_get_spectrum_bounds(
    uint8_t  spec_mode,
    uint8_t  band_idx,
    uint32_t center_freq_10hz,
    uint8_t  span_idx,
    uint32_t *out_start_10hz,
    uint32_t *out_end_10hz)
{
    if (spec_mode == SPEC_MODE_BAND) {
        const Us8itaBand_t *b = &US8ITA_BANDS[band_idx % US8ITA_BAND_COUNT];
        *out_start_10hz = b->start_10hz;
        *out_end_10hz   = b->end_10hz;
        return;
    }
    uint32_t half = US8ITA_HALF_SPANS[span_idx % 5];
    *out_start_10hz = (center_freq_10hz > half) ? (center_freq_10hz - half) : 1800000;
    *out_end_10hz   = center_freq_10hz + half;
}

static inline uint16_t us8ita_vox_level_to_threshold(uint8_t level)
{
    if (level == US8ITA_VOX_OFF) {
        return 0xFFFFu;
    }
    if (level > US8ITA_VOX_MAX_LEVEL) {
        level = US8ITA_VOX_MAX_LEVEL;
    }
    return (uint16_t)(308u - ((uint16_t)level * 28u));
}

static inline uint8_t us8ita_vox_should_trigger(uint8_t vox_level, uint16_t *hold_ticks)
{
    if (vox_level == US8ITA_VOX_OFF) {
        *hold_ticks = 0;
        return 0;
    }
    uint16_t mic_amp = 0;
    BK4819_GetVoxAmp(&mic_amp);
    if (mic_amp >= us8ita_vox_level_to_threshold(vox_level)) {
        *hold_ticks = 60;
        return 1;
    }
    if (*hold_ticks > 0) {
        (*hold_ticks)--;
        return 1;
    }
    return 0;
}

#endif
