/*
 * MSPM0G3519 audio recorder/player
 * - 8 kHz sampling, 1-20 s selectable storage to internal flash (8-bit per sample)
 * - Physical keypad (standard 4x4): 1=REC 2=PLAY 3=STOP 4=VOL 5=SPEED #=CONFIRM
 * - Volume: 1-10x (base 5x). Speed: 1=0.5x 2=1x 3=2x
 */

#include "ti_msp_dl_config.h"
#include "oled_spi_V0.2.h"
#include "Keyboard.h"
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

/* ===================== Parameters ===================== */
#define AUDIO_SAMPLE_RATE_HZ      8000U
#define AUDIO_MAX_RECORD_SECONDS  20U
#define AUDIO_SAMPLE_COUNT        (AUDIO_SAMPLE_RATE_HZ * AUDIO_MAX_RECORD_SECONDS)
#define AUDIO_STORAGE_BYTES       (AUDIO_SAMPLE_COUNT)

#define AUDIO_BLOCK_SIZE          1024U
#define AUDIO_BLOCK_COUNT         ((AUDIO_STORAGE_BYTES + AUDIO_BLOCK_SIZE - 1U) / AUDIO_BLOCK_SIZE)

#define AUDIO_TIMER_CLOCK_HZ      PWM_0_INST_CLK_FREQ
#define AUDIO_TIMER_TICKS         (AUDIO_TIMER_CLOCK_HZ / AUDIO_SAMPLE_RATE_HZ)

#define ADC_MIDPOINT              2048U
#define DAC_MIDPOINT              2048U

#define FLASH_BASE_ADDR           0x00013000U
#define FLASH_SECTOR_SIZE         1024U
#define FLASH_SECTOR_NUM          AUDIO_BLOCK_COUNT

/* Key mapping: standard 4x4 matrix (R1:1-3/A R2:4-6/B R3:7-9/C R4:* 0 # D) */
#define KEY_RECORD                1U  /* physical '1' */
#define KEY_PLAY                  2U  /* physical '2' */
#define KEY_STOP                  3U  /* physical '3' */
#define KEY_VOLUME                5U  /* physical '4' */
#define KEY_SPEED                 6U  /* physical '5' */
#define KEY_DIRECT                7U  /* physical '6' */
#define KEY_CONFIRM              15U  /* physical '#' */

/* Sample-rate test GPIO (toggles on each ADC sample) */
#define SAMPLE_TEST_PORT           LED_L1_PORT
#define SAMPLE_TEST_PIN            LED_L1_PIN

typedef enum {
    AUDIO_IDLE = 0,
    AUDIO_RECORDING,
    AUDIO_RECORD_DONE,
    AUDIO_PLAYING,
    AUDIO_DIRECT,
    AUDIO_ERROR
} AudioState;

/* ===================== Globals ===================== */
static volatile AudioState g_audio_state = AUDIO_IDLE;

static volatile uint32_t g_record_seconds = 10U;
static volatile uint8_t g_setting_duration = 0U;
static volatile uint32_t g_duration_input = 0U;

static volatile uint8_t g_volume = 5U;
static volatile uint8_t g_play_speed = 2U;
static volatile uint8_t g_setting_volume = 0U;
static volatile uint8_t g_setting_speed = 0U;
static volatile uint32_t g_vol_input = 0U;
static uint8_t g_play_tick_toggle = 0U;

static volatile uint32_t g_recorded_samples = 0U;
static uint32_t g_flash_write_offset = 0U;

static uint8_t g_rec_buf[2][AUDIO_BLOCK_SIZE];
static volatile uint8_t g_rec_buf_ready[2] = {0U, 0U};
static volatile uint8_t g_rec_active_buf = 0U;
static volatile uint16_t g_rec_index = 0U;
static volatile uint8_t g_rec_overrun = 0U;
static volatile uint8_t g_record_flush_pending = 0U;
static volatile uint8_t g_flash_error = 0U;
static volatile uint8_t g_adc_sample_pending = 0U;

static uint8_t g_play_buf[2][AUDIO_BLOCK_SIZE];
static uint16_t g_play_buf_len[2] = {0U, 0U};
static volatile uint8_t g_play_buf_ready[2] = {0U, 0U};
static volatile uint8_t g_play_active_buf = 0U;
static volatile uint16_t g_play_index = 0U;
static volatile uint32_t g_play_samples_remaining = 0U;
static uint32_t g_play_read_offset = 0U;
static volatile uint8_t g_play_underrun = 0U;
static volatile uint8_t g_play_done_pending = 0U;

static volatile DL_FLASHCTL_COMMAND_STATUS gCmdStatus;
static uint32_t g_flash_word_buf[AUDIO_BLOCK_SIZE / 4U];

/* ===================== Forward Declarations ===================== */
static void delay_ms(uint32_t ms);

static void Board_init(void);
static void AudioTimer_init(void);
static void AudioTimer_start(void);
static void AudioTimer_stop(void);

static void Display_showState(AudioState state);
static void Display_updateRecordProgress(void);
static void Display_showDurationSetting(uint32_t seconds);
static void Display_showVolumeSetting(uint32_t vol);
static void Display_showSpeedSetting(uint8_t speed);

static void Audio_startRecord(void);
static void Audio_startPlayback(void);
static void Audio_startDirect(void);
static void Audio_stop(void);
static void Audio_backgroundTask(void);
static void Audio_fillPlaybackBuffer(uint8_t buf_index);
static void Audio_playbackTick(void);

static void Flash_EraseRegion(uint32_t addr, uint32_t sectors);
static void Flash_WriteBlock(uint32_t addr, const uint8_t *buf);
static void Flash_ReadBlock(uint32_t addr, uint8_t *buf, uint32_t len);

static inline uint8_t KeyToDigit(uint16_t cvt);
static inline uint32_t Audio_getRecordSeconds(void);
static inline uint8_t Audio_packSample8(uint16_t adc_raw);
static inline uint16_t Audio_unpackSample12(uint8_t sample8);

/* ===================== Main ===================== */
int main(void)
{
    uint16_t key = 0U;
    uint16_t last_key = 0U;

    Board_init();
    Display_showState(AUDIO_IDLE);

    while (1) {
        key = KeySCInput();
        if ((key != 0U) && (key != last_key)) {
            last_key = key;

            if (g_setting_volume != 0U) {
                /* Volume mode: digits 0-9, confirm with '#' */
                uint8_t digit = KeyToDigit(key);
                if (digit <= 9U) {
                    g_vol_input = g_vol_input * 10U + digit;
                    if (g_vol_input > 10U) g_vol_input = 10U;
                    Display_showVolumeSetting(g_vol_input);
                } else if (key == KEY_CONFIRM) {
                    if (g_vol_input < 1U) g_vol_input = 1U;
                    g_volume = (uint8_t)g_vol_input;
                    g_vol_input = 0U;
                    g_setting_volume = 0U;
                    Display_showState(AUDIO_IDLE);
                }
            } else if (g_setting_speed != 0U) {
                /* Speed mode: physical 1=0.5x, 2=1x, 3=2x, #=cancel */
                uint8_t spd = KeyToDigit(key);
                if (spd >= 1U && spd <= 3U) {
                    g_play_speed = spd;
                    g_setting_speed = 0U;
                    Display_showState(AUDIO_IDLE);
                } else if (key == KEY_CONFIRM) {
                    g_setting_speed = 0U;
                    Display_showState(AUDIO_IDLE);
                }
            } else if (g_setting_duration != 0U) {
                /* Duration-setting mode: digits accumulate, CONFIRM stores */
                uint8_t digit = KeyToDigit(key);
                if (digit <= 9U) {
                    g_duration_input = g_duration_input * 10U + digit;
                    if (g_duration_input > (uint32_t)AUDIO_MAX_RECORD_SECONDS) {
                        g_duration_input = (uint32_t)AUDIO_MAX_RECORD_SECONDS;
                    }
                    Display_showDurationSetting(g_duration_input);
                } else if (key == KEY_CONFIRM) {
                    if (g_duration_input < 1U) {
                        g_duration_input = 1U;
                    } else if (g_duration_input > (uint32_t)AUDIO_MAX_RECORD_SECONDS) {
                        g_duration_input = (uint32_t)AUDIO_MAX_RECORD_SECONDS;
                    }
                    g_record_seconds = g_duration_input;
                    g_duration_input = 0U;
                    g_setting_duration = 0U;
                    Display_showState(AUDIO_IDLE);
                }
            } else if ((key == KEY_VOLUME) && (g_audio_state == AUDIO_IDLE)) {
                g_setting_volume = 1U;
                g_vol_input = g_volume;
                Display_showVolumeSetting(g_vol_input);
            } else if ((key == KEY_SPEED) && (g_audio_state == AUDIO_IDLE)) {
                g_setting_speed = 1U;
                Display_showSpeedSetting(g_play_speed);
            } else if ((key == KEY_DIRECT) && (g_audio_state == AUDIO_IDLE)) {
                Audio_startDirect();
            } else if ((key == KEY_RECORD) && (g_audio_state == AUDIO_IDLE)) {
                Audio_startRecord();
            } else if ((key == KEY_PLAY) &&
                       ((g_audio_state == AUDIO_RECORD_DONE) || (g_audio_state == AUDIO_IDLE)) &&
                       (g_recorded_samples > 0U) &&
                       (g_record_flush_pending == 0U)) {
                Audio_startPlayback();
            } else if ((key == KEY_STOP) &&
                       ((g_audio_state == AUDIO_RECORDING) || (g_audio_state == AUDIO_PLAYING) ||
                        (g_audio_state == AUDIO_DIRECT))) {
                Audio_stop();
            }
        }
        if (key == 0U) {
            last_key = 0U;
        }

        Audio_backgroundTask();
        if (g_audio_state == AUDIO_RECORDING) {
            Display_updateRecordProgress();
        }

        delay_ms(20U);
    }
}

/* ===================== Board/Timer ===================== */
static void Board_init(void)
{
    SYSCFG_DL_init();
    OLED_Init();
    Keyboard_init();

    DL_DAC12_enable(DAC12_0_INST);
    DL_DAC12_enableOutputPin(DAC12_0_INST);
    DL_DAC12_output12(DAC12_0_INST, DAC_MIDPOINT);

    DL_ADC12_clearInterruptStatus(ADC12_0_INST, DL_ADC12_INTERRUPT_MEM0_RESULT_LOADED);
    DL_ADC12_enableConversions(ADC12_0_INST);

    AudioTimer_init();

    NVIC_EnableIRQ(ADC12_0_INST_INT_IRQN);
    NVIC_EnableIRQ(PWM_0_INST_INT_IRQN);
    __enable_irq();
}

static void AudioTimer_init(void)
{
    DL_TimerA_stopCounter(PWM_0_INST);
    DL_TimerA_disableInterrupt(PWM_0_INST, DL_TIMER_INTERRUPT_ZERO_EVENT);
    DL_TimerA_setLoadValue(PWM_0_INST, AUDIO_TIMER_TICKS);
    DL_TimerA_clearInterruptStatus(PWM_0_INST, DL_TIMER_INTERRUPT_ZERO_EVENT);
}

static void AudioTimer_start(void)
{
    DL_TimerA_clearInterruptStatus(PWM_0_INST, DL_TIMER_INTERRUPT_ZERO_EVENT);
    DL_TimerA_enableInterrupt(PWM_0_INST, DL_TIMER_INTERRUPT_ZERO_EVENT);
    DL_TimerA_startCounter(PWM_0_INST);
}

static void AudioTimer_stop(void)
{
    DL_TimerA_disableInterrupt(PWM_0_INST, DL_TIMER_INTERRUPT_ZERO_EVENT);
    DL_TimerA_stopCounter(PWM_0_INST);
}

/* ===================== Display ===================== */
static void Display_showState(AudioState state)
{
    OLED_Clear();
    OLED_ShowString(0, 0, "Audio 8kHz");
    OLED_ShowString(0, 1, "1REC 2PLAY 3STOP 6DIR");

    switch (state) {
    case AUDIO_IDLE:
        OLED_ShowString(0, 3, "State: IDLE");
        {
            char info[16];
            snprintf(info, sizeof(info), "Vol:%ux Spd:%u", g_volume, g_play_speed);
            OLED_ShowString(0, 5, info);
        }
        break;
    case AUDIO_RECORDING:
        OLED_ShowString(0, 3, "State: REC");
        OLED_ShowString(0, 5, "Time: 0s");
        break;
    case AUDIO_RECORD_DONE:
        OLED_ShowString(0, 3, "State: DONE");
        OLED_ShowString(0, 5, "Press 2 Play");
        break;
    case AUDIO_PLAYING:
        OLED_ShowString(0, 3, "State: PLAY");
        break;
    case AUDIO_DIRECT:
        OLED_ShowString(0, 3, "State: DIRECT");
        OLED_ShowString(0, 5, "3:STOP to exit");
        break;
    default:
        OLED_ShowString(0, 3, "State: ERROR");
        break;
    }
}

static void Display_updateRecordProgress(void)
{
    static uint32_t last_sec = 0U;
    uint32_t sec = g_recorded_samples / AUDIO_SAMPLE_RATE_HZ;

    if (sec != last_sec) {
        char buf[16];
        uint32_t duration = Audio_getRecordSeconds();
        last_sec = sec;
        if (sec > duration) {
            sec = duration;
        }
        snprintf(buf, sizeof(buf), "Time: %lus", (unsigned long)sec);
        OLED_ShowString(0, 5, buf);
    }
}

static void Display_showDurationSetting(uint32_t seconds)
{
    char buf[16];
    OLED_Clear();
    OLED_ShowString(0, 0, "Set Rec Dur:");
    snprintf(buf, sizeof(buf), "%lus (1-20s)", (unsigned long)seconds);
    OLED_ShowString(0, 2, buf);
    OLED_ShowString(0, 4, "Press # to ok");
}

static void Display_showVolumeSetting(uint32_t vol)
{
    char buf[16];
    OLED_Clear();
    OLED_ShowString(0, 0, "Set Volume:");
    snprintf(buf, sizeof(buf), "%lux (1-10)", (unsigned long)vol);
    OLED_ShowString(0, 2, buf);
    OLED_ShowString(0, 4, "Press # to ok");
}

static void Display_showSpeedSetting(uint8_t speed)
{
    OLED_Clear();
    OLED_ShowString(0, 0, "Set Speed:");
    OLED_ShowString(0, 2, "1:0.5x 2:1x 3:2x");
    if (speed == 1U) {
        OLED_ShowString(0, 4, "Cur: 0.5x");
    } else if (speed == 3U) {
        OLED_ShowString(0, 4, "Cur: 2x");
    } else {
        OLED_ShowString(0, 4, "Cur: 1x");
    }
}

/* ===================== Audio State Machine ===================== */
static void Audio_startRecord(void)
{
    AudioTimer_stop();
    g_audio_state = AUDIO_IDLE;

    OLED_Clear();
    OLED_ShowString(0, 0, "Erasing Flash");
    Flash_EraseRegion(FLASH_BASE_ADDR, FLASH_SECTOR_NUM);

    g_recorded_samples = 0U;
    g_flash_write_offset = 0U;
    g_rec_active_buf = 0U;
    g_rec_index = 0U;
    g_rec_buf_ready[0] = 0U;
    g_rec_buf_ready[1] = 0U;
    g_rec_overrun = 0U;
    g_record_flush_pending = 0U;
    g_flash_error = 0U;
    g_adc_sample_pending = 0U;

    DL_ADC12_stopConversion(ADC12_0_INST);
    DL_ADC12_clearInterruptStatus(ADC12_0_INST, DL_ADC12_INTERRUPT_MEM0_RESULT_LOADED);

    g_audio_state = AUDIO_RECORDING;
    Display_showState(g_audio_state);
    AudioTimer_start();
}

static void Audio_startPlayback(void)
{
    AudioTimer_stop();

    DL_ADC12_stopConversion(ADC12_0_INST);

    g_play_samples_remaining = g_recorded_samples;
    g_play_read_offset = 0U;
    g_play_active_buf = 0U;
    g_play_index = 0U;
    g_play_buf_ready[0] = 0U;
    g_play_buf_ready[1] = 0U;
    g_play_buf_len[0] = 0U;
    g_play_buf_len[1] = 0U;
    g_play_underrun = 0U;
    g_play_done_pending = 0U;
    g_play_tick_toggle = 0U;

    Audio_fillPlaybackBuffer(0U);
    Audio_fillPlaybackBuffer(1U);

    g_audio_state = AUDIO_PLAYING;
    Display_showState(g_audio_state);
    AudioTimer_start();
}

static void Audio_startDirect(void)
{
    AudioTimer_stop();
    DL_ADC12_stopConversion(ADC12_0_INST);

    g_adc_sample_pending = 0U;

    DL_ADC12_clearInterruptStatus(ADC12_0_INST, DL_ADC12_INTERRUPT_MEM0_RESULT_LOADED);

    g_audio_state = AUDIO_DIRECT;
    Display_showState(g_audio_state);
    AudioTimer_start();
}

static void Audio_stop(void)
{
    if (g_audio_state == AUDIO_RECORDING) {
        AudioTimer_stop();
        DL_ADC12_stopConversion(ADC12_0_INST);
        g_record_flush_pending = 1U;
        g_audio_state = AUDIO_RECORD_DONE;
    } else if (g_audio_state == AUDIO_PLAYING) {
        AudioTimer_stop();
        g_audio_state = AUDIO_RECORD_DONE;
        DL_DAC12_output12(DAC12_0_INST, DAC_MIDPOINT);
    } else if (g_audio_state == AUDIO_DIRECT) {
        AudioTimer_stop();
        DL_ADC12_stopConversion(ADC12_0_INST);
        g_audio_state = AUDIO_IDLE;
        DL_DAC12_output12(DAC12_0_INST, DAC_MIDPOINT);
    }

    Display_showState(g_audio_state);
}

static void Audio_backgroundTask(void)
{
    uint8_t buf;

    if ((g_audio_state == AUDIO_RECORDING) || (g_record_flush_pending != 0U)) {
        for (buf = 0U; buf < 2U; buf++) {
            if (g_rec_buf_ready[buf] != 0U) {
                if (g_flash_write_offset < AUDIO_STORAGE_BYTES) {
                    Flash_WriteBlock(FLASH_BASE_ADDR + g_flash_write_offset, g_rec_buf[buf]);
                    g_flash_write_offset += AUDIO_BLOCK_SIZE;
                }
                g_rec_buf_ready[buf] = 0U;
            }
        }
    }

    if (g_flash_error != 0U) {
        AudioTimer_stop();
        g_audio_state = AUDIO_ERROR;
        Display_showState(g_audio_state);
        g_record_flush_pending = 0U;
        return;
    }

    if (g_record_flush_pending != 0U) {
        if ((g_rec_index > 0U) && (g_flash_write_offset < AUDIO_STORAGE_BYTES)) {
            uint8_t active = g_rec_active_buf;
            memset(&g_rec_buf[active][g_rec_index], 0, AUDIO_BLOCK_SIZE - g_rec_index);
            Flash_WriteBlock(FLASH_BASE_ADDR + g_flash_write_offset, g_rec_buf[active]);
            g_flash_write_offset += AUDIO_BLOCK_SIZE;
            g_rec_index = 0U;
        }

        g_record_flush_pending = 0U;
        g_audio_state = (g_rec_overrun != 0U) ? AUDIO_ERROR : AUDIO_RECORD_DONE;
        Display_showState(g_audio_state);
    }

    if (g_audio_state == AUDIO_PLAYING) {
        if (g_play_buf_ready[0] == 0U) {
            Audio_fillPlaybackBuffer(0U);
        }
        if (g_play_buf_ready[1] == 0U) {
            Audio_fillPlaybackBuffer(1U);
        }
    }

    if (g_play_done_pending != 0U) {
        g_play_done_pending = 0U;
        Display_showState(AUDIO_RECORD_DONE);
    }
}

static void Audio_fillPlaybackBuffer(uint8_t buf_index)
{
    uint32_t remaining = g_recorded_samples - g_play_read_offset;
    uint32_t len;

    if (g_play_read_offset >= g_recorded_samples) {
        return;
    }

    len = (remaining > AUDIO_BLOCK_SIZE) ? AUDIO_BLOCK_SIZE : remaining;
    Flash_ReadBlock(FLASH_BASE_ADDR + g_play_read_offset, g_play_buf[buf_index], len);
    g_play_buf_len[buf_index] = (uint16_t)len;
    g_play_buf_ready[buf_index] = 1U;
    g_play_read_offset += len;
}

static void Audio_playbackTick(void)
{
    uint8_t samples_this_tick;

    if (g_play_speed == 1U) {
        g_play_tick_toggle ^= 1U;
        samples_this_tick = g_play_tick_toggle ? 1U : 0U;
    } else if (g_play_speed == 3U) {
        samples_this_tick = 2U;
    } else {
        samples_this_tick = 1U;
    }

    for (uint8_t s = 0U; s < samples_this_tick; s++) {
        if (g_play_samples_remaining == 0U) {
            AudioTimer_stop();
            g_audio_state = AUDIO_RECORD_DONE;
            g_play_done_pending = 1U;
            DL_DAC12_output12(DAC12_0_INST, DAC_MIDPOINT);
            return;
        }

        if (g_play_buf_ready[g_play_active_buf] == 0U) {
            g_play_underrun = 1U;
            DL_DAC12_output12(DAC12_0_INST, DAC_MIDPOINT);
            return;
        }

        uint8_t sample8 = g_play_buf[g_play_active_buf][g_play_index++];
        g_play_samples_remaining--;

        if (g_play_index >= g_play_buf_len[g_play_active_buf]) {
            g_play_buf_ready[g_play_active_buf] = 0U;
            g_play_index = 0U;
            g_play_active_buf ^= 1U;
        }

        DL_DAC12_output12(DAC12_0_INST, Audio_unpackSample12(sample8));
    }
}

/* ===================== ISRs ===================== */
void TIMA1_IRQHandler(void)
{
    DL_TimerA_clearInterruptStatus(PWM_0_INST, DL_TIMER_INTERRUPT_ZERO_EVENT);

    if (g_audio_state == AUDIO_RECORDING) {
        g_adc_sample_pending = 1U;
        DL_ADC12_startConversion(ADC12_0_INST);
    } else if (g_audio_state == AUDIO_DIRECT) {
        g_adc_sample_pending = 1U;
        DL_ADC12_startConversion(ADC12_0_INST);
    } else if (g_audio_state == AUDIO_PLAYING) {
        Audio_playbackTick();
    }
}

void ADC0_IRQHandler(void)
{
    uint32_t status = DL_ADC12_getPendingInterrupt(ADC12_0_INST);

    if (status == DL_ADC12_IIDX_MEM0_RESULT_LOADED) {
        uint16_t adc_raw = DL_ADC12_getMemResult(ADC12_0_INST, ADC12_0_ADCMEM_0);
        DL_ADC12_stopConversion(ADC12_0_INST);
        DL_ADC12_clearInterruptStatus(ADC12_0_INST, DL_ADC12_INTERRUPT_MEM0_RESULT_LOADED);

        if (g_audio_state == AUDIO_RECORDING) {
            if (g_adc_sample_pending == 0U) {
                return;
            }
            g_adc_sample_pending = 0U;
            DL_GPIO_togglePins(SAMPLE_TEST_PORT, SAMPLE_TEST_PIN);

            uint8_t active = g_rec_active_buf;
            uint8_t sample8 = Audio_packSample8(adc_raw);

            if (g_recorded_samples < AUDIO_SAMPLE_COUNT) {
                if (g_rec_buf_ready[active] != 0U) {
                    g_rec_overrun = 1U;
                    AudioTimer_stop();
                    g_record_flush_pending = 1U;
                    return;
                }

                g_rec_buf[active][g_rec_index++] = sample8;
                g_recorded_samples++;

                if (g_rec_index >= AUDIO_BLOCK_SIZE) {
                    g_rec_buf_ready[active] = 1U;
                    g_rec_active_buf ^= 1U;
                    g_rec_index = 0U;
                }

                if (g_recorded_samples >= (Audio_getRecordSeconds() * AUDIO_SAMPLE_RATE_HZ)) {
                    AudioTimer_stop();
                    g_record_flush_pending = 1U;
                    g_audio_state = AUDIO_RECORD_DONE;
                }
            }
        } else if (g_audio_state == AUDIO_DIRECT) {
            if (g_adc_sample_pending == 0U) {
                return;
            }
            g_adc_sample_pending = 0U;
            DL_GPIO_togglePins(SAMPLE_TEST_PORT, SAMPLE_TEST_PIN);
            /* Apply volume scaling to raw 12-bit ADC value */
            {
                uint32_t scaled = (uint32_t)adc_raw * g_volume / 5U;
                if (scaled > 4095U) scaled = 4095U;
                DL_DAC12_output12(DAC12_0_INST, (uint16_t)scaled);
            }
        }
    }
}

/* ===================== Flash ===================== */
static void Flash_EraseRegion(uint32_t addr, uint32_t sectors)
{
    for (uint32_t i = 0U; i < sectors; i++) {
        uint32_t a = addr + (i * FLASH_SECTOR_SIZE);
        DL_FlashCTL_unprotectSector(FLASHCTL, a, DL_FLASHCTL_REGION_SELECT_MAIN);
        gCmdStatus = DL_FlashCTL_eraseMemoryFromRAM(FLASHCTL, a, DL_FLASHCTL_COMMAND_SIZE_SECTOR);
        if (gCmdStatus == DL_FLASHCTL_COMMAND_STATUS_FAILED) {
            g_flash_error = 1U;
            break;
        }
    }
}

static void Flash_WriteBlock(uint32_t addr, const uint8_t *buf)
{
    if (g_flash_error != 0U) {
        return;
    }

    DL_FlashCTL_unprotectSector(FLASHCTL, addr, DL_FLASHCTL_REGION_SELECT_MAIN);
    memcpy(g_flash_word_buf, buf, AUDIO_BLOCK_SIZE);
    gCmdStatus = DL_FlashCTL_programMemoryBlockingFromRAM64WithECCGenerated(
        FLASHCTL, addr, g_flash_word_buf, AUDIO_BLOCK_SIZE / 4U,
        DL_FLASHCTL_REGION_SELECT_MAIN);
    if (gCmdStatus == DL_FLASHCTL_COMMAND_STATUS_FAILED) {
        g_flash_error = 1U;
    }
}

static void Flash_ReadBlock(uint32_t addr, uint8_t *buf, uint32_t len)
{
    memcpy(buf, (const void *)addr, len);
}

/* ===================== Helpers ===================== */
static inline uint8_t KeyToDigit(uint16_t cvt)
{
    switch (cvt) {
    case 14U: return 0U;  /* physical '0' (R4,C2) */
    case  1U: return 1U;  /* physical '1' (R1,C1) */
    case  2U: return 2U;  /* physical '2' (R1,C2) */
    case  3U: return 3U;  /* physical '3' (R1,C3) */
    case  5U: return 4U;  /* physical '4' (R2,C1) */
    case  6U: return 5U;  /* physical '5' (R2,C2) */
    case  7U: return 6U;  /* physical '6' (R2,C3) */
    case  9U: return 7U;  /* physical '7' (R3,C1) */
    case 10U: return 8U;  /* physical '8' (R3,C2) */
    case 11U: return 9U;  /* physical '9' (R3,C3) */
    default:  return 0xFFU;
    }
}

static inline uint32_t Audio_getRecordSeconds(void)
{
    return g_record_seconds;
}
static inline uint8_t Audio_packSample8(uint16_t adc_raw)
{
    int32_t centered = (int32_t)adc_raw - (int32_t)ADC_MIDPOINT;
    if (centered > 2047) {
        centered = 2047;
    } else if (centered < -2048) {
        centered = -2048;
    }
    return (uint8_t)(((uint16_t)(centered + ADC_MIDPOINT)) >> 4);
}

static inline uint16_t Audio_unpackSample12(uint8_t sample8)
{
    uint16_t raw = ((uint16_t)sample8) << 4;
    uint32_t scaled = (uint32_t)raw * g_volume / 5U;
    if (scaled > 4095U) scaled = 4095U;
    return (uint16_t)scaled;
}

static void delay_ms(uint32_t ms)
{
    delay_cycles(CPUCLK_FREQ / 1000U * ms);
}