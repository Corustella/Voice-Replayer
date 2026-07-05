#include "ti_msp_dl_config.h"
#include "bsp.h"
#include "oled_spi_V0.2.h"
#include <math.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>

#define CPU_Frq 32000000  // ??????????,MSPM0G3519???32MHz?24MHz

// ==================== ?????? ====================
#define SAMPLE_COUNT        1024    // ????,2???????
#define ADC_VREF            3.3f    // ????3.3V
#define ADC_MAX_VALUE       4095.0f // 12?ADC???

// ??SysConfig??:Sample Time 0.1ms + ???? � 104.7us/?
// ?????? 9540 Hz,??????100Hz-1KHz????
#define SAMPLE_RATE_HZ      9540.0f

// ?????(????,??????)
uint16_t adc_buffer[SAMPLE_COUNT];

// ==================== ?????? ====================
typedef struct {
    float vpp;          // ??? (V)
    float vrms;         // ??? (V)
    float freq;         // ?? (Hz)
    float duty;         // ??? (%)
    uint8_t wave_type;  // 0:???, 1:???, 2:??/???
} Signal_Data;

Signal_Data meas_result = {0};

// ==================== ???? ====================
void adc_collect_samples(void);
void calculate_vpp(void);
void calculate_vrms(void);
void calculate_freq_and_duty(void);
void recognize_waveform(void);
void display_measurement(void);
void delay_ms(uint32_t ms);

// ==================== ???? ====================
void delay_ms(uint32_t ms) {
    delay_cycles(CPU_Frq / 1000 * ms);
}

// ????????????(??3?????)
void float_to_string(float value, char* str) {
    if (value < 1.0f) {
        sprintf(str, "%.3f", value);
    } else if (value < 10.0f) {
        sprintf(str, "%.2f", value);
    } else if (value < 100.0f) {
        sprintf(str, "%.1f", value);
    } else {
        sprintf(str, "%.0f", value);
    }
}

// ==================== ADC???? ====================
/**
 * @brief ??SAMPLE_COUNT?ADC???adc_buffer??
 * ??Repeat Mode??????,??????
 */
void adc_collect_samples(void) {
    uint16_t i;
    
    // ?????????
    DL_ADC12_clearInterruptStatus(ADC12_test, DL_ADC12_INTERRUPT_MEM0_RESULT_LOADED);
    
    // ??ADC??(Sequence?? + Repeat,???????)
    DL_ADC12_startConversion(ADC12_test);
    
    // ???????????
    for (i = 0; i < SAMPLE_COUNT; i++) {
        // ????????(??MEM0??????)
        while (DL_ADC12_getRawInterruptStatus(ADC12_test, DL_ADC12_INTERRUPT_MEM0_RESULT_LOADED) 
               != DL_ADC12_INTERRUPT_MEM0_RESULT_LOADED);
        
        // ??12?ADC??(0-4095)
        adc_buffer[i] = DL_ADC12_getMemResult(ADC12_test, DL_ADC12_MEM_IDX_0);
        
        // ????,???????
        DL_ADC12_clearInterruptStatus(ADC12_test, DL_ADC12_IIDX_MEM0_RESULT_LOADED);
    }
    
    // ??ADC??(????,??????ADC????)
    DL_ADC12_stopConversion(ADC12_test);
}

// ==================== ?????? ====================

/**
 * @brief ?????(Vpp)
 * ?????????????,??????
 */
void calculate_vpp(void) {
    uint16_t i;
    uint16_t max_val = 0;
    uint16_t min_val = 4095;
    
    for (i = 0; i < SAMPLE_COUNT; i++) {
        if (adc_buffer[i] > max_val) max_val = adc_buffer[i];
        if (adc_buffer[i] < min_val) min_val = adc_buffer[i];
    }
    
    // ??????:V = (ADC/4095) * 3.3
    float v_max = (max_val / ADC_MAX_VALUE) * ADC_VREF;
    float v_min = (min_val / ADC_MAX_VALUE) * ADC_VREF;
    meas_result.vpp = v_max - v_min;
}

/**
 * @brief ?????(Vrms) - ????
 * ??:Vrms = sqrt( (1/N) * sum(Vi^2) )
 */
void calculate_vrms(void) {
    uint16_t i;
    double sum_squares = 0.0;
    float voltage;
    
    for (i = 0; i < SAMPLE_COUNT; i++) {
        voltage = (adc_buffer[i] / ADC_MAX_VALUE) * ADC_VREF;
        sum_squares += voltage * voltage;
    }
    
    meas_result.vrms = (float)sqrt(sum_squares / SAMPLE_COUNT);
}

/**
 * @brief ????????
 * ???????????????
 * ?????????????
 */
void calculate_freq_and_duty(void) {
    uint16_t i;
    uint32_t sum = 0;
    uint16_t avg_val;
    uint16_t cross_points[20];  // ???????,????20?
    uint8_t cross_count = 0;
    uint16_t high_count = 0;
    
    // 1. ??????(???)
    for (i = 0; i < SAMPLE_COUNT; i++) {
        sum += adc_buffer[i];
    }
    avg_val = sum / SAMPLE_COUNT;
    
    // 2. ????(???:??????????)
    // ?????????(?????)
    for (i = 1; i < SAMPLE_COUNT && cross_count < 20; i++) {
        // ?????
        if (adc_buffer[i] > avg_val) high_count++;
        
        // ????(???,?????????)
        if (adc_buffer[i-1] < avg_val && adc_buffer[i] >= avg_val) {
            cross_points[cross_count++] = i;
        }
    }
    
    // 3. ????
    if (cross_count >= 4) {  // ??2?????(4????)
        uint32_t total_samples = 0;
        uint8_t periods = 0;
        
        // ?????????(???????????)
        for (i = 2; i < cross_count; i += 2) {
            total_samples += (cross_points[i] - cross_points[i-2]);
            periods++;
        }
        
        if (periods > 0) {
            float avg_period_samples = (float)total_samples / periods;
            meas_result.freq = SAMPLE_RATE_HZ / avg_period_samples;
        } else {
            meas_result.freq = 0.0f;
        }
    } else {
        meas_result.freq = 0.0f;  // ???????????
    }
    
    // 4. ?????(???????)
    meas_result.duty = ((float)high_count / SAMPLE_COUNT) * 100.0f;
}

/**
 * @brief ??????
 * ??????????????????
 * 0: ???, 1: ???, 2: ??
 */
void recognize_waveform(void) {
    uint16_t i;
    uint16_t max_val = 0, min_val = 4095;
    uint16_t mid_high, mid_low;
    uint16_t mid_region_count = 0;
    float form_factor;  // ???? = Vrms / (Vpp/2)
    
    // ???????
    for (i = 0; i < SAMPLE_COUNT; i++) {
        if (adc_buffer[i] > max_val) max_val = adc_buffer[i];
        if (adc_buffer[i] < min_val) min_val = adc_buffer[i];
    }
    
    // ??????(20%-80%??)
    uint16_t range = max_val - min_val;
    mid_low = min_val + range * 0.2;
    mid_high = min_val + range * 0.8;
    
    // ????????(??????????,?????,?????)
    for (i = 0; i < SAMPLE_COUNT; i++) {
        if (adc_buffer[i] > mid_low && adc_buffer[i] < mid_high) {
            mid_region_count++;
        }
    }
    
    float mid_ratio = (float)mid_region_count / SAMPLE_COUNT;
    
    // ??????????
    if (meas_result.vpp > 0.01f) {  // ????0
        form_factor = meas_result.vrms / (meas_result.vpp / 2.0f);
    } else {
        form_factor = 0;
    }
    
    // ????
    // ??:????????(<10%),????�1.0
    // ???:???????(>40%),????�0.707
    // ???:????????,????�0.577
    
    if (mid_ratio < 0.15f) {
        meas_result.wave_type = 2;  // ??/???
    } else if (form_factor < 0.65f) {
        meas_result.wave_type = 1;  // ???
    } else {
        meas_result.wave_type = 0;  // ???
    }
}

/**
 * @brief ??????
 */
void calculate_all(void) {
    calculate_vpp();
    calculate_vrms();
    calculate_freq_and_duty();
    recognize_waveform();
}

// ==================== ???? ====================

/**
 * @brief ?OLED???????
 * ??main.c?OLED_ShowString??
 */
void display_measurement(void) {
    char str_buf[16];
    
    OLED_Clear();
    delay_ms(10);  // ???????????
    
    // ?0?:??????
    OLED_ShowString(0, 0, "Type: ");
    switch (meas_result.wave_type) {
        case 0: OLED_ShowString(40, 0, "Sine"); break;
        case 1: OLED_ShowString(40, 0, "Tri"); break;
        case 2: OLED_ShowString(40, 0, "Square"); break;
        default: OLED_ShowString(40, 0, "Unknown"); break;
    }
    
    // ?2?:?? (Hz)
    OLED_ShowString(0, 2, "Freq:");
    float_to_string(meas_result.freq, str_buf);
    OLED_ShowString(40, 2, str_buf);
    OLED_ShowString(90, 2, "Hz");
    
    // ?3?:??? (V)
    OLED_ShowString(0, 3, "Vpp:");
    float_to_string(meas_result.vpp, str_buf);
    OLED_ShowString(40, 3, str_buf);
    OLED_ShowString(90, 3, "V");
    
    // ?4?:??? (V)
    OLED_ShowString(0, 4, "Vrms:");
    float_to_string(meas_result.vrms, str_buf);
    OLED_ShowString(40, 4, str_buf);
    OLED_ShowString(90, 4, "V");
    
    // ?5?:??? (%)
    OLED_ShowString(0, 5, "Duty:");
    float_to_string(meas_result.duty, str_buf);
    OLED_ShowString(40, 5, str_buf);
    OLED_ShowString(90, 5, "%");
    
    // ?7?:????
    OLED_ShowString(0, 7, "Auto Measuring...");
}

// ==================== ??? ====================

void SignalMeter_main(void) {
    // ?????(??ADC12_test?GPIO????)
    SYSCFG_DL_init();
    
    // OLED???(??main.c)
    OLED_Init();
    delay_ms(100);
    OLED_Clear();
    delay_ms(100);
    
    // ??????(??,??main.c??)
    OLED_ShowString(20, 3, "Signal Meter");
    delay_ms(1000);
    OLED_Clear();
    
    // ???:????,??????
    while (1) {
        // 1. ????(?100ms??1024???)
        adc_collect_samples();
        
        // 2. ??????
        calculate_all();
        
        // 3. ????(??3?????,????1?)
        display_measurement();
        
        // 4. ???1?(?????????)
        // ???????0.1?,?????0.9?
        delay_ms(900);
    }
}