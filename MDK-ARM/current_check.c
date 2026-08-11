#include "all.h"
#define ADC_FILTER_SAMPLE_COUNT  6U
#define ADC_DMA_PAIR_COUNT      48U
#define ADC_DMA_BUFFER_LENGTH   (ADC_DMA_PAIR_COUNT * 2U)
#define ADC_DMA_HALF_PAIR_COUNT (ADC_DMA_PAIR_COUNT / 2U)
#define POWER_ZERO_OFFSET_W     10.0f
#define POWER_LIMIT_W         1500.0f
#define CURRENT_LIMIT_A         40.0f
#define CURRENT_RECOVERY_A      35.0f
#define OVERCURRENT_TRIP_MS   2000U
#define OVERPOWER_TRIP_MS     2000U
#define WORKING_POWER_LIMIT_W  1400.0f
#define WORKING_CURRENT_LIMIT_A 35.0f
/* 60 A with the current conversion: raw / 4096 * 3.3 V * 20 A/V. */
#define FAST_OVERCURRENT_ADC_RAW 3724U
#define POWER_KP                 0.15f
#define POWER_KI                 0.004f
#define POWER_DEADBAND_W        10.0f

volatile uint16_t testbuffer[ADC_DMA_BUFFER_LENGTH] = {0};

float current_valve = 0.0f;
float voltage_valve = 0.0f;
float power_valve = 0.0f;

static volatile uint16_t filtered_current_raw = 0U;
static volatile uint16_t filtered_voltage_raw = 0U;
static volatile uint32_t adc_filter_generation = 0U;
static volatile uint8_t adc_filter_ready = 0U;
static float power_pi_integral = 0.0f;

static int ApplyOperatingLimits(int desired_pwm)
{
    int limited_magnitude;

    if ((power_valve < WORKING_POWER_LIMIT_W) &&
        (current_valve < WORKING_CURRENT_LIMIT_A))
    {
        return desired_pwm;
    }

    limited_magnitude = abs(pwm_current) - PWM_RAMP_STEP_PERMILLE;
    if (limited_magnitude < 0) limited_magnitude = 0;

    if (abs(desired_pwm) > limited_magnitude)
    {
        return (desired_pwm < 0) ? -limited_magnitude : limited_magnitude;
    }

    return desired_pwm;
}

static uint16_t TrimmedMeanChannel(uint32_t first_pair, uint32_t channel_offset)
{
    uint32_t sum = 0U;
    uint16_t minimum = 0xFFFFU;
    uint16_t maximum = 0U;
    uint32_t i;

    for (i = 0U; i < ADC_FILTER_SAMPLE_COUNT; i++)
    {
        uint16_t sample = testbuffer[((first_pair + i) * 2U) + channel_offset];
        sum += sample;
        if (sample < minimum) minimum = sample;
        if (sample > maximum) maximum = sample;
    }

    return (uint16_t)((sum - minimum - maximum) /
                      (ADC_FILTER_SAMPLE_COUNT - 2U));
}

static void PublishFilteredBlock(uint32_t first_pair)
{
    uint16_t current_raw = TrimmedMeanChannel(first_pair, 0U);
    uint16_t voltage_raw = TrimmedMeanChannel(first_pair, 1U);

    filtered_current_raw = current_raw;
    filtered_voltage_raw = voltage_raw;
    adc_filter_generation++;
    adc_filter_ready = 1U;
}

void HAL_ADC_ConvHalfCpltCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc == &hadc1)
    {
        PublishFilteredBlock(ADC_DMA_HALF_PAIR_COUNT - ADC_FILTER_SAMPLE_COUNT);
    }
}

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc == &hadc1)
    {
        PublishFilteredBlock(ADC_DMA_PAIR_COUNT - ADC_FILTER_SAMPLE_COUNT);
    }
}

void ADC_init()
{
    ADC_AnalogWDGConfTypeDef watchdog = {0};

    if (HAL_ADCEx_Calibration_Start(&hadc1) != HAL_OK)
    {
        Motor_FaultShutdown(FAULT_CODE_ADC_ERROR);
        return;
    }

    watchdog.WatchdogNumber = ADC_ANALOGWATCHDOG_1;
    watchdog.WatchdogMode = ADC_ANALOGWATCHDOG_SINGLE_REG;
    watchdog.Channel = ADC_CHANNEL_5;
    watchdog.ITMode = ENABLE;
    watchdog.HighThreshold = FAST_OVERCURRENT_ADC_RAW;
    watchdog.LowThreshold = 0U;
    if (HAL_ADC_AnalogWDGConfig(&hadc1, &watchdog) != HAL_OK)
    {
        Motor_FaultShutdown(FAULT_CODE_ADC_ERROR);
        return;
    }

    HAL_NVIC_SetPriority(ADC1_IRQn, 0, 0);
    HAL_NVIC_EnableIRQ(ADC1_IRQn);

    if (HAL_ADC_Start_DMA(&hadc1, (uint32_t *)testbuffer,
                          ADC_DMA_BUFFER_LENGTH) != HAL_OK)
    {
        Motor_FaultShutdown(FAULT_CODE_ADC_ERROR);
    }
}

void HAL_ADC_LevelOutOfWindowCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc == &hadc1)
    {
        fault_trip_adc_raw = (uint16_t)HAL_ADC_GetValue(hadc);
        Motor_FaultShutdown(FAULT_CODE_OVERCURRENT);
    }
}

void Get_current_and_protect()
{
    static uint32_t processed_generation = 0U;
    static uint32_t overcurrent_accumulated_ms = 0U;
    static uint32_t overpower_accumulated_ms = 0U;
    static uint32_t last_protection_tick = 0U;
    static uint8_t overcurrent_timing = 0U;
    static uint8_t overpower_timing = 0U;
    uint32_t generation_before;
    uint32_t generation_after;
    uint32_t now;
    uint32_t elapsed_ms;
    uint16_t cur_raw;
    uint16_t vol_raw;
    float power_error;
    float pwm_output;

    if (!adc_filter_ready)
    {
        pwm_target = 0;
        return;
    }

    do
    {
        generation_before = adc_filter_generation;
        cur_raw = filtered_current_raw;
        vol_raw = filtered_voltage_raw;
        generation_after = adc_filter_generation;
    } while (generation_before != generation_after);

    if (generation_after == processed_generation)
    {
        return;
    }
    processed_generation = generation_after;

    current_valve = (float)cur_raw / 4096.0f * 3.3f * 20.0f;
    voltage_valve = (float)vol_raw / 4096.0f * 3.3f * 35.0f / 2.0f;
    power_valve = current_valve * voltage_valve;
    if (power_valve <= POWER_ZERO_OFFSET_W)
    {
        power_valve = 0.0f;
    }
    else
    {
        power_valve -= POWER_ZERO_OFFSET_W;
    }

    if (fault_latched)
    {
        pwm_target = 0;
        return;
    }

    now = HAL_GetTick();
    elapsed_ms = now - last_protection_tick;
    last_protection_tick = now;

    if (current_valve > CURRENT_LIMIT_A)
    {
        if (!overcurrent_timing)
        {
            overcurrent_timing = 1U;
            overcurrent_accumulated_ms = 0U;
        }
        else
        {
            overcurrent_accumulated_ms += elapsed_ms;
        }

        if (overcurrent_accumulated_ms >= OVERCURRENT_TRIP_MS)
        {
            fault_trip_adc_raw = cur_raw;
            Motor_FaultShutdown(FAULT_CODE_SUSTAINED_OVERCURRENT);
            return;
        }
    }
    else if (current_valve < CURRENT_RECOVERY_A)
    {
        overcurrent_timing = 0U;
        overcurrent_accumulated_ms = 0U;
    }

    if (power_valve > POWER_LIMIT_W)
    {
        if (!overpower_timing)
        {
            overpower_timing = 1U;
            overpower_accumulated_ms = 0U;
        }
        else
        {
            overpower_accumulated_ms += elapsed_ms;
        }

        if (overpower_accumulated_ms >= OVERPOWER_TRIP_MS)
        {
            fault_trip_adc_raw = cur_raw;
            Motor_FaultShutdown(FAULT_CODE_OVERPOWER);
            return;
        }
    }
    else
    {
        overpower_timing = 0U;
        overpower_accumulated_ms = 0U;
    }

    if ((control_mode == CONTROL_MODE_STOP) || (motor_direction == 0))
    {
        pwm_target = 0;
        power_pi_integral = 0.0f;
        power_pi_reset = 0;
        return;
    }

    if (control_mode == CONTROL_MODE_SPEED)
    {
        power_pi_integral = 0.0f;
        power_pi_reset = 0;
        pwm_target = ApplyOperatingLimits(speed_target_pwm);
        return;
    }

    if (power_target_valve <= 0.0f)
    {
        pwm_target = 0;
        power_pi_integral = 0.0f;
        power_pi_reset = 0;
        return;
    }

    if (power_pi_reset)
    {
        if (((motor_direction > 0) && (pwm_current > 0)) ||
            ((motor_direction < 0) && (pwm_current < 0)))
        {
            power_pi_integral = (float)abs(pwm_current);
        }
        else
        {
            power_pi_integral = 0.0f;
        }
        power_pi_reset = 0;
    }

    power_error = power_target_valve - power_valve;
    if ((power_error > -POWER_DEADBAND_W) &&
        (power_error < POWER_DEADBAND_W))
    {
        power_error = 0.0f;
    }

    power_pi_integral += POWER_KI * power_error;
    if (power_pi_integral < 0.0f) power_pi_integral = 0.0f;
    if (power_pi_integral > PWM_LIMIT_PERMILLE) power_pi_integral = PWM_LIMIT_PERMILLE;

    pwm_output = power_pi_integral + POWER_KP * power_error;
    if (pwm_output < 0.0f) pwm_output = 0.0f;
    if (pwm_output > PWM_LIMIT_PERMILLE) pwm_output = PWM_LIMIT_PERMILLE;

    pwm_target = ApplyOperatingLimits(
        motor_direction * (int)(pwm_output + 0.5f));
}

