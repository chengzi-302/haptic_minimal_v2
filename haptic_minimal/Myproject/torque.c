#include "torque.h"

#define ADC_COUNTS_PER_RANGE 4096.0f
/* Sensor certificate 261107168: 50 N.m, 1.2 mV/V (tested at 10 V). */
#define SENSOR_RATED_TORQUE_NM 50.0f
#define SENSOR_SENSITIVITY_V_PER_V 0.0012f

static ADC_HandleTypeDef torque_adc;
static float zero_counts = TORQUE_ZERO_ADC_COUNTS;
volatile float torque_nm_per_count;

HAL_StatusTypeDef Torque_Init(void)
{
    GPIO_InitTypeDef gpio = {0};
    ADC_ChannelConfTypeDef channel = {0};
    HAL_StatusTypeDef status;
#ifndef TORQUE_CALIBRATED_NM_PER_COUNT
    float gain;
#endif

    if (TORQUE_GAIN_RESISTOR_OHM <= 0.0f || TORQUE_BRIDGE_EXCITATION_V <= 0.0f ||
        TORQUE_ADC_REFERENCE_V <= 0.0f || TORQUE_SECOND_STAGE_GAIN <= 0.0f) {
        return HAL_ERROR;
    }
#ifdef TORQUE_CALIBRATED_NM_PER_COUNT
    torque_nm_per_count = TORQUE_CALIBRATED_NM_PER_COUNT;
#else
    gain = (1.0f + 49400.0f / TORQUE_GAIN_RESISTOR_OHM) * TORQUE_SECOND_STAGE_GAIN;
    torque_nm_per_count = (TORQUE_DIRECTION * SENSOR_RATED_TORQUE_NM * TORQUE_ADC_REFERENCE_V) /
                          (ADC_COUNTS_PER_RANGE * gain * TORQUE_BRIDGE_EXCITATION_V *
                           SENSOR_SENSITIVITY_V_PER_V);
#endif

    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_ADC2_CLK_ENABLE();
    gpio.Pin = GPIO_PIN_4;
    gpio.Mode = GPIO_MODE_ANALOG;
    gpio.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOC, &gpio);

    torque_adc.Instance = ADC2;
    torque_adc.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;
    torque_adc.Init.Resolution = ADC_RESOLUTION_12B;
    torque_adc.Init.ScanConvMode = DISABLE;
    torque_adc.Init.ContinuousConvMode = DISABLE;
    torque_adc.Init.DiscontinuousConvMode = DISABLE;
    torque_adc.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
    torque_adc.Init.ExternalTrigConv = ADC_SOFTWARE_START;
    torque_adc.Init.DataAlign = ADC_DATAALIGN_RIGHT;
    torque_adc.Init.NbrOfConversion = 1;
    torque_adc.Init.DMAContinuousRequests = DISABLE;
    torque_adc.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
    status = HAL_ADC_Init(&torque_adc);
    if (status != HAL_OK) {
        return status;
    }

    channel.Channel = ADC_CHANNEL_14;
    channel.Rank = 1;
    channel.SamplingTime = ADC_SAMPLETIME_84CYCLES;
    return HAL_ADC_ConfigChannel(&torque_adc, &channel);
}

HAL_StatusTypeDef Torque_SetZeroCounts(float counts)
{
    if (!(counts >= 0.0f && counts <= 4095.0f)) {
        return HAL_ERROR;
    }
    zero_counts = counts;
    return HAL_OK;
}

HAL_StatusTypeDef Torque_Read(TorqueSample *sample)
{
    HAL_StatusTypeDef status;
    uint16_t raw = 0;

    if (sample == NULL) {
        return HAL_ERROR;
    }
    status = HAL_ADC_Start(&torque_adc);
    if (status != HAL_OK) {
        return status;
    }
    status = HAL_ADC_PollForConversion(&torque_adc, 2U);
    if (status == HAL_OK) {
        raw = (uint16_t)HAL_ADC_GetValue(&torque_adc);
    }
    if (HAL_ADC_Stop(&torque_adc) != HAL_OK && status == HAL_OK) {
        status = HAL_ERROR;
    }
    if (status == HAL_OK) {
        sample->raw_counts = raw;
        sample->torque_nm = ((float)raw - zero_counts) * torque_nm_per_count;
    }
    return status;
}
