/**
 * @file bsp_adc.c
 * @brief ADC voltage measurement encapsulates implementation.
 * @author Gao Xing
 * @date 2025/3/8
 * @version 1.0
 */

#include "bsp_ADC.h"
#include "main.h"

/** @brief ⲿADC */
extern ADC_HandleTypeDef hadc1;
extern ADC_HandleTypeDef hadc3;

/** @brief ѹֵοڲ */
volatile float voltage_vrefint_proportion = 8.0586080586080586080586080586081e-4f;

/** @brief صѹѹϵ (22K + 200K) / 22K = 10.09 */
const float BATTERY_VOLTAGE_DIVIDER = 10.090909090909090909090909090909f;

//------------------------------------------------------------------------------

/**
 * @brief ȡָADCͨԭʼֵ
 * @param ADCx ADCָ
 * @param ch ADCͨ
 * @return ͨԭʼֵ
 */
static uint16_t getAdcChannelValue(ADC_HandleTypeDef *ADCx, uint32_t ch)
{
    static ADC_ChannelConfTypeDef sConfig = {0};
    sConfig.Channel = ch;
    sConfig.Rank = 1;
    sConfig.SamplingTime = ADC_SAMPLETIME_3CYCLES;

    if (HAL_ADC_ConfigChannel(ADCx, &sConfig) != HAL_OK)
    {
        Error_Handler();
    }

    HAL_ADC_Start(ADCx);
    HAL_ADC_PollForConversion(ADCx, 10);
    return (uint16_t)HAL_ADC_GetValue(ADCx);
}

/**
 * @brief ʼڲοѹУ׼ֵ
 * @details ͨβڲοѹת
 */
void initVrefintCalibration(void)
{
    uint8_t i = 0;
    uint32_t total_adc = 0;

    // β׼ȷ
    for (i = 0; i < 200; i++)
    {
        total_adc += getAdcChannelValue(&hadc1, ADC_CHANNEL_VREFINT);
    }

    // ϵ (1.2VΪڲοѹ׼ֵ)
    voltage_vrefint_proportion = 200 * 1.2f / total_adc;
}

/**
 * @brief ȡصѹֵ
 * @return صѹֵ(V)
 * @details ͨADC3ͨ8ȡѹĵصѹתʵֵ
 */
float getBatteryVoltage(void)
{
    float voltage;
    uint16_t adc_value = 0;

    // ȡADCԭʼֵ
    adc_value = getAdcChannelValue(&hadc3, ADC_CHANNEL_8);

    // תΪʵʵѹֵ: ԭʼֵ * ڲο * ѹ
    voltage = (float)adc_value * voltage_vrefint_proportion * BATTERY_VOLTAGE_DIVIDER;

    return voltage;
}

//------------------------------------------------------------------------------
/*Ϊѹʵ*/

/** @brief ȫֵѹʵ */
Voltage_Monitor_s voltage_monitor = {0};

/**
 * @brief ʼѹ
 * @param monitor ѹָ
 * @param low_threshold ͵ֵ(V)
 * @param critical_threshold Σյֵ(V)
 */
void initVoltageMonitor(Voltage_Monitor_s *monitor, float low_threshold, float critical_threshold)
{
    monitor->low_threshold = low_threshold;
    monitor->critical_threshold = critical_threshold;
    monitor->last_check_time = 0;
    monitor->status = VOLTAGE_NORMAL;

    // ʼοѹУ׼
    initVrefintCalibration();
}

/**
 * @brief µѹ״̬
 * @param monitor ѹָ
 * @details ڼصѹ״̬
 * @note Ҫѭжڵ
 */
void updateVoltageMonitor(Voltage_Monitor_s *monitor)
{
    uint32_t current_time = HAL_GetTick();

    // ÿ1000msһεѹ
    if (current_time - monitor->last_check_time >= VOLTAGE_CHECK_INTERVAL)
    {
        monitor->last_check_time = current_time;
        monitor->current_voltage = getBatteryVoltage();

        // µѹ״̬
        if (monitor->current_voltage < monitor->critical_threshold)
        {
            monitor->status = VOLTAGE_CRITICAL;
        }
        else if (monitor->current_voltage < monitor->low_threshold)
        {
            monitor->status = VOLTAGE_LOW;
        }
        else
        {
            monitor->status = VOLTAGE_NORMAL;
        }
    }
}

/**
 * @brief ȡǰѹ״̬
 * @param monitor ѹָ
 * @return ѹ״̬öֵ
 */
Voltage_Status_e getVoltageStatus(Voltage_Monitor_s *monitor)
{
    return monitor->status;
}

/**
 * @brief ȡǰѹֵ
 * @param monitor ѹָ
 * @return ǰѹֵ(V)
 */
float getCurrentVoltage(Voltage_Monitor_s *monitor)
{
    return monitor->current_voltage;
}
