#include "sma.h"

void SMA_Init(sma_t* sma, ADC_HandleTypeDef *hadc)
{
    uint32_t raw = (uint16_t)HAL_ADC_GetValue(hadc);

    sma->sum = 0;

    for (uint8_t i = 0; i < SMA_VALUES_COUNT; i++) {
        sma->values[i] = raw;
        sma->sum += raw;
    }
}

void SMA_Update(sma_t* sma, uint32_t value)
{
    sma->sum -= sma->values[sma->index];
    sma->sum += value;
    sma->values[sma->index] = value;
    sma->index++;
    sma->index %= SMA_VALUES_COUNT;
}

uint32_t SMA_Get(sma_t* sma)
{
    return sma->sum / SMA_VALUES_COUNT;
}
