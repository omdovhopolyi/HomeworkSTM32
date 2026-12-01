#ifndef SMA_H
#define SMA_H

#include "stm32f4xx_hal.h"
#include <stdint.h>
#include <stdbool.h>

#define SMA_VALUES_COUNT 15
#define SMA_INDEX_MASK SMA_VALUES_COUNT

typedef struct sma_t
{
    uint16_t values[SMA_VALUES_COUNT];
    uint32_t sum;
    uint8_t index;
    bool inited;
} sma_t;

void SMA_Init(sma_t* sma, ADC_HandleTypeDef *hadc);
uint32_t SMA_Get(sma_t* sma, uint32_t value);

#endif