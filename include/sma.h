#ifndef SMA_H
#define SMA_H

#include "stm32f4xx_hal.h"
#include <stdint.h>
#include <stdbool.h>

#define SMA_VALUES_COUNT 10

typedef struct sma_t
{
    uint16_t values[SMA_VALUES_COUNT];
    uint32_t sum;
    uint8_t index;
    bool inited;
} sma_t;



void SMA_Init(sma_t* sma, ADC_HandleTypeDef *hadc);
void SMA_Update(sma_t* sma, uint32_t value);
uint32_t SMA_Get(sma_t* sma);

#endif