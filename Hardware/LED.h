#ifndef _LED_H
#define _LED_H
#include "main.h"

void LED_OFF(GPIO_TypeDef *GPIOx, uint16_t GPIO_Pin);

void LED_ON(GPIO_TypeDef *GPIOx, uint16_t GPIO_Pin);


void LED_Toggle(GPIO_TypeDef *GPIOx, uint16_t GPIO_Pin);

#endif


