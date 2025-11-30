#include "LED.h"

void LED_OFF(GPIO_TypeDef *GPIOx, uint16_t GPIO_Pin)
{
    HAL_GPIO_WritePin(GPIOx,  GPIO_Pin,GPIO_PIN_SET);
}

void LED_ON(GPIO_TypeDef *GPIOx, uint16_t GPIO_Pin)
{
    HAL_GPIO_WritePin(GPIOx,  GPIO_Pin,GPIO_PIN_RESET);
}

void LED_Toggle(GPIO_TypeDef *GPIOx, uint16_t GPIO_Pin)
{
    HAL_GPIO_TogglePin(GPIOx,GPIO_Pin);
}


