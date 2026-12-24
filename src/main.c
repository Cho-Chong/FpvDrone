#include "stm32f4xx.h"

/// See section 8.4.1 of stm32f405 datasheet
typedef enum
{
    GPIO_INPUT = 0,
    GPIO_OUTPUT,
    GPIO_AF,
    GPIO_ANALOG
} GPIO_MODE;

/// pin is zero based
static void Gpio_SetMode(GPIO_TypeDef* GPIO, GPIO_MODE mode, uint8_t pin)
{
    uint32_t pin_mask = 0x3 << (pin * 2);   

    GPIO->MODER &= ~pin_mask;
    GPIO->MODER |= mode << (pin * 2);
}

static void Gpio_Set(GPIO_TypeDef* GPIO, uint8_t pin)
{
    uint32_t pin_mask = 1 << pin;
    GPIO->BSRR = pin_mask;
}

static void Gpio_Reset(GPIO_TypeDef* GPIO, uint8_t pin)
{
    uint32_t pin_mask = 1 << (pin + 16);
    GPIO->BSRR = pin_mask;
}

static void spin(volatile uint32_t count)
{
    while (count--)
    {
        __NOP(); // CMSIS "nop" instruction so GCC doesn't optimize the loop away
    }
}

int main(void)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOBEN;
    
    Gpio_SetMode(GPIOB, GPIO_OUTPUT, 9);
    while (1)
    {
        Gpio_Set(GPIOB, 9);
        spin(100000);
        Gpio_Reset(GPIOB, 9);
        spin(100000);
    }
}
