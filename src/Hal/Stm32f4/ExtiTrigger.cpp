#include "Hal/Stm32f4/ExtiTrigger.h"

namespace Drone::Hal::Stm32f4
{

namespace
{
constexpr std::uint8_t  kExtiPin         = 3U;
constexpr std::uint32_t kExtiIrqPriority = 2U; // < configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY (5)

ExtiCallback g_exti3_callback = nullptr;

std::uint32_t PortToExticrIndex(const GPIO_TypeDef* port) noexcept
{
    if (port == GPIOA)      { return 0U; }
    if (port == GPIOB)      { return 1U; }
    if (port == GPIOC)      { return 2U; }
    if (port == GPIOD)      { return 3U; }
    if (port == GPIOE)      { return 4U; }
    return 0U;
}

void EnableGpioClock(const GPIO_TypeDef* port) noexcept
{
    if (port == GPIOA)      { RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN; }
    else if (port == GPIOB) { RCC->AHB1ENR |= RCC_AHB1ENR_GPIOBEN; }
    else if (port == GPIOC) { RCC->AHB1ENR |= RCC_AHB1ENR_GPIOCEN; }
    else if (port == GPIOD) { RCC->AHB1ENR |= RCC_AHB1ENR_GPIODEN; }
    else if (port == GPIOE) { RCC->AHB1ENR |= RCC_AHB1ENR_GPIOEEN; }
}
} // namespace

void StartExti3Trigger(GPIO_TypeDef* port, ExtiCallback callback) noexcept
{
    if (port == nullptr || callback == nullptr)
    {
        return;
    }

    g_exti3_callback = callback;

    // 1. Enable GPIO port clock and SYSCFG clock (required for SYSCFG->EXTICR writes!)
    EnableGpioClock(port);
    RCC->APB2ENR |= RCC_APB2ENR_SYSCFGEN;
    (void)RCC->APB2ENR;

    // 2. Configure pin 3 as input with internal pull-down (active-high DRDY pulse)
    const std::uint32_t shift2 = static_cast<std::uint32_t>(kExtiPin) * 2U;
    port->MODER &= ~(0x3U << shift2);                               // Input (00)
    port->PUPDR  = (port->PUPDR & ~(0x3U << shift2)) | (0x2U << shift2); // Pull-down (10)

    // 3. Map chosen GPIO port (e.g. PC3 -> port index 2) to EXTI3 in SYSCFG->EXTICR[0]
    const std::uint32_t port_idx   = PortToExticrIndex(port);
    const std::uint32_t exti_shift = static_cast<std::uint32_t>(kExtiPin) * 4U;
    SYSCFG->EXTICR[0] = (SYSCFG->EXTICR[0] & ~(0xFU << exti_shift)) | (port_idx << exti_shift);

    // 4. Configure rising-edge trigger on EXTI line 3, clear pending flag, then unmask
    EXTI->RTSR |= EXTI_RTSR_TR3;
    EXTI->FTSR &= ~EXTI_FTSR_TR3;
    EXTI->PR    = EXTI_PR_PR3;
    EXTI->IMR  |= EXTI_IMR_MR3;

    // 5. Enable EXTI3 NVIC interrupt at bare-metal priority 2 (above FreeRTOS)
    NVIC_SetPriority(EXTI3_IRQn, kExtiIrqPriority);
    NVIC_EnableIRQ(EXTI3_IRQn);
}

} // namespace Drone::Hal::Stm32f4

extern "C" void EXTI3_IRQHandler(void)
{
    if ((EXTI->PR & EXTI_PR_PR3) == 0U)
    {
        return;
    }
    EXTI->PR = EXTI_PR_PR3;

    if (Drone::Hal::Stm32f4::g_exti3_callback != nullptr)
    {
        Drone::Hal::Stm32f4::g_exti3_callback();
    }
}
