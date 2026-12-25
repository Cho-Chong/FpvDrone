#include "stm32f4xx.h"

#include "FreeRTOS.h"
#include "task.h"

#include "pb_encode.h"

#include "Interfaces/ILogSink.h"
#include "Interfaces/ILogger.h"
#include "Logging/SdLogSink.h"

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
    uint32_t pin_mask = 0x3U << (pin * 2U);

    GPIO->MODER &= ~pin_mask;
    GPIO->MODER |= static_cast<uint32_t>(mode) << (pin * 2U);
}

static void Gpio_Set(GPIO_TypeDef* GPIO, uint8_t pin)
{
    uint32_t pin_mask = 1U << pin;
    GPIO->BSRR = pin_mask;
}

static void Gpio_Reset(GPIO_TypeDef* GPIO, uint8_t pin)
{
    uint32_t pin_mask = 1U << (pin + 16U);
    GPIO->BSRR = pin_mask;
}

// --- Static Logging Objects ---
struct LogTaskContext
{
    Drone::ILogger* logger;
    Drone::ILogSink* sink;
};

static Drone::ILogger g_logger;
static Drone::SdLogSink g_sd_sink;
static LogTaskContext g_log_ctx{&g_logger, nullptr};

static void LogTask(void* param)
{
    auto* ctx = static_cast<LogTaskContext*>(param);

    // Priority-fallback sink selection:
    //   1st: USART1 sink if enabled (inject UartLogSink here once implemented)
    //   2nd: Fallback to MicroSD sink (needs SPI3 implementation in diskio)
    if (ctx->sink == nullptr)
    {
        if (g_sd_sink.Init())
        {
            ctx->sink = &g_sd_sink;
        }
    }

    uint8_t encode_buf[drone_LogPacket_size + 4U]{};
    drone_LogPacket packet = drone_LogPacket_init_zero;
    TickType_t last_flush = xTaskGetTickCount();
    bool dirty = false;

    while (1)
    {
        bool drained_any = false;
        while (ctx->logger->Pop(packet))
        {
            drained_any = true;

            if (ctx->sink != nullptr && ctx->sink->IsReady())
            {
                pb_ostream_t stream = pb_ostream_from_buffer(encode_buf, sizeof(encode_buf));
                if (pb_encode_delimited(&stream, drone_LogPacket_fields, &packet))
                {
                    if (ctx->sink->Write({encode_buf, stream.bytes_written}))
                    {
                        dirty = true;
                    }
                }
            }
        }

        // Periodically flush SD/UART sink (~1 Hz) so FAT32 file size stays persisted
        const TickType_t now = xTaskGetTickCount();
        if (dirty && (now - last_flush) >= pdMS_TO_TICKS(1000))
        {
            if (ctx->sink != nullptr && ctx->sink->IsReady())
            {
                (void)ctx->sink->Flush();
            }
            dirty = false;
            last_flush = now;
        }

        if (!drained_any)
        {
            vTaskDelay(pdMS_TO_TICKS(10));
        }
    }
}

static void BlinkTask(void* param)
{
    (void)param;

    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOBEN;
    Gpio_SetMode(GPIOB, GPIO_OUTPUT, 9);

    std::uint32_t seq = 0U;
    g_logger.Info(xTaskGetTickCount() * 1000U, "boot: FreeRTOS started");

    while (1)
    {
        const std::uint32_t ts_us = static_cast<std::uint32_t>(xTaskGetTickCount()) * 1000U;

        // Dummy text + telemetry packets to test Nanopb + RingBuffer + SdLogSink end-to-end
        g_logger.Info(ts_us, "blink heartbeat");
        if ((seq % 5U) == 0U)
        {
            g_logger.Warn(ts_us, "dummy periodic warn");
        }

        drone_TelemetryFrame telem = drone_TelemetryFrame_init_zero;
        telem.gyro_mdps[0] = static_cast<int32_t>((seq % 20U) * 100U) - 1000;
        telem.gyro_mdps[1] = static_cast<int32_t>(-((seq % 10U) * 50U));
        telem.gyro_mdps[2] = static_cast<int32_t>(seq * 10U);
        telem.accel_mg[0]  = 0;
        telem.accel_mg[1]  = 0;
        telem.accel_mg[2]  = -1000; // ~ -1g resting flat (FRD)
        telem.motor[0]     = 1000U + (seq % 100U);
        telem.motor[1]     = 1000U + ((seq + 25U) % 100U);
        telem.motor[2]     = 1000U + ((seq + 50U) % 100U);
        telem.motor[3]     = 1000U + ((seq + 75U) % 100U);
        telem.vbat_mv      = 15800U; // dummy 4S pack (15.8 V)
        g_logger.LogTelemetry(ts_us, telem);
        ++seq;

        // Visual SD status on Blue LED (PB9):
        //   Steady 1 Hz blink (500ms/500ms) = SD mounted & logging active
        //   Quick double-blink              = SD sink not ready (no card or init failed)
        const bool sink_ok = (g_log_ctx.sink != nullptr && g_log_ctx.sink->IsReady());
        if (sink_ok)
        {
            Gpio_Set(GPIOB, 9);
            vTaskDelay(pdMS_TO_TICKS(500));
            Gpio_Reset(GPIOB, 9);
            vTaskDelay(pdMS_TO_TICKS(500));
        }
        else
        {
            Gpio_Set(GPIOB, 9);
            vTaskDelay(pdMS_TO_TICKS(100));
            Gpio_Reset(GPIOB, 9);
            vTaskDelay(pdMS_TO_TICKS(100));
            Gpio_Set(GPIOB, 9);
            vTaskDelay(pdMS_TO_TICKS(100));
            Gpio_Reset(GPIOB, 9);
            vTaskDelay(pdMS_TO_TICKS(700));
        }
    }
}

int main(void)
{
    // Required before starting FreeRTOS on Cortex-M4:
    //   1) Sync SystemCoreClock (16 MHz HSI until you add 168 MHz PLL)
    //   2) All 4 NVIC bits assigned to preemption priority (Priority Group 4)
    SystemCoreClockUpdate();
    NVIC_SetPriorityGrouping(0U);

    xTaskCreate(LogTask,   "LogTask",   512, &g_log_ctx, 1, nullptr);
    xTaskCreate(BlinkTask, "BlinkTask", 256, nullptr,    1, nullptr);

    vTaskStartScheduler();

    // Should never reach here unless FreeRTOS heap is insufficient
    while (1)
    {
    }
}
