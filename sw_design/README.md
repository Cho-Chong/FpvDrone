# Software Design & Architecture

Architecture notes, diagrams, and subsystem interface plans for the Matek F405-CTR flight controller firmware (**Embedded C++20**).

## Diagrams
* [sw_architecture.html](sw_architecture.html) — Hybrid architecture diagram: **8 kHz Bare-Metal ISR** (above FreeRTOS) + **FreeRTOS tasks**, priorities, frequencies, multi-sink `USART1` / `MicroSD` logger, and open IPC/data-sharing design areas.
* [flight_control_loops.html](flight_control_loops.html) — Interactive control-loop explorer (Acro rate loop, Cascaded Angle loop, PID derivative-on-measurement + Quad-X mixer sandbox).

---

## High-Level Architecture Decisions
1. **Language:** Embedded C++20 (`-fno-exceptions -fno-rtti -fno-threadsafe-statics`, static/no-heap in flight paths).
2. **Execution Model (Hybrid):**
   * **Hard Real-Time Bare-Metal ISR Domain (`NVIC Priority 1–3`):** Runs the **8 kHz PID flight loop** (`PC3` EXTI → `SPI1` DMA MPU-6000 → PID/Mixer → `TIM3`/`TIM8` DShot600) *above* `configMAX_SYSCALL_INTERRUPT_PRIORITY` (`5`) so FreeRTOS critical sections never introduce jitter.
   * **FreeRTOS Domain (`NVIC Priority 5–15`, `1 kHz` tick):** Runs slower, event-driven, and I/O-bound tasks (`RcRxTask`, `SystemSafetyTask`, `Estimator/BaroTask`, `OsdTask`, `VtxTask`, `LogRouterTask`).
3. **Composition-Based Priority-Fallback Logging:** `Logger : ILogger` owns a `RingBuffer<drone_LogPacket>`, a low-priority FreeRTOS `LogTask` (running Nanopb `pb_encode_delimited()`), and an **injected `ILogSink`** — selecting **`UartLogSink` (`USART1` `PA9/PA10`) if enabled**, otherwise **`SdLogSink` (`FatFs` + `MicroSD SPI3`)** if mounted (else no-op/drop) — never blocking the 8 kHz flight loop.
4. **Portability Goals:**
   * **RC Receiver (`rc_sbus` → `rc_crsf`):** Protocol-agnostic `rc_input` separated from pluggable `RcBackend` (`init`, `poll`, optional `send_telemetry`).
   * **OSD Display (`osd_at7456e` → `osd_msp_dp`):** Hardware-agnostic virtual character grid (`rows × cols`) separated from `OsdBackend`.
   * **Board / MCU Portability (`core/` / `drivers/` / `hal/` / `boards/`):** Clean 4-layer split so porting to modern F405 (`Matek F405-HDTE`, `SpeedyBee F405 V5`) or H743 (`Matek H743-SLIM`) boards touches only `boards/`, `hal/`, and new sensor drivers.

---

## FreeRTOS Integration Checklist (Boilerplate Reference)
* **Official Kernel Repo:** `https://github.com/FreeRTOS/FreeRTOS-Kernel` (recommended: latest `V11.1.0`+ tag via git submodule or `third_party/freertos/`).
* **Required Port for STM32F405:** `GCC_ARM_CM4F` (`portable/GCC/ARM_CM4F/port.c` + `portmacro.h`, matching our `-mfpu=fpv4-sp-d16 -mfloat-abi=hard` flags).
* **Memory Model:** `heap_4.c` (coalescing allocator) or pure static allocation (`configSUPPORT_STATIC_ALLOCATION = 1`, `configSUPPORT_DYNAMIC_ALLOCATION = 0`).
* **Required Boilerplate Files:**
  * `FreeRTOSConfig.h` — sets `configCPU_CLOCK_HZ` (`SystemCoreClock`), `configTICK_RATE_HZ` (`1000`), `configPRIO_BITS` (`4` on STM32F4), `configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY` (`5`), `configLIBRARY_LOWEST_INTERRUPT_PRIORITY` (`15`), and maps the 3 Cortex-M handlers:
    * `#define vPortSVCHandler     SVC_Handler`
    * `#define xPortPendSVHandler  PendSV_Handler`
    * `#define xPortSysTickHandler SysTick_Handler`
  * Call `NVIC_SetPriorityGrouping(0)` (CMSIS Priority Group 4 = 4 preemption bits, 0 subpriority bits) in startup before starting the scheduler!
