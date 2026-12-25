# AI Usage & Engineering Ownership Log

This document tracks **what I build and decide myself** vs. **what AI assists with**, along with how AI is used throughout this flight controller project. The primary goal of this repo is hands-on practice in embedded systems, STM32 firmware, and flight control engineering—so AI is used as a research assistant, documentation helper, and code reviewer rather than a replacement for writing and understanding the firmware.

---

## How I Am Using AI in This Project

### AI Role (Assistant / Mentor / Tooling)
* **Hardware & datasheet research:** Locating official MCU/sensor/radio datasheets, open-source pinout references (Betaflight/ArduPilot targets), and wire-protocol specifications.
* **Diagrams & documentation:** Generating visual wiring/bus diagrams, organizing reference files, and maintaining markdown documentation.
* **Concept & architecture explanations:** Comparing flight controller architectures (e.g., Betaflight bare-metal vs. Crazyflie FreeRTOS), pointing out STM32 peripheral gotchas (e.g., 9-bit word length for SBUS 8E2, DMA stream conflicts), and explaining control/DSP theory.
* **Code review & debugging support:** Reviewing code I write, helping trace register misconfigurations against RM0090 / sensor datasheets, and suggesting bench-test procedures.
* **Repo & build boilerplate:** Helping with Git setup, `.gitignore`, and non-core scripting when explicitly requested.

### My Role (Firmware Engineer / Project Owner)
* **Hardware build & verification:** Sourcing parts, soldering, power/continuity checks, smoke-stopper bring-up, radio binding, and physical bench/flight testing.
* **Firmware design & implementation:** Choosing the software architecture, configuring STM32 peripherals, and writing the flight controller drivers and control loops (IMU, SBUS, ESC PWM/DShot, sensor fusion, PID, failsafe, OSD, VTX).
* **Validation & tuning:** Verifying signals on hardware (serial logs, OSD output, motor direction/spin tests with props off), tuning PIDs, and owning every line of code flashed to the quadcopter.

---

## Responsibility Breakdown

| Project Area | What I Do | What AI Does |
| :--- | :--- | :--- |
| **Hardware Selection & Wiring** | Choose components, design system block diagram, solder & assemble drone | Verify voltage/pin compatibility, flag hardware gotchas (e.g., 4S limit on GS30 ESCs, shared pins) |
| **Datasheets & Protocols** | Read specs and verify behavior on real hardware | Locate/download official datasheets, summarize register maps and protocol frames |
| **Firmware Architecture** | Decide language, bare-metal vs. RTOS, module boundaries, and loop rates | Compare reference architectures (Betaflight, Crazyflie, ArduPilot) and trade-offs |
| **Driver & Control Code** | Write, flash, and own the embedded firmware code | Explain registers, review my code, suggest edge-case fixes when asked |
| **Bench & Flight Testing** | Run all hardware tests (props off on bench), measure voltages/signals, fly & tune | Suggest structured bring-up steps and troubleshooting checklists |
| **Documentation & Git** | Review/approve commits, track milestones, maintain project direction | Help format docs, generate diagrams, organize reference folders |

---

## Activity Log

| Date | Milestone / Area | What I Did | What AI Did |
| :--- | :--- | :--- | :--- |
| 2026-12-24 | **Hardware & Block Diagram** | Selected and sourced all drone hardware (Matek F405-CTR, 4× Spedix GS30 30A, FrSky XM+, Tramp HV, 5040 props) and created the system block diagram | Identified exact MCU pin mappings from Betaflight/ArduPilot target configs and summarized SBUS, DShot, BLHeli_32 telemetry, AT7456E OSD, and IRC Tramp protocols |
| 2026-12-24 | **Datasheets & Wiring Diagram** | Requested local datasheets, evaluated/removed unrelated third-party reference schematic, and requested a Matek-specific PDF diagram | Downloaded official MCU/sensor/OSD/ESC/RX datasheets & Matek wiring photos; generated [Matek_F405CTR_Connection_Diagram.pdf](datasheets/flight_controller/Matek_F405CTR_Connection_Diagram.pdf) from verified target configs |
| 2026-12-24 | **Architecture & Bench Research** | Researched OSD testing, FPV goggle options, and bare-metal vs. RTOS architectures (Betaflight vs. Crazyflie) | Provided AT7456E SPI/internal-sync test procedure, analog goggle options, and Betaflight vs. Crazyflie software architecture comparison |
| 2026-12-24 | **Repository Setup & Organization** | Created GitHub repo (`Cho-Chong/FpvDrone`), decided datasheet folder organization & tracking policy | Linked workspace (`sha256` git init + remote), organized `datasheets/` into subfolders, documented exact source URLs in [datasheets/README.md](datasheets/README.md), and created this log |
| 2026-12-24 | **Toolchain & Empty Build Scaffold** | Selected Option A (C/C++ in VS Code), installed STM32CubeProgrammer, and connected Matek F405-CTR in DFU mode | Installed ARM GNU Toolchain (`16.2.Rel1`), CMake (`4.5.2`), Ninja (`1.13.2`); fetched official ARM/ST CMSIS headers & startup for `STM32F405xx`; created CMake/linker/VS Code config and empty `src/main.c`; backed up stock 1 MB flash |
| 2026-12-24 | **Milestone: `manual-blinky`** | Wrote bare-metal GPIO driver (`Gpio_SetMode`, `Gpio_Set`, `Gpio_Reset`) and LED blinky on `PB9` in `src/main.c` using RM0090 registers, built and verified on Matek F405-CTR | Provided STM32F4 blinky links, explained `ODR` vs `BSRR` and default 16 MHz HSI clock, fixed VS Code `tasks.json` PATH/DFU flags, reviewed `src/main.c` compile issues, and flashed binary via `STM32_Programmer_CLI` |
| 2026-12-24 | **Software Architecture Planning (IMU, Control Loops, SBUS)** | Explored IMU filtering/estimation trade-offs (Complementary/Mahony vs. EKF), Acro vs. Angle mode switching, Quad-X mixing, and SBUS/failsafe concepts; initiated `sw_design/` folder; decided on C++20, hybrid 8 kHz bare-metal ISR + FreeRTOS architecture, and configurable multi-sink (`USART1` + `MicroSD`) logging | Explained IMU/MEMS internals, EKF pros/cons, Quad-X mixer physics, SBUS/EdgeTX, modern FC porting targets, and robotics stack parallels; created standalone [sw_design/flight_control_loops.html](sw_design/flight_control_loops.html), [sw_design/sw_architecture.html](sw_design/sw_architecture.html) (with open IPC areas for user design), and [sw_design/README.md](sw_design/README.md); enabled C++20 in `CMakeLists.txt` and renamed `src/main.c` → `src/main.cpp`; researched FreeRTOS `ARM_CM4F` boilerplate requirements |
| 2026-12-24 | **Milestone: `working-logging-infra` (FreeRTOS, FatFs, Nanopb & SPI3 DMA SD Logging)** | Chose CMake `FetchContent` for FreeRTOS (`V11.3.3`), ChaN FatFs (`R0.16`), and Nanopb (`0.4.9.3`); designed composition-based `Logger` + `RingBuffer` + injected `ILogSink` (`USART1` else `MicroSD`); drafted `src/Interfaces/ILogger.h`; downloaded SD Physical Layer Simplified Spec v9.10; verified end-to-end MicroSD logging live on Matek F405-CTR (`LOG000.BIN`, 149 packets / 4,450 B, 0 errors) | Wired FreeRTOS (`GCC_ARM_CM4F`, `heap_4`), FatFs (`R0.16`), and Nanopb (`0.4.9.3` + auto `log.proto` codegen) into `CMakeLists.txt`; created `FreeRTOSConfig.h`, `ffconf.h`, `proto/log.proto` + `log.options`, `ILogger.h`, `RingBuffer.h`, `ILogSink.h`, `SdLogSink`, `Spi3Dma` (`PB3/4/5` + `PC1` + `DMA1 S2/S7`), `SdCardSpi`, and `DiskIo.cpp`; plumbed `LogTask` + `BlinkTask` dummy test logging in `src/main.cpp`; flashed via DFU; wrote zero-dependency decoders (`tools/decode_log.py`, `tools/decode_log.ps1`) and decoded `H:\LOG000.BIN` |
| 2026-12-24 | **Milestone: `basic-imu-with-debug` (168 MHz, Vyukov MPSC, BSP, SPI1 DMA MPU-6000 & Log Viewer)** | Identified `ILogger` copy overhead and drove architectural move to Vyukov lock-free MPSC zero-copy ring buffer, concrete singleton `Logger`, portable BSP/HAL layering (`Boards/MatekF405Ctr`, `ISpiDevice`, `IBlockDevice`, `IImu`/`ImuManager`), 168 MHz max clock, and 8 kHz bare-metal loop; bench-tested live MPU-6000 360° roll playback on Matek F405-CTR and caught Euler wrap-around bug in visualizer | Upgraded `RingBuffer.h` to Vyukov lock-free MPSC + `Logger` singleton; split tasks (`Tasks/`) & `FastLoop` (`Control/`); implemented `Hal/Stm32f4/` (`SystemClock` 168 MHz, `Spi1Dma` DMA2 S2/S5, `Spi3Dma`, `GpioLed`, `FastLoopTimer` TIM7 8 kHz), `Boards/MatekF405Ctr/`, `ImuManager`, and `Mpu6000` driver with init/error logging across SD and IMU; created offline 3D Quaternion Mahony browser log viewer (`tools/log_viewer.html`) and PowerShell generator (`tools/visualize_log.ps1`); flashed via DFU |
| 2026-12-25 | **Milestone: `plumbing-done-except-osd` (PC3 EXTI, ADC Power, BDShot600, BMP280, SBUS/CRSF, HealthMonitor & Host Sim/Unit Tests)** | Directed unified Nanopb proto reuse across sensors/motors/health/system, switched 8 kHz loop to `PC3` IMU DRDY, requested BitbangDShot600 + Bidirectional DShot, BMP280 barometer, SBUS/CRSF RC receiver layering, safety health-check task, host unit-test & quad simulator layering, `-O2` Release default, and origin-based altitude visualization; began `src/Control/PID.h` for tunable PID; bench-tested and caught BMP280 zero-reading bug | Implemented `ExtiTrigger` (`PC3`), `AdcPowerSense` (`ADC1+DMA2_S0`), `DShotCodec` + `MotorManager` + `BitbangDShot` (`TIM8+DMA2_S1`), `I2c1` + `Bmp280`/`Bmp280Math` + `BaroManager`/`BaroTask`, `UartRxDma` + `SbusParser`/`CrsfParser` + `RcManager`/`RcTask`, `HealthMonitor`/`HealthTask`, `SeqLock`, `PlatformTime` seam, 116 host unit/simulator tests (`tests/` + `QuadPlant`), VS Code build/flash/test tasks, and altitude-aware `tools/log_viewer.html`; fixed `I2c1::Init()` omission and optimized BDShot RX + Release `-O2` build; flashed via DFU |
| *TBD* | **Phase 5: Control Loop, Tunable PID & Mixer** | *Implement rate/angle PID (`src/Control/PID.h`), attitude estimator, quad-X mixer, and field-tunable config* | *—* |
| *TBD* | **Phase 6: OSD & VTX** | *Implement AT7456E SPI2 OSD and ImmersionRC Tramp HV `TX3` control* | *—* |
