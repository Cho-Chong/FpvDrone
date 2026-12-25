# Hardware Datasheets, Manuals & Sources

Organized reference documentation for this custom **STM32F405** FPV quadcopter flight controller build:

* **Flight Controller:** Matek Systems F405-CTR (STM32F405RGT6, MPU-6000, BMP280, AT7456E OSD, MicroSD, PDB + 5V/2A BEC)
* **ESCs:** 4× Spedix GS30 30A BLHeli_32 (2–4S)
* **Receiver:** FrSky XM+ (ACCST D16, 16CH SBUS)
* **VTX:** ImmersionRC Tramp HV 5.8 GHz (International Version, IRC Tramp telemetry)
* **Camera:** Analog FPV Camera (CVBS → AT7456E → Tramp HV)

---

## Directory Structure & Sources

### `mcu/` — STM32F405RGT6 Microcontroller
| File | Description | Source / Origin |
| :--- | :--- | :--- |
| [STM32F405RG_Datasheet_DS8626.pdf](mcu/STM32F405RG_Datasheet_DS8626.pdf) | Device datasheet (DS8626): pinouts, AF mux tables, electrical ratings | STMicroelectronics — `https://www.st.com/resource/en/datasheet/stm32f405rg.pdf` |
| [STM32F405_ReferenceManual_RM0090.pdf](mcu/STM32F405_ReferenceManual_RM0090.pdf) | Complete peripheral register manual (RM0090): RCC, GPIO, TIM, DMA, SPI, I2C, USART, ADC, USB | STMicroelectronics — `https://www.st.com/resource/en/reference_manual/rm0090-stm32f405415-stm32f407417-stm32f427437-and-stm32f429439-advanced-armbased-32bit-mcus-stmicroelectronics.pdf` |
| [STM32_CortexM4_ProgrammingManual_PM0214.pdf](mcu/STM32_CortexM4_ProgrammingManual_PM0214.pdf) | ARM Cortex-M4 core programming manual (PM0214): NVIC, SysTick, FPU, SCB | STMicroelectronics — `https://www.st.com/resource/en/programming_manual/pm0214-stm32-cortexm4-mcus-and-mpus-programming-manual-stmicroelectronics.pdf` |
| [STM32_BootMode_AN2606.pdf](mcu/STM32_BootMode_AN2606.pdf) | System memory boot mode application note (AN2606): built-in USB DFU flashing | STMicroelectronics — `https://www.st.com/resource/en/application_note/an2606-stm32-microcontroller-system-memory-boot-mode-stmicroelectronics.pdf` |

### `flight_controller/` — Matek Systems F405-CTR
> **Note:** Matek Systems does not publish proprietary component-level circuit schematics. The authoritative MCU-to-pad netlist comes from the verified Betaflight and ArduPilot hardware target files below, paired with Matek's official wiring diagrams.

| File | Description | Source / Origin |
| :--- | :--- | :--- |
| [Matek_F405CTR_Connection_Diagram.pdf](flight_controller/Matek_F405CTR_Connection_Diagram.pdf) | Custom 2-page vector diagram of internal STM32F405 buses, external wiring for this build, pinout table, and protocol cheat sheet | **Generated in this repo** directly from `Matek_F405CTR_Betaflight_config.h` and `Matek_F405CTR_ArduPilot_hwdef.dat` |
| [Matek_F405CTR_Betaflight_config.h](flight_controller/Matek_F405CTR_Betaflight_config.h) | Official Betaflight unified target pinout, timers, DMA options, `SYSTEM_HSE_MHZ 8`, `GYRO_1_ALIGN CW270_DEG` | Betaflight Config Repo — `https://github.com/betaflight/config/blob/master/configs/MTKS/MATEKF405CTR/config.h` |
| [Matek_F405CTR_ArduPilot_hwdef.dat](flight_controller/Matek_F405CTR_ArduPilot_hwdef.dat) | Official ArduPilot ChibiOS hardware definition (ADC channels, SPI modes, BMP280 `0x76`, timer assignments) | ArduPilot Repo — `https://github.com/ArduPilot/ardupilot/blob/master/libraries/AP_HAL_ChibiOS/hwdef/MatekF405/hwdef.dat` |
| [diagrams/F405-CTR_layout.jpg](flight_controller/diagrams/F405-CTR_layout.jpg) | Official board pad layout diagram | Matek Systems — `https://www.mateksys.com/wp-content/uploads/2017/12/F405-CTR_layout.jpg` |
| [diagrams/F405-CTR_5.jpg](flight_controller/diagrams/F405-CTR_5.jpg) | Official board photo / pad reference | Matek Systems — `https://www.mateksys.com/wp-content/uploads/2017/12/F405-CTR_5.jpg` |
| [diagrams/F405-CTR_6.jpg](flight_controller/diagrams/F405-CTR_6.jpg) | Official board photo / pad reference | Matek Systems — `https://www.mateksys.com/wp-content/uploads/2017/12/F405-CTR_6.jpg` |
| [diagrams/F405-CTR_10.jpg](flight_controller/diagrams/F405-CTR_10.jpg) | Official board photo / pad reference | Matek Systems — `https://www.mateksys.com/wp-content/uploads/2017/12/F405-CTR_10.jpg` |
| [diagrams/F405-CTR_BF_wiring_1.jpg](flight_controller/diagrams/F405-CTR_BF_wiring_1.jpg) | Official Betaflight wiring diagram (ESCs, VTX, camera, battery) | Matek Systems — `https://www.mateksys.com/wp-content/uploads/2017/12/F405-CTR_BF_1.jpg` |
| [diagrams/F405-CTR_BF_wiring_2.jpg](flight_controller/diagrams/F405-CTR_BF_wiring_2.jpg) | Official Betaflight wiring diagram (peripherals) | Matek Systems — `https://www.mateksys.com/wp-content/uploads/2017/12/F405-CTR_BF_2.jpg` |
| [diagrams/F405-CTR_RX_wiring.jpg](flight_controller/diagrams/F405-CTR_RX_wiring.jpg) | Official receiver wiring diagram (SBUS / FrSky / PPM / DSM) | Matek Systems — `https://www.mateksys.com/wp-content/uploads/2017/12/F405-CTR_RX.jpg` |

*(Product archive page: `https://www.mateksys.com/?portfolio=f405-ctr`)*

### `sensors/` — Onboard IMU & Barometer
| File | Description | Source / Origin |
| :--- | :--- | :--- |
| [MPU6000_ProductSpec_PS-MPU-6000A.pdf](sensors/MPU6000_ProductSpec_PS-MPU-6000A.pdf) | TDK/InvenSense MPU-6000 6-axis gyro + accel product specification (`PS-MPU-6000A`) | GitHub Datasheet Archive mirror of InvenSense `PS-MPU-6000A` — `https://raw.githubusercontent.com/Edragon/Datasheet/master/PS-MPU-6000A.pdf` |
| [MPU6000_RegisterMap_RM-MPU-6000A.pdf](sensors/MPU6000_RegisterMap_RM-MPU-6000A.pdf) | TDK/InvenSense MPU-6000 register map and descriptions (`RM-MPU-6000A`) | SparkFun CDN mirror of InvenSense `RM-MPU-6000A` — `https://cdn.sparkfun.com/datasheets/Sensors/Accelerometers/RM-MPU-6000A.pdf` |
| [BMP280_Datasheet_BST-BMP280-DS001.pdf](sensors/BMP280_Datasheet_BST-BMP280-DS001.pdf) | Bosch Sensortec BMP280 digital barometer datasheet (`BST-BMP280-DS001`) | Bosch Sensortec — `https://www.bosch-sensortec.com/media/boschsensortec/downloads/datasheets/bst-bmp280-ds001.pdf` |

### `osd/` — Onboard Analog OSD (AT7456E)
| File | Description | Source / Origin |
| :--- | :--- | :--- |
| [MAX7456_AT7456E_Datasheet.pdf](osd/MAX7456_AT7456E_Datasheet.pdf) | Maxim Integrated / Analog Devices MAX7456 datasheet (register-compatible with onboard AT7456E chip) | SparkFun CDN mirror of Maxim `MAX7456.pdf` — `https://cdn.sparkfun.com/datasheets/BreakoutBoards/MAX7456.pdf` |

### `esc/` — Spedix GS30 30A BLHeli_32 ESCs
| File | Description | Source / Origin |
| :--- | :--- | :--- |
| [BLHeli32_Manual_ARM_Rev32x.pdf](esc/BLHeli32_Manual_ARM_Rev32x.pdf) | Official BLHeli_32 ARM manual (protocols, DShot, telemetry, settings) | Official BLHeli GitHub Repo — `https://github.com/bitdump/BLHeli/blob/master/BLHeli_32%20ARM/BLHeli_32%20manual%20ARM%20Rev32.x.pdf` |

### `receiver/` — FrSky XM+ Receiver (D16 / SBUS)
| File | Description | Source / Origin |
| :--- | :--- | :--- |
| [FrSky_XM_Plus_Manual.pdf](receiver/FrSky_XM_Plus_Manual.pdf) | Official FrSky XM+ manual (pinout, binding, failsafe, CH16 RSSI) | FrSky Electronic — `https://www.frsky-rc.com/wp-content/uploads/2017/07/Manual/Manual-XM%2B.pdf` |

### `vtx/` — ImmersionRC Tramp HV (5.8 GHz International)
| File | Description | Source / Origin |
| :--- | :--- | :--- |
| [IRC_Tramp_Betaflight_vtx_tramp.c](vtx/IRC_Tramp_Betaflight_vtx_tramp.c) | Reference C implementation of the 16-byte 9600-baud half-duplex IRC Tramp VTX telemetry protocol | Betaflight Repo (GPLv3) — `https://github.com/betaflight/betaflight/blob/master/src/main/io/vtx_tramp.c` |

* **Operator's Manual (online viewer):** The Tramp HV manual PDF host blocks automated downloads (`HTTP 403`), so view/download it manually in a browser at `https://www.manualslib.com/manual/1464920/Immersionrc-Tramp-Hv.html`.

### MicroSD Card (SPI3 Blackbox Protocol References)
* **Local Spec PDF:** [Part1PhysicalLayerSimplifiedSpecificationVer9.10Fin_20231201.pdf](Part1PhysicalLayerSimplifiedSpecificationVer9.10Fin_20231201.pdf) — SD Association Physical Layer Simplified Specification v9.10 (Ch. 7: SPI Mode — command set, `R1`/`R3`/`R7` responses, and block read/write timing). Source: `https://www.sdcard.org/downloads/pls/`
* **ChaN — How to Use MMC/SDC:** `https://elm-chan.org/docs/mmc/mmc_e.html` — Practical SD-over-SPI guide (init flowchart, `CMD0/8/ACMD41/58/17/24`, tokens, CRC, timing) by the author of FatFs.
