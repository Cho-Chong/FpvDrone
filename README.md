# FpvDrone

Custom flight controller firmware project for an STM32F405-based 5" FPV quadcopter.

## Hardware Stack
* **Flight Controller:** Matek Systems F405-CTR (`STM32F405RGT6`, `MPU-6000` IMU, `BMP280` baro, `AT7456E` OSD, MicroSD, PDB)
* **ESCs:** 4× Spedix GS30 30A BLHeli_32 (2–4S)
* **Receiver:** FrSky XM+ (ACCST D16, SBUS)
* **VTX:** ImmersionRC Tramp HV 5.8 GHz (International, IRC Tramp protocol on `TX3`)
* **Video:** Analog FPV Camera

## Documentation
* [sw_design/README.md](sw_design/README.md) — Software architecture ([Hybrid ISR + FreeRTOS Diagram](sw_design/sw_architecture.html) & [Control Loop Diagrams](sw_design/flight_control_loops.html))
* [datasheets/README.md](datasheets/README.md) — Hardware datasheets, manuals, pinout definitions, and source URLs
* [Matek F405-CTR Connection Diagram](datasheets/flight_controller/Matek_F405CTR_Connection_Diagram.pdf) — Custom 2-page MCU bus & wiring reference
* [AI_USAGE.md](AI_USAGE.md) — Log of engineering ownership (what I do vs. how AI assists in this project)
