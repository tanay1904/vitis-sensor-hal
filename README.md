# Vitis-Sensor-HAL

> **A Vendor-Agnostic Hardware Abstraction Layer (HAL) to synthesize official C/C++ sensor drivers directly into FPGA programmable logic without CPU overhead.**
> Supports both **I2C (8-bit & 16-bit addressing)** and **SPI (Mode 0 with strict timing enforcement)** with autonomous **10 ms hardware watchdog protection** on every bus.

[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](https://opensource.org/licenses/MIT)
[![Platform: Xilinx Zynq-7000](https://img.shields.io/badge/Platform-Zynq--7000-blue.svg)](https://www.xilinx.com)
[![Tools: Vivado / Vitis HLS](https://img.shields.io/badge/Tools-Vivado%20%7C%20Vitis%20HLS-orange.svg)](https://www.xilinx.com/products/design-tools/vitis/vitis-hls.html)
[![Verification: Silicon Verified](https://img.shields.io/badge/Verification-Silicon%20Verified%20(PYNQ--Z2)-green.svg)]()

---

## The Problem: The FPGA Sensor Interface Dilemma

When interfacing digital sensors (IMUs, barometers, Time-of-Flight rangefinders, optical flow sensors) to FPGAs, hardware designers are typically forced into one of two compromises:

1. **The CPU Route (Zynq PS / MicroBlaze + AXI IIC / AXI SPI):**
   * *Mechanism:* Run vendor C drivers on an ARM Cortex-A9 or softcore processor over AXI peripherals.
   * *Downside:* Heavy CPU overhead (15%–35%), non-deterministic OS scheduling jitter, interrupt latency, cache thrashing, and high software complexity for mundane telemetry polling.
2. **The Hand-Rolled RTL FSM Route:**
   * *Mechanism:* Write a custom 1,000-line Verilog/VHDL Finite State Machine from scratch specifically for one sensor.
   * *Downside:* Extremely brittle and rigid. Swapping the sensor requires discarding the FSM and rewriting hundreds of lines of RTL. Cannot reuse official vendor calibration algorithms, digital motion processing (DMP), or complex multi-step boot sequences.
3. **The Conventional HLS Dogma:**
   * *"Do not write bus drivers in High-Level Synthesis. HLS is meant for matrix math and DSP, not physical I/O timing, bidirectional open-drain lines, or clock stretching."*

---

## The Solution: A Decoupled 3-Tier Architecture

`vitis-sensor-hal` resolves the **HLS I/O Impedance Mismatch** through a strict separation of algorithmic sequencing from physical electrical bus execution:

```
+-----------------------------------------------------------------------------------------+
|                        TIER 1: HIGH-LEVEL ALGORITHMIC SEQUENCING                        |
|                         (Synthesized from C/C++ via Vitis HLS)                          |
|                                                                                         |
|   Official Vendor Drivers:                                                              |
|   - InvenSense MPU-6050 (inv_mpu.c)       - STMicroelectronics VL53L1X (VL53L1X_api.cpp)|
|   - Bosch Sensortec BMP-581 (bmp5.cpp)    - PixArt PMW3901 Optical Flow (pmw3901_spi.cpp)|
|                                     │                                                   |
|        hal_write()          hal_read()          hal_delay_us()        hal_get_uptime()  |
|             │                   │                     │                      │          |
+─────────────┼───────────────────┼─────────────────────┴──────────────────────┴──────────+
              │                   │
         [cmd_fifo]          [resp_fifo]  (32-bit Command / 16-bit Response via FWFT)
              │                   │
+─────────────▼───────────────────┴───────────────────────────────────────────────────────+
|                        TIER 2: ASYNCHRONOUS DECOUPLING LAYER                            |
|                            (Hardware FWFT Streaming FIFOs)                              |
|                                                                                         |
|   - Parameterized First-Word Fall-Through (FWFT) isolation (fwft_fifo.v)                |
|   - 32-bit Packed Token: [31:24] Data | [23:16] RegAddr | [14:8] DevAddr | [4:1] Len-1 | [0] R/W |
|   - Isolates high-speed HLS clock domains from physical bus clock domains               |
+─────────────────────────────────┬───────────────────────────────────────────────────────+
                                  │
+─────────────────────────────────▼───────────────────────────────────────────────────────+
|                        TIER 3: AUTONOMOUS RTL BUS EXECUTION                             |
|                                                                                         |
|   ┌────────────────────────────────────────┐ ┌────────────────────────────────────────┐ |
|   │       I2C BUS MANAGERS (8 & 16-BIT)    │ │         SPI BUS MANAGER (MODE 0)       │ |
|   │  fifo_i2c_mgr.v / fifo_i2c_mgr_16bit.v │ │  fifo_spi_mgr.v                        │ |
|   │  - 10 ms Hardware Watchdog Timer       │ │  - 10 ms Hardware Watchdog Timer       │ |
|   │  - Sticky ACK error recovery           │ │  - Strict tSWW, tSRAD, tSRR enforcement│ |
|   │  - Autonomous busy-edge tracking       │ │  - Automatic Chip Select (CS_N) framing│ |
|   └───────────────────┬────────────────────┘ └───────────────────┬────────────────────┘ |
|                       │                                          │                      |
|                       ▼                                          ▼                      |
|              i2c_master.vhd                              spi_master.vhd                 |
|              IOBUF Primitives                            Physical SCLK / MOSI / MISO / CS|
+───────────────────────┬──────────────────────────────────────────┬──────────────────────+
                        ▼                                          ▼
             [ Physical I2C Sensors ]                    [ Physical SPI Sensors ]
             - MPU-6050 (JA1P / JA3P)                    - PMW3901 (JB1P..JB2N)
             - BMP-581  (JA1N / JA3N)
             - VL53L1X  (JA2P / JA4P)
```

---

## Autonomous 10 ms Hardware Watchdog Protection

A critical failure mode of conventional bus controllers is **bus lockup**: if a sensor wire disconnects, a slave holds SDA/SCL low, or MISO never clocks in valid data, naive state machines hang indefinitely, causing the entire pipeline to freeze.

In `vitis-sensor-hal`, **every bus manager contains a dedicated, autonomous 10 ms hardware watchdog counter**:

* **I2C Watchdog (`fifo_i2c_mgr.v` & `fifo_i2c_mgr_16bit.v`):**
  If `i2c_busy` remains asserted for more than `TIMEOUT_CYCLES` ($10\,\text{ms} = 1{,}000{,}000$ cycles at 100 MHz):
  1. The manager forces `i2c_ena <= 1'b0` to release the bus.
  2. Sets `latched_status <= 8'hFF` (Timeout Error).
  3. Pushes the error token directly into `resp_fifo_din`.
  4. Flushes the state machine back to `MGR_IDLE` within 1 clock cycle.
* **SPI Watchdog (`fifo_spi_mgr.v`):**
  If the SPI controller fails to complete a transaction within 10 ms:
  1. Forces physical Chip Select inactive: `cs_n <= 1'b1`.
  2. Sets error status `8'hFF`.
  3. Pushes the response token and returns to `ST_IDLE`.

**Result:** Zero processor intervention is required to recover from sensor hot-unplugging or physical electrical faults.

---

## Prebuilt HDL Verilog Directory Tree (`prebuilt_hdl/`)

> [!TIP]
> **No Vitis HLS needed!** If you do not have Vitis HLS installed, you do not need to synthesize anything.
> All pre-synthesized, silicon-verified Verilog `.v` netlists and `.dat` ROM initialization tables are provided directly in `prebuilt_hdl/`. You can import them straight into Vivado, Quartus, or any standard EDA tool.

```
vitis-sensor-hal/prebuilt_hdl/
├── rtl/                          # Reusable Bus Managers & Physical Controllers
│   ├── fifo_i2c_mgr.v            # 8-bit Register I2C Manager with 10ms Watchdog
│   ├── fifo_i2c_mgr_16bit.v      # 16-bit Register I2C Manager with 10ms Watchdog
│   ├── fifo_spi_mgr.v            # SPI Manager with 10ms Watchdog & Microsecond Timing
│   ├── i2c_master.vhd            # Open-drain physical I2C controller
│   ├── spi_master.vhd            # Physical SPI master controller
│   ├── fwft_fifo.v               # Parameterized FWFT synchronous FIFO
│   └── sensor_hub_top.v          # Unified 4-Sensor Hub Top-Level
├── mpu6050/                      # InvenSense MPU-6050 6-DOF IMU Subsystem
│   ├── mpu6050_driver.v          # Autonomous hardware driver wrapper
│   └── *.v                       # All 31 pre-synthesized HLS Verilog modules
├── bmp581/                       # Bosch BMP-581 High-Precision Barometer Subsystem
│   ├── bmp581_driver.v           # Autonomous hardware driver wrapper
│   └── *.v                       # All 26 pre-synthesized HLS Verilog modules
├── vl53l1x/                      # STMicroelectronics VL53L1X ToF Distance Subsystem
│   ├── vl53l1x_driver.v          # Autonomous hardware driver wrapper
│   ├── *.dat                     # ROM calibration initialization tables
│   └── *.v                       # All 43 pre-synthesized HLS Verilog modules
└── pmw3901/                      # PixArt PMW3901 Optical Flow SPI Subsystem
    ├── pmw3901_driver.v          # Autonomous hardware driver wrapper
    ├── *.dat                     # Boot sequence ROM tables
    └── *.v                       # All 7 pre-synthesized HLS Verilog modules
```

---

## Architectural Benchmark Comparison

| Metric | Traditional CPU (AXI IIC / SPI) | Hand-Rolled RTL FSM | **Vitis-Sensor-HAL (This Work)** |
| :--- | :---: | :---: | :---: |
| **CPU Utilization** | 15% – 35% (Core load) | **0% (Pure Hardware)** | **0% (Pure Hardware)** |
| **Sampling Jitter** | Unpredictable (OS / Interrupts) | Cycle-Deterministic | **Cycle-Deterministic (<10 ns)** |
| **Protocols Supported**| I2C, SPI | Single fixed protocol | **I2C (8/16-bit) + SPI (Mode 0)** |
| **Vendor C Code Reuse** | 100% | 0% (Manual FSM rewrite) | **100% (Drop-in C/C++)** |
| **Sensor Porting Effort**| Low (~1 hour) | Extremely High (2–3 weeks) | **Extremely Low (<15 mins)** |
| **Hardware Bus Protection**| Software watchdog / ISR | Manual RTL timeout | **Autonomous 10 ms HW Watchdog** |
| **Simultaneous Sensors** | CPU polling contention | Complex custom interconnect | **Concurrent Multi-Bus Hub** |

---

## Complete Repository Structure

```
vitis-sensor-hal/
├── hal/
│   ├── include/
│   │   └── hls_sensor_hal.h       # Generic HAL header, command/response packets
│   ├── src/
│   │   └── hls_sensor_hal.cpp     # Synthesizable C++ HAL implementation
│   └── template/
│       └── sensor_driver_template.cpp # 4-hook C++ template for Bosch, ST, TDK, PixArt
├── rtl/                           # Source RTL Modules
│   ├── fifo_i2c_mgr.v             # 8-bit I2C Manager with 10ms watchdog
│   ├── fifo_i2c_mgr_16bit.v       # 16-bit I2C Manager with 10ms watchdog
│   ├── fifo_spi_mgr.v             # SPI Manager with 10ms watchdog & PMW3901 timing
│   ├── i2c_master.vhd             # Robust physical open-drain I2C controller
│   ├── spi_master.vhd             # Robust physical SPI controller
│   ├── fwft_fifo.v                # Parameterized FWFT synchronous FIFO
│   ├── vitis_sensor_bridge_top.v  # Modular single-sensor bridge
│   └── sensor_hub_top.v           # Unified 4-Sensor Hub Top-Level
├── prebuilt_hdl/                  # Complete pre-synthesized Verilog for immediate use
│   ├── mpu6050/                   # 31 Verilog modules
│   ├── bmp581/                    # 26 Verilog modules
│   ├── vl53l1x/                   # 43 Verilog modules + ROM tables
│   ├── pmw3901/                   # 7 Verilog modules + ROM tables
│   └── rtl/                       # All bus managers & controllers
├── examples/
│   ├── mpu6050/                   # InvenSense MPU-6050 (6-DOF Gyro + Accel)
│   │   ├── hls/                   # Official C driver + Vitis HLS project
│   │   ├── syn_verilog/           # Synthesized Verilog netlists
│   │   ├── sim/                   # Testbench & simulation scripts
│   │   └── mpu6050_driver.v       # Standalone subsystem wrapper
│   ├── bmp581/                    # Bosch Sensortec BMP-581 (Baro + Temp)
│   │   ├── hls/                   # Official C driver + Vitis HLS project
│   │   ├── syn_verilog/           # Synthesized Verilog netlists
│   │   ├── sim/                   # Testbench & simulation scripts
│   │   └── bmp581_driver.v        # Standalone subsystem wrapper
│   ├── vl53l1x/                   # STMicroelectronics VL53L1X (Laser ToF)
│   │   ├── hls/                   # Official ULD API + Vitis HLS project
│   │   ├── syn_verilog/           # Synthesized Verilog netlists + .dat ROMs
│   │   ├── sim/                   # Testbench & simulation scripts
│   │   └── vl53l1x_driver.v       # Standalone subsystem wrapper
│   ├── pmw3901/                   # PixArt PMW3901 (Optical Flow SPI)
│   │   ├── hls/                   # C++ SPI driver + Vitis HLS project
│   │   ├── syn_verilog/           # Synthesized Verilog netlists + .dat ROMs
│   │   ├── sim/                   # Testbench & simulation scripts
│   │   └── pmw3901_driver.v       # Standalone subsystem wrapper
│   └── sensor_hub/                # 4-Sensor Unified Concurrent Subsystem
│       ├── sensor_hub_top.v       # Top-level multi-sensor integration
│       └── sim/                   # Closed-loop 4-sensor multi-protocol testbench
├── LICENSE                        # MIT License
└── README.md
```

---

## Supported Sensors & Specifications

| Sensor | Protocol | Register Size | Native Output Telemetry | Format |
| :--- | :---: | :---: | :--- | :--- |
| **MPU-6050** | I2C (100 kHz, Burst) | 8-bit | Accel ($X, Y, Z$), Gyro ($X, Y, Z$), Temp | `16-bit signed` raw LSB |
| **BMP-581** | I2C (100 kHz) | 8-bit | Pressure (Pa), Temp ($^\circ\text{C}$), Status | 32-bit Integer / Q24.8 |
| **VL53L1X** | I2C (100 kHz) | **16-bit** | Distance (mm), Range Status, Driver Status | 16-bit unsigned (mm) |
| **PMW3901** | **SPI Mode 0** (2 MHz)| 8-bit | Position ($X, Y$), Delta ($X, Y$), Squal | `sfix25_En16` ($\pm 256\,\text{m}$), 16-bit raw |

---

## Silicon Validation (PYNQ-Z2 / AMD Zynq-7020)

The entire 4-sensor concurrent hub was integrated and validated on the **AMD Zynq-7020** (`xc7z020clg400-1`) on the **PYNQ-Z2** development board:

* **Clock Frequency:** 100 MHz Fabric Clock, 100 kHz I2C buses, 2 MHz SPI bus.
* **Physical Pin Mapping:**
  * **PMOD JA (I2C):** MPU-6050 (`Y18`/`U18`), BMP-581 (`Y19`/`U19`), VL53L1X (`Y16`/`W18`).
  * **PMOD JB (SPI):** PMW3901 SCLK (`W14`), MOSI (`Y14`), MISO (`T11`), CS_N (`T10`).
* **Processing System (PS) Offload:** All 4 sensors stream telemetry simultaneously into 21 parallel AXI GPIO blocks with **strictly 0.0% CPU utilization on the ARM Cortex-A9**.

---

## Porting New Sensors & Contributing

To add a new sensor using [`hal/template/sensor_driver_template.cpp`](hal/template/sensor_driver_template.cpp):
1. Strip out **function pointers, callbacks, and dynamic memory allocation** (`malloc`/`free`) from the vendor C driver, since Vitis HLS cannot synthesize indirect calls or heap allocation.
2. Route all register I/O and delays directly to `hal_write()`, `hal_read()`, and `hal_delay_us()`.
3. Synthesize to Verilog with `config_rtl -reset all` and connect the `ap_fifo` ports to the matching bus manager (`fifo_i2c_mgr.v`, `fifo_i2c_mgr_16bit.v`, or `fifo_spi_mgr.v`).

Contributions and PRs for additional sensors are welcome!

---

## Changelog

* **v1.2 — I2C Burst Support, Full RTL Reset & 16-bit MPU-6050 Sync**
  * Added 1–16 byte I2C burst read/write support (`[4:1] Len-1` in the 32-bit command token) across `fifo_i2c_mgr.v`, `mpu6050_iic.h/cpp`, and both C++ (`csim`) and Verilog (`tb_mpu6050_driver.v`) testbenches.
  * Enabled `config_rtl -reset all` in Vitis HLS so `is_initialized` and output registers reset cleanly on `ap_rst` (verified mid-run reset and recovery in Vivado `xsim`).
  * Unified MPU-6050 HLS, `syn_verilog/`, `prebuilt_hdl/`, `mpu6050_driver.v`, and `sensor_hub_top.v` on 16-bit raw outputs; boot + first sample time in simulation improved from `427.93 us` to `285.15 us`.
* **v1.1 — Multi-Protocol Expansion & Watchdogs**
  * Added 16-bit I2C addressing (`VL53L1X`), Bosch `BMP-581`, and SPI Mode 0 (`PMW3901`) with 10 ms hardware watchdog protection on every bus manager.
  * Added the `prebuilt_hdl/` Verilog/ROM tree and `sensor_hub_top.v` 4-sensor concurrent hub.
* **v1.0 — Initial Release**
  * Decoupled 32-bit Command / 16-bit Response `hls::stream` (`ap_fifo`) architecture with `fwft_fifo`, `fifo_i2c_mgr`, and Digilent `i2c_master` for `MPU-6050`.

---

## License
This project is licensed under the [MIT License](LICENSE).
