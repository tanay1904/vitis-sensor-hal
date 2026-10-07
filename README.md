# Vitis-Sensor-HAL 🚀

> **A Vendor-Agnostic Hardware Abstraction Layer (HAL) to synthesize official C/C++ sensor drivers directly into FPGA programmable logic without CPU overhead.**

[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](https://opensource.org/licenses/MIT)
[![Platform: Xilinx Zynq-7000](https://img.shields.io/badge/Platform-Zynq--7000-blue.svg)](https://www.xilinx.com)
[![Tools: Vivado / Vitis HLS](https://img.shields.io/badge/Tools-Vivado%20%7C%20Vitis%20HLS-orange.svg)](https://www.xilinx.com/products/design-tools/vitis/vitis-hls.html)
[![Verification: Silicon Verified](https://img.shields.io/badge/Verification-Silicon%20Verified%20(PYNQ--Z1)-green.svg)]()

---

## ⚡ The Problem: The FPGA Sensor Interface Dilemma

When interfacing digital sensors (IMUs, barometers, magnetometers, environmental sensors) to FPGAs, hardware designers are typically forced into one of two compromises:

1. **The CPU Route (Zynq PS / MicroBlaze + AXI IIC):**
   * *Mechanism:* Run the vendor C driver on an ARM Cortex-A9 or softcore using AXI IIC or Linux IIO.
   * *Downside:* Heavy CPU overhead, non-deterministic OS scheduling jitter, interrupt latency, and high software stack complexity for simple telemetry.
2. **The Hand-Rolled RTL FSM Route:**
   * *Mechanism:* Write a custom 1,000-line Verilog/VHDL Finite State Machine from scratch specifically for one sensor.
   * *Downside:* Brittle and rigid. Swapping the sensor (e.g., from an InvenSense MPU-6050 to a Bosch BMI088) requires discarding the FSM and rewriting hundreds of lines of RTL. Cannot reuse official vendor calibration algorithms or digital motion processing (DMP).
3. **The Conventional HLS Dogma:**
   * *"Do not write bus drivers in High-Level Synthesis. HLS is meant for matrix math and DSP, not physical I/O timing, bidirectional open-drain lines, or clock stretching."*

---

## 💡 The Solution: A Decoupled 3-Tier Architecture

`vitis-sensor-hal` resolves the **HLS I/O Impedance Mismatch** through a strict separation of concerns:

```
+---------------------------------------------------------------------------------+
|                   TIER 1: HIGH-LEVEL ALGORITHMIC SEQUENCING                     |
|                   (Synthesized from C/C++ via Vitis HLS)                        |
|                                                                                 |
|   Official Vendor C Driver (e.g. inv_mpu.c / bme280.c / lsm6dso.c)             |
|                                   │                                             |
|        hal_i2c_write()    hal_i2c_read()    hal_delay_us()   hal_get_uptime()   |
|               │                  │                 │                │           |
+───────────────┼──────────────────┼─────────────────┴────────────────┴───────────+
                │                  │
           [cmd_fifo]         [resp_fifo]  (32-bit Command / 16-bit Response)
                │                  │
+───────────────▼──────────────────┴──────────────────────────────────────────────+
|                   TIER 2: ASYNCHRONOUS DECOUPLING LAYER                         |
|                   (Hardware FWFT Streaming FIFOs)                               |
|                                                                                 |
|   - Parameterized First-Word Fall-Through (FWFT) isolation                      |
|   - Multi-Slave Packed Token: [23:16] DevAddr | [15:8] RegAddr | [7:0] Data     |
+──────────────────────────────────┬──────────────────────────────────────────────+
                                   │
+──────────────────────────────────▼──────────────────────────────────────────────+
|                   TIER 3: AUTONOMOUS RTL BUS EXECUTION                          |
|                   (Sensor-Agnostic Verilog / VHDL Subsystem)                    |
|                                                                                 |
|   fifo_i2c_manager.v:                                                           |
|     - Autonomous handshake & edge tracking                                      |
|     - 10 ms hardware watchdog timer (guaranteed anti-lockup)                    |
|     - Sticky ACK error recovery & bus clearance                                 |
|                                   │                                             |
|   i2c_master.vhd:                                                               |
|     - Hardware clock division, start/stop generation, clock stretching          |
|                                   │                                             |
|   Xilinx IOBUF Primitives:                                                      |
|     - Open-drain SCL / SDA physical line drivers                                |
+───────────────────────────────────┬─────────────────────────────────────────────+
                                    ▼
                         [ Physical I2C Sensor ]
```

---

## 📊 Architectural Benchmark Comparison

| Metric | Traditional Embedded (AXI IIC) | Hand-Rolled RTL FSM | **Vitis-Sensor-HAL (This Work)** |
| :--- | :---: | :---: | :---: |
| **CPU Utilization** | 15% – 35% (Core load) | **0% (Pure Hardware)** | **0% (Pure Hardware)** |
| **Sampling Jitter** | Unpredictable (OS/Interrupts) | Cycle-Deterministic | **Cycle-Deterministic** |
| **Vendor C Code Reuse** | 100% | 0% (Manual FSM rewrite) | **100% (Drop-in C)** |
| **Sensor Porting Effort** | Low (~1 hour) | Extremely High (2–3 weeks) | **Extremely Low (<15 mins)** |
| **Multi-Slave Scaling** | Software bus arbitration | Complex RTL muxing | **Single FIFO packed token** |
| **Hardware Bus Protection**| Software timeout | Manual watchdog | **Autonomous 10ms Watchdog** |

---

## 📁 Repository Structure

```
vitis-sensor-hal/
├── hal/
│   ├── include/
│   │   └── hls_sensor_hal.h       # Generic HAL header, command/response packets
│   ├── src/
│   │   └── hls_sensor_hal.cpp     # Synthesizable C++ HAL implementation
│   └── template/
│       └── sensor_driver_template.c # 4-hook C template for Bosch, ST, TDK
├── rtl/
│   ├── fifo_i2c_mgr.v             # RTL Manager with watchdog & sticky ACK recovery
│   ├── i2c_master.vhd             # Robust physical open-drain I2C bus controller
│   ├── fwft_fifo.v                # Parameterized FWFT synchronous FIFO
│   └── vitis_sensor_bridge_top.v  # Modular top-level bridge with IOBUFs
├── examples/
│   └── mpu6050/
│       ├── hls/
│       │   ├── mpu6050_iic.h      # Top-level HLS core declarations
│       │   ├── mpu6050_iic.cpp    # Synthesizable MPU6050 driver wrapper
│       │   ├── inv_mpu.h          # InvenSense vendor driver header
│       │   ├── inv_mpu.c          # InvenSense vendor driver (96 KB official C)
│       │   ├── tb_mpu6050.cpp     # HLS C-simulation testbench
│       │   └── run_csynth.tcl     # Automated Vitis HLS synthesis script
│       ├── sim/
│       │   ├── tb_mpu6050_driver.v # Self-checking RTL behavioral testbench
│       │   └── run_sim.tcl        # One-click Vivado simulation script
│       └── mpu6050_subsystem_top.v # Complete standalone hardware wrapper
├── docs/
│   └── paper/
│       ├── paper.tex              # Academic conference paper (IEEE LaTeX)
│       └── paper.md               # Academic conference paper (Markdown)
├── LICENSE                        # MIT License
└── README.md
```

---

## 🛠️ Porting a New Sensor in 4 Easy Steps

To add support for any new I2C sensor (e.g. Bosch BME280, ST LSM6DSO, or Honeywell HMC5883L):

1. **Copy the vendor's official C driver files** into your HLS directory.
2. **Implement the 4 HAL hook functions**:
   ```c
   int vendor_i2c_write(uint8_t dev_addr, uint8_t reg_addr, uint8_t len, const uint8_t *data) {
       return hal_i2c_write(dev_addr, reg_addr, len, data);
   }

   int vendor_i2c_read(uint8_t dev_addr, uint8_t reg_addr, uint8_t len, uint8_t *data) {
       return hal_i2c_read(dev_addr, reg_addr, len, data);
   }

   void vendor_delay_ms(uint32_t ms) {
       hal_delay_ms(ms);
   }

   void vendor_get_ms(uint32_t *count) {
       hal_get_uptime_ms(count);
   }
   ```
3. **Call the vendor initialization and read functions** in your top-level HLS module:
   ```cpp
   void top_sensor_core(...) {
       #pragma HLS INTERFACE ap_ctrl_none port=return
       
       static bool init = false;
       if (!init) {
           sensor_init();
           init = true;
       }
       sensor_read_data(&data);
   }
   ```
4. **Synthesize with Vitis HLS** and instantiate the exported IP alongside `vitis_sensor_bridge_top.v`. **Zero lines of Verilog need to be written or modified!**

---

## 🔬 Silicon Validation (PYNQ-Z1 / Zynq-7000)

The reference implementation was validated in real silicon on the **TUL PYNQ-Z1** (`xc7z020clg400-1`) interfacing with an InvenSense MPU-6050 IMU:

* **Clock Frequency:** 100 MHz System Clock, 100 kHz standard I2C bus clock.
* **Pin Routing:** Physically routed through Arduino Header pins `P15` (SCL) and `P16` (SDA).
* **Live Telemetry:** Sensor updates streamed deterministically into a hardware Complementary Filter core, maintaining stable Roll/Pitch orientation with $1.0\,\text{g}$ gravity vector convergence and zero pipeline stalls.

---

## 📜 Citation

If you use this framework in academic publications or commercial designs, please cite:

```bibtex
@inproceedings{tanay2026decoupled_hls_sensor_hal,
  author    = {Tanay},
  title     = {A Decoupled HLS-to-RTL Streaming Architecture for Autonomous Zero-CPU Sensor Subsystems on FPGAs},
  booktitle = {Proceedings of the IEEE International Symposium on Field-Programmable Custom Computing Machines (FCCM)},
  year      = {2026}
}
```

---

## 📄 License
This project is licensed under the [MIT License](LICENSE).
