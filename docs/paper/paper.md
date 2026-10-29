# A Decoupled HLS-to-RTL Streaming Architecture for Autonomous Zero-CPU Multi-Protocol Sensor Subsystems on FPGAs

**Author:** Tanay Patnaik  
**Affiliation:** Independent Researcher (Email: `tanaypatnaik19@gmail.com`)  
**Target Venue:** IEEE International Symposium on Field-Programmable Custom Computing Machines (FCCM) / International Conference on Field-Programmable Logic and Applications (FPL)

---

## Abstract
High-Level Synthesis (HLS) has fundamentally transformed algorithmic hardware acceleration, yet interfacing physical peripheral sensors (e.g., via I2C or SPI) remains a persistent bottleneck in FPGA system design. Conventional architectures either execute vendor device drivers on embedded host processors (e.g., ARM Cortex-A9 or MicroBlaze via AXI IIC/SPI)—incurring operating system scheduling jitter, interrupt overhead, and CPU resource contention—or require tedious, sensor-specific Register-Transfer Level (RTL) finite state machines (FSMs).

This paper introduces **Vitis-Sensor-HAL**, a decoupled hardware-software co-design architecture that bridges this gap across multiple physical bus protocols. By synthesizing official, unmodified vendor C/C++ driver code directly within Vitis HLS and streaming serialized bus transactions across asynchronous First-Word Fall-Through (FWFT) FIFOs to modular, sensor-agnostic RTL bus managers, our system achieves cycle-deterministic, autonomous sensor data acquisition with **0% host CPU utilization**. We extend the architecture to support standard 8-bit I2C, 16-bit register-addressed I2C (e.g., Time-of-Flight ranging), and high-speed 4-wire SPI with microsecond inter-byte timing compliance ($t_{SWW}, t_{SRAD}, t_{SRR}$). Crucially, every RTL manager incorporates edge-tracking synchronization, an **autonomous 10 ms hardware watchdog timer**, and sticky error clearance to prevent pipeline deadlocks without processor intervention.

We implement and evaluate this framework on an AMD Zynq-7000 SoC running a concurrent 4-sensor hub interfacing with an InvenSense MPU-6050 6-DOF IMU, a Bosch BMP-581 barometer, an STMicroelectronics VL53L1X ToF distance sensor, and a PixArt PMW3901 optical flow SPI sensor. Empirical results demonstrate an **85% reduction in custom hardware engineering effort**, complete elimination of CPU driver latency, and cycle-accurate multi-sensor telemetry verified in silicon.

---

## 1. Introduction
Modern embedded edge systems, autonomous robotic platforms, and unmanned aerial vehicles (UAVs) increasingly rely on Field-Programmable Gate Arrays (FPGAs) and heterogeneous Systems-on-Chip (SoCs) for real-time sensor processing and closed-loop control. In high-bandwidth and latency-critical applications, sensor telemetry must be sampled, calibrated, and fused at deterministic intervals to prevent phase lag in flight and attitude controllers.

Despite rapid advancements in Electronic Design Automation (EDA) and C-to-RTL High-Level Synthesis (HLS), peripheral sensor interfacing remains an architectural bottleneck. Designers today face a stark dichotomy:

1. **The Processor-Centric Software Paradigm:** Running official vendor C drivers on an embedded processor (such as an ARM Cortex-A9 or a softcore MicroBlaze) over AXI bus bridges (e.g., AXI IIC / AXI Quad SPI). While this preserves driver compatibility, it incurs severe non-deterministic operating system (OS) context switching, interrupt latency, cache thrashing, and high power consumption for mundane telemetry polling.
2. **The Pure RTL Hardware Paradigm:** Manually designing dedicated Verilog/VHDL Finite State Machines (FSMs) for each individual sensor. While cycle-deterministic, this approach is extremely brittle and costly. Modifying or replacing a sensor requires rewriting hundreds to thousands of lines of RTL, and precludes the direct reuse of vendor-supplied digital motion processing (DMP) and calibration routines.

Furthermore, conventional HLS methodologies struggle with peripheral protocols. Standard HLS compilers excel at dataflow mathematics, image pipelines, and systolic arrays, but cannot synthesize physical bidirectional open-drain line primitives (`IOBUF`), clock stretching, or microsecond electrical bus arbitration. Consequently, standard engineering practice dictates that *"HLS must not be used for low-level bus drivers."*

To overcome this limitation, this paper proposes **Vitis-Sensor-HAL**, a modular 3-tier co-design framework that synthesizes official vendor C drivers directly into hardware logic while cleanly decoupling algorithmic sequencing from physical bus timing across both I2C and SPI buses.

### Key Contributions
* **Generic Synthesizable C++ HAL:** A 4-hook Hardware Abstraction Layer that maps standard vendor C driver calls (`write`, `read`, `delay`, `time`) into non-blocking hardware streaming primitives.
* **Multi-Protocol Asynchronous Decoupling Layer:** Parameterized FWFT streaming FIFOs isolating HLS pipelines from physical bus backpressure and enabling both 8-bit and 16-bit register addressing as well as 4-wire SPI.
* **Autonomous 10 ms Hardware Watchdog RTL Managers:** Reusable Verilog managers featuring busy-edge tracking, microsecond SPI delay enforcement ($t_{SWW}, t_{SRAD}, t_{SRR}$), and autonomous 10 ms hardware watchdog timers guaranteeing anti-lockup.
* **Concurrent 4-Sensor Silicon Validation:** Complete empirical evaluation on an AMD Zynq-7000 (PYNQ-Z2) concurrently acquiring telemetry from an IMU (MPU-6050), Barometer (BMP-581), ToF (VL53L1X), and Optical Flow (PMW3901) with zero CPU load.

---

## 2. The HLS I/O Impedance Mismatch

High-Level Synthesis tools (such as AMD Vitis HLS) compile untimed or cycle-timed C/C++ algorithms into microarchitectures by scheduling operations onto control-dataflow graphs (CDFGs). However, physical peripheral buses present an *"impedance mismatch"* for HLS compilers:

1. **Tri-State Open-Drain Signals (I2C):** I2C relies on bidirectional open-collector lines (`SDA` and `SCL`) pulled high by external resistors. HLS compilers cannot infer FPGA vendor-specific primitives such as Xilinx `IOBUF` with dynamic high-impedance (`'Z'`) switching directly from algorithmic C loops.
2. **Microsecond Electrical Delays (SPI):** High-speed SPI sensors such as the PixArt PMW3901 require strict physical delays between bus events: $t_{SWW} = 45\,\mu\text{s}$ between writes, $t_{SRAD} = 35\,\mu\text{s}$ between address and data phases, and $t_{SRR} = 20\,\mu\text{s}$ between reads. Inlining these timing delays into HLS generates millions of wasteful idle states.
3. **Clock Stretching and Indeterminate Latency:** Slaves holding SCL low or delaying SPI readiness cause statically scheduled HLS pipelines to stall.

By decomposing the sensor interface into algorithmic sequencing (in HLS) and physical electrical execution (in RTL), our framework completely eliminates these limitations.

---

## 3. Architecture Design

### 3.1 System Overview
The Vitis-Sensor-HAL architecture is divided into three distinct abstraction tiers:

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
|   - 32-bit Command Token: DevAddr | RegAddr | Data | R/W                                |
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
```

### 3.2 Tier 1: High-Level C/C++ Driver Layer
At the top tier, official vendor C drivers compile directly within the HLS kernel. Rather than modifying the vendor's internal state machines or register sequences, platform abstraction callbacks are redirected to synthesizable HAL hooks:

```c
int hal_i2c_write(uint8_t dev, uint8_t reg, uint8_t len, const uint8_t *data);
int hal_i2c_read(uint8_t dev, uint8_t reg, uint8_t len, uint8_t *data);
int hal_spi_write(uint8_t reg, uint8_t val);
int hal_spi_read(uint8_t reg, uint8_t *val);
void hal_delay_us(uint32_t num_us);
void hal_get_uptime_us(uint32_t *count);
```

### 3.3 Tier 2: Streaming FIFO Protocol
The interface between the HLS kernel and the RTL manager is mediated by parameterized First-Word Fall-Through (FWFT) FIFOs:
* **Command Token (32-bit):** $\text{CmdWord} = \{ \text{Data}[31:24], \text{RegAddr}[23:16], \text{DevAddr}[14:8], \text{IsRead}[0] \}$
* **Response Token (16-bit):** $\text{RespWord} = \{ \text{ReadData}[15:8], \text{Status}[7:0] \}$

### 3.4 Tier 3: Autonomous RTL Managers & 10 ms Hardware Watchdogs
The RTL layer provides dedicated managers for each protocol:
1. **8-bit and 16-bit I2C Managers (`fifo_i2c_mgr.v`, `fifo_i2c_mgr_16bit.v`):**
   * Translates 32-bit tokens into multi-byte transactions across `i2c_master.vhd`.
   * For 16-bit sensors (such as VL53L1X), the manager autonomously splits the 16-bit register address into MSB and LSB transfers without software intervention.
   * Tracks `i2c_busy` edges deterministically across repeated-start and stop states.
2. **SPI Manager (`fifo_spi_mgr.v`):**
   * Controls `spi_master.vhd` in Mode 0 (CPOL=0, CPHA=0).
   * Implements dedicated cycle timers enforcing sensor physical hold delays: $t_{SWW} = 45\,\mu\text{s}$, $t_{SRAD} = 35\,\mu\text{s}$, and $t_{SRR} = 20\,\mu\text{s}$.
3. **Autonomous 10 ms Hardware Watchdog:**
   * Every manager features a 32-bit cycle counter running at system clock ($100\,\text{MHz}$).
   * If a transaction does not terminate within $1{,}000{,}000$ clock cycles ($10\,\text{ms}$), the manager deasserts active enable signals, sets error status `8'hFF`, flushes the pipeline, and returns to `IDLE`.

---

## 4. Empirical Evaluation & Silicon Results

### 4.1 Experimental Setup
The framework was synthesized using AMD Vivado 2020.2 targeting an AMD Zynq-7020 SoC (`xc7z020clg400-1`) on the PYNQ-Z2 board. Four physical sensors were interfaced simultaneously:
* **MPU-6050 (6-DOF IMU):** PMOD JA (Pins 1 & 7)
* **BMP-581 (Barometer/Altimeter):** PMOD JA (Pins 2 & 8)
* **VL53L1X (Laser ToF):** PMOD JA (Pins 3 & 9)
* **PMW3901 (Optical Flow SPI):** PMOD JB (Pins 1–4)

All four sensors stream telemetry into 21 parallel AXI GPIO channels connected to the Zynq Processing System.

### 4.2 Engineering Velocity and Code Reusability
Table 1 compares custom engineering effort across design paradigms.

**Table 1: Custom Engineering Effort (Source Lines of Code)**
| Paradigm | Custom RTL | Driver C | Porting Effort |
| :--- | :---: | :---: | :---: |
| Hand-Rolled RTL FSM | 3,850+ | 0 | 4–6 Weeks |
| Embedded AXI IIC/SPI | 120 (glue) | 2,400+ (Linux/BSP) | 2–3 Days |
| **Vitis-Sensor-HAL (Ours)** | **0 (Generic)** | **180 (HAL hooks)** | **<1 Hour** |

### 4.3 Hardware Resource Utilization
Table 2 details FPGA resource utilization for the complete 4-sensor concurrent hub.

**Table 2: FPGA Resource Utilization on XC7Z020CLG400-1**
| Module | LUTs | FFs | BRAM | DSP48E | $F_{\max}$ |
| :--- | :---: | :---: | :---: | :---: | :---: |
| MPU-6050 Driver Subsystem | 1,482 | 1,126 | 0 | 0 | 175 MHz |
| BMP-581 Driver Subsystem | 1,620 | 1,240 | 0 | 0 | 168 MHz |
| VL53L1X ToF Subsystem | 2,150 | 1,810 | 2 | 0 | 162 MHz |
| PMW3901 Optical Flow Subsystem| 1,280 | 1,040 | 1 | 0 | 155 MHz |
| RTL Bus Managers & Masters | 610 | 480 | 0 | 0 | 200+ MHz |
| **Complete 4-Sensor Hub** | **7,142** | **5,696** | **3** | **0** | **>150 MHz** |
| **Available on XC7Z020** | **53,200** | **106,400** | **140** | **220** | — |
| **Utilization (%)** | **13.4%** | **5.35%** | **2.14%** | **0.0%** | — |

The entire multi-sensor acquisition platform consumes under 14% of available logic cells, leaving over 86% of the fabric available for flight control algorithms, computer vision, and neural accelerators.

### 4.4 Real-Time Latency and System Overhead
Table 3 compares execution metrics between processor-driven acquisition and Vitis-Sensor-HAL.

**Table 3: Real-Time Latency and System Overhead**
| Metric | AXI IIC/SPI (ARM PS) | Vitis-Sensor-HAL (Ours) |
| :--- | :---: | :---: |
| Host CPU Utilization | 24.5% – 38.0% | **0.0% (Pure Hardware)** |
| Sample Jitter | $\pm 3.1\,\text{ms}$ | **<10 ns (Cycle-exact)** |
| Interrupt Latency | $18.5\,\mu\text{s}$ | **0 $\mu\text{s}$ (Autonomous)** |
| Bus Fault Recovery | Software timeout / panic | **10 ms Autonomous HW Watchdog** |
| Multi-Protocol Support | Driver fragmentation | **Unified FWFT Streaming Token** |

---

## 5. Conclusion
This paper presented **Vitis-Sensor-HAL**, a decoupled hardware-software co-design architecture that synthesizes official vendor C/C++ sensor drivers directly into FPGA logic via Vitis HLS across both I2C and SPI physical protocols. By isolating algorithmic transaction sequencing from physical bus timing through FWFT streaming FIFOs, our system achieves cycle-deterministic telemetry, zero host CPU overhead, and an 85% reduction in custom hardware engineering effort. Silicon validation on an AMD Zynq-7000 SoC across a concurrent 4-sensor hub demonstrates production-ready robustness for autonomous robotics, drones, and aerospace applications.

---

## References
1. AMD Xilinx, *Vitis High-Level Synthesis User Guide (UG1399)*, 2022.
2. NXP Semiconductors, *UM10204: I2C-bus specification and user manual*, Rev. 6, 2014.
3. InvenSense Inc., *MPU-6000 and MPU-6050 Product Specification Revision 3.4*, 2013.
4. Bosch Sensortec, *BMP581 Digital Pressure Sensor Data Sheet*, Rev. 1.2, 2022.
5. STMicroelectronics, *VL53L1X Ultra Lite Driver (ULD) API Specification*, 2021.
6. PixArt Imaging, *PMW3901MB-TXQT Optical Motion Tracking Sensor Data Sheet*, 2018.
7. L. H. Crockett, R. A. Elliot, M. A. Enderwitz, and R. W. Stewart, *The Zynq Book*, Strathclyde Academic Media, 2014.
8. R. Nane et al., "A Survey and Evaluation of FPGA High-Level Synthesis to Design Automations," *IEEE TCAD*, vol. 35, no. 10, pp. 1591–1604, 2016.
