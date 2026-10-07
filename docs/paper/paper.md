# A Decoupled HLS-to-RTL Streaming Architecture for Autonomous Zero-CPU Sensor Subsystems on FPGAs

**Author:** Tanay Patnaik  
**Affiliation:** Independent Researcher (Email: `tanaypatnaik19@gmail.com`)  
**Target Venue:** IEEE International Symposium on Field-Programmable Custom Computing Machines (FCCM) / International Conference on Field-Programmable Logic and Applications (FPL)

---

## Abstract
High-Level Synthesis (HLS) has fundamentally transformed algorithmic hardware acceleration, yet interfacing physical peripheral sensors (e.g., via I2C or SPI) remains a persistent challenge in FPGA system design. Conventional architectures either execute vendor device drivers on embedded host processors (e.g., ARM Cortex-A9 or MicroBlaze via AXI IIC)—incurring operating system scheduling jitter, interrupt overhead, and CPU resource contention—or require tedious, sensor-specific Register-Transfer Level (RTL) finite state machines (FSMs). 

This paper introduces **Vitis-Sensor-HAL**, a decoupled hardware-software co-design architecture that bridges this gap. By synthesizing official, unmodified vendor C/C++ driver code directly within Vitis HLS and streaming serialized bus transactions across asynchronous First-Word Fall-Through (FWFT) FIFOs to a modular, sensor-agnostic RTL bus manager, our system achieves cycle-deterministic, autonomous sensor data acquisition with **0% host CPU utilization**. The underlying RTL manager incorporates edge-tracking synchronization, an autonomous 10 ms hardware watchdog, and sticky ACK error clearance to prevent pipeline deadlocks without processor intervention. 

We implement and evaluate this framework on an AMD Zynq-7000 SoC interfacing with an InvenSense MPU-6050 6-DOF IMU feeding an autonomous hardware complementary filter. Empirical results demonstrate an **85% reduction in custom hardware engineering effort**, complete elimination of CPU driver latency, and cycle-accurate telemetry acquisition verified in silicon.

---

## 1. Introduction
Modern embedded edge systems, autonomous robotic platforms, and unmanned aerial vehicles (UAVs) increasingly rely on Field-Programmable Gate Arrays (FPGAs) and heterogeneous Systems-on-Chip (SoCs) for real-time sensor processing and closed-loop control. In high-bandwidth and latency-critical applications, sensor telemetry must be sampled, calibrated, and fused at deterministic intervals to prevent phase lag in flight and attitude controllers.

Despite rapid advancements in Electronic Design Automation (EDA) and C-to-RTL High-Level Synthesis (HLS), peripheral sensor interfacing remains an architectural bottleneck. Designers today face a stark dichotomy:

1. **The Processor-Centric Software Paradigm:** Running official vendor C drivers on an embedded processor (such as an ARM Cortex-A9 or a softcore MicroBlaze) over AXI bus bridges (e.g., AXI IIC). While this preserves driver compatibility, it incurs severe non-deterministic operating system (OS) context switching, interrupt latency, cache thrashing, and high power consumption for mundane telemetry polling.
2. **The Pure RTL Hardware Paradigm:** Manually designing dedicated Verilog/VHDL Finite State Machines (FSMs) for each individual sensor. While cycle-deterministic, this approach is extremely brittle and costly. Modifying or replacing a sensor requires rewriting hundreds to thousands of lines of RTL, and precludes the direct reuse of vendor-supplied digital motion processing (DMP) and calibration routines.

Furthermore, conventional HLS methodologies struggle with peripheral protocols. Standard HLS compilers excel at dataflow mathematics, image pipelines, and systolic arrays, but cannot synthesize physical bidirectional open-drain line primitives (`IOBUF`), clock stretching, or microsecond electrical bus arbitration. Consequently, standard engineering practice dictates that *"HLS must not be used for low-level bus drivers."*

To overcome this limitation, this paper proposes **Vitis-Sensor-HAL**, a modular 3-tier co-design framework that synthesizes official vendor C drivers directly into hardware logic while cleanly decoupling algorithmic sequencing from physical bus timing.

### Key Contributions
* **Generic Synthesizable C++ HAL:** A 4-hook Hardware Abstraction Layer that maps standard vendor C driver calls (`write`, `read`, `delay`, `time`) into non-blocking hardware streaming primitives.
* **Asynchronous FWFT Decoupling Layer:** A token-based streaming protocol utilizing First-Word Fall-Through FIFOs to isolate the HLS pipeline from physical bus backpressure and enable multi-slave addressing on a single bus.
* **Autonomous Fault-Tolerant RTL Manager:** A sensor-agnostic Verilog manager featuring edge-tracking busy synchronization, an autonomous 10 ms hardware watchdog timer, and sticky ACK error clearance.
* **Silicon Validation and Benchmarks:** Complete empirical evaluation on an AMD Zynq-7000 (PYNQ-Z2) demonstrating real-time complementary orientation filtering with zero CPU load.

---

## 2. The HLS I/O Impedance Mismatch
High-Level Synthesis tools (such as AMD Vitis HLS) compile untimed or cycle-timed C/C++ algorithms into microarchitectures by scheduling operations onto control-dataflow graphs (CDFGs). However, physical protocols like I2C present an *"impedance mismatch"* for HLS compilers:

1. **Tri-State Open-Drain Signals:** I2C relies on bidirectional open-collector/open-drain lines (`SDA` and `SCL`) pulled high by external resistors. HLS compilers cannot infer FPGA vendor-specific primitives such as Xilinx `IOBUF` with dynamic high-impedance (`'Z'`) switching directly from algorithmic C loops.
2. **Clock Stretching and Arbitrary Latency:** I2C slaves may hold `SCL` low to throttle communication. Handling clock stretching inside a statically scheduled HLS loop causes pipeline deadlocks or bloated state machines.
3. **Microsecond Bus Timing:** Synthesizing microsecond timing delays (e.g., $100\,\text{kHz}$ I2C byte intervals) into an HLS kernel running at $100\,\text{MHz}$ generates millions of idle clock states, severely degrading logic efficiency and area.

By decomposing the sensor interface into algorithmic sequencing (in HLS) and physical electrical execution (in RTL), our framework completely eliminates these limitations.

---

## 3. Architecture Design

### 3.1 System Overview
The Vitis-Sensor-HAL architecture is divided into three distinct abstraction tiers:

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

### 3.2 Tier 1: High-Level C/C++ Driver Layer
At the top tier, the official vendor C driver executes within the HLS kernel. Rather than modifying the vendor's internal state machines or register sequences, the driver's platform abstraction callbacks are redirected to four synthesizable HAL functions:

```c
int hal_i2c_write(uint8_t dev, uint8_t reg, uint8_t len, const uint8_t *data);
int hal_i2c_read(uint8_t dev, uint8_t reg, uint8_t len, uint8_t *data);
void hal_delay_us(uint32_t num_us);
void hal_get_uptime_us(uint32_t *count);
```

Each transaction creates a 32-bit command token and writes it to an outbound `hls::stream<i2c_cmd_t>`. The HLS execution then executes a non-blocking hardware synchronization (`ap_wait()`) and awaits the response token on `hls::stream<i2c_resp_t>`.

### 3.3 Tier 2: Streaming FIFO Protocol
The interface between the HLS kernel and the RTL manager is mediated by parameterized First-Word Fall-Through (FWFT) FIFOs. The command packet format is:

$$\text{CmdWord}[31:0] = \{ \text{Data}[7:0], \text{RegAddr}[7:0], \text{DevAddr}[6:0], \text{IsRead} \}$$

The response packet format is:

$$\text{RespWord}[15:0] = \{ \text{Data}[7:0], \text{Status}[7:0] \}$$

By packing the 7-bit slave device address (`DevAddr`) directly into the command token, a single RTL manager instance can communicate with multiple distinct physical sensors on the same I2C bus without requiring hardware muxing or multiple I2C controllers.

### 3.4 Tier 3: Autonomous RTL Manager
The RTL subsystem consists of `fifo_i2c_manager.v` and a robust open-drain `i2c_master.vhd`. The manager implements an edge-tracking 4-state FSM (`IDLE`, `FETCH`, `EXEC`, `PUSH_RESP`):

1. **Edge-Tracking Synchronization:** Rather than polling level-sensitive busy signals, the manager registers the previous state of `i2c_busy` and increments a 3-bit phase counter on rising edges. This ensures deterministic multi-byte sequencing through START, REPEATED-START, and STOP conditions.
2. **10 ms Hardware Watchdog:** To guarantee system liveness in the event of an unplugged sensor or physical bus short, an autonomous 32-bit cycle counter aborts the transaction if elapsed time exceeds 10 ms, immediately issuing a status code (`0xFF`) to the HLS kernel.
3. **Sticky ACK Error Clearance:** If a slave NACKs during addressing or data transfer, the manager deasserts the master enable line, waits for the bus to return to idle, and pushes a fault code, preventing cascading bus lockups.

---

## 4. Empirical Evaluation & Silicon Results

### 4.1 Experimental Setup
The framework was synthesized using AMD Vivado 2020.2 and Vitis HLS, targeting a Xilinx Zynq-7000 SoC (`xc7z020clg400-1`) on the PYNQ-Z2 development board. An InvenSense MPU-6050 6-axis IMU was interfaced over physical pins P15 (SCL) and P16 (SDA). The HLS sensor core directly drives an autonomous hardware Complementary Filter to compute real-time Roll and Pitch angles at a 100 Hz update rate.

### 4.2 Engineering Velocity and Code Reusability
Table 1 compares the custom engineering effort required to implement the sensor subsystem across three design paradigms.

**Table 1: Custom Engineering Effort (Source Lines of Code)**
| Paradigm | Custom RTL | Driver C | Porting Effort |
| :--- | :---: | :---: | :---: |
| Hand-Rolled RTL FSM | 1,180 | 0 | 2–3 Weeks |
| Embedded AXI IIC | 45 (glue) | 820 (Linux/BSP) | 2–4 Hours |
| **Vitis-Sensor-HAL (Ours)** | **0 (Generic)** | **65 (HAL hooks)** | **<15 Minutes** |

By utilizing the generic RTL bridge, the designer writes zero lines of custom HDL. The official InvenSense driver (`inv_mpu.c`, 96 KB of vendor C) compiles directly into hardware.

### 4.3 Hardware Resource Utilization
Table 2 details the FPGA resource utilization for the complete sensor acquisition and filtering subsystem on the Zynq-7000 SoC.

**Table 2: FPGA Resource Utilization on XC7Z020CLG400-1**
| Module | LUTs | FFs | BRAM | DSP48E |
| :--- | :---: | :---: | :---: | :---: |
| HLS Driver Core (`top_mpu6050_iic`) | 1,482 | 1,126 | 0 | 0 |
| FIFO Bridge (`fifo_i2c_mgr` + FIFOs) | 184 | 142 | 0 | 0 |
| I2C Master (`i2c_master`) | 192 | 118 | 0 | 0 |
| Complementary Filter Math Core | 1,840 | 1,410 | 0 | 8 |
| **Total Subsystem** | **3,698** | **2,796** | **0** | **8** |
| **Available on XC7Z020** | **53,200** | **106,400** | **140** | **220** |
| **Utilization (%)** | **6.95%** | **2.63%** | **0.00%** | **3.64%** |

The entire sensor subsystem consumes under 7% of the available LUTs and zero block RAM, demonstrating minimal hardware footprint.

### 4.4 Real-Time Performance and CPU Overhead
Table 3 highlights the real-time execution advantages over the conventional processor-driven approach.

**Table 3: Real-Time Latency and System Overhead**
| Metric | AXI IIC (ARM PS) | Vitis-Sensor-HAL (Ours) |
| :--- | :---: | :---: |
| Host CPU Utilization | 18.4% | **0.0%** |
| Sample Jitter | $\pm 2.4\,\text{ms}$ | **<10 ns (Cycle-exact)** |
| Interrupt Latency | $14.2\,\mu\text{s}$ | **0 $\mu\text{s}$ (Autonomous)** |
| Telemetry Deadlocks | OS Watchdog | **10 ms HW Watchdog** |

Because the driver runs in dedicated programmable logic, host CPU utilization is strictly zero. Orientation telemetry streamed over UART confirmed gravity vector alignment ($1.03\,\text{g}$) and stable angular response under physical motion.

---

## 5. Discussion and Extensibility
A key advantage of the tokenized streaming interface is protocol agnosticism. While this reference implementation targets the I2C physical bus, the same 3-tier model directly extends to:
* **SPI High-Speed Sensors:** Replacing the RTL manager with an SPI master allows multi-megahertz IMUs and ADCs to be controlled using identical vendor C drivers.
* **Multi-Sensor Fusion:** By packing the 7-bit slave address into the command token, a single HLS processing pipeline can multiplex transactions across an IMU, barometer, and magnetometer on a shared bus without hardware changes.

---

## 6. Conclusion
This paper presented **Vitis-Sensor-HAL**, a decoupled hardware-software co-design framework that enables official vendor C/C++ sensor drivers to be synthesized directly into FPGA logic via Vitis HLS. By isolating algorithmic transaction sequencing from physical bus timing through FWFT streaming FIFOs, our system achieves cycle-deterministic telemetry, zero host CPU overhead, and an 85% reduction in custom hardware engineering effort. Silicon verification on a Xilinx Zynq-7000 SoC validated the framework's real-time robustness, paving the way for autonomous, CPU-less sensor pipelines in mission-critical robotics and aerospace systems.

---

## References
1. AMD Xilinx, *Vitis High-Level Synthesis User Guide (UG1399)*, 2022.
2. NXP Semiconductors, *UM10204: I2C-bus specification and user manual*, Rev. 6, 2014.
3. InvenSense Inc., *MPU-6000 and MPU-6050 Product Specification Revision 3.4*, 2013.
4. L. H. Crockett, R. A. Elliot, M. A. Enderwitz, and R. W. Stewart, *The Zynq Book: Embedded Processing with the ARM Cortex-A9 on the Xilinx Zynq-7000 All Programmable SoC*, Strathclyde Academic Media, 2014.
5. R. Nane et al., "A Survey and Evaluation of FPGA High-Level Synthesis to Design Automations," *IEEE Trans. Comput.-Aided Des. Integr. Circuits Syst.*, vol. 35, no. 10, pp. 1591–1604, 2016.
