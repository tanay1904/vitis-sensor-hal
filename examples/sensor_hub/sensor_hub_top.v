`timescale 1ns / 1ps
// ============================================================================
// Author: Tanay Patnaik (IIT Madras)
// Module: sensor_hub_top
// Project: Autonomous Zero-CPU Sensor Hub (Vitis-Sensor-HAL)
// Target: AMD Zynq-7000 / PYNQ-Z2
// Description: Multi-Sensor Autonomous Hardware Hub for MPU-6050, BMP-581, VL53L1X, and PMW3901
// ============================================================================
//////////////////////////////////////////////////////////////////////////////////
// Module Name: sensor_hub_top (in sensor_hub_top.v)
// Description: Multi-Sensor Autonomous Flight Hardware Hub.
//              Integrates all 4 primary flight sensors:
//              1. MPU-6050 (6-DOF IMU) - Dedicated I2C Master & bus (mpu_scl, mpu_sda)
//              2. BMP-581 (Barometer/Altimeter) - Dedicated I2C Master & bus (bmp5_scl, bmp5_sda)
//              3. VL53L1X (Laser ToF Rangefinder) - Dedicated I2C Master & bus (tof_scl, tof_sda)
//              4. PMW3901 (Optical Flow Velocity Tracker) - Dedicated SPI Master & bus (flow_spi_*)
//
// Every sensor runs autonomously in parallel in hardware fabric without bus arbitration
// or latency contention. All motion and position outputs match Attitude_Altitude1 Q-formats.
//////////////////////////////////////////////////////////////////////////////////

module sensor_hub_top #(
    parameter integer CLK_FREQ_HZ = 100_000_000,
    parameter integer I2C_BUS_HZ  = 400_000,
    parameter integer SPI_SCLK_HZ = 2_000_000,
    parameter integer SIM_FAST    = 0
)(
    input  wire        clk,
    input  wire        rst_n,

    // --- MPU-6050 6-DOF IMU Outputs (Attitude_Altitude1 Q-Formats) ---
    output wire [17:0] mpu_accel_x,     // sfix18_En11 (m/s^2)
    output wire [17:0] mpu_accel_y,     // sfix18_En11 (m/s^2)
    output wire [17:0] mpu_accel_z,     // sfix18_En11 (m/s^2)
    output wire [21:0] mpu_gyro_x,      // sfix22_En16 (rad/s)
    output wire [21:0] mpu_gyro_y,      // sfix22_En16 (rad/s)
    output wire [21:0] mpu_gyro_z,      // sfix22_En16 (rad/s)
    output wire [23:0] mpu_temp_raw,    // sfix24_En16 (deg C)

    // MPU-6050 Dedicated I2C Bus
    inout  wire        mpu_scl,
    inout  wire        mpu_sda,

    // --- BMP-581 High-Precision Barometer Outputs ---
    output wire [31:0] bmp_pressure_raw,
    output wire [31:0] bmp_temp_raw,
    output wire [31:0] bmp_pressure_pa,
    output wire [31:0] bmp_temp_c,
    output wire [7:0]  bmp_status,

    // BMP-581 Dedicated I2C Bus
    inout  wire        bmp_scl,
    inout  wire        bmp_sda,

    // --- VL53L1X Laser ToF Distance Outputs ---
    output wire [15:0] tof_distance_mm,
    output wire [7:0]  tof_range_status,
    output wire [7:0]  tof_status,

    // VL53L1X Dedicated I2C Bus
    inout  wire        tof_scl,
    inout  wire        tof_sda,

    // --- PMW3901 Optical Flow Sensor Outputs (Attitude_Altitude1 Q-Formats) ---
    output wire [24:0] flow_pos_x,      // sfix25_En16 (meters, range +-256m)
    output wire [24:0] flow_pos_y,      // sfix25_En16 (meters, range +-256m)
    output wire [15:0] flow_delta_x,    // raw pixel counts
    output wire [15:0] flow_delta_y,    // raw pixel counts
    output wire [7:0]  flow_squal,      // surface quality (0-255)
    output wire [7:0]  flow_status,     // 8'h00 = OK, non-zero = error

    // PMW3901 Dedicated 4-Wire SPI Bus
    output wire        flow_spi_sclk,
    output wire        flow_spi_mosi,
    input  wire        flow_spi_miso,
    output wire        flow_spi_cs_n
);

    // -------------------------------------------------------------------------
    // 1. MPU-6050 Autonomous Subsystem (I2C Bus 1)
    // -------------------------------------------------------------------------
    top_mpu6050_driver #(
        .CLK_FREQ_HZ      (CLK_FREQ_HZ),
        .I2C_BUS_HZ       (I2C_BUS_HZ),
        .DEFAULT_PIN_SWAP (0)
    ) u_mpu6050_subsystem (
        .clk      (clk),
        .rst_n    (rst_n),
        .accel_x  (mpu_accel_x),
        .accel_y  (mpu_accel_y),
        .accel_z  (mpu_accel_z),
        .gyro_x   (mpu_gyro_x),
        .gyro_y   (mpu_gyro_y),
        .gyro_z   (mpu_gyro_z),
        .temp_raw (mpu_temp_raw),
        .scl      (mpu_scl),
        .sda      (mpu_sda)
    );

    // -------------------------------------------------------------------------
    // 2. BMP-581 Autonomous Subsystem (I2C Bus 2)
    // -------------------------------------------------------------------------
    top_bmp581_driver #(
        .CLK_FREQ_HZ (CLK_FREQ_HZ),
        .I2C_BUS_HZ  (I2C_BUS_HZ)
    ) u_bmp581_subsystem (
        .clk          (clk),
        .rst_n        (rst_n),
        .pressure_raw (bmp_pressure_raw),
        .temp_raw     (bmp_temp_raw),
        .pressure_pa  (bmp_pressure_pa),
        .temp_c       (bmp_temp_c),
        .status       (bmp_status),
        .scl          (bmp_scl),
        .sda          (bmp_sda)
    );

    // -------------------------------------------------------------------------
    // 3. VL53L1X ToF Autonomous Subsystem (I2C Bus 3)
    // -------------------------------------------------------------------------
    top_vl53l1x_driver #(
        .CLK_FREQ_HZ (CLK_FREQ_HZ),
        .I2C_BUS_HZ  (I2C_BUS_HZ)
    ) u_vl53l1x_subsystem (
        .clk          (clk),
        .rst_n        (rst_n),
        .distance_mm  (tof_distance_mm),
        .range_status (tof_range_status),
        .status       (tof_status),
        .scl          (tof_scl),
        .sda          (tof_sda)
    );

    // -------------------------------------------------------------------------
    // 4. PMW3901 Optical Flow Autonomous Subsystem (SPI Bus 1)
    // -------------------------------------------------------------------------
    pmw3901_driver #(
        .CLK_FREQ_HZ (CLK_FREQ_HZ),
        .SPI_SCLK_HZ (SPI_SCLK_HZ),
        .SIM_FAST    (SIM_FAST)
    ) u_pmw3901_subsystem (
        .clk      (clk),
        .rst_n    (rst_n),
        .pos_x    (flow_pos_x),
        .pos_y    (flow_pos_y),
        .delta_x  (flow_delta_x),
        .delta_y  (flow_delta_y),
        .squal    (flow_squal),
        .status   (flow_status),
        .spi_sclk (flow_spi_sclk),
        .spi_mosi (flow_spi_mosi),
        .spi_miso (flow_spi_miso),
        .spi_cs_n (flow_spi_cs_n)
    );

endmodule
