#ifndef MPU6050_IIC_H_
#define MPU6050_IIC_H_

#include <stdint.h>
#include <ap_int.h>
#include <hls_stream.h>

// Master clock frequency
#define SYS_CLK_MHZ         100

// Set your I2C bus clock speed in kHz (e.g. 100 for Standard, 400 for Fast Mode)
#define I2C_SCLK_KHZ        100

// Derived exact 9-bit byte timing: (9 pulses * 1000) / SCLK_kHz
#define US_PER_I2C_BYTE     ((9 * 1000) / I2C_SCLK_KHZ)

// --- Command and Response Packet definitions for FIFO Streaming ---
struct i2c_cmd_t {
    ap_uint<8> flags;    // [0]=is_read, [4:1]=len_m1 (0=>1 byte, 15=>16 bytes), [7:5]=0
    ap_uint<8> dev_addr; // [14:8]  7-bit I2C slave address (0x68)
    ap_uint<8> reg_addr; // [23:16] Starting sensor register address
    ap_uint<8> data;     // [31:24] Data byte to write (ignored on read)
};

struct i2c_resp_t {
    ap_uint<8> status;   // 0 = Success/ACK, non-zero = NACK/Error
    ap_uint<8> data;     // Data byte read from sensor
};

// Global FIFO streams exposed directly as top-level ap_fifo RTL ports
extern hls::stream<i2c_cmd_t>  cmd_fifo;
extern hls::stream<i2c_resp_t> resp_fifo;

/**
 * Top-Level Vitis HLS Module: top_mpu6050_iic
 *
 * Interfaces with external I2C FIFO controller via global ap_fifo streams.
 * Sensor outputs are driven directly via ap_none wires.
 */
void top_mpu6050_iic(
    // Clock Frequency
    ap_uint<10>             clk_freq_mhz,

    // Calibrated Sensor Outputs (to flight controller/FPGA logic)
    int16_t                 &accel_x,
    int16_t                 &accel_y,
    int16_t                 &accel_z,
    int16_t                 &gyro_x,
    int16_t                 &gyro_y,
    int16_t                 &gyro_z,
    int16_t                 &temp_raw
);

/*
 * Hardware timer for delays
 */
void delay_us(uint32_t num_us);

/*
 * Elapsed time in microseconds written into *count
 */
void get_us(uint32_t *count);

#endif // MPU6050_IIC_H_
