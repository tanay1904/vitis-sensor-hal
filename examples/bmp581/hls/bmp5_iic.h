#ifndef BMP5_IIC_H_
#define BMP5_IIC_H_

#include <stdint.h>
#include <ap_int.h>
#include <hls_stream.h>

// Master clock frequency
#define SYS_CLK_MHZ         100

// Set I2C bus clock speed in kHz
#define I2C_SCLK_KHZ        100

// Derived exact 9-bit byte timing: (9 pulses * 1000) / SCLK_kHz
#define US_PER_I2C_BYTE     ((9 * 1000) / I2C_SCLK_KHZ)

// Default BMP581 I2C Slave Address (7-bit)
#define BMP581_DEFAULT_I2C_ADDR 0x47

// --- Command and Response Packet definitions for FIFO Streaming ---
struct i2c_cmd_t {
    ap_uint<1> is_read;  // 0 = write transaction, 1 = read transaction
    ap_uint<7> dev_addr; // 7-bit I2C slave address (0x47 or 0x46)
    ap_uint<8> reg_addr; // Sensor register address
    ap_uint<8> data;     // Data byte to write (ignored on read)
};

struct i2c_resp_t {
    ap_uint<8> status;   // 0 = Success/ACK, non-zero = NACK/Error
    ap_uint<8> data;     // Data byte read from sensor
};

// Global FIFO streams exposed directly as top-level ap_fifo RTL ports
extern hls::stream<i2c_cmd_t>  cmd_fifo;
extern hls::stream<i2c_resp_t> resp_fifo;

/**
 * Top-Level Vitis HLS Module: top_bmp5_iic
 *
 * Interfaces with external I2C FIFO controller via global ap_fifo streams.
 * Sensor outputs are driven directly via ap_none wires.
 */
void top_bmp5_iic(
    // Clock Frequency
    ap_uint<10> clk_freq_mhz,

    // Calibrated Sensor Outputs (to flight controller/FPGA logic in Q-format)
    int32_t     &pressure_raw,     // 24-bit raw, Q26.6 format (1 LSB = 1/64 Pa)
    int32_t     &temp_raw,         // 24-bit raw, Q16.16 format (1 LSB = 1/65536 deg C)
    int32_t     &pressure_pa,      // Integer Pascals (1 LSB = 1 Pa)
    int32_t     &temp_q16,         // Temperature in deg C, Q16.16 fixed-point (65536 = 1.0 C)
    uint8_t     &status
);

/*
 * Hardware timer for delays
 */
void delay_us(uint32_t num_us);

/*
 * Elapsed time in microseconds written into *count
 */
void get_us(uint32_t *count);

#endif // BMP5_IIC_H_
