#ifndef TOF_IIC_H_
#define TOF_IIC_H_

#include <stdint.h>
#include <ap_int.h>
#include <hls_stream.h>

// Master clock frequency
#define SYS_CLK_MHZ         100

// Set I2C bus clock speed in kHz
#define I2C_SCLK_KHZ        400

// Derived exact 9-bit byte timing: (9 pulses * 1000) / SCLK_kHz
#define US_PER_I2C_BYTE     ((9 * 1000) / I2C_SCLK_KHZ)

// Default VL53L1X 7-bit I2C Address (0x52 >> 1 = 0x29)
#define VL53L1X_DEFAULT_I2C_ADDR_7BIT 0x29
#define VL53L1X_DEFAULT_I2C_ADDR_8BIT 0x52

// --- Command and Response Packet definitions for FIFO Streaming ---
struct i2c_cmd_t {
    ap_uint<1>  is_read;  // 0 = write transaction, 1 = read transaction
    ap_uint<7>  dev_addr; // 7-bit I2C slave address (0x29)
    ap_uint<16> reg_addr; // 16-bit register address for VL53L1X
    ap_uint<8>  data;     // Data byte to write (ignored on read)
};

struct i2c_resp_t {
    ap_uint<8> status;   // 0 = Success/ACK, non-zero = NACK/Error
    ap_uint<8> data;     // Data byte read from sensor
};

// Global FIFO streams exposed directly as top-level ap_fifo RTL ports
extern hls::stream<i2c_cmd_t>  cmd_fifo;
extern hls::stream<i2c_resp_t> resp_fifo;

/**
 * Top-Level Vitis HLS Module: top_tof_iic
 *
 * Interfaces with external I2C FIFO controller via global ap_fifo streams.
 * Sensor outputs are driven directly via ap_none wires.
 */
void top_tof_iic(
    // Clock Frequency
    ap_uint<10> clk_freq_mhz,

    // Distance in mm and measurement status
    uint16_t    &distance_mm,
    uint8_t     &range_status,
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

#endif // TOF_IIC_H_
