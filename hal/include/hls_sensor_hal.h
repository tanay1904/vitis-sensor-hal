#ifndef HLS_SENSOR_HAL_H_
#define HLS_SENSOR_HAL_H_

#include <stdint.h>
#include <ap_int.h>
#include <hls_stream.h>

/**
 * ============================================================================
 * VITIS HLS SENSOR HARDWARE ABSTRACTION LAYER (HAL)
 * ============================================================================
 * A generic, CPU-less Hardware Abstraction Layer allowing official C/C++
 * sensor vendor drivers to be synthesized directly into FPGA hardware logic
 * via streaming FIFOs.
 *
 * Supported Bus Interfaces:
 * - Synchronous / Asynchronous FWFT FIFOs (`ap_fifo`)
 * - Packets mapped to standard physical bus managers (I2C, SPI)
 * ============================================================================
 */

// Default system clock and bus frequencies
#ifndef SYS_CLK_MHZ
#define SYS_CLK_MHZ         100
#endif

#ifndef I2C_SCLK_KHZ
#define I2C_SCLK_KHZ        100
#endif

// Microseconds per I2C 9-bit byte transfer: (9 pulses * 1000) / SCLK_kHz
#define US_PER_I2C_BYTE     ((9 * 1000) / I2C_SCLK_KHZ)

/**
 * Command Packet (32-bit width across FIFO):
 *   [0]     : is_read (0 = Write transaction, 1 = Read transaction)
 *   [14:8]  : dev_addr (7-bit I2C device address, e.g. 0x68)
 *   [23:16] : reg_addr (8-bit sensor register address)
 *   [31:24] : data (8-bit write payload; ignored on read)
 */
struct i2c_cmd_t {
    ap_uint<1> is_read;
    ap_uint<7> dev_addr;
    ap_uint<8> reg_addr;
    ap_uint<8> data;
};

/**
 * Response Packet (16-bit width across FIFO):
 *   [7:0]   : status (0x00 = ACK / Success, 0xFF = NACK / Bus Error)
 *   [15:8]  : data   (8-bit data byte read from sensor; 0x00 on write)
 */
struct i2c_resp_t {
    ap_uint<8> status;
    ap_uint<8> data;
};

// Top-level streaming FIFOs synthesized as ap_fifo hardware interfaces
extern hls::stream<i2c_cmd_t>  cmd_fifo;
extern hls::stream<i2c_resp_t> resp_fifo;

#ifdef __cplusplus
extern "C" {
#endif

/**
 * Single I2C Transaction: Pushes command packet to cmd_fifo, waits for bus
 * execution in RTL, and pops the response packet from resp_fifo.
 */
i2c_resp_t i2c_transaction(i2c_cmd_t cmd);

/**
 * Standard Multi-Byte Write Hook:
 * Compatible with Bosch Sensortec, InvenSense/TDK, and STMicro C driver HALs.
 */
int hal_i2c_write(uint8_t dev_addr, uint8_t reg_addr, uint8_t length, const uint8_t *data);

/**
 * Standard Multi-Byte Read Hook:
 * Compatible with Bosch Sensortec, InvenSense/TDK, and STMicro C driver HALs.
 */
int hal_i2c_read(uint8_t dev_addr, uint8_t reg_addr, uint8_t length, uint8_t *data);

/**
 * Cycle-Accurate Virtual Delay (Microseconds):
 * Advances internal virtual uptime counter during HLS execution.
 */
void hal_delay_us(uint32_t num_us);

/**
 * Cycle-Accurate Virtual Delay (Milliseconds).
 */
void hal_delay_ms(uint32_t num_ms);

/**
 * Query current elapsed uptime in microseconds.
 */
void hal_get_uptime_us(uint32_t *count);

/**
 * Query current elapsed uptime in milliseconds.
 */
void hal_get_uptime_ms(uint32_t *count);

#ifdef __cplusplus
}
#endif

#endif // HLS_SENSOR_HAL_H_
