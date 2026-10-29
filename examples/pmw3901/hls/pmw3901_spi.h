#ifndef PMW3901_SPI_H_
#define PMW3901_SPI_H_

#include <ap_int.h>
#include <ap_fixed.h>
#include <hls_stream.h>

// Command struct matching 32-bit Command FIFO
struct spi_cmd_t {
    ap_uint<1> is_read;   // 0: Write, 1: Read [0]
    ap_uint<7> reserved;  // Reserved [15:1]
    ap_uint<8> reg_addr;  // Register address [23:16]
    ap_uint<8> wr_data;   // Data byte to write [31:24]
};

// Response struct matching 16-bit Response FIFO
struct spi_resp_t {
    ap_uint<8> status;    // 0: OK, 0xFF: Error
    ap_uint<8> data;      // Data byte read
};

// Attitude_Altitude1 physical Q-format: sfix25_En16 (Range +/- 256m, resolution 15 um)
typedef ap_fixed<25, 9, AP_TRN, AP_SAT> pos_t;

// PMW3901 Registers
#define PMW3901_REG_PRODUCT_ID            0x00
#define PMW3901_REG_REVISION_ID           0x01
#define PMW3901_REG_MOTION                0x02
#define PMW3901_REG_DELTA_X_L             0x03
#define PMW3901_REG_DELTA_X_H             0x04
#define PMW3901_REG_DELTA_Y_L             0x05
#define PMW3901_REG_DELTA_Y_H             0x06
#define PMW3901_REG_SQUAL                 0x07
#define PMW3901_REG_POWER_UP_RESET        0x3A
#define PMW3901_REG_INVERSE_PRODUCT_ID    0x5F

#define PMW3901_PRODUCT_ID_VAL            0x49
#define PMW3901_INVERSE_PRODUCT_ID_VAL    0xB6
#define PMW3901_CMD_POWER_UP_RESET        0x5A

// Global streaming FIFOs
extern hls::stream<spi_cmd_t>  cmd_fifo;
extern hls::stream<spi_resp_t> resp_fifo;

// Top-Level HLS Function Prototype
void top_pmw3901_spi(
    ap_uint<10> clk_freq_mhz,
    pos_t      &pos_x,
    pos_t      &pos_y,
    ap_int<16> &delta_x,
    ap_int<16> &delta_y,
    ap_uint<8> &squal,
    ap_uint<8> &status
);

#endif // PMW3901_SPI_H_
