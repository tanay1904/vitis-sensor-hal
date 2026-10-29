#include "pmw3901_spi.h"
#include <stdint.h>
#include <etc/autopilot_ssdm_op.h>
#include <ap_utils.h>

// Global streaming FIFOs exposed directly as top-level ap_fifo RTL ports
hls::stream<spi_cmd_t>  cmd_fifo("cmd_fifo");
hls::stream<spi_resp_t> resp_fifo("resp_fifo");

// Static holding registers to retain stable outputs between SPI reads
static pos_t      s_pos_x   = 0;
static pos_t      s_pos_y   = 0;
static ap_int<16> s_delta_x = 0;
static ap_int<16> s_delta_y = 0;
static ap_uint<8> s_squal   = 0;
static ap_uint<8> s_status  = 0;
static bool       s_initialized = false;

#ifndef __SYNTHESIS__
#include <thread>
#include <chrono>
#endif

static spi_resp_t spi_transaction(spi_cmd_t cmd)
{
    #pragma HLS INLINE off
    {
        #pragma HLS protocol fixed
        cmd_fifo.write(cmd);
        ap_wait();
    }
#ifndef __SYNTHESIS__
    // Finite wait of 1ms before yield
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
    while (resp_fifo.empty()) {
        std::this_thread::yield();
    }
#endif
    return resp_fifo.read();
}

static uint8_t pmw_read_reg(uint8_t reg)
{
    #pragma HLS INLINE off
    spi_cmd_t cmd;
    cmd.is_read  = 1;
    cmd.reserved = 0;
    cmd.reg_addr = reg;
    cmd.wr_data  = 0;
    spi_resp_t resp = spi_transaction(cmd);
    return resp.data;
}

static void pmw_write_reg(uint8_t reg, uint8_t val)
{
    #pragma HLS INLINE off
    spi_cmd_t cmd;
    cmd.is_read  = 0;
    cmd.reserved = 0;
    cmd.reg_addr = reg;
    cmd.wr_data  = val;
    spi_transaction(cmd);
}

// Canonical Part 1 Optimization Table (59 registers)
struct reg_init_t {
    uint8_t reg;
    uint8_t val;
};

static const reg_init_t init_seq_part1[59] = {
    {0x7F, 0x00}, {0x61, 0xAD}, {0x7F, 0x03}, {0x40, 0x00}, {0x7F, 0x05},
    {0x41, 0xB3}, {0x43, 0xF1}, {0x45, 0x14}, {0x5B, 0x32}, {0x5F, 0x34},
    {0x7B, 0x08}, {0x7F, 0x06}, {0x44, 0x1B}, {0x40, 0xBF}, {0x4E, 0x3F},
    {0x7F, 0x08}, {0x65, 0x20}, {0x6A, 0x18}, {0x7F, 0x09}, {0x4F, 0xAF},
    {0x5F, 0x40}, {0x48, 0x80}, {0x49, 0x80}, {0x57, 0x77}, {0x60, 0x78},
    {0x61, 0x78}, {0x62, 0x08}, {0x63, 0x50}, {0x7F, 0x0A}, {0x45, 0x60},
    {0x7F, 0x00}, {0x4D, 0x11}, {0x55, 0x80}, {0x74, 0x1F}, {0x75, 0x1F},
    {0x4A, 0x78}, {0x4B, 0x78}, {0x44, 0x08}, {0x45, 0x50}, {0x64, 0xFF},
    {0x65, 0x1F}, {0x7F, 0x14}, {0x65, 0x67}, {0x66, 0x08}, {0x63, 0x70},
    {0x7F, 0x15}, {0x48, 0x48}, {0x7F, 0x07}, {0x41, 0x0D}, {0x43, 0x14},
    {0x4B, 0x0E}, {0x45, 0x0F}, {0x44, 0x42}, {0x4C, 0x80}, {0x7F, 0x10},
    {0x5B, 0x02}, {0x7F, 0x07}, {0x40, 0x41}, {0x70, 0x00}
};

// Canonical Part 2 Optimization Table (14 registers)
static const reg_init_t init_seq_part2[14] = {
    {0x32, 0x44}, {0x7F, 0x07}, {0x40, 0x40}, {0x7F, 0x06}, {0x62, 0xF0},
    {0x63, 0x00}, {0x7F, 0x0D}, {0x48, 0xC0}, {0x6F, 0xD5}, {0x7F, 0x00},
    {0x5B, 0xA0}, {0x4E, 0xA8}, {0x5A, 0x50}, {0x40, 0x80}
};

static void pmw3901_boot_init()
{
    #pragma HLS INLINE off

    // 1. Soft Reset
    pmw_write_reg(PMW3901_REG_POWER_UP_RESET, PMW3901_CMD_POWER_UP_RESET);

    // 2. Verify Product ID (0x49) and Inverse Product ID (0xB6)
    uint8_t pid     = pmw_read_reg(PMW3901_REG_PRODUCT_ID);
    uint8_t inv_pid = pmw_read_reg(PMW3901_REG_INVERSE_PRODUCT_ID);

    if (pid != PMW3901_PRODUCT_ID_VAL || inv_pid != PMW3901_INVERSE_PRODUCT_ID_VAL) {
        s_status = 0xFF; // Error: ID mismatch
        return;
    }

    // 3. Upload Part 1 Optimization Table (59 registers)
    INIT_LOOP1: for (int i = 0; i < 59; i++) {
        #pragma HLS PIPELINE off
        pmw_write_reg(init_seq_part1[i].reg, init_seq_part1[i].val);
    }

    // 4. Upload Part 2 Optimization Table (14 registers)
    INIT_LOOP2: for (int j = 0; j < 14; j++) {
        #pragma HLS PIPELINE off
        pmw_write_reg(init_seq_part2[j].reg, init_seq_part2[j].val);
    }

    // 5. Dummy read to clear first motion frame
    (void)pmw_read_reg(PMW3901_REG_MOTION);

    s_status      = 0x00; // Ready / OK
    s_initialized = true;
}

// Fixed-point scaling factor to convert pixel delta counts to raw position in sfix25_En16
// 1 count in En16 = 2^-16 (~15.25 um per count scaling)
static const ap_fixed<25, 9, AP_TRN, AP_SAT> FLOW_SCALE_FACTOR = 0.001; // Scaled displacement

void top_pmw3901_spi(
    ap_uint<10> clk_freq_mhz,
    pos_t      &pos_x,
    pos_t      &pos_y,
    ap_int<16> &delta_x,
    ap_int<16> &delta_y,
    ap_uint<8> &squal,
    ap_uint<8> &status
) {
    #pragma HLS INTERFACE ap_ctrl_none port=return
    #pragma HLS INTERFACE ap_none port=clk_freq_mhz
    #pragma HLS INTERFACE ap_none port=pos_x
    #pragma HLS INTERFACE ap_none port=pos_y
    #pragma HLS INTERFACE ap_none port=delta_x
    #pragma HLS INTERFACE ap_none port=delta_y
    #pragma HLS INTERFACE ap_none port=squal
    #pragma HLS INTERFACE ap_none port=status

    if (!s_initialized) {
        pmw3901_boot_init();
    }

    if (s_status == 0x00) {
        // Read motion registers
        uint8_t motion_reg = pmw_read_reg(PMW3901_REG_MOTION);
        uint8_t dx_l       = pmw_read_reg(PMW3901_REG_DELTA_X_L);
        uint8_t dx_h       = pmw_read_reg(PMW3901_REG_DELTA_X_H);
        uint8_t dy_l       = pmw_read_reg(PMW3901_REG_DELTA_Y_L);
        uint8_t dy_h       = pmw_read_reg(PMW3901_REG_DELTA_Y_H);
        uint8_t sq         = pmw_read_reg(PMW3901_REG_SQUAL);

        // Assemble signed 16-bit deltas
        int16_t raw_dx = (int16_t)(((uint16_t)dx_h << 8) | (uint16_t)dx_l);
        int16_t raw_dy = (int16_t)(((uint16_t)dy_h << 8) | (uint16_t)dy_l);

        s_delta_x = raw_dx;
        s_delta_y = raw_dy;
        s_squal   = sq;

        // Accumulate into physical Q-format: sfix25_En16 (Range +/- 256m)
        pos_t step_x = (pos_t)raw_dx * FLOW_SCALE_FACTOR;
        pos_t step_y = (pos_t)raw_dy * FLOW_SCALE_FACTOR;

        s_pos_x += step_x;
        s_pos_y += step_y;
    }

    // Drive registered outputs
    pos_x   = s_pos_x;
    pos_y   = s_pos_y;
    delta_x = s_delta_x;
    delta_y = s_delta_y;
    squal   = s_squal;
    status  = s_status;
}
