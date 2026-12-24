#include "bmp5_iic.h"
#include <stdint.h>
#include <stddef.h>
#include <stdio.h>
#include <ap_int.h>

extern "C" {
    #include "bmp5.h"
    #include "bmp5_defs.h"
}

// Global streaming FIFOs exposed directly as top-level ap_fifo RTL ports
hls::stream<i2c_cmd_t>  cmd_fifo("cmd_fifo");
hls::stream<i2c_resp_t> resp_fifo("resp_fifo");

#include "etc/autopilot_ssdm_op.h"

static uint32_t s_uptime_us = 0;
static ap_uint<10> s_clk_freq_mhz = SYS_CLK_MHZ;

void delay_us(uint32_t num_us)
{
    #pragma HLS INLINE off
    s_uptime_us += num_us;
}

void get_us(uint32_t *count)
{
    #pragma HLS INLINE off
    if (count != nullptr) {
        *count = s_uptime_us;
    }
}

static i2c_resp_t i2c_transaction(i2c_cmd_t cmd)
{
    #pragma HLS INLINE off
    ap_wait();
    cmd_fifo.write(cmd);
    ap_wait();
    return resp_fifo.read();
}

/*
 ***********************************************************
 ***************** BMP581 Driver Bindings ******************
 ***********************************************************
 */
extern "C" {

BMP5_INTF_RET_TYPE bmp5_hls_i2c_read(uint8_t reg_addr, uint8_t *read_data, uint32_t len)
{
    if (read_data == nullptr) {
        return BMP5_E_NULL_PTR;
    }
    uint8_t dev_addr = BMP581_DEFAULT_I2C_ADDR;

    for (uint32_t i = 0; i < len; i++) {
        #pragma HLS PIPELINE off
        i2c_cmd_t cmd;
        cmd.is_read  = 1;
        cmd.dev_addr = dev_addr;
        cmd.reg_addr = (uint8_t)(reg_addr + i);
        cmd.data     = 0;
        i2c_resp_t resp = i2c_transaction(cmd);
        if (resp.status != 0) {
            return BMP5_E_COM_FAIL;
        }
        read_data[i] = resp.data;
    }
    return BMP5_INTF_RET_SUCCESS;
}

BMP5_INTF_RET_TYPE bmp5_hls_i2c_write(uint8_t reg_addr, const uint8_t *write_data, uint32_t len)
{
    if (write_data == nullptr) {
        return BMP5_E_NULL_PTR;
    }
    uint8_t dev_addr = BMP581_DEFAULT_I2C_ADDR;

    for (uint32_t i = 0; i < len; i++) {
        #pragma HLS PIPELINE off
        i2c_cmd_t cmd;
        cmd.is_read  = 0;
        cmd.dev_addr = dev_addr;
        cmd.reg_addr = (uint8_t)(reg_addr + i);
        cmd.data     = write_data[i];
        i2c_resp_t resp = i2c_transaction(cmd);
        if (resp.status != 0) {
            return BMP5_E_COM_FAIL;
        }
    }
    return BMP5_INTF_RET_SUCCESS;
}

void bmp5_hls_delay_us(uint32_t period)
{
    delay_us(period);
}

} // extern "C"

/**
 * Top-Level Vitis HLS Module: top_bmp5_iic
 */
void top_bmp5_iic(
    ap_uint<10> clk_freq_mhz,
    int32_t     &pressure_raw,
    int32_t     &temp_raw,
    int32_t     &pressure_pa,
    int32_t     &temp_q16,
    uint8_t     &status
)
{
    // Clock frequency configuration input
    #pragma HLS INTERFACE ap_none port=clk_freq_mhz

    // Block level control: free-running hardware
    #pragma HLS INTERFACE ap_ctrl_none port=return

    // Calibrated sensor output pins (Q-format)
    #pragma HLS INTERFACE ap_none port=pressure_raw
    #pragma HLS INTERFACE ap_none port=temp_raw
    #pragma HLS INTERFACE ap_none port=pressure_pa
    #pragma HLS INTERFACE ap_none port=temp_q16
    #pragma HLS INTERFACE ap_none port=status

    s_clk_freq_mhz = clk_freq_mhz;

    static struct bmp5_dev s_dev;
    static struct bmp5_osr_odr_press_config s_osr_odr_cfg;
    static bool is_initialized = false;

    static int32_t s_pressure_raw = 0;
    static int32_t s_temp_raw     = 0;
    static int32_t s_pressure_pa  = 0;
    static int32_t s_temp_q16     = 0;
    static uint8_t s_status       = 0xFF;

    if (!is_initialized) {
        s_dev.intf     = BMP5_I2C_INTF;

        // Perform sensor initialization
        int8_t rslt = bmp5_init(&s_dev);
        if (rslt == BMP5_OK) {
            // Configure oversampling and output data rate
            s_osr_odr_cfg.osr_p    = BMP5_OVERSAMPLING_16X;
            s_osr_odr_cfg.osr_t    = BMP5_OVERSAMPLING_1X;
            s_osr_odr_cfg.odr      = BMP5_ODR_199_1_HZ;
            s_osr_odr_cfg.press_en = BMP5_ENABLE;

            int8_t cfg_rslt = bmp5_set_osr_odr_press_config(&s_osr_odr_cfg, &s_dev);
            if (cfg_rslt == BMP5_OK) {
                int8_t pwr_rslt = bmp5_set_power_mode(BMP5_POWERMODE_NORMAL, &s_dev);
                if (pwr_rslt == BMP5_OK) {
                    is_initialized = true;
                } else {
                    printf("bmp5_set_power_mode failed: %d\n", pwr_rslt);
                }
            } else {
                printf("bmp5_set_osr_odr_press_config failed: %d\n", cfg_rslt);
            }
        } else {
            printf("bmp5_init failed: %d\n", rslt);
        }
        if (!is_initialized) {
            s_status = 0xFF; // Initialization failed
            status = s_status;
            return;
        }
    }

    // Continuous measurement cycle
    if (is_initialized) {
        uint8_t reg_data[6] = {0};
        #pragma HLS ARRAY_PARTITION variable=reg_data complete
        int8_t rslt = bmp5_get_regs(BMP5_REG_TEMP_DATA_XLSB, reg_data, 6, &s_dev);
        if (rslt == BMP5_OK) {
            uint32_t raw_t_u32 = ((uint32_t)reg_data[2] << 16) | ((uint32_t)reg_data[1] << 8) | (uint32_t)reg_data[0];
            int32_t raw_t;
            if ((raw_t_u32 & 0x800000U) != 0U) {
                raw_t = (int32_t)(raw_t_u32 | 0xFF000000U);
            } else {
                raw_t = (int32_t)raw_t_u32;
            }

            uint32_t raw_p = ((uint32_t)reg_data[5] << 16) | ((uint32_t)reg_data[4] << 8) | (uint32_t)reg_data[3];

            s_temp_raw     = raw_t;
            s_temp_q16     = raw_t;                     // Q16.16 in deg C (65536 LSB = 1.0 C)
            s_pressure_raw = (int32_t)raw_p;            // Q26.6 in Pa (64 LSB = 1 Pa)
            s_pressure_pa  = (int32_t)((raw_p + 32) >> 6); // Integer Pa rounded
            s_status       = 0x00;
        } else {
            s_status       = (uint8_t)rslt;
        }
    }

    pressure_raw = s_pressure_raw;
    temp_raw     = s_temp_raw;
    pressure_pa  = s_pressure_pa;
    temp_q16     = s_temp_q16;
    status       = s_status;
}
