#include "mpu6050_iic.h"
#include <stdint.h>
#include <stddef.h>
#include <ap_int.h>

extern "C" {
    #include "inv_mpu.h"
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
    cmd_fifo.write(cmd);
    ap_wait();
    return resp_fifo.read();
}

/*
 ***********************************************************
 ***************** MPU6050 Driver Bindings *****************
 ***********************************************************
 */
extern "C" {

int inv_i2c_write(unsigned char slave_addr, unsigned char reg_addr,
                  unsigned char length, unsigned char const *data)
{
    unsigned char offset = 0;
    while (offset < length) {
        #pragma HLS PIPELINE off
        unsigned char rem   = length - offset;
        unsigned char chunk = (rem > 16) ? 16 : rem;

        i2c_cmd_t cmd;
        cmd.flags    = (((ap_uint<8>)(chunk - 1)) << 1); // is_read=0, len_m1=chunk-1
        cmd.dev_addr = slave_addr;
        cmd.reg_addr = (ap_uint<8>)(reg_addr + offset);
        cmd.data     = data[offset];
        cmd_fifo.write(cmd);

        for (unsigned char i = 1; i < chunk; i++) {
            #pragma HLS PIPELINE off
            i2c_cmd_t cont;
            cont.flags    = 0;
            cont.dev_addr = slave_addr;
            cont.reg_addr = 0;
            cont.data     = data[offset + i];
            cmd_fifo.write(cont);
        }

        ap_wait();
        i2c_resp_t resp = resp_fifo.read();
        if (resp.status != 0) {
            return -1;
        }
        offset += chunk;
    }
    return 0;
}

int inv_i2c_read(unsigned char slave_addr, unsigned char reg_addr,
                 unsigned char length, unsigned char *data)
{
    unsigned char offset = 0;
    while (offset < length) {
        #pragma HLS PIPELINE off
        unsigned char rem   = length - offset;
        unsigned char chunk = (rem > 16) ? 16 : rem;

        i2c_cmd_t cmd;
        cmd.flags    = (((ap_uint<8>)(chunk - 1)) << 1) | 0x01; // is_read=1, len_m1=chunk-1
        cmd.dev_addr = slave_addr;
        cmd.reg_addr = (ap_uint<8>)(reg_addr + offset);
        cmd.data     = 0;
        cmd_fifo.write(cmd);

        ap_wait();
        for (unsigned char i = 0; i < chunk; i++) {
            #pragma HLS PIPELINE off
            i2c_resp_t resp = resp_fifo.read();
            if (resp.status != 0) {
                return -1;
            }
            data[offset + i] = resp.data;
        }
        offset += chunk;
    }
    return 0;
}

void inv_delay_ms(uint32_t num_ms)
{
    delay_us(num_ms * 1000);
}

void inv_get_ms(uint32_t *count)
{
    if (count != nullptr) {
        uint32_t us = 0;
        get_us(&us);
        *count = us / 1000;
    }
}

} // extern "C"

/**
 * Top-Level Vitis HLS Module: top_mpu6050_iic
 */
void top_mpu6050_iic(
    ap_uint<10> clk_freq_mhz,
    int16_t     &accel_x,
    int16_t     &accel_y,
    int16_t     &accel_z,
    int16_t     &gyro_x,
    int16_t     &gyro_y,
    int16_t     &gyro_z,
    int16_t     &temp_raw
)
{
    // Clock frequency configuration input
    #pragma HLS INTERFACE ap_none port=clk_freq_mhz

    // Block level control: free-running hardware
    #pragma HLS INTERFACE ap_ctrl_none port=return

    // Calibrated sensor output pins (bare wires to downstream modules)
    #pragma HLS INTERFACE ap_none port=accel_x
    #pragma HLS INTERFACE ap_none port=accel_y
    #pragma HLS INTERFACE ap_none port=accel_z
    #pragma HLS INTERFACE ap_none port=gyro_x
    #pragma HLS INTERFACE ap_none port=gyro_y
    #pragma HLS INTERFACE ap_none port=gyro_z
    #pragma HLS INTERFACE ap_none port=temp_raw

    s_clk_freq_mhz = clk_freq_mhz;

    // Initialization & Check
    static bool is_initialized = false;
    if (!is_initialized) {
        // Wakes up MPU-6050, checks WHO_AM_I, sets Gyro PLL clock
        if (mpu_init() == 0) {
            // Enable 3-axis Accelerometer and 3-axis Gyroscope
            mpu_set_sensors(INV_XYZ_GYRO | INV_XYZ_ACCEL);
            is_initialized = true;
        }
    }

    // Regular sensor read cycle
    if (is_initialized) {
        short accel_buf[3] = {0, 0, 0};
        short gyro_buf[3]  = {0, 0, 0};
        long  temp_val     = 0;

        // Fetch sensor readings using official vendor driver
        mpu_get_accel_reg(accel_buf, nullptr);
        mpu_get_gyro_reg(gyro_buf, nullptr);
        mpu_get_temperature(&temp_val, nullptr);

        // Drive output wires
        accel_x  = accel_buf[0];
        accel_y  = accel_buf[1];
        accel_z  = accel_buf[2];
        gyro_x   = gyro_buf[0];
        gyro_y   = gyro_buf[1];
        gyro_z   = gyro_buf[2];
        temp_raw = (int16_t)(temp_val >> 16);
    }
}
