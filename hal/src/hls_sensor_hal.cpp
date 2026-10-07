#include "hls_sensor_hal.h"
#include <stdint.h>
#include <stddef.h>
#include <ap_int.h>

// Instantiate global streaming FIFOs
hls::stream<i2c_cmd_t>  cmd_fifo("cmd_fifo");
hls::stream<i2c_resp_t> resp_fifo("resp_fifo");

// Virtual uptime tracking inside hardware core
static uint32_t s_uptime_us = 0;

void hal_delay_us(uint32_t num_us)
{
    #pragma HLS INLINE off
    s_uptime_us += num_us;
}

void hal_delay_ms(uint32_t num_ms)
{
    #pragma HLS INLINE off
    hal_delay_us(num_ms * 1000);
}

void hal_get_uptime_us(uint32_t *count)
{
    #pragma HLS INLINE off
    if (count != nullptr) {
        *count = s_uptime_us;
    }
}

void hal_get_uptime_ms(uint32_t *count)
{
    #pragma HLS INLINE off
    if (count != nullptr) {
        *count = s_uptime_us / 1000;
    }
}

i2c_resp_t i2c_transaction(i2c_cmd_t cmd)
{
    #pragma HLS INLINE off
    cmd_fifo.write(cmd);
    ap_wait();
    return resp_fifo.read();
}

extern "C" {

int hal_i2c_write(uint8_t dev_addr, uint8_t reg_addr, uint8_t length, const uint8_t *data)
{
    for (uint8_t i = 0; i < length; i++) {
        #pragma HLS PIPELINE off
        i2c_cmd_t cmd;
        cmd.is_read  = 0;
        cmd.dev_addr = dev_addr;
        cmd.reg_addr = (ap_uint<8>)(reg_addr + i);
        cmd.data     = data[i];

        i2c_resp_t resp = i2c_transaction(cmd);
        if (resp.status != 0) {
            return -1; // Bus NACK or arbitration failure
        }
    }
    return 0; // Success
}

int hal_i2c_read(uint8_t dev_addr, uint8_t reg_addr, uint8_t length, uint8_t *data)
{
    for (uint8_t i = 0; i < length; i++) {
        #pragma HLS PIPELINE off
        i2c_cmd_t cmd;
        cmd.is_read  = 1;
        cmd.dev_addr = dev_addr;
        cmd.reg_addr = (ap_uint<8>)(reg_addr + i);
        cmd.data     = 0;

        i2c_resp_t resp = i2c_transaction(cmd);
        if (resp.status != 0) {
            return -1; // Bus NACK or arbitration failure
        }
        data[i] = resp.data;
    }
    return 0; // Success
}

} // extern "C"
