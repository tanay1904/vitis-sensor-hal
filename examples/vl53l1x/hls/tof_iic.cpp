#include "tof_iic.h"
#include <stdint.h>
#include <stddef.h>
#include <stdio.h>
#include <ap_int.h>

extern "C" {
    #include "VL53L1X_api.h"
    #include "VL53L1X_calibration.h"
    #include "vl53l1_platform.h"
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
 ***************** ST VL53L1X Platform Bindings ************
 ***********************************************************
 */
extern "C" {

static uint8_t get_7bit_addr(uint16_t dev)
{
    if (dev > 0x7F) {
        return (uint8_t)(dev >> 1);
    }
    return (uint8_t)dev;
}

int8_t VL53L1_WriteMulti(uint16_t dev, uint16_t index, uint8_t *pdata, uint32_t count)
{
    if (pdata == nullptr || count == 0) {
        return -1;
    }
    uint8_t slave_addr = get_7bit_addr(dev);

    for (uint32_t i = 0; i < count; i++) {
        #pragma HLS PIPELINE off
        i2c_cmd_t cmd;
        cmd.is_read  = 0;
        cmd.dev_addr = slave_addr;
        cmd.reg_addr = (uint16_t)(index + i);
        cmd.data     = pdata[i];
        i2c_resp_t resp = i2c_transaction(cmd);
        if (resp.status != 0) {
            return -1;
        }
    }
    return 0;
}

int8_t VL53L1_ReadMulti(uint16_t dev, uint16_t index, uint8_t *pdata, uint32_t count)
{
    if (pdata == nullptr || count == 0) {
        return -1;
    }
    uint8_t slave_addr = get_7bit_addr(dev);

    for (uint32_t i = 0; i < count; i++) {
        #pragma HLS PIPELINE off
        i2c_cmd_t cmd;
        cmd.is_read  = 1;
        cmd.dev_addr = slave_addr;
        cmd.reg_addr = (uint16_t)(index + i);
        cmd.data     = 0;
        i2c_resp_t resp = i2c_transaction(cmd);
        if (resp.status != 0) {
            return -1;
        }
        pdata[i] = resp.data;
    }
    return 0;
}

int8_t VL53L1_WrByte(uint16_t dev, uint16_t index, uint8_t data)
{
    return VL53L1_WriteMulti(dev, index, &data, 1);
}

int8_t VL53L1_WrWord(uint16_t dev, uint16_t index, uint16_t data)
{
    uint8_t buffer[2];
    buffer[0] = (uint8_t)(data >> 8);
    buffer[1] = (uint8_t)(data & 0xFF);
    return VL53L1_WriteMulti(dev, index, buffer, 2);
}

int8_t VL53L1_WrDWord(uint16_t dev, uint16_t index, uint32_t data)
{
    uint8_t buffer[4];
    buffer[0] = (uint8_t)(data >> 24);
    buffer[1] = (uint8_t)(data >> 16);
    buffer[2] = (uint8_t)(data >> 8);
    buffer[3] = (uint8_t)(data & 0xFF);
    return VL53L1_WriteMulti(dev, index, buffer, 4);
}

int8_t VL53L1_RdByte(uint16_t dev, uint16_t index, uint8_t *pdata)
{
    if (pdata == nullptr) return -1;
    return VL53L1_ReadMulti(dev, index, pdata, 1);
}

int8_t VL53L1_RdWord(uint16_t dev, uint16_t index, uint16_t *pdata)
{
    if (pdata == nullptr) return -1;
    uint8_t buffer[2];
    if (VL53L1_ReadMulti(dev, index, buffer, 2) != 0) return -1;
    *pdata = ((uint16_t)buffer[0] << 8) | ((uint16_t)buffer[1]);
    return 0;
}

int8_t VL53L1_RdDWord(uint16_t dev, uint16_t index, uint32_t *pdata)
{
    if (pdata == nullptr) return -1;
    uint8_t buffer[4];
    if (VL53L1_ReadMulti(dev, index, buffer, 4) != 0) return -1;
    *pdata = ((uint32_t)buffer[0] << 24) | ((uint32_t)buffer[1] << 16) |
             ((uint32_t)buffer[2] << 8)  | ((uint32_t)buffer[3]);
    return 0;
}

int8_t VL53L1_WaitMs(uint16_t dev, int32_t wait_ms)
{
    (void)dev;
    if (wait_ms < 0) return -1;
    delay_us((uint32_t)wait_ms * 1000);
    return 0;
}

} // extern "C"

/**
 * Top-Level Vitis HLS Module: top_tof_iic
 */
void top_tof_iic(
    ap_uint<10> clk_freq_mhz,
    uint16_t    &distance_mm,
    uint8_t     &range_status,
    uint8_t     &status
)
{
    // Clock frequency configuration input
    #pragma HLS INTERFACE ap_none port=clk_freq_mhz

    // Block level control: free-running hardware
    #pragma HLS INTERFACE ap_ctrl_none port=return

    // Sensor output pins
    #pragma HLS INTERFACE ap_none port=distance_mm
    #pragma HLS INTERFACE ap_none port=range_status
    #pragma HLS INTERFACE ap_none port=status

    s_clk_freq_mhz = clk_freq_mhz;

    static const uint16_t dev_addr = VL53L1X_DEFAULT_I2C_ADDR_8BIT;
    static bool is_initialized = false;

    if (!is_initialized) {
        uint8_t booted = 0;
        VL53L1X_BootState(dev_addr, &booted);

        if (booted) {
            uint16_t sensor_id = 0;
            VL53L1X_GetSensorId(dev_addr, &sensor_id);

            VL53L1X_ERROR err = VL53L1X_SensorInit(dev_addr);
            if (err == VL53L1X_ERROR_NONE) {
                VL53L1X_SetDistanceMode(dev_addr, 2);          // Long distance mode (up to 4m)
                VL53L1X_SetTimingBudgetInMs(dev_addr, 50);     // 50ms timing budget
                VL53L1X_SetInterMeasurementInMs(dev_addr, 50); // 50ms inter-measurement period
                VL53L1X_StartRanging(dev_addr);
                is_initialized = true;
            } else {
                status = err;
                return;
            }
        } else {
            status = 0xFE; // Boot not ready
            return;
        }
    }

    // Continuous ranging measurement cycle
    if (is_initialized) {
        uint16_t dist = 0;
        uint8_t  r_status = 0;

        VL53L1X_ERROR err = VL53L1X_GetDistance(dev_addr, &dist);
        if (err == VL53L1X_ERROR_NONE) {
            VL53L1X_GetRangeStatus(dev_addr, &r_status);
            VL53L1X_ClearInterrupt(dev_addr);

            distance_mm  = dist;
            range_status = r_status;
            status       = 0x00;
        } else {
            status = err;
        }
    }
}
