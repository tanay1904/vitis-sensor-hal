/**
 * ============================================================================
 * VITIS HLS SENSOR DRIVER INTEGRATION TEMPLATE
 * ============================================================================
 * How to integrate any official vendor C driver (Bosch, ST, InvenSense/TDK)
 * into Vitis HLS using the vitis-sensor-hal bridge.
 *
 * Most vendor drivers require you to register a function pointer structure
 * or define 4 standard hardware abstraction callbacks:
 *   1. Write: (dev_addr, reg_addr, data_ptr, len)
 *   2. Read:  (dev_addr, reg_addr, data_ptr, len)
 *   3. Delay: (delay_in_ms or delay_in_us)
 *   4. Time:  (get_time_in_ms or get_time_in_us)
 * ============================================================================
 */

#include "hls_sensor_hal.h"
#include <stdint.h>

// Example 1: InvenSense / TDK Driver Interface Pattern
// (e.g. inv_mpu.c)
int inv_i2c_write(unsigned char slave_addr, unsigned char reg_addr,
                  unsigned char length, unsigned char const *data)
{
    return hal_i2c_write((uint8_t)slave_addr, (uint8_t)reg_addr, (uint8_t)length, data);
}

int inv_i2c_read(unsigned char slave_addr, unsigned char reg_addr,
                 unsigned char length, unsigned char *data)
{
    return hal_i2c_read((uint8_t)slave_addr, (uint8_t)reg_addr, (uint8_t)length, data);
}

void inv_delay_ms(uint32_t num_ms)
{
    hal_delay_ms(num_ms);
}

void inv_get_ms(uint32_t *count)
{
    hal_get_uptime_ms(count);
}


// Example 2: Bosch Sensortec Driver Interface Pattern
// (e.g. BME280 / BMI088 / BMP388 / BNO055 standard sensor API)
/*
#include "bme280.h"

int8_t bosch_i2c_read(uint8_t reg_addr, uint8_t *reg_data, uint32_t len, void *intf_ptr)
{
    uint8_t dev_addr = *(uint8_t*)intf_ptr;
    return (hal_i2c_read(dev_addr, reg_addr, (uint8_t)len, reg_data) == 0) ? BME280_OK : BME280_E_COMM_FAIL;
}

int8_t bosch_i2c_write(uint8_t reg_addr, const uint8_t *reg_data, uint32_t len, void *intf_ptr)
{
    uint8_t dev_addr = *(uint8_t*)intf_ptr;
    return (hal_i2c_write(dev_addr, reg_addr, (uint8_t)len, reg_data) == 0) ? BME280_OK : BME280_E_COMM_FAIL;
}

void bosch_delay_us(uint32_t period, void *intf_ptr)
{
    (void)intf_ptr;
    hal_delay_us(period);
}
*/


// Example 3: STMicroelectronics Driver Interface Pattern
// (e.g. LSM6DSO / LIS3MDL / LPS22HH standard C API)
/*
#include "lsm6dso_reg.h"

int32_t stm_i2c_write(void *handle, uint8_t reg_addr, const uint8_t *buf, uint16_t len)
{
    uint8_t dev_addr = *(uint8_t*)handle;
    return hal_i2c_write(dev_addr, reg_addr, (uint8_t)len, buf);
}

int32_t stm_i2c_read(void *handle, uint8_t reg_addr, uint8_t *buf, uint16_t len)
{
    uint8_t dev_addr = *(uint8_t*)handle;
    return hal_i2c_read(dev_addr, reg_addr, (uint8_t)len, buf);
}
*/
