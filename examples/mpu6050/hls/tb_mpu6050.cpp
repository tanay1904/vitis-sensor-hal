#include "mpu6050_iic.h"
#include <iostream>
#include <iomanip>
#include <thread>
#include <atomic>

std::atomic<bool> s_stop_mock(false);

// Background thread simulating the external I2C bus responder
void mock_sensor_worker() {
    while (!s_stop_mock) {
        if (!cmd_fifo.empty()) {
            i2c_cmd_t cmd = cmd_fifo.read();
            i2c_resp_t resp;
            resp.status = 0; // Success / ACK

            if (cmd.is_read) {
                // Return mock register data based on standard MPU-6050 register addresses
                if (cmd.reg_addr == 0x75) {
                    resp.data = 0x68; // WHO_AM_I default
                } else if (cmd.reg_addr == 0x3B) {
                    resp.data = 0x03; // ACCEL_XOUT_H (1000 = 0x03E8)
                } else if (cmd.reg_addr == 0x3C) {
                    resp.data = 0xE8; // ACCEL_XOUT_L
                } else if (cmd.reg_addr == 0x3D) {
                    resp.data = 0xFE; // ACCEL_YOUT_H (-500 = 0xFE0C)
                } else if (cmd.reg_addr == 0x3E) {
                    resp.data = 0x0C; // ACCEL_YOUT_L
                } else if (cmd.reg_addr == 0x3F) {
                    resp.data = 0x40; // ACCEL_ZOUT_H (16384 = 0x4000 = 1g)
                } else if (cmd.reg_addr == 0x40) {
                    resp.data = 0x00; // ACCEL_ZOUT_L
                } else if (cmd.reg_addr == 0x41) {
                    resp.data = 0x09; // TEMP_OUT_H (2500 = 0x09C4)
                } else if (cmd.reg_addr == 0x42) {
                    resp.data = 0xC4; // TEMP_OUT_L
                } else if (cmd.reg_addr == 0x43) {
                    resp.data = 0x00; // GYRO_XOUT_H (70 = 0x0046)
                } else if (cmd.reg_addr == 0x44) {
                    resp.data = 0x46; // GYRO_XOUT_L
                } else if (cmd.reg_addr == 0x45) {
                    resp.data = 0xFF; // GYRO_YOUT_H (-40 = 0xFFD8)
                } else if (cmd.reg_addr == 0x46) {
                    resp.data = 0xD8; // GYRO_YOUT_L
                } else if (cmd.reg_addr == 0x47) {
                    resp.data = 0x00; // GYRO_ZOUT_H (15 = 0x000F)
                } else if (cmd.reg_addr == 0x48) {
                    resp.data = 0x0F; // GYRO_ZOUT_L
                } else {
                    resp.data = 0x00;
                }
            } else {
                // Write transaction acknowledged
                resp.data = 0x00;
            }

            resp_fifo.write(resp);
        } else {
            std::this_thread::yield();
        }
    }
}

int main()
{
    std::cout << "==================================================" << std::endl;
    std::cout << "      MPU-6050 Vitis HLS Testbench Verification   " << std::endl;
    std::cout << "==================================================" << std::endl;

    // Start background simulated I2C sensor thread
    std::thread worker(mock_sensor_worker);

    ap_uint<10> clk_freq = 100; // 100 MHz clock
    int16_t ax = 0, ay = 0, az = 0;
    int16_t gx = 0, gy = 0, gz = 0;
    int16_t temp = 0;

    // Cycle 1: Triggers mpu_init() and first sensor read
    std::cout << "\n[Step 1] Running Cycle 1 (Initialization & First Sample)..." << std::endl;
    top_mpu6050_iic(clk_freq, ax, ay, az, gx, gy, gz, temp);

    std::cout << "  Accel: X = " << ax << ", Y = " << ay << ", Z = " << az << " LSB" << std::endl;
    std::cout << "  Gyro:  X = " << gx << ", Y = " << gy << ", Z = " << gz << " LSB" << std::endl;
    std::cout << "  Temp:  Raw = " << temp << std::endl;

    // Cycle 2: Regular sensor sampling
    std::cout << "\n[Step 2] Running Cycle 2 (Continuous Read Cycle)..." << std::endl;
    top_mpu6050_iic(clk_freq, ax, ay, az, gx, gy, gz, temp);

    std::cout << "  Accel: X = " << ax << ", Y = " << ay << ", Z = " << az << " LSB" << std::endl;
    std::cout << "  Gyro:  X = " << gx << ", Y = " << gy << ", Z = " << gz << " LSB" << std::endl;
    std::cout << "  Temp:  Raw = " << temp << std::endl;

    // Stop mock sensor worker thread
    s_stop_mock = true;
    worker.join();

    // Validation checks
    bool pass = true;
    if (ax != 1000) { std::cout << "FAIL: ax expected 1000, got " << ax << std::endl; pass = false; }
    if (ay != -500) { std::cout << "FAIL: ay expected -500, got " << ay << std::endl; pass = false; }
    if (az != 16384) { std::cout << "FAIL: az expected 16384 (1g), got " << az << std::endl; pass = false; }
    if (gx != 70)   { std::cout << "FAIL: gx expected 70, got " << gx << std::endl; pass = false; }
    if (gy != -40)  { std::cout << "FAIL: gy expected -40, got " << gy << std::endl; pass = false; }
    if (gz != 15)   { std::cout << "FAIL: gz expected 15, got " << gz << std::endl; pass = false; }

    std::cout << "\n--------------------------------------------------" << std::endl;
    if (pass) {
        std::cout << ">>> TEST PASSED: All MPU-6050 sensor readings verified successfully! <<<" << std::endl;
        std::cout << "--------------------------------------------------" << std::endl;
        return 0;
    } else {
        std::cout << ">>> TEST FAILED: Sensor values did not match expected mock output. <<<" << std::endl;
        std::cout << "--------------------------------------------------" << std::endl;
        return 1;
    }
}
