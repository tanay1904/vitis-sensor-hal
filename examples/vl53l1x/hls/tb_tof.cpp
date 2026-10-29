#include "tof_iic.h"
#include <iostream>
#include <iomanip>
#include <thread>
#include <atomic>

std::atomic<bool> s_stop_mock(false);

// Background thread simulating the external ST VL53L1X Time-of-Flight sensor
void mock_sensor_worker() {
    while (!s_stop_mock) {
        if (!cmd_fifo.empty()) {
            i2c_cmd_t cmd = cmd_fifo.read();
            i2c_resp_t resp;
            resp.status = 0; // Success / ACK

            if (cmd.is_read) {
                // Return mock register data based on standard VL53L1X registers
                if (cmd.reg_addr == 0x00E5) {
                    // VL53L1_FIRMWARE__SYSTEM_STATUS: bit 0 indicates device booted
                    resp.data = 0x03;
                } else if (cmd.reg_addr == 0x010F) {
                    // VL53L1_IDENTIFICATION__MODEL_ID MSB
                    resp.data = 0xEA;
                } else if (cmd.reg_addr == 0x0110) {
                    // VL53L1_IDENTIFICATION__MODEL_ID LSB
                    resp.data = 0xCC;
                } else if (cmd.reg_addr == 0x0031) {
                    // GPIO__TIO_HV_STATUS: bit 0 indicates new measurement ready
                    resp.data = 0x01;
                } else if (cmd.reg_addr == 0x0089) {
                    // VL53L1_RESULT__RANGE_STATUS: raw status 9 maps to status_rtn[9] == 0 (Valid Range)
                    resp.data = 0x09;
                } else if (cmd.reg_addr == 0x0096) {
                    // VL53L1_RESULT__FINAL_CROSSTALK_CORRECTED_RANGE_MM_SD0 (MSB of 1500mm = 0x05)
                    resp.data = 0x05;
                } else if (cmd.reg_addr == 0x0097) {
                    // LSB of 1500mm = 0xDC (1500 mm = 1.50 meters)
                    resp.data = 0xDC;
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
    std::cout << "    VL53L1X ToF Vitis HLS Testbench Verification  " << std::endl;
    std::cout << "==================================================" << std::endl;

    // Start background simulated I2C sensor thread
    std::thread worker(mock_sensor_worker);

    ap_uint<10> clk_freq = 100; // 100 MHz clock
    uint16_t dist_mm = 0;
    uint8_t  range_st = 0xFF;
    uint8_t  sys_st   = 0xFF;

    // Cycle 1: Triggers sensor initialization & first ranging sample
    std::cout << "\n[Step 1] Running Cycle 1 (Initialization & First Sample)..." << std::endl;
    top_tof_iic(clk_freq, dist_mm, range_st, sys_st);

    std::cout << "  System Status: 0x" << std::hex << (int)sys_st << std::dec << std::endl;
    std::cout << "  Range Status:  0x" << std::hex << (int)range_st << std::dec << std::endl;
    std::cout << "  Distance:      " << dist_mm << " mm (" << (dist_mm / 1000.0f) << " m)" << std::endl;

    // Cycle 2: Continuous measurement cycle
    std::cout << "\n[Step 2] Running Cycle 2 (Continuous Read Cycle)..." << std::endl;
    top_tof_iic(clk_freq, dist_mm, range_st, sys_st);

    std::cout << "  System Status: 0x" << std::hex << (int)sys_st << std::dec << std::endl;
    std::cout << "  Range Status:  0x" << std::hex << (int)range_st << std::dec << std::endl;
    std::cout << "  Distance:      " << dist_mm << " mm (" << (dist_mm / 1000.0f) << " m)" << std::endl;

    // Stop mock sensor worker thread
    s_stop_mock = true;
    worker.join();

    // Validation checks
    bool pass = true;
    if (sys_st != 0x00) {
        std::cout << "FAIL: sys_st expected 0x00, got 0x" << std::hex << (int)sys_st << std::dec << std::endl;
        pass = false;
    }
    if (range_st != 0x00) {
        std::cout << "FAIL: range_st expected 0x00, got 0x" << std::hex << (int)range_st << std::dec << std::endl;
        pass = false;
    }
    if (dist_mm != 1500) {
        std::cout << "FAIL: distance expected 1500 mm, got " << dist_mm << " mm" << std::endl;
        pass = false;
    }

    std::cout << "\n--------------------------------------------------" << std::endl;
    if (pass) {
        std::cout << ">>> TEST PASSED: All VL53L1X ToF distance readings verified successfully! <<<" << std::endl;
        std::cout << "--------------------------------------------------" << std::endl;
        return 0;
    } else {
        std::cout << ">>> TEST FAILED: Sensor values did not match expected mock output. <<<" << std::endl;
        std::cout << "--------------------------------------------------" << std::endl;
        return 1;
    }
}
