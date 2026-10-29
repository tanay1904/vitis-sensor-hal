#include "bmp5_iic.h"
#include <iostream>
#include <iomanip>
#include <thread>
#include <atomic>
#include <cmath>

extern "C" {
    #include "bmp5_defs.h"
}

std::atomic<bool> s_stop_mock(false);

// Background thread simulating the external BMP581 I2C sensor
void mock_sensor_worker() {
    while (!s_stop_mock) {
        if (!cmd_fifo.empty()) {
            i2c_cmd_t cmd = cmd_fifo.read();
            i2c_resp_t resp;
            resp.status = 0; // Success / ACK

            if (cmd.is_read) {
                // Return mock register data based on standard BMP581 registers
                if (cmd.reg_addr == BMP5_REG_CHIP_ID) {
                    resp.data = BMP5_CHIP_ID_PRIM; // 0x50
                } else if (cmd.reg_addr == BMP5_REG_STATUS) {
                    // Bit 1 = NVM_RDY (0x02), Bit 0 = NVM_ERR (0x00)
                    resp.data = BMP5_INT_NVM_RDY;
                } else if (cmd.reg_addr == BMP5_REG_INT_STATUS) {
                    resp.data = BMP5_INT_ASSERTED_DRDY;
                } else if (cmd.reg_addr == BMP5_REG_TEMP_DATA_XLSB) { // 0x1D
                    resp.data = 0x00; // Temp XLSB
                } else if (cmd.reg_addr == (BMP5_REG_TEMP_DATA_XLSB + 1)) { // 0x1E
                    resp.data = 0x00; // Temp LSB
                } else if (cmd.reg_addr == (BMP5_REG_TEMP_DATA_XLSB + 2)) { // 0x1F
                    resp.data = 0x19; // Temp MSB (0x190000 = 1638400 -> 1638400 / 65536 = 25.0 C)
                } else if (cmd.reg_addr == BMP5_REG_PRESS_DATA_XLSB) { // 0x20
                    resp.data = 0x40; // Press XLSB
                } else if (cmd.reg_addr == (BMP5_REG_PRESS_DATA_XLSB + 1)) { // 0x21
                    resp.data = 0xDA; // Press LSB
                } else if (cmd.reg_addr == (BMP5_REG_PRESS_DATA_XLSB + 2)) { // 0x22
                    resp.data = 0x62; // Press MSB (0x62DA40 = 6484800 -> 6484800 / 64 = 101325.0 Pa)
                } else {
                    resp.data = 0x00;
                }
                std::cout << "  [MOCK READ]  reg=0x" << std::hex << (int)cmd.reg_addr 
                          << " -> 0x" << (int)resp.data << std::dec << std::endl;
            } else {
                // Write transaction acknowledged
                resp.data = 0x00;
                std::cout << "  [MOCK WRITE] reg=0x" << std::hex << (int)cmd.reg_addr 
                          << " val=0x" << (int)cmd.data << std::dec << std::endl;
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
    std::cout << "      BMP581 Vitis HLS Testbench Verification     " << std::endl;
    std::cout << "==================================================" << std::endl;

    // Start background simulated I2C sensor thread
    std::thread worker(mock_sensor_worker);

    ap_uint<10> clk_freq = 100; // 100 MHz clock
    int32_t press_raw = 0;
    int32_t temp_raw  = 0;
    int32_t press_pa  = 0;
    int32_t temp_q16  = 0;
    uint8_t status    = 0xFF;

    // Cycle 1: Triggers sensor initialization & first sample
    std::cout << "\n[Step 1] Running Cycle 1 (Initialization & First Sample)..." << std::endl;
    top_bmp5_iic(clk_freq, press_raw, temp_raw, press_pa, temp_q16, status);

    float temp_c = (float)temp_q16 / 65536.0f;
    std::cout << std::fixed << std::setprecision(2);
    std::cout << "  Status:       0x" << std::hex << (int)status << std::dec << std::endl;
    std::cout << "  Pressure Pa:  " << press_pa << " Pa (Raw Q26.6: " << press_raw << ")" << std::endl;
    std::cout << "  Temperature:  " << temp_c << " deg C (Q16.16: " << temp_q16 << ")" << std::endl;

    // Cycle 2: Continuous measurement streaming
    std::cout << "\n[Step 2] Running Cycle 2 (Continuous Read Cycle)..." << std::endl;
    top_bmp5_iic(clk_freq, press_raw, temp_raw, press_pa, temp_q16, status);

    temp_c = (float)temp_q16 / 65536.0f;
    std::cout << "  Status:       0x" << std::hex << (int)status << std::dec << std::endl;
    std::cout << "  Pressure Pa:  " << press_pa << " Pa (Raw Q26.6: " << press_raw << ")" << std::endl;
    std::cout << "  Temperature:  " << temp_c << " deg C (Q16.16: " << temp_q16 << ")" << std::endl;

    // Stop mock sensor worker thread
    s_stop_mock = true;
    worker.join();

    // Validation checks
    bool pass = true;
    if (status != 0x00) {
        std::cout << "FAIL: status expected 0x00, got 0x" << std::hex << (int)status << std::dec << std::endl;
        pass = false;
    }
    if (press_pa != 101225) {
        std::cout << "FAIL: pressure expected 101225 Pa, got " << press_pa << std::endl;
        pass = false;
    }
    if (temp_q16 != 0x190000) {
        std::cout << "FAIL: temperature Q16.16 expected 1638400 (25.0 C), got " << temp_q16 << std::endl;
        pass = false;
    }

    std::cout << "\n--------------------------------------------------" << std::endl;
    if (pass) {
        std::cout << ">>> TEST PASSED: All BMP581 sensor readings verified successfully! <<<" << std::endl;
        std::cout << "--------------------------------------------------" << std::endl;
        return 0;
    } else {
        std::cout << ">>> TEST FAILED: Sensor values did not match expected mock output. <<<" << std::endl;
        std::cout << "--------------------------------------------------" << std::endl;
        return 1;
    }
}
