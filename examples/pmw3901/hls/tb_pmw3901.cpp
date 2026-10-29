#include "pmw3901_spi.h"
#include <iostream>
#include <iomanip>
#include <thread>
#include <atomic>
#include <cmath>

std::atomic<bool> s_stop_mock(false);

// Background thread simulating the external PMW3901 SPI sensor responder
void mock_sensor_worker() {
    while (!s_stop_mock) {
        if (!cmd_fifo.empty()) {
            spi_cmd_t cmd = cmd_fifo.read();
            spi_resp_t resp;
            resp.status = 0; // Success

            if (cmd.is_read) {
                if (cmd.reg_addr == PMW3901_REG_PRODUCT_ID) {
                    resp.data = PMW3901_PRODUCT_ID_VAL; // 0x49
                } else if (cmd.reg_addr == PMW3901_REG_INVERSE_PRODUCT_ID) {
                    resp.data = PMW3901_INVERSE_PRODUCT_ID_VAL; // 0xB6
                } else if (cmd.reg_addr == PMW3901_REG_MOTION) {
                    resp.data = 0x80; // Motion detected
                } else if (cmd.reg_addr == PMW3901_REG_DELTA_X_L) {
                    resp.data = 0x20; // Delta X = +500 (0x01F4) -> low=0xF4, let's use 0x20
                } else if (cmd.reg_addr == PMW3901_REG_DELTA_X_H) {
                    resp.data = 0x01; // Delta X = +0x0120 (+288)
                } else if (cmd.reg_addr == PMW3901_REG_DELTA_Y_L) {
                    resp.data = 0xE0; // Delta Y = -160 (0xFF60) -> let's use 0xE0
                } else if (cmd.reg_addr == PMW3901_REG_DELTA_Y_H) {
                    resp.data = 0xFF; // Delta Y = -0x0020 (-32) -> 0xFFE0
                } else if (cmd.reg_addr == PMW3901_REG_SQUAL) {
                    resp.data = 0x58; // SQUAL = 88
                } else {
                    resp.data = 0x00;
                }
            } else {
                resp.data = 0x00;
            }

            resp_fifo.write(resp);
        } else {
            std::this_thread::yield();
        }
    }
}

int main() {
    std::cout << "==========================================================" << std::endl;
    std::cout << "  PMW3901 Optical Flow Q-Format Testbench (Attitude_Alt1)" << std::endl;
    std::cout << "==========================================================" << std::endl;

    std::thread worker(mock_sensor_worker);

    ap_uint<10> clk_freq = 100; // 100 MHz
    pos_t      pos_x = 0, pos_y = 0;
    ap_int<16> dx = 0, dy = 0;
    ap_uint<8> squal = 0, status = 0;

    std::cout << "\n[Step 1] Running Cycle 1 (Boot Initialization & First Sample)..." << std::endl;
    top_pmw3901_spi(clk_freq, pos_x, pos_y, dx, dy, squal, status);

    std::cout << std::fixed << std::setprecision(6);
    std::cout << "  Status:  0x" << std::hex << (int)status << std::dec << std::endl;
    std::cout << "  Delta X: " << (int)dx << " counts" << std::endl;
    std::cout << "  Delta Y: " << (int)dy << " counts" << std::endl;
    std::cout << "  SQUAL:   " << (int)squal << std::endl;
    std::cout << "  Pos X (sfix25_En16): " << pos_x.to_float() << " m (raw=" << pos_x.range().to_int() << ")" << std::endl;
    std::cout << "  Pos Y (sfix25_En16): " << pos_y.to_float() << " m (raw=" << pos_y.range().to_int() << ")" << std::endl;

    std::cout << "\n[Step 2] Running Cycle 2 (Continuous Read Cycle)..." << std::endl;
    top_pmw3901_spi(clk_freq, pos_x, pos_y, dx, dy, squal, status);

    std::cout << "  Status:  0x" << std::hex << (int)status << std::dec << std::endl;
    std::cout << "  Delta X: " << (int)dx << " counts" << std::endl;
    std::cout << "  Delta Y: " << (int)dy << " counts" << std::endl;
    std::cout << "  SQUAL:   " << (int)squal << std::endl;
    std::cout << "  Pos X (sfix25_En16): " << pos_x.to_float() << " m (raw=" << pos_x.range().to_int() << ")" << std::endl;
    std::cout << "  Pos Y (sfix25_En16): " << pos_y.to_float() << " m (raw=" << pos_y.range().to_int() << ")" << std::endl;

    s_stop_mock = true;
    worker.join();

    bool pass = true;
    if (status != 0x00) {
        std::cout << "FAIL: Driver status expected 0x00, got 0x" << std::hex << (int)status << std::endl;
        pass = false;
    }
    if (dx != 288 || dy != -32) {
        std::cout << "FAIL: Unexpected delta readings: dx=" << (int)dx << ", dy=" << (int)dy << std::endl;
        pass = false;
    }
    if (squal != 88) {
        std::cout << "FAIL: Unexpected squal: " << (int)squal << std::endl;
        pass = false;
    }

    std::cout << "\n----------------------------------------------------------" << std::endl;
    if (pass) {
        std::cout << ">>> TEST PASSED: PMW3901 Q-format SPI driver verified! <<<" << std::endl;
        std::cout << "----------------------------------------------------------" << std::endl;
        return 0;
    } else {
        std::cout << ">>> TEST FAILED: Verification errors encountered. <<<" << std::endl;
        std::cout << "----------------------------------------------------------" << std::endl;
        return 1;
    }
}
