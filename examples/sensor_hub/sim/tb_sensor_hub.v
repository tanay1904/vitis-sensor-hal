`timescale 1ns / 1ps
// ============================================================================
// Author: Tanay Patnaik (IIT Madras)
// Module: tb_sensor_hub
// Project: Autonomous Zero-CPU Sensor Hub (Vitis-Sensor-HAL)
// Target: AMD Zynq-7000 / PYNQ-Z2
// Description: Self-checking behavioral multi-sensor closed-loop testbench
// ============================================================================
`define SIMULATION 1
//////////////////////////////////////////////////////////////////////////////////
// Testbench: tb_sensor_hub
// Description: Multi-Sensor Hub Full Closed-Loop Parallel Verification.
//              Tests all 3 autonomous sensor hardware pipelines running concurrently:
//              1. MPU-6050 (IMU) on Bus 1 (mpu_scl, mpu_sda)
//              2. BMP-581 (Barometer) on Bus 2 (bmp_scl, bmp_sda)
//              3. VL53L1X (Laser ToF) on Bus 3 (tof_scl, tof_sda)
//////////////////////////////////////////////////////////////////////////////////

module tb_sensor_hub;

    reg clk;
    reg rst_n;

    // MPU-6050 outputs (16-bit raw signed LSB)
    wire signed [15:0] mpu_accel_x, mpu_accel_y, mpu_accel_z;
    wire signed [15:0] mpu_gyro_x, mpu_gyro_y, mpu_gyro_z;
    wire signed [15:0] mpu_temp_raw;
    wire mpu_scl, mpu_sda;
    pullup(mpu_scl);
    pullup(mpu_sda);

    // BMP-581 outputs
    wire [31:0] bmp_pressure_raw, bmp_temp_raw;
    wire [31:0] bmp_pressure_pa, bmp_temp_c;
    wire [7:0]  bmp_status;
    wire bmp_scl, bmp_sda;
    pullup(bmp_scl);
    pullup(bmp_sda);

    // VL53L1X outputs
    wire [15:0] tof_distance_mm;
    wire [7:0]  tof_range_status, tof_status;
    wire tof_scl, tof_sda;
    pullup(tof_scl);
    pullup(tof_sda);

    // -------------------------------------------------------------------------
    // 1. Device Under Test: sensor_hub_top
    // -------------------------------------------------------------------------
    sensor_hub_top #(
        .CLK_FREQ_HZ (50_000_000),
        .I2C_BUS_HZ  (2_500_000)
    ) dut (
        .clk              (clk),
        .rst_n            (rst_n),

        .mpu_accel_x      (mpu_accel_x),
        .mpu_accel_y      (mpu_accel_y),
        .mpu_accel_z      (mpu_accel_z),
        .mpu_gyro_x       (mpu_gyro_x),
        .mpu_gyro_y       (mpu_gyro_y),
        .mpu_gyro_z       (mpu_gyro_z),
        .mpu_temp_raw     (mpu_temp_raw),
        .mpu_scl          (mpu_scl),
        .mpu_sda          (mpu_sda),

        .bmp_pressure_raw (bmp_pressure_raw),
        .bmp_temp_raw     (bmp_temp_raw),
        .bmp_pressure_pa  (bmp_pressure_pa),
        .bmp_temp_c       (bmp_temp_c),
        .bmp_status       (bmp_status),
        .bmp_scl          (bmp_scl),
        .bmp_sda          (bmp_sda),

        .tof_distance_mm  (tof_distance_mm),
        .tof_range_status (tof_range_status),
        .tof_status       (tof_status),
        .tof_scl          (tof_scl),
        .tof_sda          (tof_sda)
    );

    // -------------------------------------------------------------------------
    // 2. Behavioral Slave 1: MPU-6050 (Addr 0x68)
    // -------------------------------------------------------------------------
    reg [7:0] mpu_regs [0:255];
    reg [7:0] mpu_reg_ptr;
    reg       mpu_sda_drive = 1'b0;
    reg       mpu_sda_val   = 1'b0;
    assign mpu_sda = mpu_sda_drive ? (mpu_sda_val ? 1'bz : 1'b0) : 1'bz;

    initial begin
        mpu_regs[8'h75] = 8'h68; // WHO_AM_I
        mpu_regs[8'h6B] = 8'h40; // PWR_MGMT_1
        mpu_regs[8'h19] = 8'h00; // SMPLRT_DIV
        mpu_regs[8'h1A] = 8'h00; // CONFIG
        mpu_regs[8'h1B] = 8'h00; // GYRO_CONFIG
        mpu_regs[8'h1C] = 8'h00; // ACCEL_CONFIG
        mpu_regs[8'h6A] = 8'h00; // USER_CTRL
        mpu_regs[8'h38] = 8'h00; // INT_ENABLE

        // Accel: X=1000, Y=-500, Z=16384
        mpu_regs[8'h3B] = 8'h03; mpu_regs[8'h3C] = 8'hE8;
        mpu_regs[8'h3D] = 8'hFE; mpu_regs[8'h3E] = 8'h0C;
        mpu_regs[8'h3F] = 8'h40; mpu_regs[8'h40] = 8'h00;
        // Temp: 2500 (0x09C4) -> 43.88 deg C
        mpu_regs[8'h41] = 8'h09; mpu_regs[8'h42] = 8'hC4;
        // Gyro: X=70, Y=-40, Z=15
        mpu_regs[8'h43] = 8'h00; mpu_regs[8'h44] = 8'h46;
        mpu_regs[8'h45] = 8'hFF; mpu_regs[8'h46] = 8'hD8;
        mpu_regs[8'h47] = 8'h00; mpu_regs[8'h48] = 8'h0F;
    end

    reg [3:0] mpu_bit = 0;
    reg [7:0] mpu_shift = 0;
    reg [3:0] mpu_state = 0;
    reg       mpu_rw = 0;

    always @(negedge mpu_sda) if (mpu_scl === 1'b1) begin mpu_state <= 1; mpu_bit <= 0; mpu_sda_drive <= 0; end
    always @(posedge mpu_sda) if (mpu_scl === 1'b1) begin mpu_state <= 0; mpu_sda_drive <= 0; end

    always @(posedge mpu_scl) begin
        case (mpu_state)
            1: begin
                mpu_shift[7-mpu_bit] <= mpu_sda;
                if (mpu_bit == 7) begin
                    mpu_rw <= mpu_sda;
                    mpu_state <= (mpu_shift[7:1] == 7'h68) ? 2 : 0;
                end else mpu_bit <= mpu_bit + 1;
            end
            2: begin mpu_bit <= 0; mpu_state <= (mpu_rw == 0) ? 3 : 7; end
            3: begin
                mpu_shift[7-mpu_bit] <= mpu_sda;
                if (mpu_bit == 7) begin mpu_reg_ptr <= {mpu_shift[7:1], mpu_sda}; mpu_state <= 4; end
                else mpu_bit <= mpu_bit + 1;
            end
            4: begin mpu_bit <= 0; mpu_state <= 5; end
            5: begin
                mpu_shift[7-mpu_bit] <= mpu_sda;
                if (mpu_bit == 7) begin mpu_regs[mpu_reg_ptr] <= {mpu_shift[7:1], mpu_sda}; mpu_state <= 6; end
                else mpu_bit <= mpu_bit + 1;
            end
            6: begin mpu_bit <= 0; mpu_reg_ptr <= mpu_reg_ptr + 1'b1; mpu_state <= 5; end
            7: begin if (mpu_bit == 7) begin mpu_bit <= 0; mpu_state <= 8; end else mpu_bit <= mpu_bit + 1; end
            8: begin
                if (mpu_sda === 1'b0) begin
                    mpu_reg_ptr <= mpu_reg_ptr + 1'b1;
                    mpu_bit     <= 0;
                    mpu_state   <= 7;
                end else begin
                    mpu_state   <= 0;
                end
            end
        endcase
    end

    always @(negedge mpu_scl) begin
        case (mpu_state)
            2, 4, 6: begin mpu_sda_drive <= 1; mpu_sda_val <= 0; end
            7:       begin mpu_sda_drive <= 1; mpu_sda_val <= mpu_regs[mpu_reg_ptr][7-mpu_bit]; end
            default: mpu_sda_drive <= 0;
        endcase
    end

    // -------------------------------------------------------------------------
    // 3. Behavioral Slave 2: BMP-581 (Addr 0x47)
    // -------------------------------------------------------------------------
    reg [7:0] bmp_regs [0:255];
    reg [7:0] bmp_reg_ptr;
    reg       bmp_sda_drive = 1'b0;
    reg       bmp_sda_val   = 1'b0;
    assign bmp_sda = bmp_sda_drive ? (bmp_sda_val ? 1'bz : 1'b0) : 1'bz;

    initial begin
        bmp_regs[8'h01] = 8'h50; // CHIP_ID
        bmp_regs[8'h28] = 8'h02; // STATUS (NVM RDY)
        bmp_regs[8'h36] = 8'h00;
        bmp_regs[8'h37] = 8'h00;
        bmp_regs[8'h30] = 8'h00;
        bmp_regs[8'h31] = 8'h00;
        bmp_regs[8'h18] = 8'h00;

        // Temp: 25.0 C (raw 1638400 = 0x190000)
        bmp_regs[8'h1D] = 8'h00; bmp_regs[8'h1E] = 8'h00; bmp_regs[8'h1F] = 8'h19;
        // Press: 101225.0 Pa (raw 6478400 = 0x62DA40)
        bmp_regs[8'h20] = 8'h40; bmp_regs[8'h21] = 8'hDA; bmp_regs[8'h22] = 8'h62;
    end

    reg [3:0] bmp_bit = 0;
    reg [7:0] bmp_shift = 0;
    reg [2:0] bmp_state = 0;
    reg       bmp_rw = 0;

    always @(negedge bmp_sda) if (bmp_scl === 1'b1) begin bmp_state <= 1; bmp_bit <= 0; bmp_sda_drive <= 0; end
    always @(posedge bmp_sda) if (bmp_scl === 1'b1) begin bmp_state <= 0; bmp_sda_drive <= 0; end

    always @(posedge bmp_scl) begin
        case (bmp_state)
            1: begin
                bmp_shift[7-bmp_bit] <= bmp_sda;
                if (bmp_bit == 7) begin
                    bmp_rw <= bmp_sda;
                    bmp_state <= (bmp_shift[7:1] == 7'h47) ? 2 : 0;
                end else bmp_bit <= bmp_bit + 1;
            end
            2: begin bmp_bit <= 0; bmp_state <= (bmp_rw == 0) ? 3 : 7; end
            3: begin
                bmp_shift[7-bmp_bit] <= bmp_sda;
                if (bmp_bit == 7) begin bmp_reg_ptr <= {bmp_shift[7:1], bmp_sda}; bmp_state <= 4; end
                else bmp_bit <= bmp_bit + 1;
            end
            4: begin bmp_bit <= 0; bmp_state <= 5; end
            5: begin
                bmp_shift[7-bmp_bit] <= bmp_sda;
                if (bmp_bit == 7) begin
                    bmp_regs[bmp_reg_ptr] <= {bmp_shift[7:1], bmp_sda};
                    bmp_reg_ptr <= bmp_reg_ptr + 1'b1;
                    bmp_state <= 6;
                end else bmp_bit <= bmp_bit + 1;
            end
            6: begin bmp_bit <= 0; bmp_state <= 0; end
            7: begin
                if (bmp_bit == 7) bmp_state <= 0;
                else bmp_bit <= bmp_bit + 1;
            end
        endcase
    end

    always @(negedge bmp_scl) begin
        case (bmp_state)
            2, 4, 6: begin bmp_sda_drive <= 1; bmp_sda_val <= 0; end
            7:       begin bmp_sda_drive <= 1; bmp_sda_val <= bmp_regs[bmp_reg_ptr][7-bmp_bit]; end
            default: bmp_sda_drive <= 0;
        endcase
    end

    // -------------------------------------------------------------------------
    // 4. Behavioral Slave 3: VL53L1X (Addr 0x29, 16-bit registers)
    // -------------------------------------------------------------------------
    reg [7:0] tof_regs [0:65535];
    reg [15:0] tof_reg_ptr;
    reg        tof_sda_drive = 1'b0;
    reg        tof_sda_val   = 1'b0;
    assign tof_sda = tof_sda_drive ? (tof_sda_val ? 1'bz : 1'b0) : 1'bz;

    initial begin
        tof_regs[16'h010F] = 8'hEA;
        tof_regs[16'h0110] = 8'hCC;
        tof_regs[16'h0111] = 8'h10;
        tof_regs[16'h00E5] = 8'h03; // Boot state
        tof_regs[16'h0030] = 8'h00; // GPIO_HV_MUX__CTRL (IntPol = 1)
        tof_regs[16'h0031] = 8'h01; // GPIO__TIO_HV_STATUS (Data ready = 1)
        tof_regs[16'h0089] = 8'h09; // Range status valid (raw 9 -> user 0)
        tof_regs[16'h0096] = 8'h05; // 1500 mm MSB
        tof_regs[16'h0097] = 8'hDC; // 1500 mm LSB
        tof_regs[16'h008B] = 8'h01;
    end

    reg [3:0] tof_bit = 0;
    reg [7:0] tof_shift = 0;
    reg [3:0] tof_state = 0;
    reg       tof_rw = 0;

    always @(negedge tof_sda) if (tof_scl === 1'b1) begin tof_state <= 1; tof_bit <= 0; tof_sda_drive <= 0; end
    always @(posedge tof_sda) if (tof_scl === 1'b1) begin tof_state <= 0; tof_sda_drive <= 0; end

    always @(posedge tof_scl) begin
        case (tof_state)
            1: begin
                tof_shift[7-tof_bit] <= tof_sda;
                if (tof_bit == 7) begin
                    tof_rw <= tof_sda;
                    tof_state <= (tof_shift[7:1] == 7'h29) ? 2 : 0;
                end else tof_bit <= tof_bit + 1;
            end
            2: begin tof_bit <= 0; tof_state <= (tof_rw == 0) ? 3 : 9; end
            3: begin
                tof_shift[7-tof_bit] <= tof_sda;
                if (tof_bit == 7) begin tof_reg_ptr[15:8] <= {tof_shift[7:1], tof_sda}; tof_state <= 4; end
                else tof_bit <= tof_bit + 1;
            end
            4: begin tof_bit <= 0; tof_state <= 5; end
            5: begin
                tof_shift[7-tof_bit] <= tof_sda;
                if (tof_bit == 7) begin tof_reg_ptr[7:0] <= {tof_shift[7:1], tof_sda}; tof_state <= 6; end
                else tof_bit <= tof_bit + 1;
            end
            6: begin tof_bit <= 0; tof_state <= 7; end
            7: begin
                tof_shift[7-tof_bit] <= tof_sda;
                if (tof_bit == 7) begin
                    tof_regs[tof_reg_ptr] <= {tof_shift[7:1], tof_sda};
                    tof_reg_ptr <= tof_reg_ptr + 1'b1;
                    tof_state <= 8;
                end else tof_bit <= tof_bit + 1;
            end
            8: begin tof_bit <= 0; tof_state <= 0; end
            9: begin
                if (tof_bit == 7) tof_state <= 0;
                else tof_bit <= tof_bit + 1;
            end
        endcase
    end

    always @(negedge tof_scl) begin
        case (tof_state)
            2, 4, 6, 8: begin tof_sda_drive <= 1; tof_sda_val <= 0; end
            9:          begin
                            tof_sda_drive <= 1;
                            tof_sda_val   <= (tof_reg_ptr == 16'h0031) ? 
                                             ((8'h01 >> (7 - tof_bit)) & 1'b1) : 
                                             tof_regs[tof_reg_ptr][7-tof_bit];
                        end
            default:    tof_sda_drive <= 0;
        endcase
    end

    // -------------------------------------------------------------------------
    // 5. Clock Generation (50 MHz)
    // -------------------------------------------------------------------------
    initial begin
        clk = 1'b0;
        forever #10 clk = ~clk;
    end

    // -------------------------------------------------------------------------
    // 6. Test Execution & Assertion
    // -------------------------------------------------------------------------
    integer timeout_counter = 0;

    initial begin
        $display("==================================================================");
        $display("  TESTBENCH: tb_sensor_hub (Full Multi-Sensor Parallel Verification) ");
        $display("  Sensors: MPU-6050 (IMU) + BMP-581 (Baro) + VL53L1X (Laser ToF)   ");
        $display("==================================================================");

        rst_n = 1'b0;
        #200;
        @(posedge clk);
        rst_n = 1'b1;
        $display("[INFO] System Reset Released at %0t ps. Starting parallel sensor engines...", $time);

        // Wait for sensors to produce valid data
        while ((mpu_gyro_z === 16'sd0 || mpu_temp_raw === 16'sd0 || bmp_status !== 8'h00 || tof_distance_mm === 16'h0000 || tof_range_status === 8'hff) && timeout_counter < 600000) begin
            @(posedge clk);
            timeout_counter = timeout_counter + 1;
        end

        #200;
        @(posedge clk);

        $display("\n------------------------------------------------------------------");
        $display("[RESULTS] Multi-Sensor Autonomous Hub Outputs at %0t ps:", $time);
        $display("  [MPU-6050] Accel (16-bit raw): X=%0d, Y=%0d, Z=%0d",
                 mpu_accel_x, mpu_accel_y, mpu_accel_z);
        $display("             Gyro  (16-bit raw): X=%0d, Y=%0d, Z=%0d",
                 mpu_gyro_x, mpu_gyro_y, mpu_gyro_z);
        $display("             Temp  (16-bit raw): %0d deg C", mpu_temp_raw);
        $display("  [BMP-581]  Pressure=%0d Pa (Raw Q26.6=%0d) | Temp Q16.16=%0d (%.2f C) | Status=0x%02X",
                 bmp_pressure_pa, bmp_pressure_raw, bmp_temp_c, $itor($signed(bmp_temp_c))/65536.0, bmp_status);
        $display("  [VL53L1X]  Distance=%0d mm (%.3f m) | Range Status=0x%02X | Core Status=0x%02X",
                 tof_distance_mm, $itor(tof_distance_mm)/1000.0, tof_range_status, tof_status);
        $display("------------------------------------------------------------------");

        if (mpu_accel_x == 16'sd1000 && mpu_accel_y == -16'sd500 && mpu_accel_z == 16'sd16384 &&
            mpu_gyro_x == 16'sd70 && mpu_gyro_y == -16'sd40 && mpu_gyro_z == 16'sd15 &&
            mpu_temp_raw == 16'sd43 &&
            bmp_pressure_raw == 32'd6478400 && bmp_temp_raw == 32'd1638400 &&
            tof_distance_mm == 16'd1500 && tof_range_status == 8'h00) begin
            $display("\n>>> ALL 3 SENSORS 100%% VERIFIED CONCURRENTLY IN HARDWARE! <<<");
            $display(">>> (MPU-6050, BMP-581, VL53L1X) Autonomous Multi-Master Pipelines PASSED! <<<\n");
        end else begin
            $display("\n>>> FAILURE: One or more sensor readings mismatched! <<<\n");
        end

        #200;
        $finish;
    end

endmodule
