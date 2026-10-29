`timescale 1ns / 1ps
`define SIMULATION 1
//////////////////////////////////////////////////////////////////////////////////
// Testbench: tb_pmw3901_driver
// Description: Full closed-loop verification of pmw3901_driver
//              (HLS Core + FWFT FIFOs + FIFO Manager + Digi-Key SPI Master)
//              communicating with a behavioral PMW3901 SPI slave model.
//////////////////////////////////////////////////////////////////////////////////

module tb_pmw3901_driver;

    reg clk;
    reg rst_n;

    // DUT Outputs
    wire signed [24:0] pos_x;
    wire signed [24:0] pos_y;
    wire signed [15:0] delta_x;
    wire signed [15:0] delta_y;
    wire        [7:0]  squal;
    wire        [7:0]  status;

    // Physical SPI Bus
    wire spi_sclk;
    wire spi_mosi;
    reg  spi_miso;
    wire spi_cs_n;

    // -------------------------------------------------------------------------
    // 1. Device Under Test: pmw3901_driver
    // -------------------------------------------------------------------------
    pmw3901_driver #(
        .CLK_FREQ_HZ (50_000_000), // 50 MHz clock
        .SPI_SCLK_HZ (5_000_000),  // 5 MHz SPI clock for fast simulation
        .SIM_FAST    (1)           // Fast timing delays
    ) dut (
        .clk      (clk),
        .rst_n    (rst_n),
        .pos_x    (pos_x),
        .pos_y    (pos_y),
        .delta_x  (delta_x),
        .delta_y  (delta_y),
        .squal    (squal),
        .status   (status),
        .spi_sclk (spi_sclk),
        .spi_mosi (spi_mosi),
        .spi_miso (spi_miso),
        .spi_cs_n (spi_cs_n)
    );

    // -------------------------------------------------------------------------
    // 2. Behavioral PMW3901 SPI Slave Model
    // -------------------------------------------------------------------------
    reg [7:0] s_mock_regs [0:255];
    integer k;
    initial begin
        for (k = 0; k < 256; k = k + 1) begin
            s_mock_regs[k] = 8'h00;
        end
        // Standard PMW3901 registers
        s_mock_regs[8'h00] = 8'h49; // Product ID
        s_mock_regs[8'h01] = 8'h01; // Revision ID
        s_mock_regs[8'h02] = 8'h80; // Motion (Motion bit set)
        s_mock_regs[8'h03] = 8'h20; // Delta X L (+288 = 0x0120)
        s_mock_regs[8'h04] = 8'h01; // Delta X H
        s_mock_regs[8'h05] = 8'hE0; // Delta Y L (-32 = 0xFFE0)
        s_mock_regs[8'h06] = 8'hFF; // Delta Y H
        s_mock_regs[8'h07] = 8'h58; // SQUAL (88)
        s_mock_regs[8'h5F] = 8'hB6; // Inverse Product ID
    end

    // Slave SPI Receiver / Transmitter FSM (Mode 0: sample MOSI on rising SCLK, shift MISO on falling SCLK)
    reg [2:0] bit_cnt;
    reg [7:0] shift_in;
    reg [7:0] shift_out;
    reg [6:0] slave_reg_addr;
    reg       slave_is_write;
    reg       in_data_phase;

    initial begin
        spi_miso       = 1'b0;
        bit_cnt        = 3'd7;
        shift_in       = 8'h00;
        shift_out      = 8'h00;
        slave_reg_addr = 7'd0;
        slave_is_write = 1'b0;
        in_data_phase  = 1'b0;
    end

    // Reset slave state whenever CS deasserts (high)
    always @(posedge spi_cs_n) begin
        bit_cnt       <= 3'd7;
        in_data_phase <= 1'b0;
        spi_miso      <= 1'b0;
    end

    // Sample MOSI on rising edge of SCLK when CS is active low
    always @(posedge spi_sclk) begin
        if (!spi_cs_n) begin
            shift_in[bit_cnt] <= spi_mosi;
            if (bit_cnt == 3'd0) begin
                bit_cnt <= 3'd7;
                if (!in_data_phase) begin
                    // Address Byte received:
                    // MSB = 1: Write, MSB = 0: Read
                    slave_is_write <= shift_in[7];
                    slave_reg_addr <= {shift_in[6:1], spi_mosi};
                    in_data_phase  <= 1'b1;
                    if (!shift_in[7]) begin
                        // Read: load data byte into shift_out for next phase
                        shift_out <= s_mock_regs[{shift_in[6:1], spi_mosi}];
                        $display("[SLAVE RD ADDR] reg=0x%02h, will return data=0x%02h", {shift_in[6:1], spi_mosi}, s_mock_regs[{shift_in[6:1], spi_mosi}]);
                    end else begin
                        $display("[SLAVE WR ADDR] reg=0x%02h", {shift_in[6:1], spi_mosi});
                    end
                end else begin
                    // Data Byte received (on Write)
                    if (slave_is_write) begin
                        s_mock_regs[slave_reg_addr] <= {shift_in[6:1], spi_mosi};
                        $display("[SLAVE WR DATA] reg=0x%02h <= data=0x%02h", slave_reg_addr, {shift_in[6:1], spi_mosi});
                    end
                end
            end else begin
                bit_cnt <= bit_cnt - 1;
            end
        end
    end

    // Drive MISO on falling edge of SCLK during read data phase
    always @(negedge spi_sclk or posedge spi_cs_n) begin
        if (spi_cs_n) begin
            spi_miso <= 1'b0;
        end else if (in_data_phase && !slave_is_write) begin
            spi_miso <= shift_out[bit_cnt];
        end else begin
            spi_miso <= 1'b0;
        end
    end

    // -------------------------------------------------------------------------
    // 3. Clock Generation: 50 MHz (20 ns period)
    // -------------------------------------------------------------------------
    initial begin
        clk = 1'b0;
        forever #10 clk = ~clk;
    end

    // -------------------------------------------------------------------------
    // 4. Test Sequence & Monitoring
    // -------------------------------------------------------------------------
    initial begin
        $display("==================================================================");
        $display("  PMW3901 Full Subsystem Closed-Loop Simulation Testbench");
        $display("==================================================================");

        rst_n = 1'b0;
        #100;
        @(posedge clk);
        rst_n = 1'b1;
        $display("[T=%0t] System Reset released. Bootloader sequence beginning...", $time);

        // Wait for bootloader to finish and status to transition to 8'h00
        fork : wait_boot
            begin
                wait (status == 8'h00 && pos_x != 0);
                #25_000; // Allow final register (SQUAL) SPI read cycle to complete
                $display("[T=%0t] >>> SUCCESS: PMW3901 Subsystem Initialized and Motion Captured!", $time);
                disable wait_boot;
            end
            begin
                #20_000_000; // 20 ms timeout
                $display("[T=%0t] >>> TIMEOUT: PMW3901 Subsystem did not produce valid data within 20ms!", $time);
                $display("Status = 0x%02h, PosX = %0d, PosY = %0d", status, pos_x, pos_y);
                disable wait_boot;
            end
        join

        // Display results
        $display("------------------------------------------------------------------");
        $display("  Captured Sensor Outputs:");
        $display("  Status:        0x%02h", status);
        $display("  Delta X (raw): %0d counts", delta_x);
        $display("  Delta Y (raw): %0d counts", delta_y);
        $display("  SQUAL:         %0d", squal);
        $display("  Pos X (Q25.16): %0d (0x%07h)", pos_x, pos_x);
        $display("  Pos Y (Q25.16): %0d (0x%07h)", pos_y, pos_y);
        $display("------------------------------------------------------------------");

        if (status == 8'h00 && delta_x == 288 && delta_y == -32 && squal == 88) begin
            $display(">>> ALL PMW3901 HARDWARE TESTS PASSED PERFECTLY! <<<");
        end else begin
            $display(">>> TEST WARNING: Some values did not match expected values!");
        end
        $display("==================================================================");
        #1000;
        $finish;
    end

endmodule
