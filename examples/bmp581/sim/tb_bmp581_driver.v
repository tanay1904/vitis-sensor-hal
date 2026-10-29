`timescale 1ns / 1ps
`define SIMULATION 1
//////////////////////////////////////////////////////////////////////////////////
// Testbench: tb_bmp581_driver
// Description: Full closed-loop verification of top_bmp581_driver
//              (HLS BMP5 Core + FWFT FIFOs + FIFO Manager + Digilent I2C Master)
//              communicating with a behavioral BMP-581 I2C slave on the bus.
//////////////////////////////////////////////////////////////////////////////////

module tb_bmp581_driver;

    reg clk;
    reg rst_n;

    wire [31:0] pressure_raw;
    wire [31:0] temp_raw;
    wire [31:0] pressure_pa;
    wire [31:0] temp_c;
    wire [7:0]  status;

    wire scl;
    wire sda;

    pullup(scl);
    pullup(sda);

    // -------------------------------------------------------------------------
    // 1. Device Under Test: top_bmp581_driver
    // -------------------------------------------------------------------------
    top_bmp581_driver #(
        .CLK_FREQ_HZ (50_000_000), // 50 MHz clock
        .I2C_BUS_HZ  (2_500_000)   // 2.5 MHz for fast simulation
    ) dut (
        .clk          (clk),
        .rst_n        (rst_n),
        .pressure_raw (pressure_raw),
        .temp_raw     (temp_raw),
        .pressure_pa  (pressure_pa),
        .temp_c       (temp_c),
        .status       (status),
        .scl          (scl),
        .sda          (sda)
    );

    // -------------------------------------------------------------------------
    // 2. Behavioral BMP-581 I2C Slave Model (Address 7'h47)
    // -------------------------------------------------------------------------
    reg [7:0] s_mock_regs [0:255];
    reg [7:0] slave_reg_ptr;
    reg       slave_sda_drive = 1'b0;
    reg       slave_sda_val   = 1'b0;

    assign sda = slave_sda_drive ? (slave_sda_val ? 1'bz : 1'b0) : 1'bz;

    initial begin
        slave_sda_drive = 1'b0;
        slave_sda_val   = 1'b0;
        slave_reg_ptr   = 8'h00;

        // Configuration defaults
        s_mock_regs[8'h01] = 8'h50; // CHIP_ID (BMP581 = 0x50)
        s_mock_regs[8'h28] = 8'h02; // STATUS (NVM ready = 0x02)
        s_mock_regs[8'h36] = 8'h00; // OSR_CONFIG
        s_mock_regs[8'h37] = 8'h00; // ODR_CONFIG
        s_mock_regs[8'h30] = 8'h00; // DSP_CONFIG
        s_mock_regs[8'h31] = 8'h00; // DSP_IIR
        s_mock_regs[8'h18] = 8'h00; // FIFO_SEL

        // Calibrated Sensor Test Values:
        // Temperature: 25.0 C (raw = 25 * 65536 = 1638400 = 0x190000)
        s_mock_regs[8'h1D] = 8'h00; // TEMP_DATA_XLSB
        s_mock_regs[8'h1E] = 8'h00; // TEMP_DATA_LSB
        s_mock_regs[8'h1F] = 8'h19; // TEMP_DATA_MSB

        // Pressure: 101225.0 Pa (raw = 101225 * 64 = 6478400 = 0x62DA40)
        s_mock_regs[8'h20] = 8'h40; // PRESS_DATA_XLSB
        s_mock_regs[8'h21] = 8'hDA; // PRESS_DATA_LSB
        s_mock_regs[8'h22] = 8'h62; // PRESS_DATA_MSB
    end

    reg [3:0] s_bit   = 4'd0;
    reg [7:0] s_shift = 8'd0;
    reg [6:0] s_addr  = 7'd0;
    reg       s_rw    = 1'b0;

    localparam SLV_IDLE     = 3'd0;
    localparam SLV_ADDR     = 3'd1;
    localparam SLV_ACK_ADDR = 3'd2;
    localparam SLV_REG      = 3'd3;
    localparam SLV_ACK_REG  = 3'd4;
    localparam SLV_DATA_WR  = 3'd5;
    localparam SLV_ACK_WR   = 3'd6;
    localparam SLV_DATA_RD  = 3'd7;

    reg [2:0] slv_state = SLV_IDLE;

    // Detect START & REPEATED START
    always @(negedge sda) begin
        if (scl === 1'b1) begin
            slv_state       <= SLV_ADDR;
            s_bit           <= 4'd0;
            slave_sda_drive <= 1'b0;
        end
    end

    // Detect STOP
    always @(posedge sda) begin
        if (scl === 1'b1) begin
            slv_state       <= SLV_IDLE;
            slave_sda_drive <= 1'b0;
        end
    end

    // Sample bits on posedge SCL
    always @(posedge scl) begin
        case (slv_state)
            SLV_ADDR: begin
                s_shift[7 - s_bit] <= sda;
                if (s_bit == 4'd7) begin
                    s_addr <= s_shift[7:1];
                    s_rw   <= sda;
                    if (s_shift[7:1] == 7'h47) begin
                        slv_state <= SLV_ACK_ADDR;
                    end else begin
                        slv_state <= SLV_IDLE; // NACK
                    end
                end else begin
                    s_bit <= s_bit + 1'b1;
                end
            end

            SLV_ACK_ADDR: begin
                s_bit <= 4'd0;
                if (s_rw == 1'b0) begin
                    slv_state <= SLV_REG;
                end else begin
                    slv_state <= SLV_DATA_RD;
                end
            end

            SLV_REG: begin
                s_shift[7 - s_bit] <= sda;
                if (s_bit == 4'd7) begin
                    slave_reg_ptr <= {s_shift[7:1], sda};
                    slv_state     <= SLV_ACK_REG;
                end else begin
                    s_bit <= s_bit + 1'b1;
                end
            end

            SLV_ACK_REG: begin
                s_bit     <= 4'd0;
                slv_state <= SLV_DATA_WR;
            end

            SLV_DATA_WR: begin
                s_shift[7 - s_bit] <= sda;
                if (s_bit == 4'd7) begin
                    s_mock_regs[slave_reg_ptr] <= {s_shift[7:1], sda};
                    slv_state                  <= SLV_ACK_WR;
                end else begin
                    s_bit <= s_bit + 1'b1;
                end
            end

            SLV_ACK_WR: begin
                s_bit     <= 4'd0;
                slv_state <= SLV_IDLE;
            end

            SLV_DATA_RD: begin
                if (s_bit == 4'd7) begin
                    slv_state <= SLV_IDLE;
                end else begin
                    s_bit <= s_bit + 1'b1;
                end
            end
        endcase
    end

    // Drive SDA on negedge SCL
    always @(negedge scl) begin
        case (slv_state)
            SLV_ACK_ADDR, SLV_ACK_REG, SLV_ACK_WR: begin
                slave_sda_drive <= 1'b1;
                slave_sda_val   <= 1'b0; // ACK
            end

            SLV_DATA_RD: begin
                slave_sda_drive <= 1'b1;
                slave_sda_val   <= s_mock_regs[slave_reg_ptr][7 - s_bit];
            end

            default: begin
                slave_sda_drive <= 1'b0;
            end
        endcase
    end

    // -------------------------------------------------------------------------
    // 3. Clock Generation (50 MHz = 20 ns period)
    // -------------------------------------------------------------------------
    initial begin
        clk = 1'b0;
        forever #10 clk = ~clk;
    end

    // -------------------------------------------------------------------------
    // 4. Debug Monitor
    // -------------------------------------------------------------------------
    always @(posedge clk) begin
        if (dut.hls_cmd_wr) begin
            $display("[DEBUG %0t ps] HLS -> CMD FIFO: din=0x%08X", $time, dut.hls_cmd_din);
        end
        if (dut.mgr_cmd_rd_en) begin
            $display("[DEBUG %0t ps] MGR <- CMD FIFO: dout=0x%08X", $time, dut.mgr_cmd_dout);
        end
        if (dut.mgr_resp_wr_en) begin
            $display("[DEBUG %0t ps] MGR -> RESP FIFO: din=0x%04X", $time, dut.mgr_resp_din);
        end
        if (dut.hls_resp_rd) begin
            $display("[DEBUG %0t ps] HLS <- RESP FIFO: dout=0x%04X", $time, dut.hls_resp_dout);
        end
        if (dut.i2c_ack_error) begin
            $display("[DEBUG %0t ps] I2C ACK ERROR!", $time);
        end
    end

    // -------------------------------------------------------------------------
    // 5. Test Execution & Result Assertion
    // -------------------------------------------------------------------------
    integer timeout_counter = 0;

    initial begin
        $display("==================================================================");
        $display("  TESTBENCH: tb_bmp581_driver (Full Hardware Loop Verification)  ");
        $display("  Components: HLS Driver + FWFT FIFOs + FIFO Mgr + Digilent I2C   ");
        $display("==================================================================");

        rst_n = 1'b0; // Assert active-low reset
        #200;
        @(posedge clk);
        rst_n = 1'b1; // Deassert reset
        $display("[INFO] System Reset Released at %0t ps. Starting autonomous HLS boot...", $time);

        // Wait until HLS initializes the BMP581 and produces first valid sensor reading
        while ((status !== 8'h00 || pressure_raw === 32'd0) && timeout_counter < 500000) begin
            @(posedge clk);
            timeout_counter = timeout_counter + 1;
        end

        // Wait a few cycles for all outputs to settle
        #100;
        @(posedge clk);

        $display("\n------------------------------------------------------------------");
        $display("[RESULTS] Received Sensor Outputs from BMP581 Core at %0t ps:", $time);
        $display("  Pressure Raw (Q26.6): %0d LSB (0x%08X)", pressure_raw, pressure_raw);
        $display("  Pressure Pa:          %0d Pa", pressure_pa);
        $display("  Temperature Raw:      %0d LSB (0x%08X)", temp_raw, temp_raw);
        $display("  Temperature (Q16.16): %0d (%.2f C)", temp_c, $itor($signed(temp_c))/65536.0);
        $display("  Status:               0x%02X", status);
        $display("------------------------------------------------------------------");

        // Validate results against mock sensor register values
        if (status == 8'h00 && pressure_raw == 32'd6478400 && temp_raw == 32'd1638400 && pressure_pa == 32'd101225) begin
            $display("\n>>> SUCCESS: All BMP-581 sensor readings 100%% VERIFIED! <<<");
            $display(">>> End-to-End Hardware Chain (HLS -> FIFOs -> Manager -> I2C Master -> Sensor) PASSED! <<<\n");
        end else begin
            $display("\n>>> FAILURE: Mismatch in sensor readings! <<<");
            $display("  Expected Pressure: 6478400, Got: %0d", pressure_raw);
            $display("  Expected Temp:     1638400, Got: %0d", temp_raw);
            $display("  Expected Status:   0x00,    Got: 0x%02X\n", status);
        end

        #200;
        $finish;
    end

endmodule
