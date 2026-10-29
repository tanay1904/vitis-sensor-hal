`timescale 1ns / 1ps
`define SIMULATION 1
//////////////////////////////////////////////////////////////////////////////////
// Testbench: tb_vl53l1x_driver
// Description: Full closed-loop verification of top_vl53l1x_driver
//              (HLS VL53L1X Core + FWFT FIFOs + 16-bit FIFO Mgr + Digilent I2C Master)
//              communicating with a behavioral VL53L1X I2C slave on the bus.
//////////////////////////////////////////////////////////////////////////////////

module tb_vl53l1x_driver;

    reg clk;
    reg rst_n;

    wire [15:0] distance_mm;
    wire [7:0]  range_status;
    wire [7:0]  status;

    wire scl;
    wire sda;

    pullup(scl);
    pullup(sda);

    // -------------------------------------------------------------------------
    // 1. Device Under Test: top_vl53l1x_driver
    // -------------------------------------------------------------------------
    top_vl53l1x_driver #(
        .CLK_FREQ_HZ (50_000_000), // 50 MHz clock
        .I2C_BUS_HZ  (2_500_000)   // 2.5 MHz for fast simulation
    ) dut (
        .clk          (clk),
        .rst_n        (rst_n),
        .distance_mm  (distance_mm),
        .range_status (range_status),
        .status       (status),
        .scl          (scl),
        .sda          (sda)
    );

    // -------------------------------------------------------------------------
    // 2. Behavioral VL53L1X 16-bit I2C Slave Model (Address 7'h29)
    // -------------------------------------------------------------------------
    reg [7:0] s_mock_regs [0:65535];
    reg [15:0] slave_reg_ptr;
    reg        slave_sda_drive = 1'b0;
    reg        slave_sda_val   = 1'b0;

    assign sda = slave_sda_drive ? (slave_sda_val ? 1'bz : 1'b0) : 1'bz;

    initial begin
        slave_sda_drive = 1'b0;
        slave_sda_val   = 1'b0;
        slave_reg_ptr   = 16'h0000;

        // Identification & Status Registers
        s_mock_regs[16'h010F] = 8'hEA; // Model ID
        s_mock_regs[16'h0110] = 8'hCC; // Module Type
        s_mock_regs[16'h0111] = 8'h10; // Mask Revision
        s_mock_regs[16'h00E5] = 8'h03; // Firmware System Status: Boot state (bit 0 = 1)
        s_mock_regs[16'h0030] = 8'h00; // GPIO_HV_MUX__CTRL (IntPol = 1)
        s_mock_regs[16'h0031] = 8'h01; // GPIO__TIO_HV_STATUS (Data Ready = 1)

        // Default Result Registers:
        // Range Valid: register 0x0089 returns raw 0x09 (which translates to user status 0)
        s_mock_regs[16'h0089] = 8'h09;
        // Distance: 1500 mm (0x05DC)
        s_mock_regs[16'h0096] = 8'h05; // Distance MSB
        s_mock_regs[16'h0097] = 8'hDC; // Distance LSB
        // Stream count
        s_mock_regs[16'h008B] = 8'h01;
    end

    reg [3:0]  s_bit   = 4'd0;
    reg [7:0]  s_shift = 8'd0;
    reg [6:0]  s_addr  = 7'd0;
    reg        s_rw    = 1'b0;

    localparam SLV_IDLE         = 4'd0;
    localparam SLV_ADDR         = 4'd1;
    localparam SLV_ACK_ADDR     = 4'd2;
    localparam SLV_REG_MSB      = 4'd3;
    localparam SLV_ACK_REG_MSB  = 4'd4;
    localparam SLV_REG_LSB      = 4'd5;
    localparam SLV_ACK_REG_LSB  = 4'd6;
    localparam SLV_DATA_WR      = 4'd7;
    localparam SLV_ACK_WR       = 4'd8;
    localparam SLV_DATA_RD      = 4'd9;

    reg [3:0] slv_state = SLV_IDLE;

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
                    if (s_shift[7:1] == 7'h29) begin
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
                    slv_state <= SLV_REG_MSB;
                end else begin
                    slv_state <= SLV_DATA_RD;
                end
            end

            SLV_REG_MSB: begin
                s_shift[7 - s_bit] <= sda;
                if (s_bit == 4'd7) begin
                    slave_reg_ptr[15:8] <= {s_shift[7:1], sda};
                    slv_state           <= SLV_ACK_REG_MSB;
                end else begin
                    s_bit <= s_bit + 1'b1;
                end
            end

            SLV_ACK_REG_MSB: begin
                s_bit     <= 4'd0;
                slv_state <= SLV_REG_LSB;
            end

            SLV_REG_LSB: begin
                s_shift[7 - s_bit] <= sda;
                if (s_bit == 4'd7) begin
                    slave_reg_ptr[7:0] <= {s_shift[7:1], sda};
                    slv_state          <= SLV_ACK_REG_LSB;
                end else begin
                    s_bit <= s_bit + 1'b1;
                end
            end

            SLV_ACK_REG_LSB: begin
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
            SLV_ACK_ADDR, SLV_ACK_REG_MSB, SLV_ACK_REG_LSB, SLV_ACK_WR: begin
                slave_sda_drive <= 1'b1;
                slave_sda_val   <= 1'b0; // ACK
            end

            SLV_DATA_RD: begin
                slave_sda_drive <= 1'b1;
                slave_sda_val   <= (slave_reg_ptr == 16'h0031) ? 
                                   ((8'h01 >> (7 - s_bit)) & 1'b1) : 
                                   s_mock_regs[slave_reg_ptr][7 - s_bit];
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
            $display("[DEBUG %0t ps] HLS -> CMD FIFO: din=0x%012X", $time, dut.hls_cmd_din);
        end
        if (dut.mgr_cmd_rd_en) begin
            $display("[DEBUG %0t ps] MGR <- CMD FIFO: dout=0x%012X", $time, dut.mgr_cmd_dout);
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
        $display("  TESTBENCH: tb_vl53l1x_driver (Full Hardware Loop Verification) ");
        $display("  Components: HLS ToF Core + FWFT FIFOs + 16-bit Mgr + Digilent  ");
        $display("==================================================================");

        rst_n = 1'b0; // Assert active-low reset
        #200;
        @(posedge clk);
        rst_n = 1'b1; // Deassert reset
        $display("[INFO] System Reset Released at %0t ps. Starting autonomous HLS boot...", $time);

        // Wait until HLS initializes the VL53L1X and outputs valid distance and range_status
        while ((distance_mm === 16'h0000 || distance_mm === 16'hxxxx || range_status === 8'hff || range_status === 8'hxx) && timeout_counter < 500000) begin
            @(posedge clk);
            timeout_counter = timeout_counter + 1;
        end

        // Wait a few cycles for all outputs to settle
        #100;
        @(posedge clk);

        $display("\n------------------------------------------------------------------");
        $display("[RESULTS] Received Sensor Outputs from VL53L1X Core at %0t ps:", $time);
        $display("  Distance:     %0d mm (0x%04X)", distance_mm, distance_mm);
        $display("  Range Status: 0x%02X", range_status);
        $display("  Core Status:  0x%02X", status);
        $display("------------------------------------------------------------------");

        // Validate results against mock sensor register values (1500 mm, status 0 = valid)
        if (distance_mm == 16'd1500 && range_status == 8'h00) begin
            $display("\n>>> SUCCESS: VL53L1X ToF distance reading 100%% VERIFIED! <<<");
            $display(">>> End-to-End Hardware Chain (HLS -> FIFOs -> Manager -> I2C Master -> Sensor) PASSED! <<<\n");
        end else begin
            $display("\n>>> FAILURE: Mismatch in sensor readings! <<<");
            $display("  Expected Distance: 1500 mm, Got: %0d mm", distance_mm);
            $display("  Expected Range St: 0x00,    Got: 0x%02X\n", range_status);
        end

        #200;
        $finish;
    end

endmodule
