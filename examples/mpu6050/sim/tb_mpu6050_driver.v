`timescale 1ns / 1ps

module tb_mpu6050_driver;

    reg clk;
    reg rst_n;

    wire signed [15:0] accel_x;
    wire signed [15:0] accel_y;
    wire signed [15:0] accel_z;
    wire signed [15:0] gyro_x;
    wire signed [15:0] gyro_y;
    wire signed [15:0] gyro_z;
    wire signed [15:0] temp_raw;

    wire scl;
    wire sda;

    pullup(scl);
    pullup(sda);

    top_mpu6050_driver #(
        .CLK_FREQ_HZ      (50_000_000),
        .I2C_BUS_HZ       (2_500_000),
        .DEFAULT_PIN_SWAP (0)
    ) dut (
        .clk      (clk),
        .rst_n    (rst_n),
        .accel_x  (accel_x),
        .accel_y  (accel_y),
        .accel_z  (accel_z),
        .gyro_x   (gyro_x),
        .gyro_y   (gyro_y),
        .gyro_z   (gyro_z),
        .temp_raw (temp_raw),
        .scl      (scl),
        .sda      (sda)
    );

    // Behavioral MPU-6050 I2C Slave Model (Address 7'h68)
    reg [7:0] s_mock_regs [0:255];
    reg [7:0] slave_reg_ptr;
    reg       slave_sda_drive = 1'b0;
    reg       slave_sda_val   = 1'b0;

    assign sda = slave_sda_drive ? (slave_sda_val ? 1'bz : 1'b0) : 1'bz;

    initial begin
        slave_sda_drive = 1'b0;
        slave_sda_val   = 1'b0;
        slave_reg_ptr   = 8'h00;

        s_mock_regs[8'h75] = 8'h68;
        s_mock_regs[8'h6B] = 8'h40;
        s_mock_regs[8'h19] = 8'h00;
        s_mock_regs[8'h1A] = 8'h00;
        s_mock_regs[8'h1B] = 8'h00;
        s_mock_regs[8'h1C] = 8'h00;
        s_mock_regs[8'h6A] = 8'h00;
        s_mock_regs[8'h38] = 8'h00;

        s_mock_regs[8'h3B] = 8'h03; // ACCEL_X = 1000
        s_mock_regs[8'h3C] = 8'hE8;
        s_mock_regs[8'h3D] = 8'hFE; // ACCEL_Y = -500
        s_mock_regs[8'h3E] = 8'h0C;
        s_mock_regs[8'h3F] = 8'h40; // ACCEL_Z = 16384
        s_mock_regs[8'h40] = 8'h00;

        s_mock_regs[8'h41] = 8'h09; // TEMP = 2500 -> 43 deg C
        s_mock_regs[8'h42] = 8'hC4;

        s_mock_regs[8'h43] = 8'h00; // GYRO_X = 70
        s_mock_regs[8'h44] = 8'h46;
        s_mock_regs[8'h45] = 8'hFF; // GYRO_Y = -40
        s_mock_regs[8'h46] = 8'hD8;
        s_mock_regs[8'h47] = 8'h00; // GYRO_Z = 15
        s_mock_regs[8'h48] = 8'h0F;
    end

    reg [3:0] s_bit   = 4'd0;
    reg [7:0] s_shift = 8'd0;
    reg [6:0] s_addr  = 7'd0;
    reg       s_rw            = 1'b0;
    reg       s_mstr_ack_nack = 1'b1;

    localparam SLV_IDLE     = 4'd0;
    localparam SLV_ADDR     = 4'd1;
    localparam SLV_ACK_ADDR = 4'd2;
    localparam SLV_REG      = 4'd3;
    localparam SLV_ACK_REG  = 4'd4;
    localparam SLV_DATA_WR  = 4'd5;
    localparam SLV_ACK_WR   = 4'd6;
    localparam SLV_DATA_RD  = 4'd7;
    localparam SLV_MSTR_ACK = 4'd8;

    reg [3:0] slv_state = SLV_IDLE;

    always @(negedge sda) begin
        if (scl === 1'b1) begin
            slv_state       <= SLV_ADDR;
            s_bit           <= 4'd0;
            slave_sda_drive <= 1'b0;
        end
    end

    always @(posedge sda) begin
        if (scl === 1'b1) begin
            slv_state       <= SLV_IDLE;
            slave_sda_drive <= 1'b0;
        end
    end

    always @(posedge scl) begin
        case (slv_state)
            SLV_ADDR: begin
                s_shift <= {s_shift[6:0], sda};
                if (s_bit == 4'd8) begin
                    s_addr <= {s_shift[6:0]};
                    s_rw   <= sda;
                end
            end
            SLV_REG: begin
                s_shift <= {s_shift[6:0], sda};
                if (s_bit == 4'd7) begin
                    slave_reg_ptr <= {s_shift[6:0], sda};
                end
            end
            SLV_DATA_WR: begin
                s_shift <= {s_shift[6:0], sda};
                if (s_bit == 4'd7) begin
                    s_mock_regs[slave_reg_ptr] <= {s_shift[6:0], sda};
                    slave_reg_ptr <= slave_reg_ptr + 1'b1;
                end
            end
            SLV_MSTR_ACK: begin
                s_mstr_ack_nack <= sda; // 0 = Master ACK (continue burst), 1 = NACK (stop)
            end
            default: ;
        endcase
    end

    always @(negedge scl) begin
        case (slv_state)
            SLV_ADDR: begin
                if (s_bit == 4'd8) begin
                    if (s_addr == 7'h68) begin
                        slave_sda_drive <= 1'b1;
                        slave_sda_val   <= 1'b0;
                        slv_state       <= SLV_ACK_ADDR;
                    end else begin
                        slave_sda_drive <= 1'b0;
                        slv_state       <= SLV_IDLE;
                    end
                    s_bit <= 4'd0;
                end else begin
                    s_bit <= s_bit + 1'b1;
                end
            end
            SLV_ACK_ADDR: begin
                if (s_rw == 1'b0) begin
                    slave_sda_drive <= 1'b0;
                    slv_state       <= SLV_REG;
                    s_bit           <= 4'd0;
                end else begin
                    s_shift         <= s_mock_regs[slave_reg_ptr];
                    slave_sda_drive <= 1'b1;
                    slave_sda_val   <= s_mock_regs[slave_reg_ptr][7];
                    slv_state       <= SLV_DATA_RD;
                    s_bit           <= 4'd0;
                end
            end
            SLV_REG: begin
                if (s_bit == 4'd7) begin
                    slave_sda_drive <= 1'b1;
                    slave_sda_val   <= 1'b0;
                    slv_state       <= SLV_ACK_REG;
                    s_bit           <= 4'd0;
                end else begin
                    s_bit <= s_bit + 1'b1;
                end
            end
            SLV_ACK_REG: begin
                slave_sda_drive <= 1'b0;
                slv_state       <= SLV_DATA_WR;
                s_bit           <= 4'd0;
            end
            SLV_DATA_WR: begin
                if (s_bit == 4'd7) begin
                    slave_sda_drive <= 1'b1;
                    slave_sda_val   <= 1'b0;
                    slv_state       <= SLV_ACK_WR;
                    s_bit           <= 4'd0;
                end else begin
                    s_bit <= s_bit + 1'b1;
                end
            end
            SLV_ACK_WR: begin
                slave_sda_drive <= 1'b0;
                slv_state       <= SLV_DATA_WR;
                s_bit           <= 4'd0;
            end
            SLV_DATA_RD: begin
                if (s_bit == 4'd7) begin
                    slave_sda_drive <= 1'b0;
                    slave_reg_ptr   <= slave_reg_ptr + 1'b1;
                    slv_state       <= SLV_MSTR_ACK;
                    s_bit           <= 4'd0;
                end else begin
                    s_bit         <= s_bit + 1'b1;
                    slave_sda_val <= s_shift[6 - s_bit];
                end
            end
            SLV_MSTR_ACK: begin
                if (s_mstr_ack_nack == 1'b0) begin
                    // Master ACKed: stream next sequential register byte
                    s_shift         <= s_mock_regs[slave_reg_ptr];
                    slave_sda_drive <= 1'b1;
                    slave_sda_val   <= s_mock_regs[slave_reg_ptr][7];
                    slv_state       <= SLV_DATA_RD;
                    s_bit           <= 4'd0;
                end else begin
                    slave_sda_drive <= 1'b0;
                    slv_state       <= SLV_IDLE;
                end
            end
            default: ;
        endcase
    end

    initial begin
        clk = 1'b0;
        forever #10 clk = ~clk; // 50 MHz
    end

    integer cmd_cnt = 0;
    always @(posedge clk) begin
        if (dut.hls_cmd_wr && cmd_cnt < 5) begin
            $display("[CMD %0d] t=%0t is_read=%0d dev=0x%02h reg=0x%02h data=0x%02h",
                     cmd_cnt, $time, dut.hls_cmd_din[0], dut.hls_cmd_din[14:8],
                     dut.hls_cmd_din[23:16], dut.hls_cmd_din[31:24]);
            cmd_cnt = cmd_cnt + 1;
        end
        if (dut.hls_resp_rd && cmd_cnt <= 5) begin
            $display("[RESP]  t=%0t status=0x%02h data=0x%02h",
                     $time, dut.hls_resp_dout[7:0], dut.hls_resp_dout[15:8]);
        end
    end

    integer timeout_counter = 0;

    initial begin
        rst_n = 1'b0;
        #200;
        @(posedge clk);
        rst_n = 1'b1;
        $display("[INFO] System Reset Released at %0t ps", $time);

        while ((gyro_z === 16'sd0 || temp_raw === 16'sd0) && timeout_counter < 500000) begin
            @(posedge clk);
            timeout_counter = timeout_counter + 1;
        end
        #200;
        @(posedge clk);

        $display("[PASS 1] Accel=(%0d, %0d, %0d) Gyro=(%0d, %0d, %0d) Temp=%0d at %0t ps",
                 accel_x, accel_y, accel_z, gyro_x, gyro_y, gyro_z, temp_raw, $time);

        if (accel_x != 16'sd1000 || accel_y != -16'sd500 || accel_z != 16'sd16384 ||
            gyro_x != 16'sd70 || gyro_y != -16'sd40 || gyro_z != 16'sd15 || temp_raw != 16'sd43) begin
            $display(">>> FAILURE: Pass 1 mismatch! <<<");
            $finish;
        end

        // Test mid-run reset behavior (config_rtl -reset all)
        rst_n = 1'b0;
        #100;
        @(posedge clk);
        $display("[RESET CHECK] During rst_n=0: Accel=(%0d, %0d, %0d) Gyro=(%0d, %0d, %0d) Temp=%0d",
                 accel_x, accel_y, accel_z, gyro_x, gyro_y, gyro_z, temp_raw);

        if (accel_x != 16'sd0 || accel_y != 16'sd0 || accel_z != 16'sd0 ||
            gyro_x != 16'sd0 || gyro_y != 16'sd0 || gyro_z != 16'sd0 || temp_raw != 16'sd0) begin
            $display(">>> FAILURE: Outputs did not clear to 0 on reset! <<<");
            $finish;
        end

        // Release reset and verify clean re-init + recovery
        rst_n = 1'b1;
        timeout_counter = 0;
        while ((gyro_z === 16'sd0 || temp_raw === 16'sd0) && timeout_counter < 500000) begin
            @(posedge clk);
            timeout_counter = timeout_counter + 1;
        end
        #200;
        @(posedge clk);

        $display("[PASS 2] After reset recovery: Accel=(%0d, %0d, %0d) Gyro=(%0d, %0d, %0d) Temp=%0d at %0t ps",
                 accel_x, accel_y, accel_z, gyro_x, gyro_y, gyro_z, temp_raw, $time);

        if (accel_x == 16'sd1000 && accel_y == -16'sd500 && accel_z == 16'sd16384 &&
            gyro_x == 16'sd70 && gyro_y == -16'sd40 && gyro_z == 16'sd15 && temp_raw == 16'sd43) begin
            $display(">>> SUCCESS: Full RTL + Reset All + Recovery 100%% VERIFIED! <<<");
        end else begin
            $display(">>> FAILURE: Post-reset recovery mismatch! <<<");
        end
        $finish;
    end

endmodule
