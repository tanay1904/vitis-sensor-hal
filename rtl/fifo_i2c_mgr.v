`timescale 1ns / 1ps
// ============================================================================
// Author: Tanay Patnaik (IIT Madras)
// Module: fifo_i2c_manager
// Project: Autonomous Zero-CPU Sensor Hub (Vitis-Sensor-HAL)
// Target: AMD Zynq-7000 / PYNQ-Z2
// Description: Autonomous 8-bit register address I2C FIFO bus manager with
//              multi-byte burst read/write support and 10ms watchdog
// ============================================================================

module fifo_i2c_manager #(
    parameter integer CLK_FREQ_HZ = 100_000_000 // System clock frequency in Hz
)(
    input  wire        clk,
    input  wire        rst_n,

    // --- Interface to Command FIFO (Pop) ---
    input  wire [31:0] cmd_fifo_dout,
    input  wire        cmd_fifo_empty,
    output reg         cmd_fifo_rd_en,

    // --- Interface to Response FIFO (Push) ---
    output reg  [15:0] resp_fifo_din,
    input  wire        resp_fifo_full,
    output reg         resp_fifo_wr_en,

    // --- Interface to i2c_master (i2c_master.vhd) ---
    output reg         i2c_ena,
    output reg  [6:0]  i2c_addr,
    output reg         i2c_rw,
    output reg  [7:0]  i2c_data_wr,
    input  wire        i2c_busy,
    input  wire [7:0]  i2c_data_rd,
    input  wire        i2c_ack_error
);

    // Unpack command fields from 32-bit FIFO word
    // [0]     = is_read
    // [4:1]   = len_m1 (burst length - 1: 0 => 1 byte, 5 => 6 bytes, max 16)
    // [14:8]  = dev_addr (7-bit I2C slave address)
    // [23:16] = reg_addr (starting register address)
    // [31:24] = wr_data (first data byte on write)
    wire       is_read  = cmd_fifo_dout[0];
    wire [3:0] len_m1   = cmd_fifo_dout[4:1];
    wire [6:0] dev_addr = cmd_fifo_dout[14:8];
    wire [7:0] reg_addr = cmd_fifo_dout[23:16];
    wire [7:0] wr_data  = cmd_fifo_dout[31:24];

    // Internal latches
    reg       latched_is_read;
    reg [6:0] latched_dev_addr;
    reg [7:0] latched_wr_data;
    reg [7:0] latched_rd_data;
    reg [7:0] latched_status;
    reg [4:0] rem_bytes;

    // Edge detector for i2c_busy
    reg  busy_prev;
    wire busy_rising  = (!busy_prev && i2c_busy);
    wire busy_falling = (busy_prev && !i2c_busy);

    // Watchdog Timeout (10ms): Prevents hardware lockup if I2C bus hangs
    localparam integer TIMEOUT_CYCLES = (CLK_FREQ_HZ / 100);
    reg [31:0] timeout_cnt;

    // Top-level FSM States
    localparam MGR_IDLE      = 2'd0;
    localparam MGR_FETCH     = 2'd1;
    localparam MGR_EXEC      = 2'd2;
    localparam MGR_PUSH_RESP = 2'd3;

    // Sub-phases inside MGR_EXEC
    localparam PH_REG_WAIT       = 3'd0; // Waiting for i2c_master to latch reg_addr
    localparam PH_DATA_WAIT_RISE = 3'd1; // Waiting for i2c_master to latch current data byte
    localparam PH_RD_WAIT_FALL   = 3'd2; // Waiting for intermediate read byte to complete
    localparam PH_WR_POP_NEXT    = 3'd3; // Popping next write byte from cmd_fifo
    localparam PH_WAIT_DONE      = 3'd4; // Waiting for final byte + STOP to complete

    reg [1:0] state;
    reg [2:0] phase;

    always @(posedge clk) begin
        if (!rst_n) begin
            state            <= MGR_IDLE;
            phase            <= PH_REG_WAIT;
            cmd_fifo_rd_en   <= 1'b0;
            resp_fifo_wr_en  <= 1'b0;
            resp_fifo_din    <= 16'h0000;
            i2c_ena          <= 1'b0;
            i2c_addr         <= 7'd0;
            i2c_rw           <= 1'b0;
            i2c_data_wr      <= 8'd0;
            latched_is_read  <= 1'b0;
            latched_dev_addr <= 7'd0;
            latched_wr_data  <= 8'd0;
            latched_rd_data  <= 8'd0;
            latched_status   <= 8'h00;
            rem_bytes        <= 5'd0;
            busy_prev        <= 1'b0;
            timeout_cnt      <= 32'd0;
        end else begin
            cmd_fifo_rd_en  <= 1'b0;
            resp_fifo_wr_en <= 1'b0;
            busy_prev       <= i2c_busy;

            case (state)
                // 1. Idle: Wait for incoming command and response FIFO space
                MGR_IDLE: begin
                    i2c_ena <= 1'b0;
                    if (!cmd_fifo_empty && !resp_fifo_full && !i2c_busy) begin
                        state <= MGR_FETCH;
                    end
                end

                // 2. Fetch: Latch command attributes and pop from FWFT FIFO
                MGR_FETCH: begin
                    cmd_fifo_rd_en   <= 1'b1;
                    latched_is_read  <= is_read;
                    latched_dev_addr <= dev_addr;
                    latched_wr_data  <= wr_data;
                    latched_status   <= 8'h00;
                    latched_rd_data  <= 8'h00;
                    rem_bytes        <= {1'b0, len_m1} + 5'd1;
                    timeout_cnt      <= 32'd0;

                    // Phase 0: Dev Addr + Reg Addr (Write)
                    i2c_addr    <= dev_addr;
                    i2c_rw      <= 1'b0;
                    i2c_data_wr <= reg_addr;
                    i2c_ena     <= 1'b1;
                    phase       <= PH_REG_WAIT;
                    state       <= MGR_EXEC;
                end

                // 3. Execute I2C Transaction (single or multi-byte burst)
                MGR_EXEC: begin
                    timeout_cnt <= timeout_cnt + 1'b1;

                    // Check for Watchdog timeout or NACK error (after Phase 0 starts)
                    if (timeout_cnt >= TIMEOUT_CYCLES) begin
                        latched_status <= 8'hFF;
                        i2c_ena        <= 1'b0;
                        state          <= MGR_PUSH_RESP;
                    end else if (i2c_ack_error && (phase != PH_REG_WAIT)) begin
                        latched_status <= 8'hFF;
                        i2c_ena        <= 1'b0;
                        if (!i2c_busy) begin
                            state <= MGR_PUSH_RESP;
                        end
                    end else begin
                        case (phase)
                            PH_REG_WAIT: begin
                                // Wait for i2c_master to latch reg_addr (busy rises)
                                if (busy_rising) begin
                                    i2c_addr    <= latched_dev_addr;
                                    i2c_rw      <= latched_is_read; // 1 = Repeated START + Read, 0 = Write
                                    i2c_data_wr <= latched_wr_data;
                                    i2c_ena     <= 1'b1;
                                    phase       <= PH_DATA_WAIT_RISE;
                                end
                            end

                            PH_DATA_WAIT_RISE: begin
                                // Wait for i2c_master to latch current data byte
                                if (busy_rising) begin
                                    timeout_cnt <= 32'd0; // Reset watchdog per byte in burst
                                    if (rem_bytes == 5'd1) begin
                                        // Last byte in burst: drop ena so master sends NACK (on read) + STOP
                                        i2c_ena <= 1'b0;
                                        phase   <= PH_WAIT_DONE;
                                    end else begin
                                        // More bytes follow: keep ena high
                                        i2c_ena   <= 1'b1;
                                        rem_bytes <= rem_bytes - 5'd1;
                                        if (latched_is_read) begin
                                            phase <= PH_RD_WAIT_FALL;
                                        end else begin
                                            phase <= PH_WR_POP_NEXT;
                                        end
                                    end
                                end
                            end

                            PH_RD_WAIT_FALL: begin
                                // Wait for intermediate read byte to finish (busy falls briefly in mstr_ack)
                                if (busy_falling) begin
                                    if (!resp_fifo_full) begin
                                        resp_fifo_din   <= {i2c_data_rd, (i2c_ack_error ? 8'hFF : 8'h00)};
                                        resp_fifo_wr_en <= 1'b1;
                                    end
                                    phase <= PH_DATA_WAIT_RISE;
                                end
                            end

                            PH_WR_POP_NEXT: begin
                                // Pop next write data byte from cmd_fifo while current byte shifts out
                                if (!cmd_fifo_empty) begin
                                    cmd_fifo_rd_en <= 1'b1;
                                    i2c_data_wr    <= wr_data;
                                    phase          <= PH_DATA_WAIT_RISE;
                                end
                            end

                            PH_WAIT_DONE: begin
                                // Wait for final byte + STOP to complete
                                i2c_ena <= 1'b0;
                                if (busy_falling) begin
                                    if (i2c_ack_error) begin
                                        latched_status <= 8'hFF;
                                    end else begin
                                        latched_status  <= 8'h00;
                                        latched_rd_data <= latched_is_read ? i2c_data_rd : 8'h00;
                                    end
                                    state <= MGR_PUSH_RESP;
                                end
                            end

                            default: begin
                                state <= MGR_IDLE;
                            end
                        endcase
                    end
                end

                // 4. Push final response to HLS resp_fifo
                MGR_PUSH_RESP: begin
                    if (!resp_fifo_full) begin
                        resp_fifo_din   <= {latched_rd_data, latched_status};
                        resp_fifo_wr_en <= 1'b1;
                        state           <= MGR_IDLE;
                    end
                end

                default: begin
                    state <= MGR_IDLE;
                end
            endcase
        end
    end

endmodule
