`timescale 1ns / 1ps
// ============================================================================
// Author: Tanay Patnaik (IIT Madras)
// Module: vitis_sensor_bridge_top
// Project: Autonomous Zero-CPU Sensor Hub (Vitis-Sensor-HAL)
// Target: AMD Zynq-7000 / PYNQ-Z2
// Description: Autonomous top-level hardware bridge for Vitis HLS sensor cores
// ============================================================================
//////////////////////////////////////////////////////////////////////////////////
// Module Name: vitis_sensor_bridge_top
// Description: Autonomous hardware bridge connecting any Vitis HLS Sensor Core
//              to physical open-drain I2C pins via streaming FIFOs.
//
// Ports:
//   - clk, rst_n
//   - HLS ap_fifo Command Interface (cmd_fifo_dout, cmd_fifo_empty_n, cmd_fifo_read)
//   - HLS ap_fifo Response Interface (resp_fifo_din, resp_fifo_full_n, resp_fifo_write)
//   - Physical I2C inout wires: scl, sda
//////////////////////////////////////////////////////////////////////////////////

module vitis_sensor_bridge_top #(
    parameter integer CLK_FREQ_HZ      = 100_000_000,
    parameter integer I2C_BUS_HZ       = 100_000,
    parameter integer DEFAULT_PIN_SWAP = 0 // 1: Swap SCL/SDA pins (e.g. for PYNQ-Z2 custom wiring); 0: standard
)(
    input  wire        clk,
    input  wire        rst_n,

    // --- Command Streaming Interface (from HLS Core) ---
    input  wire [31:0] hls_cmd_din,
    input  wire        hls_cmd_wr_en,
    output wire        hls_cmd_full_n,

    // --- Response Streaming Interface (to HLS Core) ---
    output wire [15:0] hls_resp_dout,
    input  wire        hls_resp_rd_en,
    output wire        hls_resp_empty_n,

    // --- Physical I2C Pins ---
    inout  wire        scl,
    inout  wire        sda
);

    // Command FIFO wires
    wire [31:0] cmd_fifo_dout;
    wire        cmd_fifo_empty;
    wire        cmd_fifo_full;
    wire        cmd_fifo_rd_en;
    assign hls_cmd_full_n = !cmd_fifo_full;

    // Response FIFO wires
    wire [15:0] resp_fifo_din;
    wire        resp_fifo_wr_en;
    wire        resp_fifo_empty;
    wire        resp_fifo_full;
    assign hls_resp_empty_n = !resp_fifo_empty;

    // Command FIFO (FWFT, depth 16)
    fwft_fifo #(
        .DATA_WIDTH(32),
        .DEPTH(16)
    ) u_cmd_fifo (
        .clk(clk),
        .rst_n(rst_n),
        .din(hls_cmd_din),
        .wr_en(hls_cmd_wr_en),
        .full(cmd_fifo_full),
        .dout(cmd_fifo_dout),
        .rd_en(cmd_fifo_rd_en),
        .empty(cmd_fifo_empty)
    );

    // Response FIFO (FWFT, depth 16)
    fwft_fifo #(
        .DATA_WIDTH(16),
        .DEPTH(16)
    ) u_resp_fifo (
        .clk(clk),
        .rst_n(rst_n),
        .din(resp_fifo_din),
        .wr_en(resp_fifo_wr_en),
        .full(resp_fifo_full),
        .dout(hls_resp_dout),
        .rd_en(hls_resp_rd_en),
        .empty(resp_fifo_empty)
    );

    // Interconnect wires between Manager and I2C Master
    wire       i2c_ena;
    wire [6:0] i2c_addr;
    wire       i2c_rw;
    wire [7:0] i2c_data_wr;
    wire       i2c_busy;
    wire [7:0] i2c_data_rd;
    wire       i2c_ack_error;

    // FIFO to I2C Manager
    fifo_i2c_manager #(
        .CLK_FREQ_HZ(CLK_FREQ_HZ)
    ) u_mgr (
        .clk(clk),
        .rst_n(rst_n),
        .cmd_fifo_dout(cmd_fifo_dout),
        .cmd_fifo_empty(cmd_fifo_empty),
        .cmd_fifo_rd_en(cmd_fifo_rd_en),
        .resp_fifo_din(resp_fifo_din),
        .resp_fifo_full(resp_fifo_full),
        .resp_fifo_wr_en(resp_fifo_wr_en),
        .i2c_ena(i2c_ena),
        .i2c_addr(i2c_addr),
        .i2c_rw(i2c_rw),
        .i2c_data_wr(i2c_data_wr),
        .i2c_busy(i2c_busy),
        .i2c_data_rd(i2c_data_rd),
        .i2c_ack_error(i2c_ack_error)
    );

    // Physical I2C Master signals
    wire sda_i, sda_o, sda_t;
    wire scl_i, scl_o, scl_t;

    i2c_master #(
        .input_clk(CLK_FREQ_HZ),
        .bus_clk(I2C_BUS_HZ)
    ) u_master (
        .clk(clk),
        .reset_n(rst_n),
        .ena(i2c_ena),
        .addr(i2c_addr),
        .rw(i2c_rw),
        .data_wr(i2c_data_wr),
        .busy(i2c_busy),
        .data_rd(i2c_data_rd),
        .ack_error(i2c_ack_error),
        .sda_i(sda_i),
        .sda_o(sda_o),
        .sda_t(sda_t),
        .scl_i(scl_i),
        .scl_o(scl_o),
        .scl_t(scl_t)
    );

    // Dynamic / Parameterized Pin Multiplexing (Standard vs Swapped)
    wire scl_t_eff = (DEFAULT_PIN_SWAP == 1) ? sda_t : scl_t;
    wire scl_o_eff = (DEFAULT_PIN_SWAP == 1) ? sda_o : scl_o;
    wire sda_t_eff = (DEFAULT_PIN_SWAP == 1) ? scl_t : sda_t;
    wire sda_o_eff = (DEFAULT_PIN_SWAP == 1) ? scl_o : sda_o;

    wire scl_in_raw;
    wire sda_in_raw;

    assign scl_i = (DEFAULT_PIN_SWAP == 1) ? sda_in_raw : scl_in_raw;
    assign sda_i = (DEFAULT_PIN_SWAP == 1) ? scl_in_raw : sda_in_raw;

    // Physical Xilinx IOBUF primitives
    IOBUF u_iobuf_scl (
        .O(scl_in_raw),
        .IO(scl),
        .I(scl_o_eff),
        .T(scl_t_eff)
    );

    IOBUF u_iobuf_sda (
        .O(sda_in_raw),
        .IO(sda),
        .I(sda_o_eff),
        .T(sda_t_eff)
    );

endmodule
