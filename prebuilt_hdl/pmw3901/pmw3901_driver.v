`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Module Name: pmw3901_driver (in pmw3901_driver.v)
// Description: Standalone Optical Flow Subsystem integrating:
//              1. Vitis HLS PMW3901 Core (top_pmw3901_spi)
//                 - 4-phase bootloader (59-reg Part 1 + 14-reg Part 2 tables)
//                 - Motion register readout (delta X/Y, SQUAL)
//                 - Physical Q-format accumulator: sfix25_En16 (matching Attitude_Altitude1)
//              2. Command & Response FWFT Streaming FIFOs (u_cmd_fifo, u_resp_fifo)
//              3. Pure Verilog FIFO-to-SPI Manager (fifo_spi_manager)
//                 - Strictly enforces PixArt timing: tSWW (45us), tSRAD (35us), tSRR (20us)
//              4. Scott Larson Digi-Key eewiki SPI Master (spi_master.vhd)
//                 - Pure non-AXI RTL, Mode 0 SPI
//
// Ports:
//   - clk, rst_n
//   - pos_x [24:0], pos_y [24:0] (sfix25_En16 displacement in meters)
//   - delta_x [15:0], delta_y [15:0] (raw pixel counts)
//   - squal [7:0], status [7:0]
//   - Physical SPI: spi_sclk, spi_mosi, spi_miso, spi_cs_n
//////////////////////////////////////////////////////////////////////////////////

module pmw3901_driver #(
    parameter integer CLK_FREQ_HZ = 100_000_000, // System clock frequency in Hz
    parameter integer SPI_SCLK_HZ = 2_000_000,   // SPI clock frequency in Hz (2 MHz default)
    parameter integer SIM_FAST    = 0            // 1 for fast simulation delays
)(
    (* X_INTERFACE_INFO = "xilinx.com:signal:clock:1.0 clk CLK",
       X_INTERFACE_PARAMETER = "ASSOCIATED_RESET rst_n" *)
    input  wire        clk,
    (* X_INTERFACE_INFO = "xilinx.com:signal:reset:1.0 rst_n RST",
       X_INTERFACE_PARAMETER = "POLARITY ACTIVE_LOW" *)
    input  wire        rst_n,

    // --- Calibrated Sensor Outputs (matching Attitude_Altitude1) ---
    // Position: sfix25_En16 (meters, range +-256m, resolution ~15.25 um)
    output wire [24:0] pos_x,
    output wire [24:0] pos_y,
    // Raw Pixel Deltas
    output wire [15:0] delta_x,
    output wire [15:0] delta_y,
    // Surface Quality (0-255)
    output wire [7:0]  squal,
    // Subsystem Status (8'h00 = OK / Valid, non-zero = Initializing / Error)
    output wire [7:0]  status,

    // --- Physical 4-wire SPI Bus to PMW3901 ---
    output wire        spi_sclk,
    output wire        spi_mosi,
    input  wire        spi_miso,
    output wire        spi_cs_n
);

    wire [9:0] clk_freq_mhz = CLK_FREQ_HZ / 1_000_000;
    wire       hls_rst      = ~rst_n;

    // --- Signals between HLS Core and Command FIFO ---
    wire [31:0] hls_cmd_din;
    wire        hls_cmd_wr;
    wire        cmd_fifo_full;

    // --- Signals between Command FIFO and Manager ---
    wire [31:0] mgr_cmd_dout;
    wire        mgr_cmd_rd_en;
    wire        cmd_fifo_empty;

    // --- Signals between Manager and Response FIFO ---
    wire [15:0] mgr_resp_din;
    wire        mgr_resp_wr_en;
    wire        resp_fifo_full;

    // --- Signals between Response FIFO and HLS Core ---
    wire [15:0] hls_resp_dout;
    wire        hls_resp_rd;
    wire        resp_fifo_empty;

    // --- Signals between Manager and spi_master.vhd ---
    wire        spi_enable;
    wire        spi_cpol;
    wire        spi_cpha;
    wire        spi_cont;
    wire [31:0] mgr_spi_clk_div;
    wire [31:0] mgr_spi_addr;
    wire [7:0]  spi_tx_data;
    wire        spi_busy;
    wire [7:0]  spi_rx_data;
    wire [0:0]  unused_ss_n;

    // Mixed-language VHDL integer mapping
    integer spi_clk_div_int;
    integer spi_addr_int;
    always @(*) begin
        spi_clk_div_int = mgr_spi_clk_div;
        spi_addr_int    = mgr_spi_addr;
    end

    // -------------------------------------------------------------------------
    // 1. Instantiate Vitis HLS PMW3901 Core
    // -------------------------------------------------------------------------
    top_pmw3901_spi u_hls_pmw3901 (
        .ap_clk              (clk),
        .ap_rst              (hls_rst),
        .clk_freq_mhz        (clk_freq_mhz),
        .pos_x               (pos_x),
        .pos_y               (pos_y),
        .delta_x             (delta_x),
        .delta_y             (delta_y),
        .squal               (squal),
        .status              (status),
        .cmd_fifo_1_din      (hls_cmd_din),
        .cmd_fifo_1_full_n   (~cmd_fifo_full),
        .cmd_fifo_1_write    (hls_cmd_wr),
        .resp_fifo_1_dout    (hls_resp_dout),
        .resp_fifo_1_empty_n (~resp_fifo_empty),
        .resp_fifo_1_read    (hls_resp_rd)
    );

    // -------------------------------------------------------------------------
    // 2. Command FIFO (32-bit FWFT)
    // -------------------------------------------------------------------------
    mpu_fwft_fifo #(
        .DATA_WIDTH (32),
        .DEPTH      (16)
    ) u_cmd_fifo (
        .clk   (clk),
        .rst_n (rst_n),
        .din   (hls_cmd_din),
        .wr_en (hls_cmd_wr),
        .full  (cmd_fifo_full),
        .dout  (mgr_cmd_dout),
        .rd_en (mgr_cmd_rd_en),
        .empty (cmd_fifo_empty)
    );

    // -------------------------------------------------------------------------
    // 3. Response FIFO (16-bit FWFT)
    // -------------------------------------------------------------------------
    mpu_fwft_fifo #(
        .DATA_WIDTH (16),
        .DEPTH      (16)
    ) u_resp_fifo (
        .clk   (clk),
        .rst_n (rst_n),
        .din   (mgr_resp_din),
        .wr_en (mgr_resp_wr_en),
        .full  (resp_fifo_full),
        .dout  (hls_resp_dout),
        .rd_en (hls_resp_rd),
        .empty (resp_fifo_empty)
    );

    // -------------------------------------------------------------------------
    // 4. Instantiate FIFO-to-SPI Manager
    // -------------------------------------------------------------------------
    fifo_spi_manager #(
        .CLK_FREQ_HZ (CLK_FREQ_HZ),
        .SPI_SCLK_HZ (SPI_SCLK_HZ),
        .SIM_FAST    (SIM_FAST)
    ) u_fifo_spi_mgr (
        .clk             (clk),
        .rst_n           (rst_n),
        .cmd_fifo_dout   (mgr_cmd_dout),
        .cmd_fifo_empty  (cmd_fifo_empty),
        .cmd_fifo_rd_en  (mgr_cmd_rd_en),
        .resp_fifo_din   (mgr_resp_din),
        .resp_fifo_full  (resp_fifo_full),
        .resp_fifo_wr_en (mgr_resp_wr_en),
        .spi_enable      (spi_enable),
        .spi_cpol        (spi_cpol),
        .spi_cpha        (spi_cpha),
        .spi_cont        (spi_cont),
        .spi_clk_div     (mgr_spi_clk_div),
        .spi_addr        (mgr_spi_addr),
        .spi_tx_data     (spi_tx_data),
        .spi_busy        (spi_busy),
        .spi_rx_data     (spi_rx_data),
        .cs_n            (spi_cs_n)
    );

    // -------------------------------------------------------------------------
    // 5. Instantiate Digi-Key Scott Larson SPI Master (VHDL)
    // -------------------------------------------------------------------------
    spi_master #(
        .slaves  (1),
        .d_width (8)
    ) u_spi_master (
        .clock   (clk),
        .reset_n (rst_n),
        .enable  (spi_enable),
        .cpol    (spi_cpol),
        .cpha    (spi_cpha),
        .cont    (spi_cont),
        .clk_div (spi_clk_div_int),
        .addr    (spi_addr_int),
        .tx_data (spi_tx_data),
        .miso    (spi_miso),
        .sclk    (spi_sclk),
        .ss_n    (unused_ss_n),
        .mosi    (spi_mosi),
        .busy    (spi_busy),
        .rx_data (spi_rx_data)
    );

endmodule
