`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Module Name: top_bmp581_driver (in bmp581_driver.v)
// Description: Standalone subsystem integrating:
//              1. Vitis HLS BMP581 Core (top_bmp5_iic)
//              2. Command & Response FWFT Streaming FIFOs (u_cmd_fifo, u_resp_fifo)
//              3. Pure Verilog FIFO-to-I2C Manager (fifo_i2c_manager)
//              4. Dedicated Digilent VHDL I2C Master (i2c_master.vhd)
//              5. Tristate IOBUFs for SCL and SDA
//
// Ports:
//   - clk, rst_n
//   - pressure_raw, temp_raw, pressure_pa, temp_c, status
//   - scl, sda (inout)
//////////////////////////////////////////////////////////////////////////////////

module top_bmp581_driver #(
    parameter integer CLK_FREQ_HZ = 100_000_000,
    parameter integer I2C_BUS_HZ  = 100_000
)(
    (* X_INTERFACE_INFO = "xilinx.com:signal:clock:1.0 clk CLK",
       X_INTERFACE_PARAMETER = "ASSOCIATED_RESET rst_n" *)
    input  wire        clk,
    (* X_INTERFACE_INFO = "xilinx.com:signal:reset:1.0 rst_n RST",
       X_INTERFACE_PARAMETER = "POLARITY ACTIVE_LOW" *)
    input  wire        rst_n,

    // Calibrated sensor outputs from HLS core
    output wire [31:0] pressure_raw,
    output wire [31:0] temp_raw,
    output wire [31:0] pressure_pa,
    output wire [31:0] temp_c,
    output wire [7:0]  status,

    // Dedicated I2C physical bus
    inout  wire        scl,
    inout  wire        sda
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

    // --- Signals between Manager and Digilent i2c_master ---
    wire        i2c_ena;
    wire [6:0]  i2c_addr;
    wire        i2c_rw;
    wire [7:0]  i2c_data_wr;
    wire        i2c_busy;
    wire [7:0]  i2c_data_rd;
    wire        i2c_ack_error;

    wire [7:0] hls_status;
    reg  [7:0] status_reg;

    always @(posedge clk) begin
        if (!rst_n) begin
            status_reg <= 8'hFF;
        end else if (hls_status === 8'd0 || hls_status === 8'd254 || hls_status === 8'd255) begin
            status_reg <= hls_status;
        end
    end

    assign status = status_reg;

    // -------------------------------------------------------------------------
    // 1. Instantiate Vitis HLS BMP581 Core
    // -------------------------------------------------------------------------
    top_bmp5_iic u_hls_bmp5 (
        .ap_clk              (clk),
        .ap_rst              (hls_rst),
        .clk_freq_mhz        (clk_freq_mhz),
        .pressure_raw        (pressure_raw),
        .temp_raw            (temp_raw),
        .pressure_pa         (pressure_pa),
        .temp_q16            (temp_c),
        .status              (hls_status),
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
    // 4. Instantiate FIFO-to-I2C Manager
    // -------------------------------------------------------------------------
    fifo_i2c_manager #(
        .CLK_FREQ_HZ (CLK_FREQ_HZ)
    ) u_fifo_i2c_mgr (
        .clk             (clk),
        .rst_n           (rst_n),
        .cmd_fifo_dout   (mgr_cmd_dout),
        .cmd_fifo_empty  (cmd_fifo_empty),
        .cmd_fifo_rd_en  (mgr_cmd_rd_en),
        .resp_fifo_din   (mgr_resp_din),
        .resp_fifo_full  (resp_fifo_full),
        .resp_fifo_wr_en (mgr_resp_wr_en),
        .i2c_ena         (i2c_ena),
        .i2c_addr        (i2c_addr),
        .i2c_rw          (i2c_rw),
        .i2c_data_wr     (i2c_data_wr),
        .i2c_busy        (i2c_busy),
        .i2c_data_rd     (i2c_data_rd),
        .i2c_ack_error   (i2c_ack_error)
    );

    // -------------------------------------------------------------------------
    // 5. Instantiate Dedicated Digilent I2C Master (VHDL)
    // -------------------------------------------------------------------------
    wire scl_i, scl_o, scl_t;
    wire sda_i, sda_o, sda_t;

    IOBUF u_scl_iobuf (
        .I  (scl_o),
        .O  (scl_i),
        .T  (scl_t),
        .IO (scl)
    );

    IOBUF u_sda_iobuf (
        .I  (sda_o),
        .O  (sda_i),
        .T  (sda_t),
        .IO (sda)
    );

    i2c_master #(
        .input_clk (CLK_FREQ_HZ),
        .bus_clk   (I2C_BUS_HZ)
    ) u_i2c_master (
        .clk       (clk),
        .reset_n   (rst_n),
        .ena       (i2c_ena),
        .addr      (i2c_addr),
        .rw        (i2c_rw),
        .data_wr   (i2c_data_wr),
        .busy      (i2c_busy),
        .data_rd   (i2c_data_rd),
        .ack_error (i2c_ack_error),
        .sda_i     (sda_i),
        .sda_o     (sda_o),
        .sda_t     (sda_t),
        .scl_i     (scl_i),
        .scl_o     (scl_o),
        .scl_t     (scl_t)
    );

endmodule
