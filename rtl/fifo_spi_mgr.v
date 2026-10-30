`timescale 1ns / 1ps
// ============================================================================
// Author: Tanay Patnaik (IIT Madras)
// Module: fifo_spi_manager
// Project: Autonomous Zero-CPU Sensor Hub (Vitis-Sensor-HAL)
// Target: AMD Zynq-7000 / PYNQ-Z2
// Description: Autonomous SPI FIFO bus manager with 10ms hardware watchdog and PMW3901 timing
// ============================================================================
//////////////////////////////////////////////////////////////////////////////////
// Module Name: fifo_spi_manager (in fifo_spi_mgr.v)
// Description: Bridges HLS streaming FIFOs (cmd_fifo, resp_fifo) to Scott Larson's
//              spi_master (spi_master.vhd) while strictly enforcing PMW3901
//              timing requirements:
//              - tSWW  = 45 us CS inactive delay between writes
//              - tSRAD = 35 us CS-held delay between read address and data byte
//              - tSRR  = 20 us CS inactive delay between reads
//              - Mode 0 SPI (CPOL=0, CPHA=0)
//
// Command FIFO Format (32-bit):
//   [0]     : is_read  (0 = Write, 1 = Read)
//   [15:1]  : reserved
//   [23:16] : reg_addr (8-bit PMW3901 register address)
//   [31:24] : wr_data  (8-bit data byte to write)
//
// Response FIFO Format (16-bit):
//   [7:0]   : status   (8'h00 = OK, 8'hFF = Timeout/Error)
//   [15:8]  : rd_data  (8-bit data byte read from sensor)
//////////////////////////////////////////////////////////////////////////////////

module fifo_spi_manager #(
    parameter integer CLK_FREQ_HZ = 100_000_000, // System clock frequency in Hz
    parameter integer SPI_SCLK_HZ = 2_000_000,   // SPI clock frequency in Hz (default 2 MHz)
    parameter integer SIM_FAST    = 0           // 1 for fast simulation delays
)(
    input  wire        clk,
    input  wire        rst_n,

    // --- Command FIFO Interface (Pop) ---
    input  wire [31:0] cmd_fifo_dout,
    input  wire        cmd_fifo_empty,
    output reg         cmd_fifo_rd_en,

    // --- Response FIFO Interface (Push) ---
    output reg  [15:0] resp_fifo_din,
    input  wire        resp_fifo_full,
    output reg         resp_fifo_wr_en,

    // --- Interface to spi_master.vhd ---
    output reg         spi_enable,
    output wire        spi_cpol,
    output wire        spi_cpha,
    output wire        spi_cont,
    output wire [31:0] spi_clk_div,
    output wire [31:0] spi_addr,
    output reg  [7:0]  spi_tx_data,
    input  wire        spi_busy,
    input  wire [7:0]  spi_rx_data,

    // --- Physical Chip Select Pin to PMW3901 ---
    output reg         cs_n
);

    // Static SPI Configuration
    assign spi_cpol    = 1'b0; // Mode 0: CPOL = 0
    assign spi_cpha    = 1'b0; // Mode 0: CPHA = 0
    assign spi_cont    = 1'b0; // Byte-by-byte with explicit manager CS control
    assign spi_addr    = 32'd0; // Slave 0

    // Clock divider: clk cycles per 1/2 period of sclk
    localparam integer CALC_CLK_DIV = CLK_FREQ_HZ / (2 * SPI_SCLK_HZ);
    assign spi_clk_div = (CALC_CLK_DIV > 0) ? CALC_CLK_DIV : 32'd1;

    // Timing Delays in clock cycles
    // tSWW  = 45 us (Write-to-write / write-to-read inter-command CS inactive delay)
    // tSRAD = 35 us (Read address-to-data in-transaction CS held delay)
    // tSRR  = 20 us (Read-to-read / read-to-write inter-command CS inactive delay)
    localparam integer CYCLES_1US   = CLK_FREQ_HZ / 1_000_000;
    localparam integer T_SWW_CYCLES = SIM_FAST ? 10 : (45 * CYCLES_1US);
    localparam integer T_SRAD_CYCLES= SIM_FAST ? 10 : (35 * CYCLES_1US);
    localparam integer T_SRR_CYCLES = SIM_FAST ? 10 : (20 * CYCLES_1US);

    // Watchdog Timeout (10ms)
    localparam integer TIMEOUT_CYCLES = CLK_FREQ_HZ / 100;
    reg [31:0] timeout_cnt;

    // Command unpacking
    wire       is_read  = cmd_fifo_dout[0];
    wire [7:0] reg_addr = cmd_fifo_dout[23:16];
    wire [7:0] wr_data  = cmd_fifo_dout[31:24];

    // Latched command parameters
    reg       latched_is_read;
    reg [7:0] latched_reg_addr;
    reg [7:0] latched_wr_data;
    reg [7:0] latched_rd_data;
    reg [7:0] latched_status;

    // Timer counter
    reg [31:0] timer_cnt;

    // Edge detector for spi_busy
    reg spi_busy_d1;
    always @(posedge clk) begin
        if (!rst_n)
            spi_busy_d1 <= 1'b0;
        else
            spi_busy_d1 <= spi_busy;
    end
    wire spi_busy_falling = (spi_busy_d1 && !spi_busy);
    wire spi_busy_rising  = (!spi_busy_d1 && spi_busy);

    // Track whether SPI transaction actually started
    reg spi_started;

    // FSM States
    localparam ST_IDLE          = 4'd0;
    localparam ST_FETCH         = 4'd1;
    localparam ST_START_TX      = 4'd2;
    localparam ST_WAIT_TX_ADDR  = 4'd3;
    localparam ST_WAIT_TSRAD    = 4'd4;
    localparam ST_START_RX      = 4'd5;
    localparam ST_WAIT_RX_DATA  = 4'd6;
    localparam ST_START_TX_DATA = 4'd7;
    localparam ST_WAIT_TX_DATA  = 4'd8;
    localparam ST_WAIT_INACTIVE = 4'd9;
    localparam ST_PUSH_RESP     = 4'd10;

    reg [3:0] state;

    always @(posedge clk) begin
        if (!rst_n) begin
            state           <= ST_IDLE;
            cs_n            <= 1'b1; // CS inactive high
            spi_enable      <= 1'b0;
            spi_tx_data     <= 8'h00;
            cmd_fifo_rd_en  <= 1'b0;
            resp_fifo_wr_en <= 1'b0;
            resp_fifo_din   <= 16'h0000;
            latched_is_read <= 1'b0;
            latched_reg_addr<= 8'h00;
            latched_wr_data <= 8'h00;
            latched_rd_data <= 8'h00;
            latched_status  <= 8'h00;
            timer_cnt       <= 32'd0;
            timeout_cnt     <= 32'd0;
            spi_started     <= 1'b0;
        end else begin
            // Default strobe resets
            cmd_fifo_rd_en  <= 1'b0;
            resp_fifo_wr_en <= 1'b0;
            spi_enable      <= 1'b0;

            case (state)
                ST_IDLE: begin
                    cs_n        <= 1'b1; // CS high
                    timeout_cnt <= 32'd0;
                    spi_started <= 1'b0;
                    if (!cmd_fifo_empty) begin
                        latched_is_read  <= is_read;
                        latched_reg_addr <= reg_addr;
                        latched_wr_data  <= wr_data;
                        cmd_fifo_rd_en   <= 1'b1; // Pop command from FIFO
                        state            <= ST_FETCH;
                    end
                end

                ST_FETCH: begin
                    // One clock cycle delay to allow FWFT FIFO pointer update
                    state <= ST_START_TX;
                end

                ST_START_TX: begin
                    cs_n <= 1'b0; // Assert CS active low
                    if (latched_is_read) begin
                        // Read command: Address with MSB = 0 (reg & 0x7F)
                        spi_tx_data <= latched_reg_addr & 8'h7F;
                    end else begin
                        // Write command: Address with MSB = 1 (reg | 0x80)
                        spi_tx_data <= latched_reg_addr | 8'h80;
                    end
                    spi_enable  <= 1'b1;
                    spi_started <= 1'b0;
                    state       <= ST_WAIT_TX_ADDR;
                end

                ST_WAIT_TX_ADDR: begin
                    if (spi_busy_rising)
                        spi_started <= 1'b1;

                    timeout_cnt <= timeout_cnt + 1;
                    if (timeout_cnt >= TIMEOUT_CYCLES) begin
                        // Watchdog timeout error
                        latched_status <= 8'hFF;
                        cs_n           <= 1'b1;
                        state          <= ST_PUSH_RESP;
                    end else if (spi_started && spi_busy_falling) begin
                        // Address byte transmission complete
                        timeout_cnt <= 32'd0;
                        if (latched_is_read) begin
                            // Dwell for tSRAD (35 us) with CS held low
                            timer_cnt <= 32'd0;
                            state     <= ST_WAIT_TSRAD;
                        end else begin
                            // Transmit write data byte
                            state     <= ST_START_TX_DATA;
                        end
                    end
                end

                ST_WAIT_TSRAD: begin
                    // Hold CS low and wait for internal sensor pipeline delay
                    timer_cnt <= timer_cnt + 1;
                    if (timer_cnt >= T_SRAD_CYCLES) begin
                        state <= ST_START_RX;
                    end
                end

                ST_START_RX: begin
                    spi_tx_data <= 8'h00; // Dummy transmit byte to clock in MISO
                    spi_enable  <= 1'b1;
                    spi_started <= 1'b0;
                    state       <= ST_WAIT_RX_DATA;
                end

                ST_WAIT_RX_DATA: begin
                    if (spi_busy_rising)
                        spi_started <= 1'b1;

                    timeout_cnt <= timeout_cnt + 1;
                    if (timeout_cnt >= TIMEOUT_CYCLES) begin
                        latched_status <= 8'hFF;
                        cs_n           <= 1'b1;
                        state          <= ST_PUSH_RESP;
                    end else if (spi_started && spi_busy_falling) begin
                        latched_rd_data <= spi_rx_data; // Capture received byte
                        latched_status  <= 8'h00;       // OK
                        cs_n            <= 1'b1;        // Deassert CS
                        timer_cnt       <= 32'd0;
                        state           <= ST_WAIT_INACTIVE;
                    end
                end

                ST_START_TX_DATA: begin
                    spi_tx_data <= latched_wr_data; // Data byte to write
                    spi_enable  <= 1'b1;
                    spi_started <= 1'b0;
                    state       <= ST_WAIT_TX_DATA;
                end

                ST_WAIT_TX_DATA: begin
                    if (spi_busy_rising)
                        spi_started <= 1'b1;

                    timeout_cnt <= timeout_cnt + 1;
                    if (timeout_cnt >= TIMEOUT_CYCLES) begin
                        latched_status <= 8'hFF;
                        cs_n           <= 1'b1;
                        state          <= ST_PUSH_RESP;
                    end else if (spi_started && spi_busy_falling) begin
                        latched_rd_data <= 8'h00;
                        latched_status  <= 8'h00; // OK
                        cs_n            <= 1'b1;  // Deassert CS
                        timer_cnt       <= 32'd0;
                        state           <= ST_WAIT_INACTIVE;
                    end
                end

                ST_WAIT_INACTIVE: begin
                    // Inter-command CS inactive delay (tSWW for write, tSRR for read)
                    timer_cnt <= timer_cnt + 1;
                    if (latched_is_read && timer_cnt >= T_SRR_CYCLES) begin
                        state <= ST_PUSH_RESP;
                    end else if (!latched_is_read && timer_cnt >= T_SWW_CYCLES) begin
                        state <= ST_PUSH_RESP;
                    end
                end

                ST_PUSH_RESP: begin
                    if (!resp_fifo_full) begin
                        resp_fifo_din   <= {latched_rd_data, latched_status};
                        resp_fifo_wr_en <= 1'b1;
                        state           <= ST_IDLE;
                    end
                end

                default: state <= ST_IDLE;
            endcase
        end
    end

endmodule
