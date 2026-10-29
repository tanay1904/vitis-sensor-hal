// ==============================================================
// Vitis HLS - High-Level Synthesis from C, C++ and OpenCL v2020.2 (64-bit)
// Copyright 1986-2020 Xilinx, Inc. All Rights Reserved.
// ==============================================================
`timescale 1 ns / 1 ps
module top_tof_iic_VL53L1X_SensorInit_1_VL51L1X_DEFAULT_CONFIGURATION_rom (
addr0, ce0, q0, clk);

parameter DWIDTH = 8;
parameter AWIDTH = 7;
parameter MEM_SIZE = 91;

input[AWIDTH-1:0] addr0;
input ce0;
output reg[DWIDTH-1:0] q0;
input clk;

reg [DWIDTH-1:0] ram[0:MEM_SIZE-1];

initial begin
    $readmemh("./top_tof_iic_VL53L1X_SensorInit_1_VL51L1X_DEFAULT_CONFIGURATION_rom.dat", ram);
end



always @(posedge clk)  
begin 
    if (ce0) 
    begin
        q0 <= ram[addr0];
    end
end



endmodule

`timescale 1 ns / 1 ps
module top_tof_iic_VL53L1X_SensorInit_1_VL51L1X_DEFAULT_CONFIGURATION(
    reset,
    clk,
    address0,
    ce0,
    q0);

parameter DataWidth = 32'd8;
parameter AddressRange = 32'd91;
parameter AddressWidth = 32'd7;
input reset;
input clk;
input[AddressWidth - 1:0] address0;
input ce0;
output[DataWidth - 1:0] q0;



top_tof_iic_VL53L1X_SensorInit_1_VL51L1X_DEFAULT_CONFIGURATION_rom top_tof_iic_VL53L1X_SensorInit_1_VL51L1X_DEFAULT_CONFIGURATION_rom_U(
    .clk( clk ),
    .addr0( address0 ),
    .ce0( ce0 ),
    .q0( q0 ));

endmodule

