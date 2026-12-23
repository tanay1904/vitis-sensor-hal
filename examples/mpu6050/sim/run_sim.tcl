# Vivado Behavioral Simulation Script for vitis-sensor-hal MPU-6050 Testbench
# Run with: vivado -mode batch -source run_sim.tcl

set proj_dir [file normalize "."]
create_project -force sim_mpu6050 ./sim_mpu6050 -part xc7z020clg400-1
set_property source_mgmt_mode None [current_project]

# Add HDL Sources
add_files -fileset sim_1 -norecurse ../../../rtl/fwft_fifo.v
add_files -fileset sim_1 -norecurse ../../../rtl/fifo_i2c_mgr.v
add_files -fileset sim_1 -norecurse ../../../rtl/i2c_master.vhd
add_files -fileset sim_1 -norecurse [glob ../syn_verilog/*.v]
add_files -fileset sim_1 -norecurse ../mpu6050_driver.v
add_files -fileset sim_1 -norecurse ./tb_mpu6050_driver.v

set_property top tb_mpu6050_driver [get_filesets sim_1]
set_property top_lib xil_defaultlib [get_filesets sim_1]
set_property -name {xsim.simulate.runtime} -value {10000us} -objects [get_filesets sim_1]

# Launch Simulation
launch_simulation -simset sim_1 -mode behavioral
puts "Simulation completed successfully!"
exit
