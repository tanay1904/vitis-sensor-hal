# Vivado Behavioral Simulation Script for vitis-sensor-hal MPU-6050 Testbench
# Run with: vivado -mode batch -source run_sim.tcl

set proj_dir [file normalize "."]
create_project -force sim_mpu6050 ./sim_mpu6050 -part xc7z020clg400-1

# Add HDL Sources
add_files -norecurse [glob ../../../rtl/*.v]
add_files -norecurse [glob ../../../rtl/*.vhd]
add_files -norecurse ../mpu6050_subsystem_top.v
add_files -fileset sim_1 -norecurse ./tb_mpu6050_driver.v

set_property top tb_mpu6050_driver [get_filesets sim_1]
set_property top_lib xil_defaultlib [get_filesets sim_1]

# Launch Simulation
launch_simulation -simset sim_1 -mode behavioral
run 500 us
puts "Simulation completed successfully!"
