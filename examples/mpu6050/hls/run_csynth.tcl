open_project MPU6050
set_top top_mpu6050_iic
add_files MPU6050/inv_mpu.c -cflags "-DMPU6050"
add_files MPU6050/inv_mpu.h
add_files MPU6050/log.h
add_files MPU6050/mpu6050_iic.cpp
add_files MPU6050/mpu6050_iic.h
open_solution "solution1" -flow_target vivado
set_part {xc7z020clg400-1}
create_clock -period 10 -name default
config_rtl -reset all
config_export -format ip_catalog -output C:/Users/tanay/ip_repo/top_mpu6050_iic.zip -rtl verilog
csynth_design
export_design -rtl verilog -format ip_catalog -output C:/Users/tanay/ip_repo/top_mpu6050_iic.zip
exit
