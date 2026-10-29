open_project -reset tof_synth_prj
set_top top_tof_iic
add_files VL53L1X_api.cpp
add_files VL53L1X_api.h
add_files VL53L1X_calibration.cpp
add_files VL53L1X_calibration.h
add_files vl53l1_platform.h
add_files vl53l1_types.h
add_files tof_iic.cpp
add_files tof_iic.h
open_solution "solution1" -flow_target vivado
set_part {xc7z020clg400-1}
create_clock -period 10 -name default
csynth_design
exit
