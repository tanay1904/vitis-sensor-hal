open_project -reset bmp5_synth_prj
set_top top_bmp5_iic
add_files bmp5.cpp
add_files bmp5.h
add_files bmp5_defs.h
add_files bmp5_iic.cpp
add_files bmp5_iic.h
open_solution "solution1" -flow_target vivado
set_part {xc7z020clg400-1}
create_clock -period 10 -name default
csynth_design
exit
