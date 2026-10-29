open_project -reset pmw3901_synth_prj
set_top top_pmw3901_spi
add_files pmw3901_spi.cpp
add_files pmw3901_spi.h
open_solution "solution1" -flow_target vivado
set_part {xc7z020clg400-1}
create_clock -period 10 -name default
csynth_design
exit
