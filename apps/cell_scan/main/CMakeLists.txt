set(repo ${CMAKE_CURRENT_LIST_DIR}/../../..)

# The console (app_main.c, on apps/lab_shell.c), the scan (scan.c) and the cell search (pss.c, sss.c, synth.c and
# sib1.c: plain C, also built on the PC).
idf_component_register(SRCS "app_main.c" "scan.c" "pss.c" "sss.c" "synth.c" "sib1.c" "ui.c" "ui_gfx.c" "../../lab_shell.c"
                       INCLUDE_DIRS "." "../.."
                       REQUIRES esp_sdr sdr_os lte_phy board_xtal esp_timer esp_partition app_update esp_lcd esp_driver_spi esp_driver_gpio)
# lte_phy_internal.h (the PHY worker's start) is not in lte_phy's public include folder.
target_include_directories(${COMPONENT_LIB} PRIVATE ${repo}/components/lte_phy)
set_source_files_properties(pss.c sss.c synth.c PROPERTIES COMPILE_OPTIONS "-O2;-ffast-math")

# The build stamp (apps/build_stamp.cmake): <build dir>/build_stamp/build_stamp.h, given to app_main.c.
set(stamp_h ${CMAKE_BINARY_DIR}/build_stamp/build_stamp.h)
add_custom_target(lte_build_stamp
  COMMAND ${CMAKE_COMMAND} -DSRC_DIR=${repo} -DOUT=${stamp_h}
          -P ${repo}/apps/build_stamp.cmake
  BYPRODUCTS ${stamp_h}
  COMMENT "Refreshing the build stamp")
add_dependencies(${COMPONENT_LIB} lte_build_stamp)
set_source_files_properties(app_main.c PROPERTIES COMPILE_OPTIONS "-include;${stamp_h}"
                                                  OBJECT_DEPENDS ${stamp_h})
