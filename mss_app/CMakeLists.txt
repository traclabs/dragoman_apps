project(MSS_APP C)

include_directories(fsw/mission_inc)
include_directories(fsw/platform_inc)
#include_directories(${mss_app_MISSION_DIR}/fsw/platform_inc) # ros_app?

# Create library for talking to robot using sockets
add_library(robot_comm_udp_mss fsw/src/robot_comm_udp_mss.c)

# Create the app module
add_cfe_app(mss_app fsw/src/mss_app.c)
target_link_libraries(mss_app
                      m
                      robot_comm_udp_mss)

target_include_directories(mss_app PUBLIC
  fsw/mission_inc
  fsw/platform_inc
)

get_target_property(target_options mss_app COMPILE_OPTIONS)
list(REMOVE_ITEM target_options "-pedantic")
set_property(TARGET mss_app PROPERTY COMPILE_OPTIONS ${target_options})

