project(GATEWAY_APP C)

include_directories(fsw/mission_inc)
include_directories(fsw/platform_inc)
#include_directories(${gateway_app_MISSION_DIR}/fsw/platform_inc) # ros_app?

# Create library for talking to robot using sockets
add_library(robot_comm_udp_gateway_big_arm fsw/src/robot_comm_udp_gateway_big_arm.c)

# Create the app module
add_cfe_app(gateway_app fsw/src/gateway_app.c)
target_link_libraries(gateway_app
                      m
                      robot_comm_udp_gateway_big_arm)

target_include_directories(gateway_app PUBLIC
  fsw/mission_inc
  fsw/platform_inc
)

get_target_property(target_options gateway_app COMPILE_OPTIONS)
list(REMOVE_ITEM target_options "-pedantic")
set_property(TARGET gateway_app PROPERTY COMPILE_OPTIONS ${target_options})

