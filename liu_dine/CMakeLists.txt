# cmake_minimum_required(VERSION 3.8)
# project(liu_dine)

# if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
#   add_compile_options(-Wall -Wextra -Wpedantic)
# endif()

# # find dependencies
# find_package(ament_cmake REQUIRED)
# find_package(ai_msgs QUIET)
# find_package(nav2_msgs QUIET)
# find_package(ament_index_cpp REQUIRED)
# find_package(OpenCV REQUIRED)
# find_package(rclcpp REQUIRED)
# find_package(rclcpp_action REQUIRED)
# find_package(sensor_msgs REQUIRED)
# find_package(geometry_msgs REQUIRED)
# find_package(nav_msgs REQUIRED)
# find_package(std_msgs REQUIRED)
# find_package(cv_bridge REQUIRED)
# find_package(rcl_interfaces REQUIRED)

# find_path(ZBAR_INCLUDE_DIR zbar.h)
# find_library(ZBAR_LIBRARY zbar)
# add_executable(pure_line_follower src/src/pure_line_follower.cpp)
# ament_target_dependencies(
#   pure_line_follower
#   ai_msgs
#   geometry_msgs
#   rclcpp
# )
# target_compile_features(pure_line_follower PUBLIC cxx_std_17)
# add_executable(multi_point_nav src/src/multi_point_nav.cpp)
# ament_target_dependencies(
#   multi_point_nav
#   geometry_msgs
#   nav2_msgs
#   rclcpp
#   rclcpp_action
#   std_msgs
# )
# target_compile_features(multi_point_nav PUBLIC cxx_std_17)


# add_executable(yellow_channel_nv12_centerline src/src/yellow_channel_nv12_centerline.cpp)
# ament_target_dependencies(
#   yellow_channel_nv12_centerline
#   cv_bridge
#   geometry_msgs
#   rclcpp
#   sensor_msgs
#   std_msgs
# )
# target_link_libraries(yellow_channel_nv12_centerline
#   ${OpenCV_LIBRARIES}
# )
# target_include_directories(yellow_channel_nv12_centerline PUBLIC
#   ${OpenCV_INCLUDE_DIRS}
# )
# target_compile_features(yellow_channel_nv12_centerline PUBLIC cxx_std_17)
# add_executable(fusion_nav_state_machine src/src/fusion_nav_state_machine.cpp)
# ament_target_dependencies(
#   fusion_nav_state_machine
#   ament_index_cpp
#   geometry_msgs
#   nav_msgs
#   rcl_interfaces
#   rclcpp
#   std_msgs
# )
# target_compile_features(fusion_nav_state_machine PUBLIC cxx_std_17)

# add_executable(Smart_car src/src/Smart_car.cpp)
# ament_target_dependencies(
#   Smart_car
#   ament_index_cpp
#   geometry_msgs
#   nav2_msgs
#   nav_msgs
#   rcl_interfaces
#   rclcpp
#   std_msgs
# )
# target_compile_features(Smart_car PUBLIC cxx_std_17)


# add_executable(yellow_channel src/src/yellow_channel.cpp)
# ament_target_dependencies(
#   yellow_channel
#   cv_bridge
#   geometry_msgs
#   rcl_interfaces
#   rclcpp
#   sensor_msgs
#   std_msgs
# )
# target_link_libraries(yellow_channel
#   ${OpenCV_LIBRARIES}
# )
# target_include_directories(yellow_channel PUBLIC
#   ${OpenCV_INCLUDE_DIRS}
# )
# target_compile_features(yellow_channel PUBLIC cxx_std_17)

# add_executable(qr_approach_reader src/src/qr_approach_reader.cpp)
# ament_target_dependencies(
#   qr_approach_reader
#   ament_index_cpp
#   geometry_msgs
#   rclcpp
#   sensor_msgs
#   std_msgs
# )
# target_link_libraries(qr_approach_reader
#   ${OpenCV_LIBRARIES}
#   opencv_wechat_qrcode
# )
# target_compile_features(qr_approach_reader PUBLIC cxx_std_17)
# target_include_directories(qr_approach_reader PUBLIC
#   ${OpenCV_INCLUDE_DIRS}
# )

# add_executable(fusion_nav_yellow_state_machine src/src/fusion_nav_yellow_state_machine.cpp)
# ament_target_dependencies(
#   fusion_nav_yellow_state_machine
#   ament_index_cpp
#   geometry_msgs
#   nav2_msgs
#   nav_msgs
#   rcl_interfaces
#   rclcpp
#   std_msgs
# )
# target_compile_features(fusion_nav_yellow_state_machine PUBLIC cxx_std_17)

# add_executable(fusion_nav_yellow_point_state_machine src/src/fusion_nav_yellow_point_state_machine.cpp)
# ament_target_dependencies(
#   fusion_nav_yellow_point_state_machine
#   ai_msgs
#   ament_index_cpp
#   geometry_msgs
#   nav2_msgs
#   nav_msgs
#   rcl_interfaces
#   rclcpp
#   std_msgs
# )
# target_compile_features(fusion_nav_yellow_point_state_machine PUBLIC cxx_std_17)
# # 

# add_executable(qr_tracking_decoder src/src/qr_tracking_decoder.cpp)
# ament_target_dependencies(
#   qr_tracking_decoder
#   ai_msgs
#   ament_index_cpp
#   geometry_msgs
#   rclcpp
#   sensor_msgs
#   std_msgs
# )
# target_link_libraries(qr_tracking_decoder
#   ${OpenCV_LIBRARIES}
#   opencv_wechat_qrcode
# )
# target_include_directories(qr_tracking_decoder PUBLIC
#   ${OpenCV_INCLUDE_DIRS}
# )
# target_compile_definitions(qr_tracking_decoder PRIVATE QR_TRACKING_DECODER_HAS_ZBAR=1)
# target_include_directories(qr_tracking_decoder PUBLIC ${ZBAR_INCLUDE_DIR})
# target_link_libraries(qr_tracking_decoder ${ZBAR_LIBRARY})



# add_executable(fusion_nav_four_stage_state_machine src/src/fusion_nav_four_stage_state_machine.cpp)
# ament_target_dependencies(
#   fusion_nav_four_stage_state_machine
#   ai_msgs
#   ament_index_cpp
#   geometry_msgs
#   nav2_msgs
#   rcl_interfaces
#   rclcpp
#   std_msgs
# )
# target_compile_features(fusion_nav_four_stage_state_machine PUBLIC cxx_std_17)

# install(TARGETS
#   pure_line_follower
#   multi_point_nav
#   qr_tracking_decoder
#   fusion_nav_state_machine
#   qr_approach_reader
#   yellow_channel
#   fusion_nav_four_stage_state_machine
#   fusion_nav_yellow_state_machine
#   fusion_nav_yellow_point_state_machine
#   Smart_car
#   yellow_channel_nv12_centerline
#   DESTINATION lib/${PROJECT_NAME}
# )

# install(DIRECTORY
#   launch
#   config
#   model
#   maps
#   DESTINATION share/${PROJECT_NAME}
# )
# if(BUILD_TESTING)
#   find_package(ament_lint_auto REQUIRED)
#   # the following line skips the linter which checks for copyrights
#   # comment the line when a copyright and license is added to all source files
#   set(ament_cmake_copyright_FOUND TRUE)
#   # the following line skips cpplint (only works in a git repo)
#   # comment the line when this package is in a git repo and when
#   # a copyright and license is added to all source files
#   set(ament_cmake_cpplint_FOUND TRUE)
#   ament_lint_auto_find_test_dependencies()
# endif()

# ament_package()

cmake_minimum_required(VERSION 3.8)
project(liu_dine)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(ai_msgs QUIET)
find_package(nav2_msgs QUIET)
find_package(ament_index_cpp REQUIRED)
find_package(OpenCV REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(rcl_interfaces REQUIRED)

find_path(ZBAR_INCLUDE_DIR zbar.h)
find_library(ZBAR_LIBRARY zbar)
add_executable(pure_line_follower src/src/pure_line_follower.cpp)
ament_target_dependencies(
  pure_line_follower
  ai_msgs
  geometry_msgs
  rclcpp
  std_msgs
)
target_compile_features(pure_line_follower PUBLIC cxx_std_17)

add_executable(multi_point_nav src/src/multi_point_nav.cpp)
ament_target_dependencies(
  multi_point_nav
  geometry_msgs
  nav2_msgs
  rclcpp
  rclcpp_action
  std_msgs
)
target_compile_features(multi_point_nav PUBLIC cxx_std_17)

add_executable(yellow_channel_nv12_centerline src/src/yellow_channel_nv12_centerline.cpp)
ament_target_dependencies(
  yellow_channel_nv12_centerline
  cv_bridge
  geometry_msgs
  rclcpp
  sensor_msgs
  std_msgs
)
target_link_libraries(yellow_channel_nv12_centerline
  ${OpenCV_LIBRARIES}
)
target_include_directories(yellow_channel_nv12_centerline PUBLIC
  ${OpenCV_INCLUDE_DIRS}
)
target_compile_features(yellow_channel_nv12_centerline PUBLIC cxx_std_17)
add_executable(fusion_nav_state_machine src/src/fusion_nav_state_machine.cpp)
ament_target_dependencies(
  fusion_nav_state_machine
  ament_index_cpp
  geometry_msgs
  nav_msgs
  rcl_interfaces
  rclcpp
  std_msgs
)
target_compile_features(fusion_nav_state_machine PUBLIC cxx_std_17)

add_executable(Smart_car src/src/Smart_car.cpp)
ament_target_dependencies(
  Smart_car
  ament_index_cpp
  geometry_msgs
  nav2_msgs
  nav_msgs
  rcl_interfaces
  rclcpp
  std_msgs
)
target_compile_features(Smart_car PUBLIC cxx_std_17)


add_executable(yellow_channel src/src/yellow_channel.cpp)
ament_target_dependencies(
  yellow_channel
  cv_bridge
  geometry_msgs
  rcl_interfaces
  rclcpp
  sensor_msgs
  std_msgs
)
target_link_libraries(yellow_channel
  ${OpenCV_LIBRARIES}
)
target_include_directories(yellow_channel PUBLIC
  ${OpenCV_INCLUDE_DIRS}
)
target_compile_features(yellow_channel PUBLIC cxx_std_17)

add_executable(qr_approach_reader src/src/qr_approach_reader.cpp)
ament_target_dependencies(
  qr_approach_reader
  ament_index_cpp
  geometry_msgs
  rclcpp
  sensor_msgs
  std_msgs
)
target_link_libraries(qr_approach_reader
  ${OpenCV_LIBRARIES}
  opencv_wechat_qrcode
)
target_compile_features(qr_approach_reader PUBLIC cxx_std_17)
target_include_directories(qr_approach_reader PUBLIC
  ${OpenCV_INCLUDE_DIRS}
)

add_executable(fusion_nav_yellow_state_machine src/src/fusion_nav_yellow_state_machine.cpp)
ament_target_dependencies(
  fusion_nav_yellow_state_machine
  ament_index_cpp
  geometry_msgs
  nav2_msgs
  nav_msgs
  rcl_interfaces
  rclcpp
  std_msgs
)
target_compile_features(fusion_nav_yellow_state_machine PUBLIC cxx_std_17)

add_executable(fusion_nav_yellow_point_state_machine src/src/fusion_nav_yellow_point_state_machine.cpp)
ament_target_dependencies(
  fusion_nav_yellow_point_state_machine
  ai_msgs
  ament_index_cpp
  geometry_msgs
  nav2_msgs
  nav_msgs
  rcl_interfaces
  rclcpp
  std_msgs
)
target_compile_features(fusion_nav_yellow_point_state_machine PUBLIC cxx_std_17)

add_executable(ljq src/src/ljq.cpp)
ament_target_dependencies(
  ljq
  ai_msgs
  ament_index_cpp
  geometry_msgs
  nav2_msgs
  nav_msgs
  rcl_interfaces
  rclcpp
  std_msgs
)
target_compile_features(ljq PUBLIC cxx_std_17)

add_executable(oldsix src/src/oldsix.cpp)
ament_target_dependencies(
  oldsix
  ai_msgs
  ament_index_cpp
  cv_bridge
  geometry_msgs
  nav2_msgs
  nav_msgs
  rcl_interfaces
  rclcpp
  rclcpp_action
  sensor_msgs
  std_msgs
)
target_link_libraries(oldsix
  ${OpenCV_LIBRARIES}
  opencv_wechat_qrcode
)
target_include_directories(oldsix PUBLIC
  ${OpenCV_INCLUDE_DIRS}
)
target_compile_features(oldsix PUBLIC cxx_std_17)



add_executable(qr_tracking_decoder src/src/qr_tracking_decoder.cpp)
ament_target_dependencies(
  qr_tracking_decoder
  ai_msgs
  ament_index_cpp
  geometry_msgs
  rclcpp
  sensor_msgs
  std_msgs
)
target_link_libraries(qr_tracking_decoder
  ${OpenCV_LIBRARIES}
  opencv_wechat_qrcode
)
target_include_directories(qr_tracking_decoder PUBLIC
  ${OpenCV_INCLUDE_DIRS}
)
target_compile_definitions(qr_tracking_decoder PRIVATE QR_TRACKING_DECODER_HAS_ZBAR=1)
target_include_directories(qr_tracking_decoder PUBLIC ${ZBAR_INCLUDE_DIR})
target_link_libraries(qr_tracking_decoder ${ZBAR_LIBRARY})



add_executable(fusion_nav_four_stage_state_machine src/src/fusion_nav_four_stage_state_machine.cpp)
ament_target_dependencies(
  fusion_nav_four_stage_state_machine
  ai_msgs
  ament_index_cpp
  geometry_msgs
  nav2_msgs
  rcl_interfaces
  rclcpp
  std_msgs
)
target_compile_features(fusion_nav_four_stage_state_machine PUBLIC cxx_std_17)

install(TARGETS
  pure_line_follower
  multi_point_nav
  qr_tracking_decoder
  fusion_nav_state_machine
  qr_approach_reader
  yellow_channel
  fusion_nav_four_stage_state_machine
  fusion_nav_yellow_state_machine
  fusion_nav_yellow_point_state_machine
  ljq
  oldsix
  Smart_car
  yellow_channel_nv12_centerline
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  launch
  config
  model
  maps
  DESTINATION share/${PROJECT_NAME}
)
if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
