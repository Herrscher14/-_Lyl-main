cmake_minimum_required(VERSION 3.8)
project(fusion_nav)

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

set(fusion_nav_install_targets)

if(ai_msgs_FOUND)
  add_executable(pure_line_follower src/pure_line_follower.cpp)
  ament_target_dependencies(
    pure_line_follower
    ai_msgs
    geometry_msgs
    rclcpp
  )
  target_compile_features(pure_line_follower PUBLIC cxx_std_17)
  list(APPEND fusion_nav_install_targets pure_line_follower)

  add_executable(p_priority_line_follower src/p_priority_line_follower.cpp)
  ament_target_dependencies(
    p_priority_line_follower
    ai_msgs
    geometry_msgs
    rclcpp
  )
  target_compile_features(p_priority_line_follower PUBLIC cxx_std_17)
  list(APPEND fusion_nav_install_targets p_priority_line_follower)

  add_executable(x5go src/x5go.cpp)
  ament_target_dependencies(
    x5go
    ai_msgs
    geometry_msgs
    rclcpp
    std_msgs
  )
  target_compile_features(x5go PUBLIC cxx_std_17)
  list(APPEND fusion_nav_install_targets x5go)

  add_executable(qr_tracking_decoder src/qr_tracking_decoder.cpp)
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
  if(ZBAR_INCLUDE_DIR AND ZBAR_LIBRARY)
    target_compile_definitions(qr_tracking_decoder PRIVATE QR_TRACKING_DECODER_HAS_ZBAR=1)
    target_include_directories(qr_tracking_decoder PUBLIC ${ZBAR_INCLUDE_DIR})
    target_link_libraries(qr_tracking_decoder ${ZBAR_LIBRARY})
  else()
    message(WARNING "ZBar development files not found; qr_tracking_decoder will use WeChatQRCode only")
  endif()
  target_compile_features(qr_tracking_decoder PUBLIC cxx_std_17)
  list(APPEND fusion_nav_install_targets qr_tracking_decoder)
else()
  message(WARNING "ai_msgs not found; skipping pure_line_follower, p_priority_line_follower, x5go, and qr_tracking_decoder targets")
endif()

if(nav2_msgs_FOUND)
  add_executable(multi_point_nav src/multi_point_nav.cpp)
  ament_target_dependencies(
    multi_point_nav
    geometry_msgs
    nav2_msgs
    rclcpp
    rclcpp_action
    std_msgs
  )
  target_compile_features(multi_point_nav PUBLIC cxx_std_17)
  list(APPEND fusion_nav_install_targets multi_point_nav)

  add_executable(fusion_nav_yellow_state_machine src/fusion_nav_yellow_state_machine.cpp)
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
  list(APPEND fusion_nav_install_targets fusion_nav_yellow_state_machine)

  if(ai_msgs_FOUND)
    add_executable(fusion_nav_yellow_point_state_machine src/fusion_nav_yellow_point_state_machine.cpp)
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
    list(APPEND fusion_nav_install_targets fusion_nav_yellow_point_state_machine)

    add_executable(fusion_nav_yellow_point_state_machine_fast src/succeed_fast.cpp)
    ament_target_dependencies(
      fusion_nav_yellow_point_state_machine_fast
      ai_msgs
      ament_index_cpp
      geometry_msgs
      nav2_msgs
      nav_msgs
      rcl_interfaces
      rclcpp
      std_msgs
    )
    target_compile_features(fusion_nav_yellow_point_state_machine_fast PUBLIC cxx_std_17)
    list(APPEND fusion_nav_install_targets fusion_nav_yellow_point_state_machine_fast)

    add_executable(fusion_nav_four_stage_state_machine src/fusion_nav_four_stage_state_machine.cpp)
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
    list(APPEND fusion_nav_install_targets fusion_nav_four_stage_state_machine)

    add_executable(fusion_nav_four_stage_state_machine_fast src/fusion_nav_four_stage_state_machine_fast.cpp)
    ament_target_dependencies(
      fusion_nav_four_stage_state_machine_fast
      ai_msgs
      ament_index_cpp
      geometry_msgs
      nav2_msgs
      rcl_interfaces
      rclcpp
      std_msgs
    )
    target_compile_features(fusion_nav_four_stage_state_machine_fast PUBLIC cxx_std_17)
    list(APPEND fusion_nav_install_targets fusion_nav_four_stage_state_machine_fast)
  else()
    message(WARNING "ai_msgs not found; skipping fusion_nav_yellow_point_state_machine, fusion_nav_four_stage_state_machine, and fusion_nav_four_stage_state_machine_fast targets")
  endif()

  add_executable(Smart_car src/Smart_car.cpp)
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
  list(APPEND fusion_nav_install_targets Smart_car)
else()
  message(WARNING "nav2_msgs not found; skipping multi_point_nav, fusion_nav_yellow_state_machine, fusion_nav_yellow_point_state_machine, and Smart_car targets")
endif()

add_executable(fusion_nav_state_machine src/fusion_nav_state_machine.cpp)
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
list(APPEND fusion_nav_install_targets fusion_nav_state_machine)

add_executable(yellow_channel src/yellow_channel.cpp)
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
list(APPEND fusion_nav_install_targets yellow_channel)

add_executable(yellow_channel_nv12_centerline src/yellow_channel_nv12_centerline.cpp)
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
list(APPEND fusion_nav_install_targets yellow_channel_nv12_centerline)

if(ai_msgs_FOUND)
  add_executable(ackermann_centerline_roi_follower src/ackermann_centerline_roi_follower.cpp)
  ament_target_dependencies(
    ackermann_centerline_roi_follower
    ai_msgs
    cv_bridge
    geometry_msgs
    rclcpp
    sensor_msgs
    std_msgs
  )
  target_link_libraries(ackermann_centerline_roi_follower
    ${OpenCV_LIBRARIES}
  )
  target_include_directories(ackermann_centerline_roi_follower PUBLIC
    ${OpenCV_INCLUDE_DIRS}
  )
  target_compile_features(ackermann_centerline_roi_follower PUBLIC cxx_std_17)
  list(APPEND fusion_nav_install_targets ackermann_centerline_roi_follower)
else()
  message(WARNING "ai_msgs not found; skipping ackermann_centerline_roi_follower target")
endif()

add_executable(qr_approach_reader src/qr_approach_reader.cpp)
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
if(ZBAR_INCLUDE_DIR AND ZBAR_LIBRARY)
  target_compile_definitions(qr_approach_reader PRIVATE QR_APPROACH_HAS_ZBAR=1)
  target_include_directories(qr_approach_reader PUBLIC ${ZBAR_INCLUDE_DIR})
  target_link_libraries(qr_approach_reader ${ZBAR_LIBRARY})
else()
  message(WARNING "ZBar development files not found; qr_approach_reader will use WeChatQRCode only")
endif()
list(APPEND fusion_nav_install_targets qr_approach_reader)

if(ZBAR_INCLUDE_DIR AND ZBAR_LIBRARY)
  add_executable(qr_reader src/qr_reader.cpp)
  ament_target_dependencies(
    qr_reader
    ament_index_cpp
    rclcpp
    sensor_msgs
    std_msgs
  )
  target_link_libraries(qr_reader
    ${OpenCV_LIBRARIES}
    opencv_wechat_qrcode
    ${ZBAR_LIBRARY}
  )
  target_include_directories(qr_reader PUBLIC
    ${OpenCV_INCLUDE_DIRS}
    ${ZBAR_INCLUDE_DIR}
  )
  target_compile_features(qr_reader PUBLIC cxx_std_17)
  list(APPEND fusion_nav_install_targets qr_reader)
else()
  message(WARNING "ZBar development files not found; skipping qr_reader target")
endif()

install(TARGETS
  ${fusion_nav_install_targets}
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
