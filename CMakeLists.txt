cmake_minimum_required(VERSION 3.8)
project(stereo_v4l2_camera)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgcodecs imgproc)
find_package(rclcpp REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(PkgConfig REQUIRED)
find_package(Threads REQUIRED)
pkg_check_modules(LIBUSB REQUIRED IMPORTED_TARGET libusb-1.0)

add_library(u2sc132_usb STATIC src/usb_camera.cpp src/async_usb_receiver.cpp)
set_target_properties(u2sc132_usb PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_compile_features(u2sc132_usb PUBLIC cxx_std_17)
target_include_directories(u2sc132_usb PUBLIC include)
target_link_libraries(u2sc132_usb PUBLIC PkgConfig::LIBUSB Threads::Threads)

add_executable(u2sc132_usb_probe src/u2sc132_usb_probe.cpp)
target_link_libraries(u2sc132_usb_probe u2sc132_usb)

add_executable(u2sc132_soak src/u2sc132_soak.cpp)
target_include_directories(u2sc132_soak PRIVATE ${OpenCV_INCLUDE_DIRS})
target_link_libraries(u2sc132_soak u2sc132_usb ${OpenCV_LIBRARIES})

add_library(stereo_v4l2_camera_component SHARED src/stereo_v4l2_direct_node.cpp
  src/calibration.cpp src/v4l2_support.cpp
  src/camera_v4l2.cpp src/camera_usb.cpp src/camera_publication.cpp src/camera_diagnostics.cpp)
target_compile_features(stereo_v4l2_camera_component PUBLIC cxx_std_17)
ament_target_dependencies(
  stereo_v4l2_camera_component
  rclcpp
  rclcpp_components
  rcl_interfaces
  sensor_msgs
  std_msgs
  diagnostic_msgs
)
target_link_libraries(stereo_v4l2_camera_component u2sc132_usb ${YAML_CPP_LIBRARIES} ${OpenCV_LIBRARIES})
target_include_directories(stereo_v4l2_camera_component PUBLIC include PRIVATE ${OpenCV_INCLUDE_DIRS})
rclcpp_components_register_nodes(stereo_v4l2_camera_component "stereo_v4l2_camera::StereoV4l2DirectNode")

add_executable(stereo_v4l2_direct_node src/stereo_v4l2_direct_main.cpp)
target_link_libraries(stereo_v4l2_direct_node stereo_v4l2_camera_component)
ament_target_dependencies(stereo_v4l2_direct_node rclcpp)
install(TARGETS stereo_v4l2_camera_component LIBRARY DESTINATION lib)
ament_export_libraries(stereo_v4l2_camera_component)

install(
  TARGETS stereo_v4l2_direct_node u2sc132_usb_probe u2sc132_soak
  DESTINATION lib/${PROJECT_NAME}
)
install(
  DIRECTORY launch config docs
  DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE
  PATTERN "*.pyc" EXCLUDE
)

install(FILES README.md LICENSE DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  option(STEREO_CAMERA_BUILD_TRANSPORT_TESTS "Enable isolated ROS transport tests (no hardware)" OFF)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_camera_support test/test_camera_support.cpp src/calibration.cpp)
  target_compile_features(test_camera_support PUBLIC cxx_std_17)
  target_include_directories(test_camera_support PRIVATE include)
  ament_target_dependencies(test_camera_support sensor_msgs)
  target_link_libraries(test_camera_support ${YAML_CPP_LIBRARIES})
  ament_add_gtest(test_vendor_metadata test/test_vendor_metadata.cpp)
  target_compile_features(test_vendor_metadata PUBLIC cxx_std_17)
  target_include_directories(test_vendor_metadata PRIVATE include)
  ament_add_gtest(test_device_clock test/test_device_clock.cpp)
  target_compile_features(test_device_clock PUBLIC cxx_std_17)
  target_include_directories(test_device_clock PRIVATE include)
  ament_add_gtest(test_capture_pipeline test/test_capture_pipeline.cpp)
  target_compile_features(test_capture_pipeline PUBLIC cxx_std_17)
  target_include_directories(test_capture_pipeline PRIVATE include)
  ament_add_gtest(test_left_color_pipeline test/test_left_color_pipeline.cpp)
  target_compile_features(test_left_color_pipeline PUBLIC cxx_std_17)
  target_include_directories(test_left_color_pipeline PRIVATE include ${OpenCV_INCLUDE_DIRS})
  target_link_libraries(test_left_color_pipeline ${OpenCV_LIBRARIES})
  ament_add_gtest(test_async_usb_receiver test/test_async_usb_receiver.cpp TIMEOUT 30)
  target_link_libraries(test_async_usb_receiver u2sc132_usb)
  ament_add_gtest(test_usb_stream_watchdog test/test_usb_stream_watchdog.cpp)
  target_compile_features(test_usb_stream_watchdog PUBLIC cxx_std_17)
  target_include_directories(test_usb_stream_watchdog PRIVATE include)
  ament_add_gtest(test_usb_camera_close test/test_usb_camera_close.cpp TIMEOUT 30)
  target_link_libraries(test_usb_camera_close u2sc132_usb)
  set_property(TARGET test_usb_camera_close APPEND_STRING PROPERTY LINK_FLAGS
    " -Wl,--wrap=libusb_clear_halt,--wrap=libusb_release_interface,--wrap=libusb_close,--wrap=libusb_exit,--wrap=libusb_init")
  ament_add_gtest(test_usb_camera_protocol test/test_usb_camera_protocol.cpp TIMEOUT 30)
  target_link_libraries(test_usb_camera_protocol u2sc132_usb)
  foreach(USB_WRAPPER
    init exit get_device_list free_device_list
    get_device_descriptor open close get_string_descriptor_ascii
    get_device get_device_speed get_active_config_descriptor free_config_descriptor
    set_auto_detach_kernel_driver claim_interface set_interface_alt_setting control_transfer
    clear_halt release_interface bulk_transfer submit_transfer
    cancel_transfer handle_events_timeout_completed reset_device set_configuration
    detach_kernel_driver attach_kernel_driver alloc_transfer
  )
    set_property(TARGET test_usb_camera_protocol APPEND_STRING PROPERTY LINK_FLAGS
      " -Wl,--wrap=libusb_${USB_WRAPPER}")
  endforeach()
  if(STEREO_CAMERA_BUILD_TRANSPORT_TESTS)
    ament_add_gtest(test_v4l2_transport test/test_v4l2_transport.cpp TIMEOUT 30)
    target_link_libraries(test_v4l2_transport stereo_v4l2_camera_component ${OpenCV_LIBRARIES})
    target_include_directories(test_v4l2_transport PRIVATE ${OpenCV_INCLUDE_DIRS})
    ament_target_dependencies(test_v4l2_transport rclcpp sensor_msgs)
    ament_add_gtest(test_camera_transport test/test_camera_transport.cpp TIMEOUT 60)
    target_link_libraries(test_camera_transport stereo_v4l2_camera_component ${CMAKE_DL_LIBS})
    # Test-only interposition injects blocked/failed publish calls below rclcpp.
    set_property(TARGET test_camera_transport APPEND_STRING PROPERTY LINK_FLAGS " -Wl,--export-dynamic")
    ament_target_dependencies(test_camera_transport rclcpp sensor_msgs std_msgs diagnostic_msgs)
  endif()
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  add_test(
    NAME test_camera_calibration_profile
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_camera_calibration_profile.py
  )
  add_test(
    NAME test_stereo_calibrate
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_stereo_calibrate.py
  )
  add_test(
    NAME test_stereo_calibration_job
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_stereo_calibration_job.py
  )
  add_test(
    NAME test_v4l2_launch
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_v4l2_launch.py
  )
  add_test(
    NAME test_usb_launch
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_usb_launch.py
  )
  add_test(
    NAME test_rectified_launch
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_rectified_launch.py
  )
  add_test(
    NAME test_overnight_audit
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_overnight_audit.py
  )
  add_test(
    NAME test_imu_bag_pure
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_imu_bag_pure.py
  )
  add_test(
    NAME test_imu_bag_storage
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_imu_bag_storage.py
  )
  add_test(
    NAME test_ros_audit_storage
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_ros_audit.py
  )
  if(STEREO_CAMERA_BUILD_TRANSPORT_TESTS)
    add_test(
      NAME test_ros_audit_transport
      COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_ros_audit_transport.py
    )
    set_tests_properties(test_ros_audit_transport PROPERTIES ENVIRONMENT
      "ROS_LOCALHOST_ONLY=1;RMW_IMPLEMENTATION=rmw_fastrtps_cpp;FASTRTPS_DEFAULT_PROFILES_FILE=${CMAKE_CURRENT_SOURCE_DIR}/config/fastdds_camera_local.xml"
    )
    add_test(
      NAME test_v4l2_error_transport
      COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/v4l2_error_transport.py
    )
    set_tests_properties(test_v4l2_error_transport PROPERTIES TIMEOUT 30)
  endif()
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
