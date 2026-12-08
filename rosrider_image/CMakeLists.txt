cmake_minimum_required(VERSION 3.5)
project(rosrider_image)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs highgui)

add_executable(apriltag_viewer src/apriltag_viewer.cpp)
target_link_libraries(apriltag_viewer
  rclcpp::rclcpp
  ${sensor_msgs_TARGETS}
  ${OpenCV_LIBS}
)
install(TARGETS apriltag_viewer DESTINATION lib/${PROJECT_NAME})

install(
  DIRECTORY launch param
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/apriltag_overlay.py
  DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/apriltag_localization.py
  DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/apriltag_navigation.py
  DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/racetrack.py
  DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/card_commander.py
  DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/follow.py
  DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/program_switcher.py
  DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/fix_p_matrix_rect.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
