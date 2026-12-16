cmake_minimum_required(VERSION 3.5)
project(rosrider_image)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY launch param rviz
  DESTINATION share/${PROJECT_NAME}
)

# the floors' roads for programs: the carpet (floor/make_floor.py --track) and the mat
install(
  FILES floor/floor_21x11_track.yaml floor/mat_16x4_stadium.yaml
  DESTINATION share/${PROJECT_NAME}/floor
)

install(PROGRAMS
  scripts/apriltag_overlay.py
  DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/apriltag_viewer.py
  DESTINATION lib/${PROJECT_NAME}
)

# runs on the viewing machine: the track's zones as RViz markers
install(PROGRAMS
  scripts/track_markers.py
  DESTINATION lib/${PROJECT_NAME}
)

# the floors' localization and loop: carpet_driver imports carpet_fusion from its own directory
# (and these, nod too, events_executor)
install(PROGRAMS
  scripts/carpet_localization.py
  scripts/carpet_fusion.py
  scripts/events_executor.py
  scripts/carpet_driver.py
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
  scripts/nod.py
  DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/fix_p_matrix_rect.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
