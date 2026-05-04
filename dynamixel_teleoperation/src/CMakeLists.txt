link_directories(
    ${CMAKE_SOURCE_DIR}
    ${catkin_LIB_DIRS}
  )

add_executable(${PROJECT_NAME}_dynamixel_teleoperation
    dynamixel_teleoperation.cpp
)

target_link_libraries(${PROJECT_NAME}_dynamixel_teleoperation
    ${catkin_LIBRARIES} ${PROJECT_SOURCE_DIR})
set_target_properties(${PROJECT_NAME}_dynamixel_teleoperation PROPERTIES
                      OUTPUT_NAME dynamixel_teleoperation PREFIX "")

add_executable(${PROJECT_NAME}_dynamixel_teleoperation_position
  dynamixel_teleoperation_position.cpp
)

target_link_libraries(${PROJECT_NAME}_dynamixel_teleoperation_position
  ${catkin_LIBRARIES} ${PROJECT_SOURCE_DIR})
set_target_properties(${PROJECT_NAME}_dynamixel_teleoperation_position PROPERTIES
                    OUTPUT_NAME dynamixel_teleoperation_position PREFIX "")


add_executable(${PROJECT_NAME}_parallel_control_micro
  socket.cpp
  parallel_control_micro.cpp
  parallel_kinematics
)

add_executable(${PROJECT_NAME}_parallel_control_macro
  socket.cpp
  parallel_control_macro.cpp
  parallel_kinematics
)

add_executable(${PROJECT_NAME}_parallel_control_mix
  socket.cpp
  parallel_control_mix.cpp
  parallel_kinematics
)

add_executable(${PROJECT_NAME}_arduino_test
  thumb_publisher.cpp
  parallel_kinematics.cpp
)

add_executable(${PROJECT_NAME}_parallel_control_calibration
  socket.cpp
  parallel_control_calibration.cpp
  parallel_kinematics
)


target_link_libraries(${PROJECT_NAME}_parallel_control_micro
  ${catkin_LIBRARIES} ${PROJECT_SOURCE_DIR})
set_target_properties(${PROJECT_NAME}_parallel_control_micro PROPERTIES
                    OUTPUT_NAME parallel_control_micro PREFIX "")

target_link_libraries(${PROJECT_NAME}_parallel_control_macro
  ${catkin_LIBRARIES} ${PROJECT_SOURCE_DIR})
set_target_properties(${PROJECT_NAME}_parallel_control_macro PROPERTIES
                    OUTPUT_NAME parallel_control_macro PREFIX "")

target_link_libraries(${PROJECT_NAME}_parallel_control_mix
  ${catkin_LIBRARIES} ${PROJECT_SOURCE_DIR})
set_target_properties(${PROJECT_NAME}_parallel_control_mix PROPERTIES
                    OUTPUT_NAME parallel_control_mix PREFIX "")

target_link_libraries(${PROJECT_NAME}_arduino_test
  ${catkin_LIBRARIES} ${PROJECT_SOURCE_DIR})
set_target_properties(${PROJECT_NAME}_arduino_test PROPERTIES
                    OUTPUT_NAME arduino_test PREFIX "")

target_link_libraries(${PROJECT_NAME}_parallel_control_calibration
  ${catkin_LIBRARIES} ${PROJECT_SOURCE_DIR})
set_target_properties(${PROJECT_NAME}_parallel_control_calibration PROPERTIES
                    OUTPUT_NAME parallel_control_calibration PREFIX "")

install(TARGETS
    ${PROJECT_NAME}_dynamixel_teleoperation
    ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
    LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
    RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(TARGETS
    ${PROJECT_NAME}_parallel_control_micro
    ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
    LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
    RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

