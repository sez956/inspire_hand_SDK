cmake_minimum_required(VERSION 2.8.3)
project(inspire_gripper)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  serial
  message_generation
  tf
  std_msgs
  genmsg
  )

include_directories(${catkin_INCLUDE_DIRS}
                    ${PROJECT_SOURCE_DIR}/include/)
                   
#SET(SOURCES ${PROJECT_SOURCE_DIR}/src/gripper_control.cpp
            #${PROJECT_SOURCE_DIR}/src/gripper_control_lib.cpp
            #${PROJECT_SOURCE_DIR}/src/gripper_control_client.cpp
	    #${PROJECT_SOURCE_DIR}/src/gripper_control_topic.cpp)
   
#SET(HEADERS ${PROJECT_SOURCE_DIR}/include/gripper_control.h)


add_service_files(FILES set_id.srv
				  set_redu_ratio.srv
				  set_clear_error.srv
				  set_save_flash.srv
				  set_reset_para.srv
				  set_drop_detection.srv
				  set_pos.srv
				  set_force.srv
				  set_speed.srv
				  get_pos_act.srv
				  get_force_act.srv
				  get_current.srv
				  get_error.srv
				  get_status.srv
				  get_temp.srv
				  get_pos_set.srv
				  get_force_set.srv
				  get_max_current.srv
				  get_max_force.srv
				  get_max_pos.srv
				  get_max_speed.srv)

generate_messages(DEPENDENCIES
    std_msgs)

catkin_package(
  INCLUDE_DIRS include
  LIBRARIES
  DEPENDS roscpp serial tf
  )

add_executable(${PROJECT_NAME} src/gripper_control.cpp src/gripper_control_lib.cpp include/gripper_control.h)
add_dependencies(${PROJECT_NAME} ${catkin_EXPORTED_TARGETS} inspire_gripper_gencpp)
target_link_libraries(${PROJECT_NAME} ${ROS_LIBRARIES} ${catkin_LIBRARIES})

add_executable(gripper_control_client src/gripper_control_client.cpp)
target_link_libraries(gripper_control_client ${ROS_LIBRARIES} ${catkin_LIBRARIES})
add_dependencies(gripper_control_client inspire_gripper_gencpp)

add_executable(grippercontroltopicpublisher src/grippercontroltopicpublisher.cpp)
target_link_libraries(grippercontroltopicpublisher ${ROS_LIBRARIES} ${catkin_LIBRARIES})
add_dependencies(grippercontroltopicpublisher inspire_gripper_gencpp)

add_executable(grippercontroltopicsubscriber src/grippercontroltopicsubscriber.cpp)
target_link_libraries(grippercontroltopicsubscriber ${ROS_LIBRARIES} ${catkin_LIBRARIES})
add_dependencies(grippercontroltopicsubscriber inspire_gripper_gencpp)

add_executable(grippercontroltopicpublisher1 src/grippercontroltopicpublisher1.cpp)
target_link_libraries(grippercontroltopicpublisher1 ${ROS_LIBRARIES} ${catkin_LIBRARIES})
add_dependencies(grippercontroltopicpublisher1 inspire_gripper_gencpp)

add_executable(grippercontroltopicsubscriber1 src/grippercontroltopicsubscriber1.cpp)
target_link_libraries(grippercontroltopicsubscriber1 ${ROS_LIBRARIES} ${catkin_LIBRARIES})
add_dependencies(grippercontroltopicsubscriber1 inspire_gripper_gencpp)
