cmake_minimum_required(VERSION 3.0.2)
project(shellbot_pkg)

find_package(catkin REQUIRED COMPONENTS
  rospy
  std_msgs
  message_generation
)

## 1) Python module 安裝機制
catkin_python_setup()

## 2) message 定義（一定要在 catkin_python_setup() 之後）
add_message_files(
  FILES Pose.msg
)
generate_messages(DEPENDENCIES std_msgs)

## 3) package export
catkin_package(
  CATKIN_DEPENDS rospy std_msgs message_runtime
)

## 4) 安裝 share 下的資源
install(DIRECTORY
  launch/ config/ meshes/ models/ worlds/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)