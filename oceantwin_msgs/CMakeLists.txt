cmake_minimum_required(VERSION 3.16)
project(oceantwin_msgs)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/AcousticRanges.msg"
  "msg/ActuatorCommand.msg"
  "msg/AisReport.msg"
  "msg/AisReports.msg"
  "msg/Course.msg"
  "msg/Ctd.msg"
  "msg/Dvl.msg"
  "msg/MissionStatus.msg"
  "msg/SideScan.msg"
  "msg/SonarEcho.msg"
  "msg/SoundLevels.msg"
  "msg/TwinState.msg"
  "msg/WaterClarity.msg"
  "msg/WaterProfile.msg"
  "msg/Wind.msg"
  "srv/SetActuatorFault.srv"
  DEPENDENCIES std_msgs geometry_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
