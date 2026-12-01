cmake_minimum_required(VERSION 3.8)
project(autocobots_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)

# Keep this list in sync with msg/ and srv/ (enforced by tests/interfaces/test_interfaces.py).
set(msg_files
  "msg/RoleLabel.msg"
  "msg/PersonDetection2D.msg"
  "msg/PersonDetection2DArray.msg"
  "msg/PersonDetection3D.msg"
  "msg/PersonDetection3DArray.msg"
  "msg/TrackedPerson.msg"
  "msg/TrackedPersonArray.msg"
  "msg/TrajectoryPoint.msg"
  "msg/PredictedTrajectory.msg"
  "msg/PredictedTrajectoryArray.msg"
  "msg/RiskAssessment.msg"
  "msg/SafetyExplanation.msg"
  "msg/ScenarioEvent.msg"
)

set(srv_files
  "srv/SetBehaviorProfile.srv"
  "srv/TriggerScenarioEvent.srv"
)

rosidl_generate_interfaces(${PROJECT_NAME}
  ${msg_files}
  ${srv_files}
  DEPENDENCIES builtin_interfaces geometry_msgs std_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
