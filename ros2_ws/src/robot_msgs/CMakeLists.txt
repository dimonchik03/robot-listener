cmake_minimum_required(VERSION 3.8)
project(robot_msgs)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  msg/ComeHereIntent.msg
  msg/CompartmentEvent.msg
  msg/DoaFrame.msg
  msg/DoaUtterance.msg
  msg/EpisodeRecord.msg
  msg/FastStop.msg
  msg/GroundingCandidate.msg
  msg/GroundingStatus.msg
  msg/LidState.msg
  msg/MissionRecord.msg
  msg/MissionState.msg
  msg/ObjectInstance.msg
  msg/RefineHint.msg
  msg/SpeechSegment.msg
  msg/Transcript.msg
  msg/TaskStatus.msg
  msg/TaskEvent.msg
  msg/TaskGoal.msg
  msg/TaskRequest.msg
  srv/TaskControl.srv
  srv/MotionControl.srv
  srv/ForgetLocation.srv
  srv/GetLocation.srv
  srv/ListLocations.srv
  srv/MockSay.srv
  srv/PlacePerson.srv
  srv/PlaceObject.srv
  srv/QueryObjects.srv
  srv/OpenLid.srv
  srv/RememberLocation.srv
  srv/SetDoaNoise.srv
  srv/SetLoaded.srv
  action/Say.action
  DEPENDENCIES std_msgs geometry_msgs builtin_interfaces
)

ament_package()
