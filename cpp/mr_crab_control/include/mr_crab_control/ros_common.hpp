// hand_follow_controller / hand_teleop_controller 가 같이 쓰는 ROS 쪽 도우미
#pragma once

#include <cstdint>
#include <string>

#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>

#include "mr_crab_control/follow_core.hpp"

namespace mr_crab
{

/// /joint_states 에서 joint1~4 위치를 모아 둔다
struct JointCache
{
  Joints q{};
  unsigned have = 0;

  void update(const sensor_msgs::msg::JointState & m)
  {
    for (size_t i = 0; i < m.name.size() && i < m.position.size(); ++i) {
      for (int j = 0; j < 4; ++j) {
        if (m.name[i] == kArmJoints[j]) {
          q[j] = m.position[i];
          have |= 1u << j;
        }
      }
    }
  }
  /// 네 관절을 다 받았으면 위치, 아니면 nullptr
  const Joints * get() const {return have == 0xF ? &q : nullptr;}
};

/// observation.data = [t, dt, x, y, size, flags(, pose1~4(, dist))] → Observation. 길이가 모자라면 false
inline bool parse_observation(const std_msgs::msg::Float64MultiArray & m, Observation & o)
{
  if (m.data.size() < 6) {return false;}
  o.t = m.data[0];
  o.dt = m.data[1];
  o.x = m.data[2];
  o.y = m.data[3];
  o.size = m.data[4];
  o.flags = static_cast<std::uint32_t>(m.data[5]);
  if (m.data.size() >= 10) {
    o.has_pose = true;
    o.pose = {m.data[6], m.data[7], m.data[8], m.data[9]};
  }
  if (m.data.size() >= 11) {
    o.has_dist = true;
    o.dist = m.data[10];
  }
  return true;
}

/// 점 하나짜리 궤적: horizon 초 뒤에 target 에 도달
inline trajectory_msgs::msg::JointTrajectory make_trajectory(const Joints & target, double horizon)
{
  trajectory_msgs::msg::JointTrajectory msg;
  msg.joint_names.assign(kArmJoints, kArmJoints + 4);
  trajectory_msgs::msg::JointTrajectoryPoint pt;
  pt.positions.assign(target.begin(), target.end());
  pt.time_from_start.sec = static_cast<int32_t>(horizon);
  pt.time_from_start.nanosec = static_cast<uint32_t>((horizon - static_cast<int32_t>(horizon)) * 1e9);
  msg.points.push_back(pt);
  return msg;
}

}  // namespace mr_crab
