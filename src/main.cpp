
#include "fcu_msg/FcuInfo.h"
#include "uav.h"
#include <cstring>
#include <iostream>
#include <sensor_msgs/PointCloud2.h>

void publishFcuInfo(ros::Publisher uav_pos_pub, UAVPose uav_pose,
                    UAVState uav_state) {
  fcu_msg::FcuInfo fcu_msg;

  // 转换为 fcu_msg 消息
  fcu_msg.header.frame_id = "enu";
  fcu_msg.header.stamp = ros::Time::now();

  // 位置信息
  fcu_msg.pose.x = uav_pose.x;
  fcu_msg.pose.y = uav_pose.y;
  fcu_msg.pose.alt = uav_pose.alt;

  // 姿态信息
  fcu_msg.pose.roll = uav_pose.roll;
  fcu_msg.pose.pitch = uav_pose.pitch;
  fcu_msg.pose.yaw = uav_pose.yaw;

  // 速度信息
  fcu_msg.pose.vel_e = uav_pose.vel_e;
  fcu_msg.pose.vel_n = uav_pose.vel_n;
  fcu_msg.pose.vel_u = uav_pose.vel_u;

  // 角加速度信息
  fcu_msg.pose.roll_rate = uav_pose.roll_rate;
  fcu_msg.pose.pitch_rate = uav_pose.pitch_rate;
  fcu_msg.pose.yaw_rate = uav_pose.yaw_rate;

  // 状态信息
  fcu_msg.status.armed = uav_state.armed;
  fcu_msg.status.fly_mode = uav_state.fly_mode;
  fcu_msg.status.landed = uav_state.landed;
  fcu_msg.status.track_id = uav_state.track_id;

  uav_pos_pub.publish(fcu_msg);
}

int main(int argc, char **argv) {
  ros::init(argc, argv, "fcu_data");
  ros::NodeHandle nh;

  // 启动uav驱动线程
  std::shared_ptr<UAV> uav = std::make_shared<UAV>("can0");

  // 发布uav_pose话题
  ros::Publisher uav_pos_pub = nh.advertise<fcu_msg::FcuInfo>("/uav_pos", 10);

  while (ros::ok()) {
    bool cur_landing = uav->Landing();
    UAVPose uav_pose = uav->GetPose();
    UAVState uav_state = uav->GetState();
    publishFcuInfo(uav_pos_pub, uav_pose, uav_state);
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }

  return 0;
}