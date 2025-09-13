/**
 * \file uav.h
 * \author Zhihao Zhan (zhanzhihao_dt@163.com)
 * \brief UAV SDK 监听飞控状态
 * \version 0.1
 * \date 2024-07-03
 *
 * @copyright Copyright (c) 2024
 *
 */

#ifndef UAV_H
#define UAV_H

#include <ros/ros.h>

#include <cmath>
#include <fstream>
#include <linux/can.h>
#include <linux/can/error.h>
#include <linux/can/raw.h>
#include <linux/socket.h>
#include <mutex>
#include <net/if.h>
#include <string>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <sys/types.h>
#include <thread>

#define EULER_ANGLE_UPDATE_HZ 100  // 姿态更新频率

const canid_t UAV_STATE_ID = 0x0000FF17;     // 飞行状态
const canid_t POSE_ANGLE_ID = 0x0000FF13;    // 姿态角
const canid_t FUSION_SPEED_ID = 0x0000FF14;  // 融合速度
const canid_t FUSION_LOCATION_XY_ID =
    0x0000FF15;  // 融合位置x,y（转换成经纬度）
const canid_t FUSION_LOCATION_Z_ID = 0x0000FF16;  // 融合位置z
const canid_t IMU_RPY_RATE = 0x0000FF1D;          // IMU三轴角速
const canid_t RTK_ALT_ID = 0x00080002;            // RTK海拔高度

struct UAVPose {
  UAVPose() {
    roll = 0.0;
    pitch = 0.0;
    yaw = 0.0;
    roll_rate = 0.0;
    pitch_rate = 0.0;
    yaw_rate = 0.0;
    vel_n = 0.0;
    vel_e = 0.0;
    vel_u = 0.0;
    lat = 0.0;
    lon = 0.0;
    alt = 0.0;
  }

  /**
   * @brief Construct a new UAVPose object
   *
   * \param roll
   * \param pitch
   * \param yaw
   * \param v_n
   * \param v_e
   * \param v_u
   * \param lat
   * \param lon
   * \param alt
   */
  UAVPose(double roll, double pitch, double yaw, double v_n, double v_e,
          double v_u, double lat, double lon, double alt) {
    roll = roll;
    pitch = pitch;
    yaw = yaw;
    vel_n = v_n;
    vel_e = v_e;
    vel_u = v_u;
    lat = lat;
    lon = lon;
    alt = alt;
  }

  float roll;
  float pitch;
  float yaw;
  float roll_rate;
  float pitch_rate;
  float yaw_rate;
  float vel_n;
  float vel_e;
  float vel_u;

  double lat;
  double lon;
  float alt;
  float terrain_dist;
  float x;  // east distance to home.
  float y;  // north distance ro home.
};

struct UAVState {
  UAVState() {
    armed = false;
    landed = true;
    fly_mode = 0;
    track_id = 0;
  }

  bool armed;
  bool landed;
  uint8_t fly_mode;
  uint8_t track_id;
};

struct UAVPoseTimeStamped {
  ros::Time time;
  UAVPose uav_pose;
  UAVPoseTimeStamped() { time = ros::Time::now(); }
};

class UAV {
 public:
  UAV(std::string can_id);

  ~UAV();

  UAVPose GetPose();

  UAVState GetState();
  bool Landing();
  /**
   * \brief 获取home点
   *
   * \param latitude
   * \param longitude
   */
  void GetHome(double& latitude, double& longitude, double& alt);

 private:
  void RecvLoop();

  void ParseState(unsigned char* data);

  /**
   * \brief
   * 滚转角，[-18000,18000]@0.01deg，s16
   * 俯仰角，[-9000,9000]@0.01deg，s16
   * 偏航角，[0-36000]@0.01deg，u16
   * \param data
   */
  void ParseEulerAngle(unsigned char* data);

  /**
   * \brief
   * 北向速度，@0.01m/s，s16
   * 东向速度，@0.01m/s，s16
   * 向上速度，@0.01m/s，s16
   *
   * \param data
   */
  void ParseVel(unsigned char* data);

  /**
   * \brief
   * 融合纬度，@1e-7deg，s32
   * 融合经度，@1e-7deg，s32
   *
   * \param data
   */
  void ParsePosition(unsigned char* data);

  /**
   * \brief
   * 滚转角速度，@0.01deg/s，s16
   * 俯仰角速度，@0.01deg/s，s16
   * 偏航角速度，@0.01deg/s，s16
   *
   * \param data
   */
  void ParseEularRate(unsigned char* data);

  /**
   * \brief
   * 融合高度，@0.01m，s32
   *
   * \param data
   */
  void ParseAlt(unsigned char* data);

  /**
   * \brief
   * RTK 高度，@0.01m，s32
   *
   * \param data
   */
  void ParseRtkAlt(unsigned char* data);

  /**
   * \brief 角速度
   *
   */
  void UpdateEulerRate();

  /**
   * \brief 设置home点
   *
   * \param latitude
   * \param longitude
   */
  void SetHome(double latitude, double longitude, double alt);

  /**
   * \brief 转y
   *
   * \param latitude
   * \return double
   */
  double Lat2M(double latitude);

  /**
   * \brief 转x
   *
   * \param longitude
   * \return double
   */
  double Lon2M(double longitude);

 private:
  UAVPose uav_pose_;
  double rtk_alt_;
  UAVPose uav_pose_pre_;
  sockaddr_can can_addr_;
  int sock_fd_;
  bool can_off_;
  std::shared_ptr<std::thread> recv_thr_;
  std::mutex pose_mutex_;
  std::ofstream log_;
  char* time_str_;
  double home_lon_;
  double home_lat_;
  double home_rtk_alt_;
  float home_x_;
  float home_y_;
  bool landing_;
  bool armed_;
  UAVState state_;
};

#endif  // UAV_H