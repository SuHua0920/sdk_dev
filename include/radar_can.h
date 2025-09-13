/**
 * \file radar_can.h
 * \author Hua Su (hsu@topxgun.com)
 * \brief radar sdk
 * \version 0.1
 * \date 2024-08-05
 *
 * @copyright Copyright (c) 2024
 *
 */
// 适配CUB-Tek雷达接口协议。

#pragma once

#include <math.h>
#include <string.h>
#include <unistd.h>

#include <chrono>
#include <cstdint>
#include <iostream>
#include <list>
#include <mutex>
#include <thread>

#include <arpa/inet.h>
#include <fcntl.h>
#include <linux/can.h>
#include <linux/can/error.h>
#include <linux/can/raw.h>
#include <linux/socket.h>
#include <net/if.h>
#include <ros/ros.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <sys/types.h>

// #include "api.h"
#include "radar_data.h"
#include "uav.h"

#define TERRIAN_LOG_FILE "terrain_ptc"

#define RADAR_RECEIVE_TIMEOUT_S 0.5
#define RADAR_DEVICE_TIMEOUT_S 15

/*** CAN数据ID定义 仿地雷达 ***/
const canid_t TERRIAN_DEVICE_ID = 0x01100001;  // 仿地雷达设备版本信息
const canid_t TERRIAN_RADAR_MULTI_ID = 0x0010FF04;  // 仿地雷达点云数据帧

inline int16_t swap_endian_s16(uint16_t value) {
  return (value >> 8) | (value << 8);
}

inline uint16_t swap_endian_u16(uint16_t value) {
  return (value >> 8) | (value << 8);
}

typedef enum RADAR_KIND {
  TYPE_FRONT_RADAR = 0,
  TYPE_FRONT_MUTI_RADAR,
  TYPE_REAR_RADAR,
  TYPE_REAR_MUTI_RADAR,
  TYPE_TERRIAN_MUTI_RADAR
} RADAR_KIND;

class RadarCan {
 public:
  RadarCan(std::shared_ptr<UAV> uav, std::string can_id);
  ~RadarCan();

  void Start();

  /**
   * \brief 停止数据通讯
   *
   * \return true
   * \return false
   */
  bool Stop();

  /**
   * \brief 清空缓存数据队列
   *
   * \return true
   * \return false
   */
  bool Clear();

  std::vector<std::shared_ptr<DetectionList>> GetFrames();

  bool Is_Connect();

 private:
  void InitSocket();

  void RecvLoop();

  void CreateLog();

  void LogFrame(std::shared_ptr<DetectionList> f);

 private:
  bool working_;
  std::string can_id_;
  struct sockaddr_can can_addr_;
  int sock_fd_;

  // 飞机位置、速度、姿态、角速度，来源于CAN
  std::shared_ptr<UAV> uav_;
  bool landing_;
  UAVPose uav_pose_;
  // 设备运行状态
  bool can_off_;  // CAN静默状态

  // 雷达距离数据最后获取时间
  // time_t terrain_update_time_;
  double terrain_update_time_;
  double last_update_time_;  

  // 仿地雷达
  std::ofstream terrain_log_;
  char time_str_[200] = {0};

  // terrain_radar
  int terrain_last_frame_id_;
  std::deque<std::shared_ptr<DetectionList>> terrain_ptc_recv_deque_;
  std::mutex terrain_ptc_recv_mutex_;
  std::shared_ptr<std::thread> recv_thr_;

  bool terrain_connected_;  // 雷达连接状态
};
