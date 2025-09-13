#include "uav.h"

/* 2字节转换为有符号整数 */
inline short net_switch_16bit_to_short(unsigned char byte1,
                                       unsigned char byte2) {
  return byte1 + (byte2 << 8);
}

/* 2字节转换为无符号整数 */
inline unsigned short net_switch_16bit_to_ushort(unsigned char byte1,
                                                 unsigned char byte2) {
  return byte1 + (byte2 << 8);
}

/* 4字节转换为有符号整数 */
inline int net_switch_32bit_to_int(unsigned char byte1, unsigned char byte2,
                                   unsigned char byte3, unsigned char byte4) {
  return byte1 + (byte2 << 8) + (byte3 << 16) + (byte4 << 24);
}

UAV::UAV(std::string can_id) {
  can_off_ = false;
  landing_ = true;
  armed_ = false;

  struct ifreq ifr;
  struct can_filter recv_filter[7];
  can_err_mask_t err_mask = (CAN_ERR_TX_TIMEOUT | CAN_ERR_BUSOFF);

  // 建立套接字，设置为原始套接字，原始CAN协议
  sock_fd_ = socket(PF_CAN, SOCK_RAW, CAN_RAW);
  // 以下是对CAN接口进行初始化，如设置CAN接口名，即当我们用ifconfig命令时显示的名字
  strcpy(ifr.ifr_name, can_id.c_str());
  ioctl(sock_fd_, SIOCGIFINDEX, &ifr);
  ROS_INFO(" can_ifindex = %x", ifr.ifr_ifindex);

  // 设置CAN协议
  struct sockaddr_can addr;
  addr.can_family = AF_CAN;
  addr.can_ifindex = ifr.ifr_ifindex;
  bind(sock_fd_, (struct sockaddr*)&addr, sizeof(addr));
  ROS_INFO("socket bind address, socket id %d", sock_fd_);

  recv_filter[0].can_id = POSE_ANGLE_ID;
  recv_filter[1].can_id = FUSION_SPEED_ID;
  recv_filter[2].can_id = FUSION_LOCATION_XY_ID;
  recv_filter[3].can_id = FUSION_LOCATION_Z_ID;
  recv_filter[4].can_id = UAV_STATE_ID;
  recv_filter[5].can_id = IMU_RPY_RATE;
  recv_filter[6].can_id = RTK_ALT_ID;

  recv_filter[0].can_mask = 0x1FFFFFFF;
  recv_filter[1].can_mask = 0x1FFFFFFF;
  recv_filter[2].can_mask = 0x1FFFFFFF;
  recv_filter[3].can_mask = 0x1FFFFFFF;
  recv_filter[4].can_mask = 0x1FFFFFFF;
  recv_filter[5].can_mask = 0x1FFFFFFF;
  recv_filter[6].can_mask = 0x1FFFFFFF;

  int ret = setsockopt(sock_fd_, SOL_CAN_RAW, CAN_RAW_FILTER, &recv_filter,
                       sizeof(recv_filter));
  if (ret != 0) {
    ROS_ERROR("err can %d set filter failed!!", sock_fd_);
  }

  ret = setsockopt(sock_fd_, SOL_CAN_RAW, CAN_RAW_ERR_FILTER, &err_mask,
                   sizeof(err_mask));
  if (ret != 0) {
    ROS_ERROR("err can %d set mask failed!!", sock_fd_);
  }

  struct timeval timeout = {2, 0};  // 3s
  ret = setsockopt(sock_fd_, SOL_SOCKET, SO_RCVTIMEO, (const char*)&timeout,
                   sizeof(timeout));
  if (ret == 0) {
    ROS_INFO("can %d set done", sock_fd_);
  } else {
    ROS_ERROR("err can %d set timeout failed!!", sock_fd_);
  }
  ROS_INFO("RadarUAV Init done! \n");

  recv_thr_ = std::make_shared<std::thread>(&UAV::RecvLoop, this);
}

UAV::~UAV() {
  if (sock_fd_ != -1) {
    close(sock_fd_);
    sock_fd_ = -1;
  }
}

UAVPose UAV::GetPose() {
  std::unique_lock<std::mutex> lck(pose_mutex_);
  return uav_pose_;
}

bool UAV::Landing() { return landing_; }

void UAV::RecvLoop() {
  time_t current_time;

  while (true) {
    struct can_frame recv_frame;
    int nbytes = 0;

    memset(&recv_frame, 0, sizeof(can_frame));
    nbytes = read(sock_fd_, &recv_frame, sizeof(recv_frame));

    if (nbytes <= 0) {
      if (can_off_ == false) {
        ROS_ERROR("receive no message from CAN.");
        can_off_ = true;
      }
    } else {
      if (can_off_ == true) {
        ROS_INFO("receive message from CAN again.");
        can_off_ = false;
      }

      if ((recv_frame.can_id & 0x00FFFFFF) == UAV_STATE_ID) {
        ParseState(recv_frame.data);
      } else if ((recv_frame.can_id & 0x00FFFFFF) == POSE_ANGLE_ID) {
        ParseEulerAngle(recv_frame.data);
      } else if ((recv_frame.can_id & 0x00FFFFFF) == FUSION_SPEED_ID) {
        ParseVel(recv_frame.data);
      } else if ((recv_frame.can_id & 0x00FFFFFF) == FUSION_LOCATION_XY_ID) {
        ParsePosition(recv_frame.data);
      } else if ((recv_frame.can_id & 0x00FFFFFF) == FUSION_LOCATION_Z_ID) {
        ParseAlt(recv_frame.data);
      } else if ((recv_frame.can_id & 0x00FFFFFF) == IMU_RPY_RATE) {
        ParseEularRate(recv_frame.data);
      } else if ((recv_frame.can_id & 0x00FFFFFF) == RTK_ALT_ID) {
        ParseRtkAlt(recv_frame.data);
      } else {
        ROS_INFO("Radar recv useless can id :%#x", recv_frame.can_id);
      }
    }
  }
}

void UAV::ParseRtkAlt(unsigned char* data) {
  auto alt_int = net_switch_32bit_to_int(data[3], data[2], data[1], data[0]);
  rtk_alt_ = float(alt_int) * 0.01;
}

void UAV::ParseState(unsigned char* data) {
  bool armed = data[0] & 0x20;
  if (armed && !armed_ && (abs(uav_pose_.lat) > 0.1)) {
    SetHome(uav_pose_.lat, uav_pose_.lon, rtk_alt_);
    ROS_INFO("uav armed, set home location to (%f, %f, %f)", uav_pose_.lat,
             uav_pose_.lon, rtk_alt_);
  }

  armed_ = armed;
  landing_ = data[0] & 0x10;
  state_.fly_mode = data[0] & 0x0f;
  if (state_.fly_mode == 5) state_.track_id = data[4];
}

void UAV::ParseEulerAngle(unsigned char* data) {
  std::unique_lock<std::mutex> lck(pose_mutex_);
  short roll_original = net_switch_16bit_to_short(data[0], data[1]);
  short pitch_original = net_switch_16bit_to_short(data[2], data[3]);
  unsigned short yaw_original = net_switch_16bit_to_ushort(data[4], data[5]);
  uav_pose_.roll = roll_original * 0.01;
  uav_pose_.pitch = pitch_original * 0.01;
  uav_pose_.yaw = yaw_original * 0.01;
  // UpdateEulerRate();
}

void UAV::ParseEularRate(unsigned char* data) {
  std::unique_lock<std::mutex> lck(pose_mutex_);
  short roll_rate_original = net_switch_16bit_to_short(data[0], data[1]);
  short pitch_rate_original = net_switch_16bit_to_short(data[2], data[3]);
  short yaw_rate_original = net_switch_16bit_to_short(data[4], data[5]);
  uav_pose_.roll_rate = roll_rate_original * 0.01;
  uav_pose_.pitch_rate = pitch_rate_original * 0.01;
  uav_pose_.yaw_rate = yaw_rate_original * 0.01;
}

void UAV::ParseVel(unsigned char* data) {
  std::unique_lock<std::mutex> lck(pose_mutex_);
  short vel_n_original = net_switch_16bit_to_short(data[0], data[1]);
  short vel_e_original = net_switch_16bit_to_short(data[2], data[3]);
  short vel_u_original = net_switch_16bit_to_short(data[4], data[5]);
  uav_pose_.vel_n = vel_n_original * 0.01;
  uav_pose_.vel_e = vel_e_original * 0.01;
  uav_pose_.vel_u = vel_u_original * 0.01;
}

void UAV::ParsePosition(unsigned char* data) {
  std::unique_lock<std::mutex> lck(pose_mutex_);
  int lat_original =
      net_switch_32bit_to_int(data[0], data[1], data[2], data[3]);
  int lng_original =
      net_switch_32bit_to_int(data[4], data[5], data[6], data[7]);
  uav_pose_.lat = lat_original * 0.0000001;
  uav_pose_.lon = lng_original * 0.0000001;
  uav_pose_.x = Lon2M(uav_pose_.lon);
  uav_pose_.y = Lat2M(uav_pose_.lat);
}

void UAV::ParseAlt(unsigned char* data) {
  int alt_original =
      net_switch_32bit_to_int(data[0], data[1], data[2], data[3]);
  uav_pose_.alt = alt_original * 0.01;
}

void UAV::UpdateEulerRate() {
  uav_pose_.roll_rate =
      (uav_pose_.roll - uav_pose_pre_.roll) * EULER_ANGLE_UPDATE_HZ;
  uav_pose_pre_.roll = uav_pose_.roll;

  uav_pose_.pitch_rate =
      (uav_pose_.pitch - uav_pose_pre_.pitch) * EULER_ANGLE_UPDATE_HZ;
  uav_pose_pre_.pitch = uav_pose_.pitch;

  float yaw_vel_diff = (uav_pose_.yaw - uav_pose_pre_.yaw);
  if (yaw_vel_diff > 180.0) {
    yaw_vel_diff = yaw_vel_diff - 360.0;
  } else if (yaw_vel_diff < -180.0) {
    yaw_vel_diff = yaw_vel_diff + 360.0;
  }
  uav_pose_.yaw_rate = yaw_vel_diff * EULER_ANGLE_UPDATE_HZ;
  uav_pose_pre_.yaw = uav_pose_.yaw;
}

void UAV::SetHome(double latitude, double longitude, double alt) {
  home_lon_ = longitude;
  home_lat_ = latitude;
  home_rtk_alt_ = alt;
  home_x_ = home_lon_ / (360.0 / (40030173.0 * cos(home_lat_ * M_PI / 180.0)));
  home_y_ = home_lat_ / 0.00000899;
}

void UAV::GetHome(double& latitude, double& longitude, double& alt) {
  latitude = home_lat_;
  longitude = home_lon_;
  alt = home_rtk_alt_;
}

UAVState UAV::GetState() { return state_; }

double UAV::Lat2M(double latitude) { return latitude / 0.00000899 - home_y_; }

double UAV::Lon2M(double longitude) {
  return longitude / (360.0 / (40030173.0 * cos(home_lat_ * M_PI / 180.0))) -
         home_x_;
}
