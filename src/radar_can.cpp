#include "radar_can.h"

RadarCan::RadarCan(std::shared_ptr<UAV> uav, std::string can_id) {
  uav_ = uav;
  can_id_ = can_id;

  sock_fd_ = -1;
  recv_thr_ = nullptr;
  working_ = false;
  can_off_ = false;
  terrain_last_frame_id_ = -1;
  landing_ = true;
  terrain_update_time_ = -1;
  last_update_time_ = -1;
}

RadarCan::~RadarCan() {}

void RadarCan::Start() {
  if (working_) return;
  working_ = true;

  // Init can bus
  InitSocket();
  ROS_INFO("RadarCan Init done! \n");

  recv_thr_ = std::make_shared<std::thread>(&RadarCan::RecvLoop, this);
}

bool RadarCan::Stop() {
  if (!working_) return true;
  working_ = false;

  if (recv_thr_ != nullptr) {
    recv_thr_->join();
    recv_thr_ = nullptr;
  }

  if (sock_fd_ != -1) {
    close(sock_fd_);
    sock_fd_ = -1;
  }

  return true;
}

bool RadarCan::Clear() {
  terrain_ptc_recv_mutex_.lock();
  while (!terrain_ptc_recv_deque_.empty()) terrain_ptc_recv_deque_.pop_front();
  terrain_ptc_recv_mutex_.unlock();
  return true;
}

void RadarCan::InitSocket() {
  struct ifreq ifr;
  struct can_filter recv_filter[2];
  can_err_mask_t err_mask = (CAN_ERR_TX_TIMEOUT | CAN_ERR_BUSOFF);

  /*建立套接字，设置为原始套接字，原始CAN协议 */
  sock_fd_ = socket(PF_CAN, SOCK_RAW, CAN_RAW);

  /*以下是对CAN接口进行初始化，如设置CAN接口名，即当我们用ifconfig命令时显示的名字
   */
  strcpy(ifr.ifr_name, can_id_.c_str());
  ioctl(sock_fd_, SIOCGIFINDEX, &ifr);
  ROS_INFO(" can_ifindex = %x", ifr.ifr_ifindex);

  /*设置CAN协议 */
  struct sockaddr_can addr;
  addr.can_family = AF_CAN;
  addr.can_ifindex = ifr.ifr_ifindex;

  /*将刚生成的套接字与网络地址进行绑定*/
  bind(sock_fd_, (struct sockaddr*)&addr, sizeof(addr));
  ROS_INFO("socket bind address, socket id %d", sock_fd_);

  recv_filter[0].can_id = TERRIAN_RADAR_MULTI_ID;
  recv_filter[1].can_id = TERRIAN_DEVICE_ID;

  recv_filter[0].can_mask = 0x1FFFFFFF;
  recv_filter[1].can_mask = 0x1FFFFFFF;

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

  struct timeval timeout = {2, 0};  // 2s
  ret = setsockopt(sock_fd_, SOL_SOCKET, SO_RCVTIMEO, (const char*)&timeout,
                   sizeof(timeout));
  if (ret == 0) {
    ROS_INFO("can %d set done", sock_fd_);
  } else {
    ROS_ERROR("err can %d set timeout failed!!", sock_fd_);
  }
}

void RadarCan::RecvLoop() {
  std::shared_ptr<DetectionList> terrain_frame = nullptr;
  while (true) {
    struct can_frame recv_frame;
    int nbytes = 0;

    memset(&recv_frame, 0, sizeof(can_frame));
    nbytes = read(sock_fd_, &recv_frame, sizeof(recv_frame));

    if (nbytes <= 0) {
      if (can_off_ == false) {
        ROS_WARN("receive no message from CAN.");
        can_off_ = true;
      }
    } else {
      if (can_off_ == true) {
        ROS_INFO("receive message from CAN again.");
        can_off_ = false;
      }

      if (recv_frame.can_dlc < 8) {
        ROS_WARN("recv from can_id %x is incomplete", recv_frame.can_id);
        return;
      }

      if ((recv_frame.can_id & 0x1FFFFFFF) == TERRIAN_RADAR_MULTI_ID) {
        terrain_update_time_ = ros::Time::now().toSec();
        RadarPoint target;
        target.parse_v3(recv_frame.data);
        std::shared_ptr<Detection> detection =
            std::make_shared<Detection>(target);
        // new frame come.
        if (target.frame_id != terrain_last_frame_id_) {
          if (terrain_frame && !landing_) {
            terrain_ptc_recv_mutex_.lock();
            terrain_ptc_recv_deque_.push_back(terrain_frame);
            LogFrame(terrain_frame);
            terrain_ptc_recv_mutex_.unlock();
          };
          // // print frame frequcency.
          // auto curr_update_time = ros::Time::now().toSec();
          // if (last_update_time_ > 0) {
          //   ROS_INFO("[RadarCan] Get Frames, Skip time is %f ms!",
          //            (curr_update_time - last_update_time_) * 1000);
          // }
          // last_update_time_ = curr_update_time;

          terrain_frame = std::make_shared<DetectionList>();
          terrain_frame->header.version = TYPE_TERRIAN_MUTI_RADAR;
          terrain_frame->uav_pose = uav_->GetPose();
          terrain_frame->timestamp = ros::Time::now();
          terrain_last_frame_id_ = target.frame_id;
        }
        if (terrain_frame) {
          float x = detection->range;
          float y = detection->azimuth;
          float z = detection->elevation;
          float distance = std::sqrt(x * x + y * y + z * z);
          bool valid = !(distance < 0.5 || std::abs(detection->vel) > 2.5 ||
                         detection->rcs < -40);
          if (valid) {
            terrain_frame->detections.push_back(detection);
          }
        }
      }
    }

    // create new after takeoff.
    if (!uav_->Landing() && landing_) {
      CreateLog();
      terrain_frame = nullptr;
    }

    // flush log after landing.
    if (uav_->Landing() && !landing_) {
      terrain_log_.flush();
    }
    landing_ = uav_->Landing();

    // 0.5S内未能接收到雷达数据，则认为雷达工作异常
    auto current_time = ros::Time::now().toSec();
    double duration = current_time - terrain_update_time_;
    bool update_flag = duration > RADAR_RECEIVE_TIMEOUT_S;
    // ROS_INFO("terrain dutation: %f ", duration);

    if (update_flag) {
      terrain_connected_ = false;
    } else {
      terrain_connected_ = true;
    }
  }
}

bool RadarCan::Is_Connect() { return terrain_connected_; }

std::vector<std::shared_ptr<DetectionList>> RadarCan::GetFrames() {
  std::vector<std::shared_ptr<DetectionList>> terrain_frames;

  terrain_ptc_recv_mutex_.lock();
  while (!terrain_ptc_recv_deque_.empty()) {
    terrain_frames.push_back(terrain_ptc_recv_deque_.front());
    terrain_ptc_recv_deque_.pop_front();
  }
  terrain_ptc_recv_mutex_.unlock();
  return terrain_frames;
}

void RadarCan::CreateLog() {
  if (terrain_log_.is_open()) terrain_log_.close();

  auto now = std::chrono::system_clock::now();
  auto in_time_t = std::chrono::system_clock::to_time_t(now);
  tm time_tm = *localtime(&in_time_t);
  char time_str[80];
  strftime(time_str, sizeof(time_str), "%y%m%d%H%M%S", &time_tm);

  // 获取雷达数据存储路径
  std::string terrian_log_path;
  char* log_dir = getenv("ROS_LOG_DIR");
  if (log_dir != NULL) {
    terrian_log_path = std::string(log_dir) + "/" + TERRIAN_LOG_FILE + "_" +
                       time_str + ".data";
  } else {
    ROS_ERROR("can't read env $ROS_LOG_DIR");
  }

  // 创建雷达数据存储文件
  // std::cout << terrian_log_path.c_str() << std::endl; // for debug
  terrain_log_.open(terrian_log_path.c_str());
  if (!terrain_log_.is_open()) {
    ROS_ERROR("failed to create terrain point cloud log !!!");
  } else {
    ROS_INFO("create terrain point cloud log: %s", terrian_log_path.c_str());
    terrain_log_.setf(std::ios::fixed, std::ios::floatfield);
  }
}

void RadarCan::LogFrame(std::shared_ptr<DetectionList> f) {
  if (!terrain_log_.is_open()) return;

  // GetLocalTime(time_str_);

  auto radar_type = 0;
  auto install_angle = 8.5;
  auto uav = f->uav_pose;

  // format: time version coord_type radar_type uav_x uav_y uav_z toland_height
  // vel_east vel_north vel_up
  terrain_log_ << std::setiosflags(std::ios::fixed) << "\n"
               << std::setprecision(8) << time_str_ << " " << 200 << " " << 0
               << " " << radar_type << " " << std::setprecision(2) << uav.x
               << " " << uav.y << " " << uav.alt << " " << std::setprecision(1)
               << 0.0 << " " << uav.vel_e << " " << uav.vel_n << " "
               << uav.vel_u << " ";

  // format: roll pitch yaw roll_rate pitch_rate yaw_rate
  terrain_log_ << std::setiosflags(std::ios::fixed) << std::setprecision(2)
               << uav.roll << " " << uav.pitch << " " << uav.yaw << " "
               << uav.roll_rate << " " << uav.pitch_rate << " " << uav.yaw_rate
               << " ";

  // format: install_angle
  terrain_log_ << std::setiosflags(std::ios::fixed) << std::setprecision(1)
               << install_angle << " ";

  for (auto ob : f->detections) {
    // format: x y z velocity rcs confidence beam id flags snr
    // doppler_confidence frame ext_counter
    terrain_log_ << std::setiosflags(std::ios::fixed) << " "
                 << std::setprecision(2) << ob->range << " " << ob->azimuth
                 << " " << ob->elevation << " " << ob->vel << " " << ob->rcs
                 << " ";
  }
  // terrain_log_.flush(); // for debug
}