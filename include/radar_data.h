
/**
 * \file radar_data.h
 * \author Hua Su (hsu@topxgun.com)
 * \brief radar data type
 * \version 0.1
 * \date 2024-08-06
 *
 * @copyright Copyright (c) 2024
 *
 */

#ifndef RADAR_DATA_H
#define RADAR_DATA_H

#include <ros/ros.h>

#include <arpa/inet.h>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <iostream>
#include <memory>
#include <queue>
#include <string>
#include <sys/socket.h>
#include <thread>
#include <vector>

#include "uav.h"

// from 2023, with rcs, vel...
typedef struct RadarPointV3 {
  uint8_t frame_id : 4;
  uint8_t target_id : 4;
  int8_t rcs : 8;
  int16_t _vel : 10;
  uint8_t frame_type : 2;
  uint8_t _x_l : 4;
  uint8_t _x_h : 8;
  uint8_t _y_l : 8;
  uint8_t _y_h : 4;
  uint8_t _z_l : 4;
  uint8_t _z_h : 8;

  inline float vel()  // @0.1m/s
  {
    return _vel * 0.1;
  };

  inline float x()  // @0.1m
  {
    return ((int16_t)(((_x_h << 4) + _x_l) << 4) >> 4) * 0.1;
  };

  inline float y()  // @0.1m
  {
    return ((int16_t)(((_y_h << 8) + _y_l) << 4) >> 4) * 0.1;
  };

  inline float z()  // @0.1m
  {
    return ((int16_t)(((_z_h << 4) + _z_l) << 4) >> 4) * 0.1;
  }
} RadarPointV3;

typedef struct RadarPoint {
  float x;
  float y;
  float z;
  int rcs;
  float vel;
  uint16_t frame_id;
  uint16_t target_id;
  inline void parse_v3(unsigned char* p_data) {
    RadarPointV3* p_v3 = (RadarPointV3*)p_data;
    x = p_v3->x();
    y = p_v3->y();
    z = p_v3->z();
    rcs = p_v3->rcs;
    vel = p_v3->vel();
    frame_id = p_v3->frame_id;
    target_id = p_v3->target_id;
  };
} RadarPoint;

/* MINDCRUISE
    Message:
    |  2 |      2      |    2    |  1-248  |  2  |
    | ID | Data Length | Counter | Payload | CRC |

    ID:
        0x100 Detection List Header
        0x101 Detection List

    Detection List Header Message:
    |    2    |      2      |          2           |    2     |
    | version | frame count | number of detections | reserved |

    Detection Message:
    |  2 |   2   |   4   |    2    |    2    |     2     |  2  |  2  |  1 |  1 |
   2   |   1  |  1 | * 10 | id | flags | range | doppler | azimuth | elevation |
   rcs | snr | dc | ec | frame | beam | ec |
*/
#define DETECTION_SIZE 24
#define LISTEN_PORT 9999
#define MESSAGE_LENGTH_MIN 9

enum MessageID {
  DETECTION_TIME_STAMP = 0x001,
  DETECTION_LIST_HEADER = 0x100,
  DETECTION_LIST = 0x101,
  DETECTION_LIST_END = 0X1FF
};

struct Message {
  uint16_t id;
  uint16_t data_length;
  uint16_t counter;
  std::string payload;
  uint16_t crc;
};

struct Header {
  uint16_t version;
  uint16_t frame_count;
  uint16_t detection_number;
  uint16_t reserved;
};

struct Detection {
  uint16_t id;
  uint16_t flags;
  int32_t range_;
  int16_t doppler_;
  int16_t azimuth_;
  int16_t elevation_;
  int16_t rcs_;
  int16_t snr;
  uint8_t doppler_confidence;
  uint8_t exist_confidence;
  uint16_t frame;
  uint8_t beam;
  uint8_t ext_counter;

  float range;
  float azimuth;
  float elevation;
  float vel;
  float rcs;

  Detection(const char* data) {
    memcpy(this, data, DETECTION_SIZE);
    range = range_ / 100.0;
    azimuth = azimuth_ / 100.0;
    elevation = elevation_ / 100.0;
    vel = doppler_ / 100.0;
    rcs = rcs_ / 256.0;
  }

  Detection(const RadarPoint& data) {
    range = data.x;
    azimuth = data.y;
    elevation = data.z;
    vel = data.vel;
    rcs = data.rcs;
    snr = 0;
  }
};

struct DetectionList {
  Header header;
  ros::Time timestamp;
  std::vector<std::shared_ptr<Detection>> detections;
  UAVPose uav_pose;
};

#endif  // RADAR_DATA_H