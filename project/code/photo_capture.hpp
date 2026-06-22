#pragma once
#ifndef __PHOTO_CAPTURE_HPP__
#define __PHOTO_CAPTURE_HPP__

#include <opencv2/opencv.hpp>
#include <vector>
#include <mutex>
#include <cstdint>

class TCPClient;

extern std::mutex             photo_mutex;
extern std::vector<uint8_t>   photo_jpeg_buf;
extern volatile bool          photo_ready;
extern volatile bool          photo_request;
extern volatile int           photo_quality;

void save_photo(const cv::Mat& bgr_frame, int quality = 90);

// 通过 TCP 发送已缓存的照片 (龙芯 SDK 中 "client" 被宏定义了，参数名用 cl)
bool send_photo(TCPClient& cl);

#endif
