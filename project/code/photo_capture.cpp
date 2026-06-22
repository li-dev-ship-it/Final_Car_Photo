#include "photo_capture.hpp"
#include "TCPClient.hpp"
#include <cstdio>
#include <cstdint>

std::mutex              photo_mutex;
std::vector<uint8_t>    photo_jpeg_buf;
volatile bool           photo_ready   = false;
volatile bool           photo_request = false;
volatile int            photo_quality = 90;

void save_photo(const cv::Mat& bgr_frame, int quality)
{
    if (bgr_frame.empty()) return;

    std::lock_guard<std::mutex> lock(photo_mutex);
    std::vector<int> params = {cv::IMWRITE_JPEG_QUALITY, quality};
    photo_jpeg_buf.clear();
    cv::imencode(".jpg", bgr_frame, photo_jpeg_buf, params);
    photo_ready = true;
    printf("[PHOTO] captured %zu bytes (quality=%d)\r\n",
           photo_jpeg_buf.size(), quality);
}

bool send_photo(TCPClient& cl)
{
    std::lock_guard<std::mutex> lock(photo_mutex);
    if (!photo_ready || photo_jpeg_buf.empty())
        return false;

    size_t total = photo_jpeg_buf.size();

    char header[64];
    snprintf(header, sizeof(header), "PHOTO %zu\r\n", total);
    cl.sendData(std::string(header));

    const size_t CHUNK = 4096;
    for (size_t off = 0; off < total; off += CHUNK)
    {
        size_t len = (total - off > CHUNK) ? CHUNK : (total - off);
        cl.sendData(std::string(
            reinterpret_cast<const char*>(photo_jpeg_buf.data() + off), len));
    }

    printf("[PHOTO] sent %zu bytes to PC\r\n", total);
    photo_ready = false;
    photo_jpeg_buf.clear();
    return true;
}
