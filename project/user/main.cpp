/****************************************************************************
 * SmartCar 视觉巡线系统 + 拍照功能 — 主入口
 *
 * 新功能: 按下 KEY2 一键拍高分辨率照，JPEG 编码后通过 TCP 传回 PC
 *         实时逐飞助手上位机图像不受影响
 *
 * 架构：
 *   主循环 (帧率驱动)            定时器中断 (5ms / 200Hz)
 *   ├─ TCP 命令接收              ├─ Key_Tick()
 *   ├─ 图像处理                  ├─ gyroscope_get_gyro()
 *   ├─ 可视化发送                ├─ encoder_update()
 *   ├─ 遥测回传                  └─ Pit_Fuwu() → 方向环 + 速度环 + 电机
 *   ├─ 照片发送
 *   └─ 按键处理
 *
 * TCP 协议 (端口 CONFIG_PORT):
 *   STOP/TURN     — 总开关
 *   PHOTO_SNAP    — 远程触发拍照 (等同按 KEY2)
 *   SPEED_ON/OFF  — 速度环独立开关
 *   DIR_ON/OFF    — 方向环独立开关
 *   ALL_ON/OFF    — 全开/全关
 *   STATUS        — 回传控制位状态
 *   PRINT         — 打印全部参数
 *   READ/WRITE    — 文件读写参数
 *   key:value     — 单个参数实时更新
 *
 * 照片协议 (同一 TCP 连接):
 *   车→PC: PHOTO <size_bytes>\r\n  + JPEG 二进制数据
 ****************************************************************************/

#include "zf_common_headfile.hpp"
#include "tuoluo.hpp"
#include "encoder.hpp"
#include "deal_img.hpp"
#include "close_loop.hpp"
#include "Key.hpp"
#include "vofa.hpp"
#include "Ring.hpp"
#include "cross.hpp"
#include "menu.hpp"
#include "motor.hpp"
#include "config_store.hpp"
#include "TCPClient.hpp"
#include "photo_capture.hpp"

#include <chrono>
#include <iostream>
#include <thread>
#include <mutex>
#include <string>

// ============================================================================
// 1. 网络配置
// ============================================================================
#define CONFIG_SERVER_IP  "192.168.43.184"
#define CONFIG_PORT       8087

#define ENABLE_VISUALIZATION    0
#define VIS_SEND_GRAY           1   // 1=灰度图  0=二值化黑白图
#define SERCH_PLAN              0   // 巡线环策略 1为双串，0为三串

#define ENABLE_GYRO_STEP_TUNING    1
#define GYRO_STEP_HIGH_TARGET      200.0f
#define GYRO_STEP_LOW_TARGET       -200.0f
#define GYRO_STEP_INTERVAL_TICKS   400

#if ENABLE_VISUALIZATION
#define SERVER_IP    "192.168.43.184"
#define VIS_PORT     8086
#define BOUNDARY_NUM 800
#define IMG_W        160
#define IMG_H        60
#define SEND_CNT  UVC_FPS/4
#endif

// ============================================================================
// 2. 控制标志
// ============================================================================
bool speed_control_enable     = false;
bool direction_control_enable = true;

// ============================================================================
// 3. 可视化相关变量 (仅 ENABLE_VISUALIZATION=1 时编译)
// ============================================================================

zf_driver_tcp_client tcp_client_dev;

// 调参 TCP 客户端
TCPClient config_client;
bool     config_ok = false;

// 遥测帧计数
static int telemetry_frame_cnt = 0;

#if ENABLE_GYRO_STEP_TUNING
static float gyro_step_target_now = GYRO_STEP_HIGH_TARGET;

static float gyro_step_target_update(void)
{
    static uint32 step_ticks = 0;
    step_ticks++;
    uint32 phase = (step_ticks / GYRO_STEP_INTERVAL_TICKS) & 1U;
    gyro_step_target_now = (phase == 0U) ? GYRO_STEP_HIGH_TARGET : GYRO_STEP_LOW_TARGET;
    return gyro_step_target_now;
}
#endif

// 图像处理锁
std::mutex img_mutex;
volatile bool img_ready = false;

#if ENABLE_VISUALIZATION
uint8 image_copy_gray[IMG_H][IMG_W];

uint8 xy_x1_boundary[BOUNDARY_NUM];
uint8 xy_y1_boundary[BOUNDARY_NUM];
uint8 xy_x2_boundary[BOUNDARY_NUM];
uint8 xy_y2_boundary[BOUNDARY_NUM];
uint8 xy_x3_boundary[BOUNDARY_NUM];
uint8 xy_y3_boundary[BOUNDARY_NUM];

extern zf_device_uvc uvc_dev;
extern uint8  imgotsu[60][160];
extern uint16 points_l[800][2];
extern uint16 points_r[800][2];
extern uint16 guide_line[800][2];
extern int    l_data_statics;
extern int    r_data_statics;
extern uint16 mid_count;

uint32 tcp_send_wrap(const uint8 *buf, uint32 len)
{
    return tcp_client_dev.send_data(buf, len);
}

uint32 tcp_read_wrap(uint8 *buf, uint32 len)
{
    return tcp_client_dev.read_data(buf, len);
}

static int copy_pts_to_boundary(uint16 pts[][2], int num,
                                uint8 *x_buf, uint8 *y_buf)
{
    int n = (num > BOUNDARY_NUM) ? BOUNDARY_NUM : num;
    for (int i = 0; i < n; i++)
    {
        int x = pts[i][0];
        int y = pts[i][1];
        if (x < 0)      x = 0;
        if (x >= IMG_W) x = IMG_W - 1;
        if (y < 0)      y = 0;
        if (y >= IMG_H) y = IMG_H - 1;
        x_buf[i] = (uint8)x;
        y_buf[i] = (uint8)y;
    }
    return n;
}

static int visualization_init(void)
{
    if (tcp_client_dev.init(SERVER_IP, VIS_PORT) != 0)
    {
        printf("[VIS] tcp_client error, visualization disabled\r\n");
        return -1;
    }
    printf("[VIS] tcp_client ok\r\n");
    seekfree_assistant_interface_init(tcp_send_wrap, tcp_read_wrap);
    seekfree_assistant_camera_information_config(
        SEEKFREE_ASSISTANT_MT9V03X,
        image_copy_gray[0], IMG_W, IMG_H);
    seekfree_assistant_camera_boundary_config(
        XY_BOUNDARY, 0,
        xy_x1_boundary, xy_x2_boundary, xy_x3_boundary,
        xy_y1_boundary, xy_y2_boundary, xy_y3_boundary);
    return 0;
}

static void imgotsu_to_gray(void)
{
#if VIS_SEND_GRAY
    extern uint8 imggray[60][160];
    memcpy(image_copy_gray, imggray, IMG_H * IMG_W * sizeof(uint8));
#else
    memcpy(image_copy_gray, imgotsu, IMG_H * IMG_W * sizeof(uint8));
#endif
    for (int y = 0; y < IMG_H; y++)
        image_copy_gray[y][80] = 128;

    extern uint16 points_l[800][2], points_r[800][2];
    extern int Lpt_l[], Lpt_r[], Lptl_num, Lptr_num;

    for (int i = 0; i < Lptl_num; i++)
    {
        int cx = points_l[Lpt_l[i]][0];
        int cy = points_l[Lpt_l[i]][1];
        for (int dx = -2; dx <= 2; dx++)
            for (int dy = -2; dy <= 2; dy++)
                if (cx+dx >= 0 && cx+dx < IMG_W && cy+dy >= 0 && cy+dy < IMG_H)
                    image_copy_gray[cy+dy][cx+dx] = 128;
    }
    for (int i = 0; i < Lptr_num; i++)
    {
        int cx = points_r[Lpt_r[i]][0];
        int cy = points_r[Lpt_r[i]][1];
        for (int dx = -2; dx <= 2; dx++)
            for (int dy = -2; dy <= 2; dy++)
                if (cx+dx >= 0 && cx+dx < IMG_W && cy+dy >= 0 && cy+dy < IMG_H)
                    image_copy_gray[cy+dy][cx+dx] = 200;
    }
}

static void visualization_send(void)
{
    static int skip_cnt = 0;
    if (++skip_cnt < SEND_CNT) return;
    skip_cnt = 0;

    imgotsu_to_gray();

    int l_num = copy_pts_to_boundary(points_l,   l_data_statics,
                                     xy_x1_boundary, xy_y1_boundary);
    int r_num = copy_pts_to_boundary(points_r,   r_data_statics,
                                     xy_x2_boundary, xy_y2_boundary);
    int m_num = copy_pts_to_boundary(guide_line, (int)mid_count,
                                     xy_x3_boundary, xy_y3_boundary);

    int send_num = l_num;
    if (r_num > send_num) send_num = r_num;
    if (m_num > send_num) send_num = m_num;

    seekfree_assistant_camera_boundary_config(
        XY_BOUNDARY, send_num,
        xy_x1_boundary, xy_x2_boundary, xy_x3_boundary,
        xy_y1_boundary, xy_y2_boundary, xy_y3_boundary);

    seekfree_assistant_camera_send();
}
#endif  // ENABLE_VISUALIZATION

// --------------------------------------------------------------------------
// 遥测回传 (每 5 帧发 1 次)
// --------------------------------------------------------------------------
static void send_telemetry(void)
{
    if (!config_ok) return;
    config_client.sendFormattedData(
        "%d,%d,%.3f,%.3f,%.3f,%.1f,%.1f,%.1f,%d,%d\r\n",
        speed_L, speed_R,
        Error, correct_L,
        avl_gyro_z,
        speed_target,
        out_L, out_R,
        speed_control_enable, direction_control_enable);
}

// --------------------------------------------------------------------------
// TCP 命令分发
// --------------------------------------------------------------------------
static void dispatch_tcp_command(const std::string &cmd)
{
    if (cmd == "WRITE")
    {
        handleWriteCommand(config_client);
    }
    else if (cmd == "READ")
    {
        handleReadCommand();
    }
    else if (cmd == "PHOTO_SNAP")
    {
        photo_request = true;
        printf("[PHOTO] remote trigger from PC\r\n");
    }
    else if (cmd == "STOP")
    {
        speed_control_enable = false;
        out_L = out_R = 0;
        motor_control(0, 0);
        printf("[CONFIG] STOP: 电机停止\r\n");
    }
    else if (cmd == "TURN")
    {
        if (!speed_control_enable)
        {
            speed_control_enable = true;
            printf("[CONFIG] TURN: 电机启动\r\n");
        }
        else
        {
            speed_control_enable = false;
            out_L = out_R = 0;
            motor_control(0, 0);
            printf("[CONFIG] TURN: 电机停止\r\n");
        }
    }
    else
    {
        parseAndUpdateParameter(cmd);
    }
}

// ============================================================================
// 4. 控制变量与函数
// ============================================================================
zf_driver_pit pit_timer;
UartVofa*     vofa = nullptr;

std::mutex display_mutex;
int  ex_sp_l, ex_sp_r;
float error_filter = 0;

void Pit_Fuwu(void)
{
    Error = calculate_error();
    static float error_filt = 0;
    error_filt = 0.4f * error_filt + 0.6f * Error;

    if (direction_control_enable)
    {
        direction_return(error_filt);
#if ENABLE_GYRO_STEP_TUNING
        expect_gyro = gyro_step_target_update();
#endif
        gyro_loop();
    }
    else
    {
        correct_L = 0;
    }

    float target_adjusted = adaptive_speed_target(speed_target, error_filt, white_row, YY);
    if (cross_state == CROSS_IN)
        target_adjusted *= 0.85f;

    soft_start(target_adjusted);
    loop_speed_LR(target_a_L, target_a_R);

    if (speed_control_enable)
        motor_control(out_L, out_R);
    else
        motor_control(0, 0);
}

// ============================================================================
// 5. 5ms 定时器回调
// ============================================================================
void pit_callback()
{
    Key_Tick();
    gyroscope_get_gyro();
    encoder_update();

    ex_sp_l = speed_target + correct_L;
    ex_sp_r = speed_target - correct_L;

    if (ring_ctrl.time_counter > 0)
    {
        ring_ctrl.time_counter--;
        if (ring_ctrl.time_counter <= 0)
            ring_ctrl.time_counter = 0;
    }

    // ---- 按键启停 ----
    if (Key_Check(KEY0, KEY_SINGLE)) speed_control_enable = true;
    if (Key_Check(KEY1, KEY_SINGLE)) speed_control_enable = false;

    // ---- 拍照按键 (KEY2) ----
    if (Key_Check(KEY2, KEY_SINGLE) || Key_Check(KEY2, KEY_DOWN))
    {
        photo_request = true;
        printf("[PHOTO] KEY2 pressed, capturing...\r\n");
    }

    Pit_Fuwu();
}

// ============================================================================
// 6. 视觉线程
// ============================================================================
void image_thread()
{
    while (1)
    {
        if (uvc_dev.wait_image_refresh() == 0)
        {
            std::unique_lock<std::mutex> lock(frame_mutex, std::try_to_lock);
            if (!lock.owns_lock() || img_ready)
                continue;

            deal_image();
            img_ready = true;
        }
    }
}

// ============================================================================
// 7. PC 端照片接收工具 (打印到 stdout，方便写脚本保存)
// ============================================================================
static void print_photo_receiver_help()
{
    printf("\r\n============================================\r\n");
    printf("📷 Photo Capture Ready\r\n");
    printf("   PC 端用 netcat 接收照片:\r\n");
    printf("   nc -l 8087 > photo.jpg\r\n");
    printf("   或 Python 脚本: python3 photo_receiver.py\r\n");
    printf("   按键: KEY2 拍一张  |  TCP: PHOTO_SNAP\r\n");
    printf("============================================\r\n\r\n");
}

// ============================================================================
// 8. 主函数
// ============================================================================
int main()
{
    // ---- 硬件初始化 ----
    imu_init();
    motor_init();

    vofa = new UartVofa("/dev/ttyS0");

    if (uvc_dev.init(UVC_PATH) < 0)
        return -1;

#if ENABLE_VISUALIZATION
    bool vis_ok = (visualization_init() == 0);
#endif

    param_loading_from_file("/home/root/run/car_config.txt");
    param_print();

    config_ok = config_client.connect(CONFIG_SERVER_IP, CONFIG_PORT);
    if (!config_ok)
        printf("[CONFIG] TCP config channel failed, IP=%s Port=%d\r\n",
               CONFIG_SERVER_IP, CONFIG_PORT);
    else
    {
        printf("[CONFIG] TCP config channel connected, IP=%s Port=%d\r\n",
               CONFIG_SERVER_IP, CONFIG_PORT);
        print_photo_receiver_help();
    }

    // ---- 启动 5ms 定时器 ----
    pit_timer.init_ms(5, pit_callback);

    // ---- 图像处理子线程 ----
    std::thread t_img(image_thread);

    // ---- 主循环 ----
    while (1)
    {
        // ---- TCP 命令接收 (非阻塞) ----
        std::string cmd;
        if (config_ok && config_client.receiveLine(cmd, 10))
        {
            cmd.erase(cmd.find_last_not_of("\r\n") + 1);
            dispatch_tcp_command(cmd);
        }

        // ---- 图像处理结果 ----
        bool need_send = false;
        {
            std::lock_guard<std::mutex> lock(frame_mutex);
            if (img_ready)
            {
                img_ready = false;
                need_send = true;
            }
        }

        if (need_send)
        {
#if ENABLE_VISUALIZATION
            std::lock_guard<std::mutex> lock(frame_mutex);
            if (vis_ok)
                visualization_send();
#endif

            if (++telemetry_frame_cnt >= 5)
            {
                send_telemetry();
                telemetry_frame_cnt = 0;
            }
        }

        // ---- 照片发送 (有就发，不阻塞) ----
        if (config_ok && photo_ready)
        {
            send_photo(config_client);
        }
    }

    return 0;
}
