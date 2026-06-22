/**
 * @file config_store.cpp
 * @brief 控制器参数缓存、文件读写、上位机调参解析与控制器同步实现
 */

#include "config_store.hpp"

#include <fstream>
#include <string>
#include <cstring>
#include <cstdlib>
#include <cstdio>

// ==================== 参数缓存定义（默认值 = 当前 close_loop.cpp 硬编码值） ====================

// 速度目标
float cache_speed_target = 90.0f;

// 速度环 PID（左右统一）
float cache_speed_kp = 0.8f;
float cache_speed_ki = 3.0f;
float cache_speed_kd = 0.0f;

// 方向环 PID
float cache_direction_kp = 0.333f;
float cache_direction_ki = 0.0f;
float cache_direction_kd = 1.19f;

// 角速度环 PID
float cache_angle_kp = 0.18f;
float cache_angle_ki = 0.0f;
float cache_angle_kd = 0.0f;

// ==================== 文件读写 ====================

/**
 * @brief 从配置文件读取参数到缓存并写入控制器
 * @param config_file 配置文件路径
 *
 * 文件格式：每行 key:value（与 TCP 协议一致）
 *   speed_target:90.0
 *   speed_p:0.8
 *   speed_i:3.0
 *   ...
 */
void param_loading_from_file(const char* config_file)
{
    std::ifstream file(config_file);
    if (!file.is_open())
    {
        printf("[CONFIG] 配置文件 %s 打开失败，使用默认参数\r\n", config_file);
        param_setting();
        return;
    }

    std::string line;
    int count = 0;

    while (std::getline(file, line))
    {
        // 跳过空行和注释
        if (line.empty() || line[0] == '#')
            continue;

        if (parseAndUpdateParameter(line))
            count++;
    }

    file.close();
    printf("[CONFIG] 从文件加载 %d 个参数\r\n", count);
    param_setting();
}

/**
 * @brief 将缓存参数写入控制器对象
 *
 * 缓存 → close_loop.cpp 中的 struct PID 变量
 * 下一帧 Pit_Fuwu() 自动使用新参数
 */
void param_setting()
{
    // === 速度目标 ===
    speed_target = cache_speed_target;

    // === 速度环 PID（左右统一） ===
    pid_left_speed.Kp  = cache_speed_kp;
    pid_left_speed.Ki  = cache_speed_ki;
    pid_left_speed.Kd  = cache_speed_kd;
    pid_right_speed.Kp = cache_speed_kp;
    pid_right_speed.Ki = cache_speed_ki;
    pid_right_speed.Kd = cache_speed_kd;

    // === 方向环 PID ===
    pid_motor_run.Kp = cache_direction_kp;
    pid_motor_run.Ki = cache_direction_ki;
    pid_motor_run.Kd = cache_direction_kd;

    // === 角速度环 PID ===
    pid_gyro.Kp = cache_angle_kp;
    pid_gyro.Ki = cache_angle_ki;
    pid_gyro.Kd = cache_angle_kd;

    printf("[CONFIG] 参数已写入控制器\r\n");
}

/**
 * @brief 将当前缓存参数写入配置文件
 * @return true 写入成功，false 写入失败
 */
bool write_param_into_file()
{
    std::ofstream file("/home/root/run/car_config.txt");
    if (!file.is_open())
    {
        printf("[CONFIG] 错误：无法打开配置文件进行写入\r\n");
        return false;
    }

    file << "# SmartCar 控制器参数配置文件\n";
    file << "# 格式: key:value（与 TCP 调参协议一致）\n";
    file << "\n";

    file << "speed_target:" << cache_speed_target << "\n";
    file << "speed_p:"      << cache_speed_kp      << "\n";
    file << "speed_i:"      << cache_speed_ki      << "\n";
    file << "speed_d:"      << cache_speed_kd      << "\n";
    file << "direction_p:"  << cache_direction_kp  << "\n";
    file << "direction_i:"  << cache_direction_ki  << "\n";
    file << "direction_d:"  << cache_direction_kd  << "\n";
    file << "angle_p:"      << cache_angle_kp      << "\n";
    file << "angle_i:"      << cache_angle_ki      << "\n";
    file << "angle_d:"      << cache_angle_kd      << "\n";

    if (file.fail())
    {
        printf("[CONFIG] 错误：写入配置文件失败\r\n");
        file.close();
        return false;
    }

    file.close();
    printf("[CONFIG] 配置文件保存成功: /home/root/run/car_config.txt\r\n");
    return true;
}

// ==================== 参数打印 ====================

/**
 * @brief 打印当前所有控制器参数
 */
void param_print()
{
    printf("\r\n========== 当前控制器参数 ==========\r\n");

    printf("[速度目标]\r\n");
    printf("  speed_target = %.1f\r\n", cache_speed_target);

    printf("[速度环 PID] (左右统一)\r\n");
    printf("  speed_p = %.3f, speed_i = %.3f, speed_d = %.3f\r\n",
           cache_speed_kp, cache_speed_ki, cache_speed_kd);
    printf("  实际: L_Kp=%.3f L_Ki=%.3f L_Kd=%.3f  R_Kp=%.3f R_Ki=%.3f R_Kd=%.3f\r\n",
           pid_left_speed.Kp, pid_left_speed.Ki, pid_left_speed.Kd,
           pid_right_speed.Kp, pid_right_speed.Ki, pid_right_speed.Kd);

    printf("[方向环 PID]\r\n");
    printf("  direction_p = %.3f, direction_i = %.3f, direction_d = %.3f\r\n",
           cache_direction_kp, cache_direction_ki, cache_direction_kd);
    printf("  实际: Kp=%.3f Ki=%.3f Kd=%.3f\r\n",
           pid_motor_run.Kp, pid_motor_run.Ki, pid_motor_run.Kd);

    printf("[角速度环 PID]\r\n");
    printf("  angle_p = %.3f, angle_i = %.3f, angle_d = %.3f\r\n",
           cache_angle_kp, cache_angle_ki, cache_angle_kd);
    printf("  实际: Kp=%.3f Ki=%.3f Kd=%.3f\r\n",
           pid_gyro.Kp, pid_gyro.Ki, pid_gyro.Kd);

    printf("====================================\r\n\r\n");
    fflush(stdout);
}

// ==================== TCP 参数解析 ====================

/**
 * @brief 解析上位机传入的一行参数并更新缓存，立即生效
 * @param line 参数行，格式为 key:value
 * @return true 解析成功，false 未识别或格式错误
 */
bool parseAndUpdateParameter(const std::string& line)
{
    // 查找冒号分隔符
    size_t colon_pos = line.find(':');
    if (colon_pos == std::string::npos)
        return false;

    std::string key = line.substr(0, colon_pos);
    std::string value_str = line.substr(colon_pos + 1);

    // 去除可能的空格和换行符
    key.erase(0, key.find_first_not_of(" \t\r\n"));
    key.erase(key.find_last_not_of(" \t\r\n") + 1);
    value_str.erase(0, value_str.find_first_not_of(" \t\r\n"));
    value_str.erase(value_str.find_last_not_of(" \t\r\n") + 1);

    // 处理末尾的 'f' 后缀（兼容 "90.0f" 格式）
    if (!value_str.empty() && value_str.back() == 'f')
        value_str.pop_back();

    float value = std::stof(value_str);

    // ============ 速度目标 ============
    if (key == "speed_target")
    {
        cache_speed_target = value;
        speed_target = value;
        printf("[CONFIG] update speed_target: %.3f\r\n", value);
    }

    // ============ 速度环 PID（左右统一） ============
    else if (key == "speed_p")
    {
        cache_speed_kp = value;
        pid_left_speed.Kp = value;
        pid_right_speed.Kp = value;
        printf("[CONFIG] update speed_p: %.3f\r\n", value);
    }
    else if (key == "speed_i")
    {
        cache_speed_ki = value;
        pid_left_speed.Ki = value;
        pid_right_speed.Ki = value;
        printf("[CONFIG] update speed_i: %.3f\r\n", value);
    }
    else if (key == "speed_d")
    {
        cache_speed_kd = value;
        pid_left_speed.Kd = value;
        pid_right_speed.Kd = value;
        printf("[CONFIG] update speed_d: %.3f\r\n", value);
    }

    // ============ 方向环 PID ============
    else if (key == "direction_p")
    {
        cache_direction_kp = value;
        pid_motor_run.Kp = value;
        printf("[CONFIG] update direction_p: %.3f\r\n", value);
    }
    else if (key == "direction_i")
    {
        cache_direction_ki = value;
        pid_motor_run.Ki = value;
        printf("[CONFIG] update direction_i: %.3f\r\n", value);
    }
    else if (key == "direction_d")
    {
        cache_direction_kd = value;
        pid_motor_run.Kd = value;
        printf("[CONFIG] update direction_d: %.3f\r\n", value);
    }

    // ============ 角速度环 PID ============
    else if (key == "angle_p")
    {
        cache_angle_kp = value;
        pid_motor_run.Kp_gyro = value;
        printf("[CONFIG] update angle_p: %.3f\r\n", value);
    }
    else if (key == "angle_i")
    {
        cache_angle_ki = value;
        pid_motor_run.Ki_gyro = value;
        printf("[CONFIG] update angle_i: %.3f\r\n", value);
    }
    else if (key == "angle_d")
    {
        cache_angle_kd = value;
        pid_motor_run.Kd_gyro = value;
        printf("[CONFIG] update angle_d: %.3f\r\n", value);
    }

    else
    {
        printf("[CONFIG] ERROR: unknown key \"%s\"\r\n", key.c_str());
        return false;
    }

    return true;
}

// ==================== 命令处理 ====================

/**
 * @brief 处理 READ 命令：从文件重新加载参数
 */
void handleReadCommand()
{
    param_loading_from_file("/home/root/run/car_config.txt");
    printf("[CONFIG] READ: 已从文件重新加载参数\r\n");
    param_print();
}

/**
 * @brief 处理 WRITE 命令：将当前参数写入文件
 * @param client TCP 客户端对象
 * @return true 写入成功
 */
bool handleWriteCommand(TCPClient& client)
{
    if (write_param_into_file())
    {
        // 回传当前参数确认
        client.sendFormattedData("speed_target:%.3f\r\n", cache_speed_target);
        client.sendFormattedData("speed_p:%.3f\r\n", cache_speed_kp);
        client.sendFormattedData("speed_i:%.3f\r\n", cache_speed_ki);
        client.sendFormattedData("speed_d:%.3f\r\n", cache_speed_kd);
        client.sendFormattedData("direction_p:%.3f\r\n", cache_direction_kp);
        client.sendFormattedData("direction_i:%.3f\r\n", cache_direction_ki);
        client.sendFormattedData("direction_d:%.3f\r\n", cache_direction_kd);
        client.sendFormattedData("angle_p:%.3f\r\n", cache_angle_kp);
        client.sendFormattedData("angle_i:%.3f\r\n", cache_angle_ki);
        client.sendFormattedData("angle_d:%.3f\r\n", cache_angle_kd);
        printf("[CONFIG] WRITE: 已保存并回传所有参数\r\n");
        return true;
    }
    return false;
}
