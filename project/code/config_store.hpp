#pragma once
#ifndef __CONFIG_STORE_HPP__
#define __CONFIG_STORE_HPP__

/**
 * @file config_store.hpp
 * @brief 控制器参数缓存、文件读写与 TCP 调参接口声明
 *
 * 设计思路：
 *   参数缓存（本文件的 extern 变量）是"中间层"
 *     上位机 TCP → parseAndUpdateParameter() → 缓存 → param_setting() → PID struct
 *     配置文件 → param_loading_from_file()   → 缓存 → param_setting() → PID struct
 *     保存     → write_param_into_file()     → 缓存 → /home/root/run/car_config.txt
 */

#include "zf_common_headfile.hpp"
#include "close_loop.hpp"
#include "TCPClient.hpp"
#include <string>

// ==================== 参数缓存变量 ====================
// 速度目标
extern float cache_speed_target;

// 速度环 PID（左右统一，参考 tem 的 speed_p/i/d）
extern float cache_speed_kp;
extern float cache_speed_ki;
extern float cache_speed_kd;

// 方向环 PID（参考 tem 的 direction_p/i/d）
extern float cache_direction_kp;
extern float cache_direction_ki;
extern float cache_direction_kd;

// 角速度环 PID（参考 tem 的 angle_p/i/d）
extern float cache_angle_kp;
extern float cache_angle_ki;
extern float cache_angle_kd;

// ==================== 函数声明 ====================

/**
 * @brief 从配置文件读取参数到缓存并写入控制器
 * @param config_file 配置文件路径
 */
void param_loading_from_file(const char* config_file);

/**
 * @brief 将缓存参数写入控制器对象 (PID structs)
 */
void param_setting();

/**
 * @brief 将当前缓存参数写入配置文件
 * @return true 写入成功，false 写入失败
 */
bool write_param_into_file();

/**
 * @brief 打印当前所有控制器参数
 */
void param_print();

/**
 * @brief 解析上位机传入的一行参数并更新缓存，立即生效
 * @param line 参数行，格式为 key:value
 * @return true 解析成功，false 未识别或格式错误
 */
bool parseAndUpdateParameter(const std::string& line);

/**
 * @brief 处理 READ 命令：从文件重新加载参数
 */
void handleReadCommand();

/**
 * @brief 处理 WRITE 命令：将当前参数写入文件
 * @param client TCP 客户端对象
 * @return true 写入成功
 */
bool handleWriteCommand(TCPClient& client);

#endif // __CONFIG_STORE_HPP__
