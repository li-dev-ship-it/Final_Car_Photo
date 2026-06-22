# Final_Car_Photo — 智能车按键拍照系统 🏎️📷

> 基于龙芯 LS2K0300 智能车的功能型拍照扩展项目。
> 按下板载按键（相当于快门），摄像头抓拍全分辨率照片，通过 WiFi 实时传回 PC 上位机。

## ✨ 核心功能

| 功能 | 触发方式 | 说明 |
|------|----------|------|
| 📸 一键拍照 | 按下 KEY2 | 抓拍当前帧 → JPEG 编码 → TCP 发往 PC |
| 🖥️ 远程拍照 | TCP 命令 `PHOTO_SNAP` | 上位机/脚本远程触发 |
| 📊 实时图像 | 逐飞上位机 | 60×160 巡线图不受影响 |
| 🎮 启停控制 | KEY0/KEY1 或 TCP STOP/TURN | 电机安全启停 |
| 🛡️ 丢线保护 | 自动检测 | 出赛道自动停车 |

## 🚀 快速开始

### 编译（在龙芯板子上）
```bash
cd ~/桌面/XNJdocu/Final_Car_Photo/project/user
bash build_all.sh
```

### PC 端接收照片

**开机前先启动接收程序：**

```bash
# 安装依赖
pip install opencv-python  # 仅验证照片需要

# 启动接收（会持续监听）
cd tools
python photo_receiver.py --port 8087 --dir ./photos/
```

> ⚠️ **重要：** 每次用车前，先在上位机运行 `photo_receiver.py`！
> 车启动后自动连接，按下 KEY2 照片即刻传回。

### 照片协议

```
车 → PC (同一 TCP 连接):
  PHOTO <字节数>\r\n
  <JPEG 二进制数据>
```

## 🎯 按键说明

| 按键 | 功能 |
|------|------|
| KEY0 | 🟢 启动电机 |
| KEY1 | 🔴 停止电机 |
| KEY2 | 📷 拍照上传 |

## 📁 项目结构

```
Final_Car_Photo/
├── libraries/           # 逐飞开源库（龙芯交叉编译）
├── project/
│   ├── code/            # 核心代码
│   │   ├── Key.cpp/hpp           # 按键状态机
│   │   ├── deal_img.cpp/hpp      # 图像处理 + 拍照钩子
│   │   ├── photo_capture.cpp/hpp # 📷 JPEG编码 + TCP发送
│   │   ├── close_loop.cpp/hpp    # PID闭环控制
│   │   ├── TCPClient.cpp/hpp     # TCP客户端
│   │   └── ...                   # 其他模块
│   └── user/
│       ├── main.cpp              # 主程序入口
│       ├── CMakeLists.txt        # 构建配置
│       └── build.sh              # 编译脚本
└── tools/
    └── photo_receiver.py         # PC端照片接收器
```

## 🔧 技术要点

- **平台：** 龙芯 LS2K0300 (loongarch64)
- **摄像头：** UVC 协议，OpenCV VideoCapture
- **图像处理：** 大津法二值化、边缘检测、中线提取
- **控制算法：** 串级 PID（位置环 + 速度环 + 陀螺仪阻尼）
- **网络通信：** TCP/IP，WiFi 局域网
- **照片格式：** 全分辨率 (640×480) JPEG，质量 92%
- **编译工具链：** loongarch64-linux-gnu-g++ (GCC 8.3)

## 📝 TCP 命令参考

```
STOP          — 紧急停车
TURN          — 启停切换
PHOTO_SNAP    — 远程触发拍照
WRITE         — 写入配置参数
READ          — 读取配置参数
key:value     — 动态调参（如 P:2.5）
```

## ⚙️ 网络配置

默认配置在 `project/user/main.cpp` 顶部：
```cpp
#define CONFIG_SERVER_IP  "192.168.43.184"  // PC IP
#define CONFIG_PORT       8087               // 通信端口
```

---

📬 基于 [逐飞科技](https://www.seekfree.com) 开源库构建 · 龙芯 LS2K0300 平台
