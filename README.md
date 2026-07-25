# 智橘 - 基于 STM32 + FreeRTOS + OpenMV 的智能柑橘采摘机器人

![智橘机械臂实物](video_production/assets/robot_overview.jpg)

本项目是一套面向柑橘采摘场景的嵌入式视觉机械臂控制系统。系统以 **STM32F103** 为主控制器，运行 **FreeRTOS**，通过 **OpenMV** 完成橙色果实识别、位置偏差计算和距离估算，并控制双轮底盘与六路舵机机械臂完成目标搜索、底盘靠近、机械臂对准、抓取和抬升。

项目将视觉感知、运动控制和机械臂逆运动学组合为完整的自动抓取闭环，适合用于嵌入式开发、机器人控制、机器视觉和物联网竞赛等学习与实践场景。

## 核心功能

- **柑橘视觉识别**：OpenMV 基于 LAB 颜色阈值、面积、密度和圆度筛选目标
- **目标位置估算**：输出目标相对画面中心的偏移量、置信度、尺寸和估算距离
- **底盘自动寻果**：双轮差速底盘自动旋转搜索、调整方向并靠近目标
- **六路舵机控制**：软件时序生成多路舵机 PWM，支持按时间平滑插值运动
- **机械臂逆运动学**：根据目标三维坐标求解底座、肩部、肘部和腕部姿态
- **自动抓取状态机**：依次完成搜索、确认、准备、接近、下探、前推、夹取和抬升
- **多任务实时调度**：FreeRTOS 分离机械臂、底盘、视觉接收和状态指示任务
- **目标丢失保持**：短时遮挡时沿用最近一次有效视觉结果，降低控制抖动

## 系统架构

```text
                  UART 115200
OpenMV 摄像头  ----------------->  STM32F103 + FreeRTOS
  图像采集                         | 视觉数据解析
  颜色识别                         | 抓取状态机
  距离估算                         | 逆运动学求解
                                   |
                       +-----------+-----------+
                       |                       |
                 TB6612 电机驱动          六路舵机机械臂
                    双轮底盘          旋转 / 对准 / 抓取 / 抬升
```

FreeRTOS 中包含四个主要任务：

| 任务 | 优先级 | 作用 |
| --- | --- | --- |
| `armTask` | Above Normal | 执行抓取状态机和机械臂动作 |
| `visionTask` | Normal | 初始化并维护视觉串口数据 |
| `trackTask` | Normal | 控制底盘搜索、转向和靠近目标 |
| `ledTask` | Low | 系统运行状态指示 |

## 硬件组成

- STM32F103C8T6 最小系统板
- OpenMV 摄像头模块
- 六自由度舵机机械臂及夹爪
- TB6612FNG 双路直流电机驱动
- 两轮差速移动底盘
- 独立舵机电源及共地供电系统

### 主要接口

| 功能 | STM32 接口 | 说明 |
| --- | --- | --- |
| OpenMV 通信 | USART1 | 115200 baud，接收视觉结果 |
| 左右电机 PWM | TIM3 CH1 / CH2 | 底盘速度控制 |
| 电机方向与待机 | PB0、PB1、PB10、PB11、PB12 | TB6612 控制信号 |
| 六路舵机 | PB3、PB8、PB9、PB6、PB7、PB4 | TIM2 中断生成软件 PWM |

> 舵机和电机的瞬时电流较大，请使用独立稳定电源，并确保控制板、驱动板和舵机电源共地。实际接线前请再次核对自己的硬件版本。

## 视觉通信协议

OpenMV 通过串口周期发送一行 ASCII 数据：

```text
$ORANGE,found,dx,dy,dist_mm,conf,w,h\n
```

示例：

```text
$ORANGE,1,-18,7,230,82,92,88
```

| 字段 | 含义 |
| --- | --- |
| `found` | 是否检测到目标，`1` 表示检测到 |
| `dx` / `dy` | 目标中心相对画面中心的像素偏差 |
| `dist_mm` | 根据目标像素尺寸估算的距离，单位 mm |
| `conf` | 综合面积、形状和位置得到的置信度 |
| `w` / `h` | 目标包围框宽度和高度 |

## 软件环境

- STM32CubeMX / STM32CubeIDE
- ARM GNU Toolchain (`arm-none-eabi-gcc`)
- CMake 3.22 及以上
- Ninja
- OpenMV IDE

## 编译与烧录

### 使用 CMake

```bash
cmake --preset Debug
cmake --build --preset Debug
```

生成的固件位于 `build/Debug/`。可使用 STM32CubeProgrammer、ST-Link 或开发环境内置工具烧录。

### 使用 STM32CubeMX / CubeIDE

1. 使用 STM32CubeMX 打开 `jixiebi_c8_freertos.ioc`。
2. 检查时钟、USART1、TIM3 和 FreeRTOS 配置。
3. 生成或导入 STM32CubeIDE 工程，编译并烧录固件。
4. 使用 OpenMV IDE 打开 `openmv/ganju.py`，根据现场光照调整 LAB 阈值后运行脚本。

## 目录结构

```text
.
├── Core/
│   ├── Inc/                  # 应用模块与外设头文件
│   └── Src/                  # 状态机、运动学、舵机、电机和视觉通信
├── Drivers/                  # STM32 HAL 与 CMSIS 驱动
├── Middlewares/              # FreeRTOS 中间件
├── cmake/stm32cubemx/        # CubeMX 生成的 CMake 配置
├── openmv/ganju.py           # OpenMV 柑橘识别程序
├── video_production/assets/  # 项目展示图片
├── jixiebi_c8_freertos.ioc   # STM32CubeMX 工程配置
├── CMakeLists.txt            # CMake 工程入口
└── CMakePresets.json         # Debug / Release 编译预设
```

## 工作流程

1. OpenMV 在 QVGA 图像中识别橙色目标并发送视觉数据。
2. STM32 连续确认目标有效性，过滤瞬时误识别和过期数据。
3. 底盘旋转搜索并根据 `dx` 修正方向，根据 `dist_mm` 靠近目标。
4. 机械臂切换到搜索姿态，结合视觉偏差构造目标空间坐标。
5. 逆运动学求解各关节目标脉宽，舵机平滑移动到接近和抓取姿态。
6. 夹爪闭合并抬升，完成一次自动抓取流程。

## 参数标定

实际效果受镜头、舵机安装角度、机械臂连杆尺寸、供电和环境光影响，部署时建议依次标定：

1. 在 OpenMV IDE 中调整 `ORANGE_THRESHOLDS`，确保不同光照下能稳定分割果实。
2. 使用已知距离和目标直径修正 `FOCAL_LENGTH_PX`。
3. 按机械结构测量并修改 `app_kinematics.c` 中的连杆长度和舵机零点。
4. 调整 `freertos.c` 中的搜索姿态、抓取高度、相机到夹爪偏移和底盘阈值。
5. 先拆除负载或抬起底盘进行单模块测试，再执行完整抓取流程。

## 说明

本仓库为实体样机的开发工程，机械尺寸、舵机方向和视觉阈值均带有当前样机的标定参数。将代码迁移到其他硬件时，请先完成限位和零点校准，避免机械臂碰撞。

## License

本项目仅供学习、交流与竞赛参考。第三方 HAL、CMSIS 和 FreeRTOS 组件遵循其各自许可证。
