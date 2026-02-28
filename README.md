# STM32底盘代码 - 全自动网球收发球机器人控制系统

## 项目简介

本项目是基于STM32F4系列微控制器的机器人底盘控制系统，用于全自动网球收发球机器人。

## 硬件平台

- **主控芯片**: STM32F407/STM32F401
- **开发环境**: Keil MDK-ARM
- **实时操作系统**: FreeRTOS

## 项目结构

```
STM32底盘代码/
├── BALANCE/          # 平衡控制算法
│   ├── balance.c/h   # 平衡控制核心
│   ├── control.c/h   # 运动控制
│   ├── filter.c/h    # 传感器滤波
│   └── ...
├── CORE/             # ARM Cortex-M4 核心文件
│   ├── startup_stm32f40_41xxx.s  # 启动文件
│   └── core_cm4.h    # CMSIS核心头文件
├── FWLIB/            # STM32标准库
│   ├── inc/          # 头文件
│   └── src/          # 源文件
├── FreeRTOS/         # FreeRTOS实时操作系统
│   ├── include/      # 头文件
│   ├── portable/     # 移植文件
│   └── ...
├── HARDWARE/         # 硬件驱动
│   ├── motor.c/h     # 电机驱动
│   ├── encoder.c/h   # 编码器读取
│   ├── MPU6050/      # IMU传感器
│   ├── usartx.c/h    # 串口通信
│   └── ...
├── SYSTEM/           # 系统文件
│   ├── delay/        # 延时函数
│   ├── sys/          # 系统配置
│   └── usart/        # 串口配置
├── USER/             # 用户代码
│   ├── main.c        # 主程序入口
│   ├── stm32f4xx_it.c # 中断服务
│   └── WHEELTEC.uvprojx # Keil工程文件
└── OBJ/              # 编译输出目录
```

## 主要功能

- **运动控制**: 差速驱动控制，支持前进、后退、转向
- **速度同步**: 双电机速度同步优化
- **姿态检测**: 基于MPU6050的姿态测量
- **通信接口**: 串口通信，支持与上位机通信
- **实时系统**: 基于FreeRTOS的多任务调度

## 编译与烧录

1. 使用Keil MDK-ARM打开 `USER/WHEELTEC.uvprojx`
2. 配置J-Link/ST-Link调试器
3. 编译并下载到STM32开发板

## 作者

- 付士超
- 学号: 2105760105

## 许可证

本项目仅供学习研究使用。
