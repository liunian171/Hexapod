# 六足机器人步态控制系统

## 项目概述

本项目是一个基于Arduino的六足机器人步态控制系统，采用四层架构设计，实现了从高层步态规划到底层舵机驱动的完整控制链。

## 系统架构

```
┌─────────────────────────────────────────────────────────────┐
│                      结构层 (Structure Layer)                │
│                   时序管理、步态组协调                        │
│                        CommandLayer                          │
├─────────────────────────────────────────────────────────────┤
│                      控制层 (Control Layer)                  │
│                  相位管理、子相位生命周期                     │
│                         Phase Class                          │
├─────────────────────────────────────────────────────────────┤
│                      打包层 (Package Layer)                  │
│               角度分割、平滑运动、微步控制                    │
│                       LegGroup Class                         │
├─────────────────────────────────────────────────────────────┤
│                      驱动层 (Driver Layer)                   │
│                   PWM信号生成、舵机控制                       │
│                  PCA9685 / LU9685 Class                      │
└─────────────────────────────────────────────────────────────┘
```

### 层次说明

| 层次 | 职责 | 关键类 | 数据单位 |
|------|------|--------|----------|
| 结构层 | 时序调度、步态组协调 | CommandLayer | 步态周期 |
| 控制层 | 相位管理、子相位分解 | Phase | 大相位/子相位 |
| 打包层 | 角度分割、平滑运动 | LegGroup | 微步(step) |
| 驱动层 | PWM输出、舵机控制 | PCA9685/LU9685 | 角度值 |

## 目录结构

```
Hexapod/
├── include/                        # 头文件
│   ├── pca9685.h                  # PCA9685驱动头文件
│   ├── lu9685.h                   # LU9685驱动头文件(备用)
│   ├── new_leggroup.h             # LegGroup头文件
│   ├── phase.h                    # Phase头文件
│   ├── phasemap.h                 # 相位映射表定义
│   └── command_layer.h            # 命令层头文件
├── src/                            # 源文件
│   ├── pca9685.cpp                # PCA9685驱动实现
│   ├── lu9685.cpp                 # LU9685驱动实现(备用)
│   ├── new_leggroup.cpp           # LegGroup实现
│   ├── phase.cpp                  # Phase实现
│   ├── command_layer.cpp          # 命令层实现
│   └── main.cpp                   # 测试入口
├── README.md                       # 本文档
└── platformio.ini                  # PlatformIO配置
```

## 硬件配置

### PCA9685地址

| 步态组 | I2C地址 | 宏定义 |
|:---|:---:|:---|
| 步态A组(左前+右中+左后) | 0x40 | PCA_ADDR_GROUP_A |
| 步态B组(右前+左中+右后) | 0x41 | PCA_ADDR_GROUP_B |

### 通道布局

| 通道 | 电机 | 说明 |
|:---:|:---|:---|
| 0-2 | 电机A(髋) | 角度范围 80°~100°，90°=中立 |
| 3-5 | 电机B(膝) | 90°=直(下)，100°=弯(上) |
| 6-8 | 电机C(踝) | 固定180° |
| 9-15 | 预留 | 固定90° |

## 核心概念

### 1. 运动层次分解

```
步态周期 (Gait Cycle)
└── 时序 (Time Sequence)
└── 大相位 (Phase)
└── 子相位 (Sub-Phase)
└── 微步 (Step)
```

### 2. 三角步态原理

六足机器人分为两个步态组，始终执行相反相位，保证至少3条腿着地：

- **步态A组**：左前腿 + 右中腿 + 左后腿
- **步态B组**：右前腿 + 左中腿 + 右后腿

每个步态组包含9个舵机（3条腿 × 3个关节），使用一块PCA9685驱动。

### 3. 时间参数

| 参数 | 值 | 说明 |
|------|-----|------|
| TIME_INTERVAL | 200ms | 微步时间间隔 |
| 运动子相位持续时间 | 600ms | 每个运动动作（=3个微步） |
| 保持子相位持续时间 | 400ms | 等待舵机物理到位（=2个微步） |
| 摆动相总时间 | 2000ms | 4个子相位（运动+保持+运动+保持） |
| 支撑相总时间 | 2000ms | 4个子相位（运动+保持+运动+保持） |
| 完整步态周期 | 4000ms | 2个时序切换 |

### 4. 子相位设计（保持子相位）

每个运动子相位后插入一个保持子相位（角度与运动终点相同），解决舵机**PWM信号到位 ≠ 物理到位**的问题：

```
LiftFront(600ms) → Hold(400ms,角度不变) → BackSwing(600ms) → Hold(400ms,角度不变)
   ↑                        ↑                        ↑                        ↑
   电机运动              等待停稳                 电机运动              等待停稳
```

## 各层详细说明

### 驱动层 (Driver Layer)

**文件**：`pca9685.h/cpp`, `lu9685.h/cpp`

**职责**：
- 封装I2C通信协议
- 角度值(0-180°)到PWM脉宽(0.5ms-2.5ms)的转换
- 批量设置多通道舵机角度

**PCA9685关键参数**：
- PWM频率：50Hz（20ms周期，舵机标准）
- 角度映射：0°→102计数，180°→512计数
- 通道数：16个（实际使用9个）

**API**：
```cpp
pca9685(uint16_t addr);           // 构造函数，I2C地址
void begin();                     // 初始化，设置PWM频率
void set_all_ch(uint8_t* angle);  // 设置所有通道角度
```

***

### 打包层 (Package Layer)

**文件**：`new_leggroup.h/cpp`

**职责**：
- 接收目标角度和持续时间
- 将运动分割为等时微步（每200ms一步）
- 计算每步的角度增量，处理非整除情况
- 按固定时间间隔输出PWM信号

**核心算法**：
```
step_counts = ceil(phase_time / TIME_INTERVAL)
step_angle[i] = (target[i] - origin[i]) / (step_counts - 1)
remained_angle[i] = 余数补偿
```

**API**：
```cpp
void set_origin(uint8_t* angle);                              // 同步origin_angle与物理位置
void angle_phase_receive(uint8_t* angle, uint16_t phase_time); // 接收子相位
void data_processing();                                        // 计算微步分割
leggroup_send_state send_data();                              // 执行微步(非阻塞)
```

***

### 控制层 (Control Layer)

**文件**：`phase.h/cpp`, `phasemap.h`

**职责**：
- 管理一个大相位（摆动相/支撑相）的完整生命周期
- 协调多个子相位的顺序执行
- 通过状态机实现接收→处理→发送的三阶段流水线

**状态机**：
```
IDLE → RECEIVE_READY → RECEIVING → PROCESS_READY → PROCESSING
    → SEND_READY → SENDING → SON_PHASE_FINISH → PROCESS_READY (循环)
    → PHASE_FINISH → IDLE
```

**数据结构**：
```cpp
// 子相位
struct sonphase {
    uint8_t angle[16];   // 目标角度数组
    uint16_t duration;   // 持续时间(ms)
};

// 大相位映射表
struct phase_map {
    phase_type type;          // 相位类型(摆动/支撑)
    sonphase* sub_phases;    // 子相位数组
    uint8_t count;           // 子相位数量
};
```

**API**：
```cpp
void receving(phase_map& map);   // 接收大相位数据
void processing();               // 处理当前子相位
void sending();                  // 驱动微步执行(多次调用)
```

**相位定义**：

| 大相位 | 子相位 | 髋A角度 | 膝B角度 | 持续时间 |
|:---|:---|:---:|:---:|:---:|
| 摆动相(足空中) | LiftFront(前抬) | 100° | 90→**100**° | 600ms |
| 摆动相(足空中) | HoldLiftFront(保持) | 100° | 100° | 400ms |
| 摆动相(足空中) | BackSwing(后摆) | 100→**80**° | 100° | 600ms |
| 摆动相(足空中) | HoldBackSwing(保持) | 80° | 100° | 400ms |
| 支撑相(足着地) | LandBack(后放) | 80° | 100→**90**° | 600ms |
| 支撑相(足着地) | HoldLandBack(保持) | 80° | 90° | 400ms |
| 支撑相(足着地) | ForwardPush(前推) | 80→**100**° | 90° | 600ms |
| 支撑相(足着地) | HoldForwardPush(保持) | 100° | 90° | 400ms |

**足端运动轨迹（从右侧看，顺时针）**：
```
下前(LiftFront) → 上前(Hold) → 上后(BackSwing) → 上后(Hold)
→ 下后(LandBack) → 下后(Hold) → 下前(ForwardPush) → 下前(Hold) → ...
```

***

### 结构层 (Structure Layer)

**文件**：`command_layer.h/cpp`

**职责**：
- 管理多个步态组的时序协调
- 实现六足机器人的交替三角步态（tripod gait）
- 控制步态周期循环

**时序设计**（2个时序交替，不是4个）：

```
时序1: A组→摆动相(空中)，B组→支撑相(着地)
时序2: A组→支撑相(着地)，B组→摆动相(空中)
(循环)
```

**设计要点**：
- 两组步态始终执行相反的相位（摆动↔支撑）
- 保证至少3条腿着地（三角支撑）
- 时序切换时协调两组同时完成当前大相位

## 数据流

### 完整数据流图

```
phasemap.h (原始数据)
  │  LIFT_FRONT_ANGLE = {100,100,...,100}
  │  LIFT_FRONT_DURATION = 600
  ↓
CommandLayer (时序调度)
  │  decide: A组→摆动相，B组→支撑相
  ↓
Phase::receving() (接收大相位)
  │  复制子相位数组
  │  current_sonphaseIndex = 0
  ↓
Phase::processing() (处理子相位)
  │  取出 LiftFront
  │  传给 LegGroup
  ↓
LegGroup::angle_phase_receive() (接收)
  │  存储目标角度
  │  step_counts = (600+200-1)/200 = 3
  ↓
LegGroup::data_processing() (分割)
  │  step_angle[i] = (100-90)/(3-1) = 5°
  │  remained_angle[i] = (100-90) - 5*2 = 0°
  ↓
LegGroup::send_data() × 3次 (执行)
  │  第1次: origin += 5° → 95° → PWM输出 (SENDING)
  │  第2次: origin += 5° → 100° → PWM输出 (SENDING)
  │  第3次: origin += 0° → 100° → PWM输出 (SEND_OK)
  │  完成: current_send_state = SEND_OK, step_process_counts = 0
  ↓
Phase::sending() 检测子相位完成
  │  current_sonphaseIndex++ → 1
  │  state = SON_PHASE_FINISH
  ↓
Loop 下一个子相位...
```

## 状态机协作

```
CommandLayer    Phase           LegGroup        PCA9685
    │              │                │               │
    ├─start()──→  │                │               │
    │              ├─receving()──→ │               │
    │              │                ├─set_origin()  │(物理到位)
    │              │                │               │
    │              ├─processing()─→│               │
    │              │                ├─angle_receive │
    │              │                ├─data_process  │
    │              │                │               │
    │              ├─sending()───→ │               │
    │              │                ├─send_data()──→│→PWM输出(第1步)
    │              │                ├─send_data()──→│→PWM输出(第2步)
    │              │                ├─send_data()──→│→PWM输出(最后步)
    │              │                ├─完成          │
    │              ├─下一子相位     │               │
    │              │                ├─send_data()──→│→PWM输出
    │              │                ├─...            │
    │              ├─大相位完成     │               │
    ├─切换时序──→  │                │               │
    │              ├─receving()     │               │    (分配相反相位)
    └─循环         └─               └─               └─
```

## 快速开始

### 硬件要求

- Arduino开发板（Uno/Mega等）
- 2× PCA9685舵机驱动板
- 18× 舵机（每腿3个关节）
- I2C连接线

### 软件依赖

```ini
[env:uno]
platform = atmelavr
board = uno
framework = arduino
lib_deps = 
    adafruit/Adafruit PWM Servo Driver Library@^3.0.3
```

### 测试程序

```cpp
// main.cpp - 完整三角步态测试
#include "pca9685.h"
#include "new_leggroup.h"
#include "phase.h"
#include "phasemap.h"
#include "command_layer.h"

pca9685 pcaA(PCA_ADDR_GROUP_A);
leggroup legA(pcaA);
phase phaseA(legA);

pca9685 pcaB(PCA_ADDR_GROUP_B);
leggroup legB(pcaB);
phase phaseB(legB);

command_layer cmd(phaseA, phaseB);

void setup() {
    Serial.begin(9600);
    pcaA.begin();
    pcaB.begin();

    uint8_t neutral[CH_NUM] = {90,90,90, 90,90,90, 180,180,180, 90,90,90,90,90,90,90};
    pcaA.set_all_ch(neutral);
    pcaB.set_all_ch(neutral);
    legA.set_origin(neutral);
    legB.set_origin(neutral);
    delay(3000);

    cmd.start();
}

void loop() {
    cmd.update();
}
```

## 调试输出

串口输出格式（9600波特率）：

```
Cyc=0 T1 A:I0/4 S1/3 Ha90 | B:I0/4 S0/3 Ha100
```

| 字段 | 说明 |
|:---|:---|
| Cyc | 完整步态周期计数 |
| T1/T2 | 当前时序（1=A摆动B支撑, 2=A支撑B摆动） |
| A:I0/4 | A组当前子相位索引/总数 |
| A:S1/3 | A组当前微步/总微步 |
| A:Ha90 | A组髋关节当前角度 |

## 扩展计划

- [x] 实现CommandLayer时序调度（2时序交替 + 保持子相位）
- [ ] 添加运动学逆解（角度计算）
- [ ] 支持多种步态（三角步态、波浪步态、转向步态）
- [ ] 添加串口命令控制
- [ ] 实现传感器反馈（IMU、足端压力）
- [ ] 上位机可视化界面

## 许可证

MIT License
