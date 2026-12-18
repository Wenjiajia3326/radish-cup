# 萝卜杯

这是基于 STM32F103RCTx、FreeRTOS 和四轮麦克纳姆底盘的 RoboMaster 小车电控工程。项目负责底盘运动、四轮速度闭环、灰度循迹、路线选择、汇合、圆环、红绿灯停车、第二段断线通过和终点停车。视觉程序运行在 MaixCAM 上，通过串口向主控发送数字牌和灯色消息。

## 当前自动流程

```text
遥控器切换自动模式
        ↓
视觉识别数字牌并发送路线
        ↓
起步慢速前进，避开启动区反光
        ↓
检测到有效黑线，进入普通循迹
        ↓
连续确认五路全黑，执行路线选择
        ↓
第一段循迹
        ↓
折线或曲线执行汇合，直角路线直接循迹
        ↓
圆环进入、绕圈和出圈
        ↓
出口后的红绿灯区域
        ↓
红灯或黄灯停车，绿灯确认后继续
        ↓
第二段普通循迹
        ↓
转角确认后开启断线直行窗口
        ↓
重新接线并循迹到终点
        ↓
底盘停稳，通知自动机械臂执行放置
```

## 红蓝路线

视觉发送路线编号后，主控按照队伍颜色映射方向。

| 路线编号 | 路线 | 红方 | 蓝方 |
|---:|---|---|---|
| 1 | 折线 | 左转 | 右转 |
| 2 | 直角 | 直行 | 直行 |
| 3 | 曲线 | 右转 | 左转 |

VS Code 中保留两个主要烧录入口。

- `红方视觉选路（遥控启动）`
- `蓝方视觉选路（遥控启动）`

两个入口都要求先由遥控器切换自动模式。上电后保持遥控待命。

## 软件分层

```text
Core / FreeRTOS
    └── 周期调度与模式互锁
application
    ├── app_robot                 整机模式
    ├── app_line_task             自动任务阶段
    ├── app_remote_line           灰度采样与循迹调用
    ├── app_line_route            起步选路
    ├── app_line_merge            折线和曲线汇合
    ├── app_line_ring             圆环过程
    ├── app_lap_trial             圆环里程和出口
    ├── app_line_tunnel           断线窗口和终点
    ├── app_chassis_control       速度斜坡、里程和底盘控制
    ├── app_chassis_wheels.cpp    四轮输出与速度闭环接口
    ├── app_vision                视觉串口和消息过滤
    └── app_auto_arm              循迹完成后的自动放置
components
    ├── line                     探头图案分析
    ├── line_follow              普通循迹、PD、记忆和异常图案处理
    └── mecanum                  麦轮运动学
bsp
    ├── 灰度探头
    ├── 电机
    ├── 编码器
    └── 串口和日志
```

普通循迹算法位于 `components/line_follow.c`。应用层负责选择当前任务，底盘层负责速度斜坡、运动学和四轮 PI。行为树目前是后续架构学习方向，比赛版本仍使用现有状态机任务链。

## 通信系统

### 串口分配

| 通道 | 硬件接口 | 连接对象 | 接收方式 |
|---|---|---|---|
| 视觉 | USART3 | MaixCAM | DMA |
| 遥控 | UART4 | 手持遥控器 | DMA |
| 舵机 | UART5 | 总线舵机 | 单字节中断 |
| 调试日志 | USART3 TX | 调试终端 | 阻塞发送 |

串口抽象位于 `bsp/bsp_uart.c` 和 `bsp/bsp_uart.h`。视觉和遥控使用环形缓冲区，主循环通过协议解析器取出完整帧，舵机通道使用中断接收。

### 遥控通信

`components/remote_protocol.c` 负责检查帧头、协议版本、类型、长度和 CRC8，并解析摇杆、按键、模式、地形和槽位字段。`application/app_remote.c` 根据有效帧更新遥控状态，超过失联时间后调用 `App_Robot_OnLinkLost()`，整机回到安全模式并停止底盘出力。

遥控模式由 `application/app_robot.c` 管理，当前主要包括自动模式、手动底盘模式、机械臂调试模式和底盘调试模式。模式切换由遥控帧触发，自动流程由 `app_line_task.c` 推进。

### 视觉通信协议

视觉协议定义在 `components/vision_protocol.h` 和 `components/vision_protocol.c`。帧格式如下：

```text
AA 55 VER TYPE LEN DATA CRC8
```

| 类型 | 数值 | 内容 |
|---|---:|---|
| 路线 | `0x10` | 数字牌路线1、2、3，置信度、有效期和序号 |
| 灯色 | `0x11` | 红、绿、黄，置信度、有效期和序号 |
| 心跳 | `0x12` | 在线状态和视觉端帧率 |

`application/app_vision.c` 负责消息时效、序号、在线状态和灯色确认。号码牌只在起步选路阶段使用，灯色只在任务进入有效区域后参与停车和放行。

## 机械臂系统

机械臂代码位于 `application/app_arm.c` 和 `application/app_arm.h`，通过 UART5 控制4个总线舵机。

```text
底座旋转 → 下臂 → 上臂 → 夹具
```

机械臂使用分段开环动作表。每个动作由多个目标脉宽和持续时间组成，`App_Arm_Update()` 每10ms推进当前动作。动作完成根据时间和动作段索引判断，不读取舵机角度反馈。

当前动作接口包括：

- `ARM_ACT_PREPARE` 夹取预备，进入伸臂态
- `ARM_ACT_SAFE` 回到垂直安全位
- `ARM_ACT_STOW` 收纳
- `ARM_ACT_SLOT` 移动到当前槽位
- `ARM_ACT_GRIP_OPEN` 张开夹具
- `ARM_ACT_AUTO_INIT` 进入自动任务时摆到伸臂态
- `ARM_ACT_AUTO_PLACE` 自动阶段完成后的放置动作

自动机械臂由 `application/app_auto_arm.c` 管理。进入自动模式时执行初始化，循迹状态变成 `LINE_FLOW_STAGE_DONE` 后执行一次自动放置。机械臂忙碌时底盘互锁会限制运动，防止机构动作期间底盘继续高速移动。

机械臂动作参数和舵机脉宽位于 `application/app_arm.c`，当前自动放置动作仍需要根据实物位置继续标定。机械臂控制属于开环动作，舵机实际安装角度和负载会影响动作结果。

## 底盘与电机系统

`application/app_chassis.c` 是底盘应用入口，负责启动检查、目标速度、速度斜坡、编码器里程、停止确认和故障状态。`components/mecanum.c` 负责麦轮运动学，把 `vx`、`vy`、`wz` 转换为四个轮子的目标速度。

四轮 PI、编码器方向、输出方向和正反转补偿集中在底盘配置和轮子控制模块中。底盘硬件访问由 `app_chassis_io.c`、`bsp/bsp_motor.c` 和编码器接口完成。底盘最终执行链为：

```text
遥控或循迹目标速度
    ↓
速度限制和斜坡
    ↓
麦轮运动学
    ↓
四轮目标速度
    ↓
编码器反馈和 PI
    ↓
PWM 与方向输出
```

## 调试和数据观测

主控日志通过 `bsp/bsp_log.c` 输出。循迹任务保留路线阶段、探头采样、灯色事件、断线状态和停车原因记录。使用 STM32CubeMonitor 或调试器可以重点观察：

- `line_merge_trial.stage` 当前自动阶段
- `line_merge_trial.stop_reason` 首次停车原因
- `line_merge_trial.second_m` 第二段里程
- `line_light_diag` 灯色处理诊断
- `App_Line_Tunnel_GetStatus()` 对应的断线状态
- 四个轮子的目标速度、实际速度和 PI 输出

读取实车数据时，应同时记录烧录的红蓝版本、视觉在线状态、路线编号、探头图案、编码器里程和停车原因。

## 视觉通信

MaixCAM 程序位于 `vision/lbcup_panel_maix_live.py`。新版 YOLO 程序备份位于项目外的 `firmware337611/payload/root/`，包含模型文件和 `lbcup_panel_maix.py`。

主控视觉参数位于 `application/app_config.h`。

```c
#define VISION_CONF_MIN                 75U
#define VISION_STOP_LIGHT_CONF_MIN      55U
#define VISION_GREEN_CONFIRM_FRAMES     3U
#define VISION_MSG_TTL_MS               200U
```

当前含义是红灯和黄灯达到最低置信度后即可触发停车，绿灯收到1帧有效消息后放行。绿灯确认帧数已按当前调试决定设为1，后续可以根据新版 YOLO 的实车误识别情况调整。

## 主要参数位置

集中参数在 [application/app_config.h](application/app_config.h)。常见调参项包括：

- `ROUTE_*` 起步出框、五路全黑、转弯和接线参数
- `CHASSIS_*` 底盘速度、角速度、斜坡和停止确认参数
- `VISION_*` 视觉置信度、灯色确认和消息有效期
- `LAP_*` 圆环入口、绕圈和出口参数
- `CHASSIS_SECOND_*` 第二段转角确认和断线距离参数

第二段断线逻辑会在编码器转角达到下限、重新稳定居中循迹后开放。当前断线最大距离参数为 `CHASSIS_SECOND_GAP_MAX_TRAVEL_M`。

## 构建与测试

红蓝固件构建脚本位于 `tests/auto_flow/build_routes.ps1`。

```powershell
powershell -ExecutionPolicy Bypass -File tests/auto_flow/build_routes.ps1 -Side Red
powershell -ExecutionPolicy Bypass -File tests/auto_flow/build_routes.ps1 -Side Blue
```

主机模拟测试位于 `tests/auto_flow/run_line_task_flow.ps1`。

```powershell
powershell -ExecutionPolicy Bypass -File tests/auto_flow/run_line_task_flow.ps1 -Side Red
powershell -ExecutionPolicy Bypass -File tests/auto_flow/run_line_task_flow.ps1 -Side Blue
```

测试覆盖路线选择、循迹任务阶段、汇合和圆环算法、红绿灯阶段、第二段断线以及终点状态转移。构建和主机测试通过只代表代码和模拟流程通过，不能替代实车赛道验证。

## 工程状态

- `main` 已合入 `ab` 分支的代码。
- 红方和蓝方视觉遥控固件可以从 VS Code 构建。
- 自动机械臂保留为循迹完成后的放置动作。
- 四轮 PI、编码器方向、轮子输出方向和机械安装状态需要以当前车辆实测为准。
- 圆环、汇合、灯色响应和断线距离仍需要在真实赛道上逐项标定。

## 相关文档

- [循迹设计方案](docs/循迹设计方案.md)
- [自动任务流程](docs/自动任务流程_待现场判断.md)
- [底盘实车待填写与判断清单](docs/底盘实车待填写与判断清单.md)
- [四轮 PI 实测同步记录](docs/四轮PI实测同步记录.md)
- [接口配置](interface_config_v06.md)

## 版本说明

这是比赛电控工程的当前整理版。涉及底盘方向、PI、编码器和路线距离的改动，应先通过主机测试，再在架空底盘和实际赛道上分别验证，并记录烧录的分支、版本和实车结果。
