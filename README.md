# RoboMaster 萝卜杯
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
