/**
 * @file    app_robot.h
 * @brief   整机状态：把遥控帧里的模式/地形/高度/载荷转成机器人当前运行状态。
 * @owner   电控B
 *
 * 职责边界：
 *   手持端负责"选哪个模式/哪档"，主控只接收"已生效值"，不做候选逻辑；
 *   模式变化时由本模块执行进入/退出动作（请求安全态、复位自动循迹任务等）。
 *   自动路线流程由 app_line_task 管理，机构流程由 app_arm 管理。
 */

#ifndef APP_ROBOT_H
#define APP_ROBOT_H

#include <stdint.h>

/**
 * @brief 初始化整机状态
 *
 * 模式回初始态，地形/高度/载荷取默认值。
 *
 * @param  无
 * @return 无
 * @note   上电调用一次，必须在 BSP_Uart_Init() 之后
 */
void App_Robot_Init(void);

/**
 * @brief 周期调用（10 ms），推进当前模式的应用逻辑
 *
 * 循迹的周期执行在底盘控制任务中完成；这里保留模式级应用更新入口。
 *
 * @param  无
 * @return 无
 * @note   非阻塞；本函数不直接写执行器目标
 */
void App_Robot_Update(void);

/**
 * @brief 应用遥控帧里的模式值
 * @param mode 帧内 mode 字段（APP_MODE_*_V，协议层已校验范围）
 * @return 无
 * @note   模式变化时先执行旧模式退出动作，再执行新模式进入动作
 * @note   模式未变化时函数立即返回，不做任何事
 */
void App_Robot_ApplyMode(uint8_t mode);

/**
 * @brief 链路丢失时调用：强制回初始模式
 * @param  无
 * @return 无
 * @note   由 app_remote 在超过 RC_RX_LOST_MS 未收到有效帧时调用
 */
void App_Robot_OnLinkLost(void);

/**
 * @brief 取当前模式
 * @param  无
 * @return 当前模式（APP_MODE_*_V）
 */
uint8_t App_Robot_GetMode(void);

/**
 * @brief 设置槽位（来自帧内 slot 字段）
 * @param slot 槽位索引
 * @return 无
 */
void App_Robot_SetSlot(uint8_t slot);

/**
 * @brief 取当前槽位
 * @param  无
 * @return 槽位索引
 */
uint8_t App_Robot_GetSlot(void);

/**
 * @brief 取模式名称字符串，用于日志
 * @param mode 模式取值
 * @return 静态字符串（"INIT"/"COMP_AUTO"/"COMP_MANUAL"/"ARM_DEBUG"/"CHASSIS_DEBUG"）
 */
const char *App_Robot_GetModeName(uint8_t mode);

#endif /* APP_ROBOT_H */
