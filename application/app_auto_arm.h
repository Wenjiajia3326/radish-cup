/**
 * @file    app_auto_arm.h
 * @brief   机械臂自动阶段编排：进入自动模式摆伸臂态，循迹完成后放置。
 *
 * 流程（赛前手动夹好积木后切自动模式）：
 *   1. 进入自动模式 → App_Arm_AutoInit()：夹具不动，其余三关节到伸臂态；
 *   2. 循迹全程保持不动；
 *   3. 循迹完成（line_merge_trial.stage == LINE_FLOW_STAGE_DONE）→ App_Arm_AutoPlace()；
 *   4. 循迹失败不放置，保持不动。
 */

#ifndef APP_AUTO_ARM_H
#define APP_AUTO_ARM_H

#include <stdint.h>

/**
 * @brief 进入自动模式时复位（放置标志清零）
 * @param  无
 * @return 无
 */
void App_Auto_Arm_Reset(void);

/**
 * @brief 主环周期调用：本身不含初始化逻辑，初始化由进入模式时单独下发
 * @param auto_active 1 = 当前处于自动模式
 * @return 无
 */
void App_Auto_Arm_Update(uint8_t auto_active);

#endif
