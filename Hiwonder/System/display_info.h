/**
 * @file display_info.h
 * @brief 240x240 SPI 状态屏（ST7789）与 IMU 数据快照的共享接口
 *
 * 本模块复用 RTOS 的 gui_task（freertos.c 中已创建，6KB 栈，Low 优先级），
 * 任务入口 gui_task_entry() 在此实现，用于持续刷新小车状态信息。
 */
#ifndef __DISPLAY_INFO_H
#define __DISPLAY_INFO_H

#include <stdint.h>

/** IMU 数据快照：由 imu_task 更新，显示任务/底盘测试只读 */
typedef struct {
    volatile uint32_t tick_ms;   /**< 最近一次有效更新的系统节拍（HAL_GetTick） */
    volatile uint8_t  valid;     /**< 1 = IMU 初始化成功 */
    volatile float    accel[3];  /**< 加速度 m/s^2 */
    volatile float    gyro[3];   /**< 角速度 rad/s */

    /* 姿态：roll/pitch 由加速度计计算，yaw 由 Z 轴陀螺积分 */
    volatile float    roll_deg;
    volatile float    pitch_deg;

    /* yaw（相对航向，无磁力计，会缓慢漂移） */
    volatile uint8_t  yaw_valid;    /**< 1 = yaw 已开始输出（陀螺零偏校准完成） */
    volatile float    yaw_deg;      /**< 航向角，单位度，范围约 ±180 */
    volatile uint32_t yaw_tick_ms;  /**< 最近一次 yaw 更新节拍 */
} ImuSnapshotTypeDef;

extern ImuSnapshotTypeDef g_imu_snapshot;

#endif /* __DISPLAY_INFO_H */
