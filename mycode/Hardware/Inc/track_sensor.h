#ifndef MYCODE_HARDWARE_TRACK_SENSOR_H_
#define MYCODE_HARDWARE_TRACK_SENSOR_H_

#include <stdint.h>

#define TRACK_SENSOR_BIT_L1  (0x80U)
#define TRACK_SENSOR_BIT_L2  (0x40U)
#define TRACK_SENSOR_BIT_L3  (0x20U)
#define TRACK_SENSOR_BIT_L4  (0x10U)
#define TRACK_SENSOR_BIT_R4  (0x08U)
#define TRACK_SENSOR_BIT_R3  (0x04U)
#define TRACK_SENSOR_BIT_R2  (0x02U)
#define TRACK_SENSOR_BIT_R1  (0x01U)

/**
 * @brief 初始化八路寻迹传感器缓存。
 *
 * @note GPIO 本身由 SYSCFG_DL_init() 初始化，本函数只清内部缓存。
 */
void TrackSensor_Init(void);

/**
 * @brief 读取八路寻迹传感器状态。
 *
 * 黑线为高电平。返回值从高位到低位依次为 L1,L2,L3,L4,R4,R3,R2,R1。
 *
 * @return 8bit 寻迹状态，1 表示检测到黑线。
 */
uint8_t TrackSensor_Read(void);

/**
 * @brief 获取寻迹误差。
 *
 * 权重为 L1=-400,L2=-300,L3=-200,L4=-100,R4=100,R3=200,R2=300,R1=400。
 * 多路同时检测到黑线时返回平均权重；全部未检测到黑线时返回上一次误差。
 *
 * @return int16_t 寻迹误差。
 */
int16_t TrackSensor_GetError(void);

/**
 * @brief 获取上一次采样状态。
 *
 * @return 8bit 寻迹状态，1 表示检测到黑线。
 */
uint8_t TrackSensor_GetLastState(void);

/**
 * @brief 获取上一次寻迹误差。
 *
 * @return int16_t 上一次寻迹误差。
 */
int16_t TrackSensor_GetLastError(void);

#endif
