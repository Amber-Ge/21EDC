#include "mycode/Hardware/Inc/track_sensor.h"

#include "ti_msp_dl_config.h"

static uint8_t g_track_sensor_state;
static int16_t g_track_sensor_error;

/**
 * @brief 初始化八路寻迹传感器缓存。
 */
void TrackSensor_Init(void)
{
    g_track_sensor_state = 0U;
    g_track_sensor_error = 0;
}

/**
 * @brief 读取八路寻迹传感器状态。
 */
uint8_t TrackSensor_Read(void)
{
    uint8_t state = 0U;

    if (DL_GPIO_readPins(Sensor_A_PORT, Sensor_A_L1_PIN) != 0U) {
        state |= TRACK_SENSOR_BIT_R1;
    }
    if (DL_GPIO_readPins(Sensor_A_PORT, Sensor_A_L2_PIN) != 0U) {
        state |= TRACK_SENSOR_BIT_R2;
    }
    if (DL_GPIO_readPins(Sensor_B_PORT, Sensor_B_L3_PIN) != 0U) {
        state |= TRACK_SENSOR_BIT_R3;
    }
    if (DL_GPIO_readPins(Sensor_B_PORT, Sensor_B_L4_PIN) != 0U) {
        state |= TRACK_SENSOR_BIT_R4;
    }
    if (DL_GPIO_readPins(Sensor_B_PORT, Sensor_B_R4_PIN) != 0U) {
        state |= TRACK_SENSOR_BIT_L4;
    }
    if (DL_GPIO_readPins(Sensor_A_PORT, Sensor_A_R3_PIN) != 0U) {
        state |= TRACK_SENSOR_BIT_L3;
    }
    if (DL_GPIO_readPins(Sensor_A_PORT, Sensor_A_R2_PIN) != 0U) {
        state |= TRACK_SENSOR_BIT_L2;
    }
    if (DL_GPIO_readPins(Sensor_B_PORT, Sensor_B_R1_PIN) != 0U) {
        state |= TRACK_SENSOR_BIT_L1;
    }

    g_track_sensor_state = state;
    return state;
}

/**
 * @brief 获取寻迹误差。
 */
int16_t TrackSensor_GetError(void)
{
    uint8_t count = 0U;
    int16_t sum = 0;
    uint8_t state = TrackSensor_Read();

    if ((state & TRACK_SENSOR_BIT_L1) != 0U) {
        sum -= 400;
        count++;
    }
    if ((state & TRACK_SENSOR_BIT_L2) != 0U) {
        sum -= 300;
        count++;
    }
    if ((state & TRACK_SENSOR_BIT_L3) != 0U) {
        sum -= 200;
        count++;
    }
    if ((state & TRACK_SENSOR_BIT_L4) != 0U) {
        sum -= 100;
        count++;
    }
    if ((state & TRACK_SENSOR_BIT_R4) != 0U) {
        sum += 100;
        count++;
    }
    if ((state & TRACK_SENSOR_BIT_R3) != 0U) {
        sum += 200;
        count++;
    }
    if ((state & TRACK_SENSOR_BIT_R2) != 0U) {
        sum += 300;
        count++;
    }
    if ((state & TRACK_SENSOR_BIT_R1) != 0U) {
        sum += 400;
        count++;
    }

    if (count != 0U) {
        g_track_sensor_error = (int16_t) (sum / (int16_t) count);
    }

    return g_track_sensor_error;
}

/**
 * @brief 获取上一次采样状态。
 */
uint8_t TrackSensor_GetLastState(void)
{
    return g_track_sensor_state;
}

/**
 * @brief 获取上一次寻迹误差。
 */
int16_t TrackSensor_GetLastError(void)
{
    return g_track_sensor_error;
}
