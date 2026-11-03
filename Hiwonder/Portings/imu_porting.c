//#include "global.h"
//#include "lwmem_porting.h"
//#include "packet_reports.h"
//#include "global_conf.h"
//#include "imu.h"
//#include "imu_mpu6050.h"

//IMU_ObjectTypeDef *imus[1];

//static int i2c_write_byte_to_mem(MPU6050ObjectTypeDef *self, uint8_t reg_addr, uint8_t data);
//static int i2c_read_from_mem(MPU6050ObjectTypeDef *self, uint8_t reg_addr, uint32_t length, uint8_t *buf);
//static void DelayMs(uint32_t ms);

//void imus_init(void)
//{
//    MPU6050ObjectTypeDef *mpu6050 = LWMEM_CCM_MALLOC(sizeof(MPU6050ObjectTypeDef));
//    mpu6050_object_init(mpu6050, MPU6050_DEV_ADDR_1);
//    mpu6050->i2c_write_byte_to_mem = i2c_write_byte_to_mem;
//    mpu6050->i2c_read_from_mem = i2c_read_from_mem;
//    mpu6050->sleep_ms = DelayMs;
//    imus[0] = (IMU_ObjectTypeDef*)mpu6050;
//}

//#if ENABLE_IMU
///**
// * @brief  imu task 入口函数
// *
// */

//void imu_task_entry(void *argument)
//{
//	//声明IMU的外部句柄
//    extern osSemaphoreId_t mpu6050_data_readyHandle;

//	//初始化IMU
//    imus_init();
//	//重置参数
//    imus[0]->reset(imus[0]);

//    for(;;) {
//		//等待IMU中断发送的信号量，若没有，则一直阻塞等待 osWaitForever
//        if( osOK == osSemaphoreAcquire(mpu6050_data_readyHandle, osWaitForever))
//		{
//			HAL_GPIO_WritePin(LED_SYS_GPIO_Port, LED_SYS_Pin, GPIO_PIN_SET);
//			//读取IMU的数据，更新姿态参数
//			imus[0]->update(imus[0]);
//			HAL_GPIO_WritePin(LED_SYS_GPIO_Port, LED_SYS_Pin, GPIO_PIN_RESET);
//		}
////		osDelay(50);
//    }
//}

//#endif


//static int i2c_write_byte_to_mem(MPU6050ObjectTypeDef *self, uint8_t reg_addr, uint8_t data)
//{
//	int value = 0;
//	//进入中断级代码临界区
//	uint32_t ret = taskENTER_CRITICAL_FROM_ISR(); 
//	value = HAL_I2C_Mem_Write(&hi2c2, self->dev_addr << 1, reg_addr, I2C_MEMADD_SIZE_8BIT, &data, 1, 0xFF);
//	//退出中断级代码临界区
//	taskEXIT_CRITICAL_FROM_ISR(ret);
//    return value;
////	return HAL_I2C_Mem_Write(&hi2c2, self->dev_addr << 1, reg_addr, I2C_MEMADD_SIZE_8BIT, &data, 1, 0xFF);
//}

//static int i2c_read_from_mem(MPU6050ObjectTypeDef *self, uint8_t reg_addr, uint32_t length, uint8_t *buf)
//{
//// return HAL_I2C_Mem_Read(&hi2c2, self->dev_addr << 1, reg_addr, I2C_MEMADD_SIZE_8BIT, buf, length, 0xFF);
////    return HAL_I2C_Mem_Read_DMA(&hi2c2, self->dev_addr << 1, reg_addr, I2C_MEMADD_SIZE_8BIT, buf, length);
//	int value = 0;
//	//进入中断级代码临界区
//	uint32_t ret = taskENTER_CRITICAL_FROM_ISR(); 
//	value = HAL_I2C_Mem_Read(&hi2c2, self->dev_addr << 1, reg_addr, I2C_MEMADD_SIZE_8BIT, buf, length, 0xFF);
//	//退出中断级代码临界区
//	taskEXIT_CRITICAL_FROM_ISR(ret);
//    return value;
//}

//static void DelayMs(uint32_t ms)
//{
//    osDelay(ms);
//}

#include "global.h"
#include "lwmem_porting.h"
#include "packet_reports.h"
#include "global_conf.h"
#include "QMI8658.h"
#include "u8g2_porting.h"
#include "cmsis_os2.h"
#include "display_info.h"
#include <math.h>

#if ENABLE_IMU
/**
 * @brief  imu task 入口函数
 *
 */

struct QMI8658 qmi8658;

/* 诊断日志：上位机 UART1 通信模式下关闭，避免干扰协议 */
#define IMU_DEBUG_LOG   0

/* yaw：先静止自校准陀螺零偏，再对 Z 轴角速度积分。
 * 不用 FusionOffset 的原因：QMI8658 静止时 X 轴零偏约 9.7°/s，超过 FusionOffset 的 5°/s
 * 静止阈值，导致它永远认为车在动、零偏校准永远完成不了（之前 yawv 一直为 0 的原因）。 */
#define IMU_YAW_CALIB_MS          2000u
#define IMU_YAW_CALIB_MIN_SAMPLES 20u
#define IMU_YAW_MOVE_LIMIT        1.5f   /* rad/s，校准期间超过认为车在动，重新校准 */
#define IMU_YAW_RAD_TO_DEG        57.2957795f
#define IMU_YAW_SCALE             1.0f   /* 实测 180° 偏大/偏小时按比例修正（如 0.99 / 1.01） */

static float    s_yaw_sum[3];
static float    s_yaw_bias[3];
static uint32_t s_yaw_calib_tick;
static uint32_t s_yaw_calib_count;
static float    s_yaw_deg;
static float    s_yaw_last_rate;   /* 上一次采样扣除零偏后的 Z 轴角速度，rad/s（梯形积分用） */
static uint32_t s_yaw_last_tick;
static uint8_t  s_yaw_ready;

static void imu_yaw_reset(uint32_t now)
{
    s_yaw_sum[0] = 0.0f;
    s_yaw_sum[1] = 0.0f;
    s_yaw_sum[2] = 0.0f;
    s_yaw_calib_count = 0u;
    s_yaw_calib_tick = now;
    s_yaw_ready = 0u;
    s_yaw_deg = 0.0f;
    s_yaw_last_rate = 0.0f;
    s_yaw_last_tick = now;
    g_imu_snapshot.yaw_valid = 0u;
    g_imu_snapshot.yaw_deg = 0.0f;
    g_imu_snapshot.yaw_tick_ms = now;
}

/* 姿态 roll/pitch：按实测安装方向（x=横向，y=车头方向）计算；
 * 若以后发现 roll/pitch 轴名互换，只需交换这两行公式即可。 */
static void imu_attitude_update(const float acc[3])
{
    float ax = acc[0];
    float ay = acc[1];
    float az = acc[2];
    float horiz = sqrtf(ax * ax + az * az);

    g_imu_snapshot.roll_deg  = atan2f(-ax, az) * IMU_YAW_RAD_TO_DEG;
    g_imu_snapshot.pitch_deg = atan2f(ay, horiz) * IMU_YAW_RAD_TO_DEG;
}

static void imu_yaw_update(const float gyro[3], uint32_t now)
{
    uint8_t i;

    if (s_yaw_ready == 0u) {
        /* 校准阶段：只累计“静止”样本，但不再因检测到运动而清空重来，
         * 否则上位机/装车时一碰车，校准就会被无限推迟，yaw 一直不可用。 */
        if ((fabsf(gyro[0]) <= IMU_YAW_MOVE_LIMIT) &&
            (fabsf(gyro[1]) <= IMU_YAW_MOVE_LIMIT) &&
            (fabsf(gyro[2]) <= IMU_YAW_MOVE_LIMIT)) {
            for (i = 0u; i < 3u; i++) {
                s_yaw_sum[i] += gyro[i];
            }
            s_yaw_calib_count++;
        }

        if (((now - s_yaw_calib_tick) >= IMU_YAW_CALIB_MS) &&
            (s_yaw_calib_count >= IMU_YAW_CALIB_MIN_SAMPLES)) {
            for (i = 0u; i < 3u; i++) {
                s_yaw_bias[i] = s_yaw_sum[i] / (float)s_yaw_calib_count;
            }
            s_yaw_deg = 0.0f;
            s_yaw_last_rate = 0.0f;
            s_yaw_last_tick = now;
            s_yaw_ready = 1u;
            g_imu_snapshot.yaw_valid = 1u;
            g_imu_snapshot.yaw_deg = 0.0f;
            g_imu_snapshot.yaw_tick_ms = now;
            printf("[IMU] yaw calibrated, bias=%+.4f,%+.4f,%+.4f rad/s\r\n",
                   (double)s_yaw_bias[0], (double)s_yaw_bias[1], (double)s_yaw_bias[2]);
        } else if ((now - s_yaw_calib_tick) >= 8000u) {
            /* 兜底：8s 后仍没有足够静止样本，也强制开始输出 yaw，
             * 避免上位机转向永远 ERR YAW；此时零偏可能不完美。 */
            for (i = 0u; i < 3u; i++) {
                s_yaw_bias[i] = (s_yaw_calib_count > 0u)
                              ? (s_yaw_sum[i] / (float)s_yaw_calib_count) : 0.0f;
            }
            s_yaw_deg = 0.0f;
            s_yaw_last_rate = 0.0f;
            s_yaw_last_tick = now;
            s_yaw_ready = 1u;
            g_imu_snapshot.yaw_valid = 1u;
            g_imu_snapshot.yaw_deg = 0.0f;
            g_imu_snapshot.yaw_tick_ms = now;
            printf("[IMU] yaw forced ready (samples=%lu)\r\n",
                   (unsigned long)s_yaw_calib_count);
        }
        return;
    }

    {
        float dt = (float)(now - s_yaw_last_tick) / 1000.0f;
        s_yaw_last_tick = now;
        if ((dt < 0.001f) || (dt > 0.20f)) {
            dt = 0.01f;
        }

        /* 只积分 Z 轴角速度；零偏已在上面的静止校准中扣除。
         * 使用梯形积分：yaw += (rate_prev + rate_now) / 2 * dt，
         * 比矩形积分（直接用 rate_now * dt）在转速变化时误差更小。 */
        {
            float rate = gyro[2] - s_yaw_bias[2];
            s_yaw_deg += 0.5f * (s_yaw_last_rate + rate) *
                         IMU_YAW_RAD_TO_DEG * IMU_YAW_SCALE * dt;
            s_yaw_last_rate = rate;
        }
        while (s_yaw_deg > 180.0f)  { s_yaw_deg -= 360.0f; }
        while (s_yaw_deg < -180.0f) { s_yaw_deg += 360.0f; }

        g_imu_snapshot.yaw_deg = s_yaw_deg;
        g_imu_snapshot.yaw_tick_ms = now;
        g_imu_snapshot.yaw_valid = 1u;
    }
}

void imu_task_entry(void *argument)
{
    /* 声明 IMU 的外部句柄 */
    extern osSemaphoreId_t IMU_data_readyHandle;
    extern osMutexId_t oled_mutexHandle;

    PacketReportIMU_Raw_TypeDef report;
    uint8_t imu_ok = 0;
    uint8_t retry;
    osStatus_t status;
    uint32_t now;
    uint32_t last_log_tick = 0;
    uint32_t last_retry_tick = 0;

    /* 初始化 IMU；失败时重试几次，结果写入共享快照供状态屏显示 */
    for (retry = 0; retry < 3u; retry++) {
        imu_ok = (begin() != 0u) ? 1u : 0u;
        printf("qmi8658_init %s (try %u)\r\n",
               (imu_ok != 0u) ? "success" : "fail", (unsigned)retry + 1u);
        if (imu_ok != 0u) {
            break;
        }
        osDelay(300);
    }

    g_imu_snapshot.valid = 0;
    g_imu_snapshot.tick_ms = 0;
    imu_yaw_reset(HAL_GetTick());

    if (imu_ok != 0u) {
        imu_yaw_reset(HAL_GetTick());
    } else {
        last_retry_tick = HAL_GetTick();
    }
    osDelay(100);

    for (;;) {
        /* 等数据就绪中断（20ms 超时）。不管有没有中断，下面都会读一次：
           read_xyz() 内部会检查 QMI8658 状态寄存器，没有新数据时返回上次缓存值。 */
        status = osSemaphoreAcquire(IMU_data_readyHandle, 20);
        (void)status;

        read_xyz(report.array.accel_array, report.array.gyro_array);

        now = HAL_GetTick();

        /* 无条件刷新快照：即使中断没来，也把最新/缓存数据给显示和 yaw 使用 */
        g_imu_snapshot.accel[0] = report.array.accel_array[0];
        g_imu_snapshot.accel[1] = report.array.accel_array[1];
        g_imu_snapshot.accel[2] = report.array.accel_array[2];
        g_imu_snapshot.gyro[0] = report.array.gyro_array[0];
        g_imu_snapshot.gyro[1] = report.array.gyro_array[1];
        g_imu_snapshot.gyro[2] = report.array.gyro_array[2];
        g_imu_snapshot.valid = imu_ok;
        g_imu_snapshot.tick_ms = now;

        if (imu_ok != 0u) {
            imu_attitude_update(report.array.accel_array);
            imu_yaw_update(report.array.gyro_array, now);
        }

        /* IMU 初始化失败时，每 5s 再尝试一次（可能上电瞬间 I2C 未就绪） */
        if ((imu_ok == 0u) && ((now - last_retry_tick) >= 5000u)) {
            last_retry_tick = now;
            imu_ok = (begin() != 0u) ? 1u : 0u;
            printf("[IMU] retry init: %s\r\n", (imu_ok != 0u) ? "success" : "fail");
            if (imu_ok != 0u) {
                imu_yaw_reset(now);
                g_imu_snapshot.valid = 1u;
            }
        }

#if IMU_DEBUG_LOG
        if ((now - last_log_tick) >= 1000u) {
            last_log_tick = now;
            printf("[IMU] ok=%u acc=%+.2f,%+.2f,%+.2f gyro=%+.3f,%+.3f,%+.3f yawv=%u yaw=%+.1f bias_z=%+.4f\r\n",
                   (unsigned)imu_ok,
                   (double)report.array.accel_array[0],
                   (double)report.array.accel_array[1],
                   (double)report.array.accel_array[2],
                   (double)report.array.gyro_array[0],
                   (double)report.array.gyro_array[1],
                   (double)report.array.gyro_array[2],
                   (unsigned)g_imu_snapshot.yaw_valid,
                   (double)g_imu_snapshot.yaw_deg,
                   (double)s_yaw_bias[2]);
        }
#endif

        osDelay(10);
    }
}

#endif
