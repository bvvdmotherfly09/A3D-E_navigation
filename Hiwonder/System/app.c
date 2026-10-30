/**
 * @file app.c
 * @author Wu TongXing (Lucas@hiwonder.com)
 * @brief 主应用逻辑
 * @version 0.1
 * @date 2023-05-08
 *
 * @copyright Copyright (c) 2023
 *
 */

#include "cmsis_os2.h"
#include "lwmem_porting.h"
#include "global.h"
#include "lvgl.h"
#include "lv_port_disp.h"
#include "global.h"
#include "adc.h"
#include "u8g2_porting.h"
#include "display_info.h"
#include <math.h>

/* ========================================================================== */
/* 底盘自检：前进 2 m -> 原地旋转 180° -> 再前进 2 m                          */
/* 几何参数按实测：直驱轮半径 2.5 cm（直径 50 mm），两条履带中心距 15 cm       */
/* ========================================================================== */
#define CHASSIS_SELF_TEST_ENABLE  1     /* 上电自检：前进 2m → yaw 闭环 180° → 前进 2m */

#define TEST_PI                   3.14159265f
#define TEST_WHEEL_DIAMETER_MM    50.0f     /* 轮径 50 mm（半径 2.5 cm） */
#define TEST_TRACK_WIDTH_MM       150.0f    /* 两条履带中心距 150 mm */
#define TEST_FORWARD_MM           2000.0f   /* 每段前进 2 m */
#define TEST_TURN_RAD             TEST_PI   /* 原地旋转 180° */
#define TEST_LINEAR_SPEED         250.0f    /* 前进速度 mm/s */
#define TEST_ANGULAR_SPEED        1.0f      /* 旋转角速度 rad/s */
#define TEST_HEADING_KP           1.5f      /* 直线行驶方向修正 P */
#define TEST_HEADING_WZ_LIMIT     0.3f      /* 方向修正角速度限幅 rad/s */
#define TEST_FORWARD_TIMEOUT_MS   15000u    /* 单段前进超时保护 */
#define TEST_TURN_TIMEOUT_MS      8000u     /* 编码器旋转超时保护 */

/* IMU yaw 转向参数（P + 角速度阻尼 + 方向探针） */
#define TEST_YAW_KP               2.0f      /* P 增益：rad/s per rad */
#define TEST_YAW_KD               0.10f     /* D 阻尼：rad/s per rad/s（用陀螺 Z 轴） */
#define TEST_YAW_MIN_WZ           0.12f     /* 最小角速度，克服履带静摩擦 */
#define TEST_YAW_COARSE_ERR_DEG   8.0f      /* 误差大于该值用高速段 */
#define TEST_YAW_COARSE_LIMIT     0.8f      /* 粗调最大角速度 rad/s */
#define TEST_YAW_FINE_LIMIT       0.25f     /* 细调最大角速度 rad/s */
#define TEST_YAW_TOL_DEG          1.0f      /* 到位阈值 */
#define TEST_YAW_SETTLE_MS        300u      /* 停车稳定时间 */
#define TEST_YAW_TIMEOUT_MS       12000u    /* yaw 转向总超时 */
#define TEST_YAW_PROBE_WZ         0.5f      /* 方向探针角速度 rad/s */
#define TEST_YAW_PROBE_MS         400u      /* 方向探针持续时间 */
#define TEST_YAW_READY_TIMEOUT_MS 5000u     /* 等 yaw 校准完成 */

/* 轮子相对本段起点的行进距离（mm）；左轮前进时编码减小，故 sign=-1 */
static float test_wheel_distance_mm(uint8_t index, int64_t counter_start, float sign)
{
    EncoderMotorObjectTypeDef *motor = motors[index];
    int64_t delta = motor->counter - counter_start;
    float circumference = TEST_PI * TEST_WHEEL_DIAMETER_MM;

    if (motor->ticks_per_circle <= 0.0f) {
        return 0.0f;
    }
    return sign * (float)delta * circumference / motor->ticks_per_circle;
}

/* 前进一段距离，同时用编码器反馈做直线方向修正 */
static void test_forward(float distance_mm, float speed_mm_s)
{
    int64_t left_start  = motors[0]->counter;
    int64_t right_start = motors[1]->counter;
    uint32_t start_tick = HAL_GetTick();
    float left = 0.0f;
    float right = 0.0f;

    for (;;) {
        left  = test_wheel_distance_mm(0, left_start, -1.0f);
        right = test_wheel_distance_mm(1, right_start, +1.0f);

        float distance = (left + right) * 0.5f;
        float heading  = (right - left) / TEST_TRACK_WIDTH_MM;   /* rad */

        if (distance >= distance_mm) {
            break;
        }
        if ((HAL_GetTick() - start_tick) > TEST_FORWARD_TIMEOUT_MS) {
            printf("[TEST] forward timeout!\r\n");
            break;
        }

        float wz = -TEST_HEADING_KP * heading;
        if (wz > TEST_HEADING_WZ_LIMIT)  { wz = TEST_HEADING_WZ_LIMIT; }
        if (wz < -TEST_HEADING_WZ_LIMIT) { wz = -TEST_HEADING_WZ_LIMIT; }

        chassis->set_velocity(chassis, speed_mm_s, 0.0f, wz);
        osDelay(10);
    }

    chassis->stop(chassis);
    osDelay(400);
    printf("[TEST] forward done: target=%.1f mm, actual=%.1f mm (L=%.1f R=%.1f)\r\n",
           distance_mm, (left + right) * 0.5f, left, right);
}

/* 角度归一化到 [-180, 180] */
static float test_wrap_deg(float angle)
{
    while (angle > 180.0f)  { angle -= 360.0f; }
    while (angle < -180.0f) { angle += 360.0f; }
    return angle;
}

/* yaw 是否有效且新鲜（IMU 任务在持续更新；用有符号差防止任务更新竞态导致无符号回绕） */
static uint8_t test_yaw_ready(void)
{
    int32_t age = (int32_t)((int32_t)HAL_GetTick() - (int32_t)g_imu_snapshot.yaw_tick_ms);

    return ((g_imu_snapshot.yaw_valid != 0u) && (age >= -1000) && (age < 300)) ? 1u : 0u;
}

/* 原地旋转（编码器差速法，IMU 不可用时回退） */
static void test_rotate_encoder(float angle_rad)
{
    int64_t left_start  = motors[0]->counter;
    int64_t right_start = motors[1]->counter;
    uint32_t start_tick = HAL_GetTick();
    float heading = 0.0f;

    for (;;) {
        float left  = test_wheel_distance_mm(0, left_start, -1.0f);
        float right = test_wheel_distance_mm(1, right_start, +1.0f);
        heading = (right - left) / TEST_TRACK_WIDTH_MM;   /* rad，正=逆时针 */

        if (fabsf(heading) >= angle_rad) {
            break;
        }
        if ((HAL_GetTick() - start_tick) > TEST_TURN_TIMEOUT_MS) {
            printf("[TEST] rotate(encoder) timeout!\r\n");
            break;
        }

        chassis->set_velocity(chassis, 0.0f, 0.0f, TEST_ANGULAR_SPEED);
        osDelay(10);
    }

    chassis->stop(chassis);
    osDelay(400);
    printf("[TEST] rotate(encoder) done: target=%.1f deg, actual=%.1f deg\r\n",
           angle_rad * 180.0f / TEST_PI, heading * 180.0f / TEST_PI);
}

/* 原地旋转：以旋转开始前的 IMU yaw 为基准，简单 P 控制到目标角度 */
static void test_rotate(float angle_rad)
{
    float angle_deg  = angle_rad * 180.0f / TEST_PI;
    float yaw_start;
    float yaw_now;
    float dir;
    float target_deg;
    float err_deg;
    uint32_t start_tick;

    /* 等 yaw 就绪（上电后需要约 1~2s 静止做陀螺零偏校准） */
    start_tick = HAL_GetTick();
    while ((HAL_GetTick() - start_tick) < TEST_YAW_READY_TIMEOUT_MS) {
        if (test_yaw_ready()) { break; }
        chassis->stop(chassis);
        osDelay(50);
    }
    if (!test_yaw_ready()) {
        printf("[TEST] yaw not ready, fallback to encoder rotate\r\n");
        test_rotate_encoder(angle_rad);
        return;
    }

    yaw_start = g_imu_snapshot.yaw_deg;

    /* 方向探针：给一个 +wz，观察 yaw 变化方向，兼容 IMU 安装方向/符号 */
    chassis->set_velocity(chassis, 0.0f, 0.0f, TEST_YAW_PROBE_WZ);
    osDelay(TEST_YAW_PROBE_MS);
    chassis->stop(chassis);
    osDelay(300);

    yaw_now = g_imu_snapshot.yaw_deg;
    if (fabsf(test_wrap_deg(yaw_now - yaw_start)) < 2.0f) {
        printf("[TEST] yaw probe invalid (dyaw=%.2f), fallback to encoder rotate\r\n",
               test_wrap_deg(yaw_now - yaw_start));
        test_rotate_encoder(angle_rad);
        return;
    }
    dir = (test_wrap_deg(yaw_now - yaw_start) >= 0.0f) ? 1.0f : -1.0f;

    target_deg = yaw_start + dir * angle_deg;
    printf("[TEST] yaw rotate: start=%.2f target=%.2f dir=%+.0f\r\n",
           yaw_start, target_deg, dir);

    start_tick = HAL_GetTick();
    for (;;) {
        if (!test_yaw_ready()) {
            printf("[TEST] yaw stale during rotate!\r\n");
            break;
        }

        yaw_now = g_imu_snapshot.yaw_deg;
        err_deg = test_wrap_deg(target_deg - yaw_now);
        if (fabsf(err_deg) <= TEST_YAW_TOL_DEG) {
            break;
        }
        if ((HAL_GetTick() - start_tick) > TEST_YAW_TIMEOUT_MS) {
            printf("[TEST] yaw rotate timeout!\r\n");
            break;
        }

        {
            float limit = (fabsf(err_deg) > TEST_YAW_COARSE_ERR_DEG)
                          ? TEST_YAW_COARSE_LIMIT : TEST_YAW_FINE_LIMIT;
            /* P + 阻尼：gyro[2] 是绕 Z 轴的原始角速度（rad/s，零偏已很小） */
            float wz = dir * TEST_YAW_KP * (err_deg * TEST_PI / 180.0f)
                       - TEST_YAW_KD * g_imu_snapshot.gyro[2];

            /* 误差还大于到位阈值时给一个最小角速度，避免履带静摩擦导致最后几度不动 */
            if (fabsf(wz) < TEST_YAW_MIN_WZ) {
                wz = ((dir * err_deg) >= 0.0f) ? TEST_YAW_MIN_WZ : -TEST_YAW_MIN_WZ;
            }
            if (wz > limit)  { wz = limit; }
            if (wz < -limit) { wz = -limit; }
            chassis->set_velocity(chassis, 0.0f, 0.0f, wz);
        }
        osDelay(10);
    }

    chassis->stop(chassis);
    osDelay(TEST_YAW_SETTLE_MS);

    /* 停稳后再低速微调一次，抵消惯性/过冲 */
    if (test_yaw_ready()) {
        uint32_t fine_tick = HAL_GetTick();
        while ((HAL_GetTick() - fine_tick) < 2000u) {
            yaw_now = g_imu_snapshot.yaw_deg;
            err_deg = test_wrap_deg(target_deg - yaw_now);
            if (fabsf(err_deg) <= TEST_YAW_TOL_DEG) {
                break;
            }
            {
                float wz = dir * 0.9f * (err_deg * TEST_PI / 180.0f)
                           - 0.08f * g_imu_snapshot.gyro[2];
                if (fabsf(wz) < 0.08f) {
                    wz = ((dir * err_deg) >= 0.0f) ? 0.08f : -0.08f;
                }
                if (wz > 0.20f)  { wz = 0.20f; }
                if (wz < -0.20f) { wz = -0.20f; }
                chassis->set_velocity(chassis, 0.0f, 0.0f, wz);
            }
            osDelay(10);
        }
        chassis->stop(chassis);
        osDelay(200);
    }

    yaw_now = g_imu_snapshot.yaw_deg;
    err_deg = test_wrap_deg(target_deg - yaw_now);
    printf("[TEST] rotate done (yaw): final=%.2f target=%.2f err=%.2f deg\r\n",
           yaw_now, target_deg, err_deg);
}

/* 自检主流程：前进 2 m → 原地 180° → 前进 2 m */
static void chassis_self_test(void)
{
    uint32_t start_tick;
    uint8_t yaw_ready = 0;

    printf("\r\n[TEST] start: forward 2 m -> rotate 180 deg (IMU yaw) -> forward 2 m\r\n");
    osDelay(500);

    /* 先静止等待 IMU 陀螺零偏校准完成，保证 yaw 可用 */
    start_tick = HAL_GetTick();
    while ((HAL_GetTick() - start_tick) < TEST_YAW_READY_TIMEOUT_MS) {
        if (test_yaw_ready()) {
            yaw_ready = 1u;
            break;
        }
        chassis->stop(chassis);
        osDelay(50);
    }
    printf("[TEST] yaw ready=%u, yaw=%.2f deg\r\n", yaw_ready, g_imu_snapshot.yaw_deg);

    test_forward(TEST_FORWARD_MM, TEST_LINEAR_SPEED);
    test_rotate(TEST_TURN_RAD);
    test_forward(TEST_FORWARD_MM, TEST_LINEAR_SPEED);

    chassis->stop(chassis);
    printf("[TEST] all done\r\n");
}

/* 云台舵机限位参数 */
#define  HOLDER_MIN   500  	//对应舵机的0°
#define  HOLDER_MAX  2500	//对应舵机的180°

/* 蜂鸣器	的频率 */
#define BUZZER_FREQ				 1300

/* 硬件初始化声明 */
void buzzers_init(void);    //蜂鸣器
void motors_init(void);     //电机
void pwm_servos_init(void); //舵机
void chassis_init(void);    //小车参数初始化

//履带车控制函数
void tankblack_control(char msg);

/* 用户入口函数 */
void app_task_entry(void *argument)
{
    /* 声明外部句柄 */
    //蜂鸣器句柄
    extern osTimerId_t buzzer_timerHandle;  
	//电量监控句柄
    extern osTimerId_t battery_check_timerHandle;
	
    //运动控制的队列句柄
    //手柄的信号是在 gampad_handle.c 中USBH_HID_EventCallback()回调函数中压入
    //在用户入口函数中取出控制小车运动
    extern osMessageQueueId_t moving_ctrl_queueHandle;  

    /* 硬件初始化 */
    motors_init();      //电机初始化
	pwm_servos_init();  //云台舵机初始化
    buzzers_init();     //蜂鸣器初始化
    //开启蜂鸣器定时器，让其在中断中运作，后面调用接口函数即可
    //参数1：定时器句柄 ， 参数2：定时器的工作间隔 ms
    osTimerStart(buzzer_timerHandle, BUZZER_TASK_PERIOD);   
	//开启电量监控定时器，实时监控电量
    osTimerStart(battery_check_timerHandle, BATTERY_TASK_PERIOD);

	
	/* 注意：不要在这里调用 HAL_ADC_Start(&hadc1)！
	 * battery_check_timer_callback() 里用 HAL_ADC_Start_DMA() 采样 VREFINT/电池分压，
	 * 这里先把 ADC 启动会占住 ADC（状态 BUSY），导致 DMA 启动失败、battery_volt 永远为 0。 */
	
    char msg = '\0';
    uint8_t msg_prio;
    //初始化 运动控制的队列（参数：队列句柄）
    osMessageQueueReset(moving_ctrl_queueHandle);   

    //初始化底盘电机运动参数
    chassis_init();     

    //选择底盘类型
    // ! ! !
    // 注意：履带车底盘 使用 CHASSIS_TYPE_TANKBLACK  ! ! ! 
    // ! ! !
    set_chassis_type(CHASSIS_TYPE_TANKBLACK);   

#if CHASSIS_SELF_TEST_ENABLE
    /* 上电自检：前进 2 m → 原地 180° → 前进 2 m（测试底盘用，测试完可改 0） */
    chassis_self_test();
    osMessageQueueReset(moving_ctrl_queueHandle);   /* 清掉自检期间可能收到的手柄/蓝牙指令 */
#endif

	// 循环  : RTOS任务中的循环，必须要有osDelay或者其他系统阻塞函数，否则会导致系统异常
    for(;;) {
        
        //接收 运动控制队列 中的信息，若获取超100ms，则视为不成功，并使电机停止，跳过 这次循环
        //osMessageQueueGet() 取出队列中的消息
        // 参数1 : 消息队列句柄
        // 参数2 : 待放入对象的地址 （这里为char类型地址）
        // 参数3 : 消息优先级
        // 参数4 : 超时设定（可设置等待获取时间）
        if(osMessageQueueGet(moving_ctrl_queueHandle, &msg, &msg_prio, 100) != osOK) {
            chassis->stop(chassis);
            continue;
        }

        printf("msg: %c\r\n", msg); //debug打印

		tankblack_control(msg);     //底盘控制函数

    }
}

/* 
*  底盘控制函数
*  参数：控制命令
*  该函数通过接收char类型的参数，来判断运行哪一个动作
*/
void tankblack_control(char msg)
{
    //定义电机运动速度
    //建议范围为 [50 , 450]
    static float speed = 300.0f;    

    //定义云台舵机的运动角度
    //舵机的初始角度值为1500（即90°），范围为[500,2500]（即[ 0°,180° ]） 宏定义为 [HOLDER_MIN , HOLDER_MAX]
	static int16_t angle_1 = 1500 , angle_2 = 1500; 

    switch(msg) {

		case 'S': {		//START
            //提示连接成功 ,蜂鸣器响一次
            //buzzer_didi() 蜂鸣器接口
            //参数1 ：自身
            //参数2 ：蜂鸣器频率 （可调节蜂鸣器的音色）
            //参数3 ；响的时间 ms
            //参数4 ：不响的时间 ms
            //参数5 ：响的次数
            buzzer_didi(buzzers[0] , BUZZER_FREQ , 150 , 200 ,1);
            break;
		}
		
		/* 底盘电机 */
        case 'I': {	//左摇杆 中
			//电机停止
            chassis->stop(chassis);
            break;
        }
        case 'A': { //左摇杆 上
            //以x轴 speed 的线速度 运动（即向前运动）
            //set_velocity()  
            //参数1：自身 ，参数2：x轴线速度 ， 参数3：y轴线速度 ， 参数4：小车的角速度
            chassis->set_velocity(chassis, speed, 0, 0);
            break;
        }
        case 'B': { //左摇杆 左上
			//以x轴 speed 的线速度，绕自身左边的半径300mm圆做转圈运动
            //set_velocity_radius() 旋转函数
            //参数1 ：自身
            //参数2 ：x速度
            //参数3 ：半径 mm [左正右负]
            //参数4 ：是否做自转运动
            chassis->set_velocity_radius(chassis, speed, 300, false);
            break;
        }
        case 'C': { //左摇杆 左
            //以 speed 线速度进行左旋
            chassis->set_velocity_radius(chassis, speed, 150, true);
            break;
        }
        case 'D': { //左摇杆 左下
            //以x轴 speed 的线速度，绕自身左边的半径300mm圆做 反向转圈运动
            chassis->set_velocity_radius(chassis, -speed, 300, false);
            break;
        }
        case 'E': { //左摇杆 下
			//以x轴 -speed 的线速度 运动（即向后运动）
            chassis->set_velocity(chassis, -speed, 0, 0);
            break;
        }
        case 'F': { //左摇杆 右下
            //以x轴 speed 的线速度，绕自身右边的半径300mm圆做 反向转圈运动
            chassis->set_velocity_radius(chassis, -speed, -300, false);
            break;
        }
        case 'G': { //左摇杆 右
            //以 speed 线速度进行右旋
            chassis->set_velocity_radius(chassis, speed, -150, true);
            break;
        }
        case 'H': { //左摇杆 右上
            //以x轴 speed 的线速度，绕自身右边的半径300mm圆做 转圈运动
            chassis->set_velocity_radius(chassis, speed, -300, false);
            break;
        }
		
		/* 右按键 */
		case 'j': { //三角形
            //加速度
            speed += 50;
            speed = speed > 450 ? 450 : speed;
            break;
		}
		case 'l': { //正方形
			break;
		}
        case 'n': { //叉
            //减速度
            speed -= 50;
            speed = speed < 50 ? 50 : speed;
            break;
		}
		case 'p': { //圆
			break;
		}
		
		/* 云台舵机 */
		case 'R': { //右摇杆 中
            break;
        }
		case 'J': { //右摇杆 上
            //将云台上舵机 原角度+50
			angle_1 += 50;
            //判断是否溢出
			angle_1 = (angle_1 >= HOLDER_MAX) ? HOLDER_MAX : angle_1;

            //设置舵机的角度值和转动时间
            //pwm_servo_set_position()  设置舵机的角度和转动的时间
            //参数1 ：舵机对象 
            //参数2 ：指定角度 （角度值范围为[500 , 2500]）
            //参数3 ：旋转的时间
			pwm_servo_set_position(pwm_servos[0] , angle_1 , 120);
            break;
        }
		case 'K': { //右摇杆 左上
            break;
		}
		case 'L': { //右摇杆 左
            //将云台下舵机 原角度+50
			angle_2 += 50;
			angle_2 = (angle_2 >= HOLDER_MAX) ? HOLDER_MAX : angle_2;
			pwm_servo_set_position(pwm_servos[3] , angle_2 , 120);
            break;
        }
		case 'M': { //右摇杆 左下
            break;
        }
		case 'N': { //右摇杆 下
            //将云台上舵机 原角度-50
			angle_1 -= 50;
			angle_1 = (angle_1 <= HOLDER_MIN) ? HOLDER_MIN : angle_1;
			pwm_servo_set_position(pwm_servos[0] , angle_1 , 120);
            break;
        }
		case 'O': { //右摇杆 右下
            break;
        }
		case 'P': { //右摇杆 右
            //将云台下舵机 原角度-50
			angle_2 -= 50;
			angle_2 = (angle_2 <= HOLDER_MIN) ? HOLDER_MIN : angle_2;
			pwm_servo_set_position(pwm_servos[3] , angle_2 , 120);
            break;
        }
		case 'Q': { //右摇杆 右上
            break;
        }
		case 'f': { // R3（右摇杆按下）
            //计算 上舵机与复位角度的差值
            uint16_t run_time = angle_1 > 1500 ? (angle_1 - 1500) : (1500 - angle_1);
            //计算旋转的时间
			run_time >>= 1;		//运动的时间值设置为角度差值的1/2
			angle_1 = 1500;
            //设置舵机转动参数
			pwm_servo_set_position(pwm_servos[0] , angle_1 , run_time);

            //下舵机，重复以上流程
			run_time = angle_2 > 1500 ? (angle_2 - 1500) : (1500 - angle_2);
			run_time >>= 1;	
			angle_2 = 1500;
			pwm_servo_set_position(pwm_servos[3] , angle_2 , run_time);
		}
        default:
            break;
    }
}

