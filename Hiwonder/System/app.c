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
#include <stdlib.h>

/* ========================================================================== */
/* 底盘自检：前进 2 m -> 原地旋转 180° -> 再前进 2 m                          */
/* 几何参数按实测：直驱轮半径 2.5 cm（直径 50 mm），两条履带中心距 15 cm       */
/* ========================================================================== */
#define CHASSIS_SELF_TEST_ENABLE  0     /* 上位机 UART1 控制模式：关闭上电自检 */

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

/* ========================================================================== */
/* UART1 上位机通信（TTL Type-C，115200 8N1，ASCII 行协议，\r\n 结尾）         */
/*                                                                            */
/*   F            前进（一直走，直到新指令或 S）                               */
/*   F,<mm>       前进 <mm> 毫米后停                                           */
/*   B            后退（一直走，直到新指令或 S）                               */
/*   B,<mm>       后退 <mm> 毫米后停                                           */
/*   L,<deg>      原地左转 <deg> 度（相对本次指令开始时的 yaw）                */
/*   R,<deg>      原地右转 <deg> 度                                            */
/*   V,<l>,<r>    直接设定左右履带转速（rps，前进为正；持续到新指令/S）        */
/*   S            立即停车                                                     */
/*   ?            查询状态                                                     */
/* 新指令随时打断当前动作，执行最新指令。                                     */
/* ========================================================================== */
#define HOST_RX_RING_SIZE         128u
#define HOST_LINE_MAX             48u
#define HOST_V_RESOLUTION         0.001f    /* V 指令最小命令分辨率：0.001 rps */
#define HOST_LINEAR_SPEED         250.0f    /* mm/s */
#define HOST_LINEAR_TIMEOUT_MS    60000u
#define HOST_DISTANCE_MAX_MM      10000.0f
#define HOST_TURN_KP              2.0f
#define HOST_TURN_COARSE_ERR      8.0f
#define HOST_TURN_COARSE_LIMIT    0.8f
#define HOST_TURN_FINE_LIMIT      0.25f
#define HOST_TURN_MIN_WZ          0.12f
#define HOST_TURN_TOL_DEG         1.0f
#define HOST_TURN_TIMEOUT_MS      15000u
#define HOST_PROBE_WZ             1.2f      /* 方向探针角速度；太小会因履带静摩擦不动 */
#define HOST_PROBE_MS             300u
#define HOST_PROBE_SETTLE_MS      300u
#define HOST_YAW_READY_TIMEOUT_MS 1000u     /* 转向时等 yaw 的最长时间，超时走编码器兜底 */

typedef enum {
    HOST_CMD_NONE = 0,
    HOST_CMD_FORWARD,
    HOST_CMD_BACKWARD,
    HOST_CMD_LEFT,
    HOST_CMD_RIGHT,
    HOST_CMD_DIRECT,
    HOST_CMD_TELEM,
    HOST_CMD_STOP,
    HOST_CMD_STATUS
} HostCmdType;

typedef enum {
    HOST_MOTION_IDLE = 0,
    HOST_MOTION_LINEAR,
    HOST_MOTION_TURN,
    HOST_MOTION_DIRECT
} HostMotionState;

typedef struct {
    HostCmdType type;
    float value;    /* 距离/角度/左履带 rps */
    float value2;   /* 右履带 rps（仅 V 指令用） */
} HostCommand;

static volatile uint8_t s_host_rx_byte;
static volatile uint8_t s_host_rx_ring[HOST_RX_RING_SIZE];
static volatile uint8_t s_host_rx_head;
static volatile uint8_t s_host_rx_tail;
static char     s_host_line[HOST_LINE_MAX];
static uint8_t  s_host_line_len;
static HostCommand s_host_pending;
static volatile uint8_t s_host_pending_new;
static uint8_t  s_host_ready;
static HostMotionState s_host_motion;
static float    s_host_linear_speed;
static float    s_host_distance_target;
static uint32_t s_host_linear_tick;
static int64_t  s_host_linear_l0;
static int64_t  s_host_linear_r0;
static float    s_host_turn_start_yaw;
static float    s_host_turn_target;
static float    s_host_turn_angle;
static uint8_t  s_host_turn_phase;
static uint32_t s_host_turn_tick;
static uint8_t  s_host_yaw_dir_valid;
static float    s_host_yaw_dir;
static uint8_t  s_host_turn_is_left;
static int64_t  s_host_turn_enc_l0;
static int64_t  s_host_turn_enc_r0;
static float    s_host_turn_enc_target;   /* rad，带符号：左转正、右转负 */
static uint8_t  s_host_manual_active;
static uint32_t s_host_manual_tick;
static uint8_t  s_host_got_cmd;
static uint32_t s_host_last_ready_tick;
static uint32_t s_host_direct_tick;

/* USART1 接收中断/回调：只做入环形缓冲，解析在任务里做 */
void USART1_IRQHandler(void)
{
    HAL_UART_IRQHandler(&huart1);
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1) {
        uint8_t next = (uint8_t)((s_host_rx_head + 1u) % HOST_RX_RING_SIZE);
        if (next != s_host_rx_tail) {
            s_host_rx_ring[s_host_rx_head] = s_host_rx_byte;
            s_host_rx_head = next;
        }
        HAL_UART_Receive_IT(&huart1, (uint8_t *)&s_host_rx_byte, 1);
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1) {
        HAL_UART_Receive_IT(&huart1, (uint8_t *)&s_host_rx_byte, 1);
    }
}

static void host_uart_init(void)
{
    s_host_rx_head = 0u;
    s_host_rx_tail = 0u;
    s_host_line_len = 0u;
    s_host_pending_new = 0u;
    s_host_ready = 0u;
    s_host_motion = HOST_MOTION_IDLE;
    s_host_yaw_dir_valid = 0u;
    s_host_manual_active = 0u;
    s_host_got_cmd = 0u;
    s_host_last_ready_tick = 0u;

    HAL_NVIC_SetPriority(USART1_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(USART1_IRQn);
    HAL_UART_Receive_IT(&huart1, (uint8_t *)&s_host_rx_byte, 1);
}

static void host_parse_line(char *line)
{
    char *p = line;
    char c;
    HostCommand cmd;

    while ((*p == ' ') || (*p == '\t')) { p++; }
    c = *p++;
    if ((c >= 'a') && (c <= 'z')) { c = (char)(c - 'a' + 'A'); }
    while ((*p == ' ') || (*p == ',') || (*p == '\t')) { p++; }

    cmd.type = HOST_CMD_NONE;
    cmd.value = 0.0f;
    cmd.value2 = 0.0f;

    if ((c == 'F') || (c == 'B')) {
        cmd.type = (c == 'F') ? HOST_CMD_FORWARD : HOST_CMD_BACKWARD;
        if ((*p == '+') || (*p == '-') || ((*p >= '0') && (*p <= '9')) || (*p == '.')) {
            cmd.value = strtof(p, NULL);
        }
        cmd.value = fabsf(cmd.value);
        if (cmd.value > HOST_DISTANCE_MAX_MM) { cmd.value = HOST_DISTANCE_MAX_MM; }
    } else if ((c == 'L') || (c == 'R')) {
        cmd.type = (c == 'L') ? HOST_CMD_LEFT : HOST_CMD_RIGHT;
        if ((*p == '+') || (*p == '-') || ((*p >= '0') && (*p <= '9')) || (*p == '.')) {
            cmd.value = strtof(p, NULL);
        }
        cmd.value = fabsf(cmd.value);
        if (cmd.value < 0.1f) { cmd.value = 90.0f; }
        if (cmd.value > 360.0f) { cmd.value = 360.0f; }
    } else if (c == 'V') {
        char *end = NULL;
        cmd.type = HOST_CMD_DIRECT;
        if ((*p == '+') || (*p == '-') || ((*p >= '0') && (*p <= '9')) || (*p == '.')) {
            cmd.value = strtof(p, &end);
            p = end;
        } else {
            printf("ERR\r\n");
            return;
        }
        while ((*p == ' ') || (*p == ',') || (*p == '\t')) { p++; }
        if ((*p == '+') || (*p == '-') || ((*p >= '0') && (*p <= '9')) || (*p == '.')) {
            cmd.value2 = strtof(p, &end);
        } else {
            printf("ERR\r\n");
            return;
        }
        /* 量化到 0.001 rps，保证协议层最小命令分辨率固定、可复现 */
        cmd.value  = roundf(cmd.value  / HOST_V_RESOLUTION) * HOST_V_RESOLUTION;
        cmd.value2 = roundf(cmd.value2 / HOST_V_RESOLUTION) * HOST_V_RESOLUTION;
    } else if (c == 'T') {
        cmd.type = HOST_CMD_TELEM;
    } else if (c == 'S') {
        cmd.type = HOST_CMD_STOP;
    } else if (c == '?') {
        cmd.type = HOST_CMD_STATUS;
    } else {
        printf("ERR\r\n");
        return;
    }

    s_host_pending = cmd;
    s_host_pending_new = 1u;
}

/* 把 UART1 环形缓冲里的完整行解析成“最新一条”命令 */
static void host_uart_poll(void)
{
    while (s_host_rx_tail != s_host_rx_head) {
        char c = (char)s_host_rx_ring[s_host_rx_tail];
        s_host_rx_tail = (uint8_t)((s_host_rx_tail + 1u) % HOST_RX_RING_SIZE);

        if ((c == '\r') || (c == '\n')) {
            if (s_host_line_len > 0u) {
                s_host_line[s_host_line_len] = '\0';
                host_parse_line(s_host_line);
                s_host_line_len = 0u;
            }
        } else if (s_host_line_len < (HOST_LINE_MAX - 1u)) {
            s_host_line[s_host_line_len++] = c;
        } else {
            s_host_line_len = 0u;   /* 行太长，丢弃 */
        }
    }
}

static float host_forward_distance_mm(void)
{
    return (test_wheel_distance_mm(0, s_host_linear_l0, -1.0f) +
            test_wheel_distance_mm(1, s_host_linear_r0, +1.0f)) * 0.5f;
}

static void host_apply_pending(void)
{
    HostCommand cmd;

    if (s_host_pending_new == 0u) {
        return;
    }

    cmd = s_host_pending;
    s_host_pending_new = 0u;
    s_host_got_cmd = 1u;

    /* 查询状态不打断当前动作 */
    if (cmd.type == HOST_CMD_STATUS) {
        int32_t yaw_age = (int32_t)((int32_t)HAL_GetTick() -
                                    (int32_t)g_imu_snapshot.yaw_tick_ms);
        printf("STATUS state=%u yaw=%.1f ready=%u yawv=%u age=%ld dirv=%u\r\n",
               (unsigned)s_host_motion,
               (double)g_imu_snapshot.yaw_deg,
               (unsigned)s_host_ready,
               (unsigned)g_imu_snapshot.yaw_valid,
               (long)yaw_age,
               (unsigned)s_host_yaw_dir_valid);
        return;
    }

    /* 只读遥测：实测左右履带 rps、目标 rps、PWM；不打断当前动作 */
    if (cmd.type == HOST_CMD_TELEM) {
        printf("TELEM l=%+.3f r=%+.3f sl=%+.3f sr=%+.3f lp=%d rp=%d\r\n",
               -(double)motors[0]->rps,
               (double)motors[1]->rps,
               -(double)motors[0]->pid_controller.set_point,
               (double)motors[1]->pid_controller.set_point,
               (int)motors[0]->current_pulse,
               (int)motors[1]->current_pulse);
        return;
    }

    /* 任何新动作先立即停车，再按新指令开始 */
    chassis->stop(chassis);
    s_host_manual_active = 0u;

    switch (cmd.type) {
    case HOST_CMD_FORWARD:
    case HOST_CMD_BACKWARD:
        s_host_motion = HOST_MOTION_LINEAR;
        s_host_linear_speed = (cmd.type == HOST_CMD_FORWARD) ? HOST_LINEAR_SPEED : -HOST_LINEAR_SPEED;
        s_host_distance_target = (cmd.type == HOST_CMD_FORWARD) ? cmd.value : -cmd.value;
        s_host_linear_l0 = motors[0]->counter;
        s_host_linear_r0 = motors[1]->counter;
        s_host_linear_tick = HAL_GetTick();
        printf("OK %s %.0f\r\n",
               (cmd.type == HOST_CMD_FORWARD) ? "F" : "B", (double)cmd.value);
        break;

    case HOST_CMD_LEFT:
    case HOST_CMD_RIGHT:
        s_host_motion = HOST_MOTION_TURN;
        s_host_turn_is_left = (cmd.type == HOST_CMD_LEFT) ? 1u : 0u;
        s_host_turn_angle = (cmd.type == HOST_CMD_LEFT) ? cmd.value : -cmd.value;
        s_host_turn_phase = 0u;
        s_host_turn_tick = HAL_GetTick();
        printf("OK %s %.1f\r\n",
               (cmd.type == HOST_CMD_LEFT) ? "L" : "R", (double)cmd.value);
        break;

    case HOST_CMD_DIRECT:
        /* 直接设定左右履带转速（rps，前进为正）。
         * 左履带物理前进对应 motors[0] 的负目标（与 tankblack_set_motors 一致）。 */
        {
            float speed_l = cmd.value;
            float speed_r = cmd.value2;

            if (speed_l >  motors[0]->rps_limit) { speed_l =  motors[0]->rps_limit; }
            if (speed_l < -motors[0]->rps_limit) { speed_l = -motors[0]->rps_limit; }
            if (speed_r >  motors[1]->rps_limit) { speed_r =  motors[1]->rps_limit; }
            if (speed_r < -motors[1]->rps_limit) { speed_r = -motors[1]->rps_limit; }

            s_host_motion = HOST_MOTION_DIRECT;
            s_host_direct_tick = HAL_GetTick();
            encoder_motor_set_speed(motors[0], -speed_l);
            encoder_motor_set_speed(motors[1], speed_r);
            printf("OK V %.3f %.3f\r\n", (double)speed_l, (double)speed_r);
        }
        break;

    case HOST_CMD_STOP:
        s_host_motion = HOST_MOTION_IDLE;
        printf("OK STOP\r\n");
        break;

    default:
        break;
    }
}

static void host_start_encoder_turn(void)
{
    s_host_turn_enc_l0 = motors[0]->counter;
    s_host_turn_enc_r0 = motors[1]->counter;
    s_host_turn_enc_target = ((s_host_turn_is_left != 0u) ? 1.0f : -1.0f) *
                             fabsf(s_host_turn_angle) * 3.14159265f / 180.0f;
    s_host_turn_phase = 4u;
    s_host_turn_tick = HAL_GetTick();
    printf("WARN YAW fallback encoder\r\n");
    chassis->set_velocity(chassis, 0.0f, 0.0f,
                          (s_host_turn_is_left != 0u) ? 1.0f : -1.0f);
}

static void host_motion_update(void)
{
    uint32_t now = HAL_GetTick();

    switch (s_host_motion) {
    case HOST_MOTION_DIRECT:
        /* 直接转速模式：目标已写入电机 PID；60s 无新指令自动停车，防上位机掉线飞车 */
        if ((now - s_host_direct_tick) > HOST_LINEAR_TIMEOUT_MS) {
            chassis->stop(chassis);
            s_host_motion = HOST_MOTION_IDLE;
            printf("DONE V TIMEOUT\r\n");
        }
        break;

    case HOST_MOTION_LINEAR: {
        float dist = host_forward_distance_mm();
        uint8_t done = 0u;

        if ((s_host_distance_target > 0.0f) && (dist >= s_host_distance_target)) { done = 1u; }
        if ((s_host_distance_target < 0.0f) && (dist <= s_host_distance_target)) { done = 1u; }
        if ((now - s_host_linear_tick) > HOST_LINEAR_TIMEOUT_MS) { done = 1u; }

        if (done != 0u) {
            chassis->stop(chassis);
            s_host_motion = HOST_MOTION_IDLE;
            printf("DONE %s\r\n", (s_host_linear_speed >= 0.0f) ? "F" : "B");
        } else {
            chassis->set_velocity(chassis, s_host_linear_speed, 0.0f, 0.0f);
        }
        break;
    }

    case HOST_MOTION_TURN: {
        float err;

        if (s_host_turn_phase == 0u) {
            /* 等 yaw 就绪，并捕获本次转向开始前的 yaw */
            if ((now - s_host_turn_tick) > HOST_YAW_READY_TIMEOUT_MS) {
                /* yaw 一直不可用：退回编码器差速转向，保证上位机转向仍能执行 */
                host_start_encoder_turn();
                break;
            }
            if (test_yaw_ready() == 0u) {
                chassis->stop(chassis);
                break;
            }
            s_host_turn_start_yaw = g_imu_snapshot.yaw_deg;
            if (s_host_yaw_dir_valid != 0u) {
                s_host_turn_target = s_host_turn_start_yaw + s_host_yaw_dir * s_host_turn_angle;
                s_host_turn_phase = 3u;
                s_host_turn_tick = now;
            } else {
                /* 第一次转向：先做一次短探针，确认 +wz 对应 yaw 增大还是减小 */
                s_host_turn_phase = 1u;
                s_host_turn_tick = now;
                chassis->set_velocity(chassis, 0.0f, 0.0f, HOST_PROBE_WZ);
            }
            break;
        }

        if (s_host_turn_phase == 1u) {
            if ((now - s_host_turn_tick) < HOST_PROBE_MS) {
                chassis->set_velocity(chassis, 0.0f, 0.0f, HOST_PROBE_WZ);
            } else {
                chassis->stop(chassis);
                s_host_turn_phase = 2u;
                s_host_turn_tick = now;
            }
            break;
        }

        if (s_host_turn_phase == 2u) {
            chassis->stop(chassis);
            if ((now - s_host_turn_tick) < HOST_PROBE_SETTLE_MS) {
                break;
            }
            {
                float dyaw = test_wrap_deg(g_imu_snapshot.yaw_deg - s_host_turn_start_yaw);
                if (fabsf(dyaw) < 2.0f) {
                    /* 探针没转起来（履带静摩擦/IMU 未更新）：退回编码器差速转向 */
                    host_start_encoder_turn();
                    break;
                }
                s_host_yaw_dir = (dyaw >= 0.0f) ? 1.0f : -1.0f;
                s_host_yaw_dir_valid = 1u;
                s_host_turn_target = s_host_turn_start_yaw + s_host_yaw_dir * s_host_turn_angle;
                s_host_turn_phase = 3u;
                s_host_turn_tick = now;
            }
            break;
        }

        if (s_host_turn_phase == 4u) {
            /* 编码器差速转向兜底（yaw 不可用或探针失败时） */
            float left  = test_wheel_distance_mm(0, s_host_turn_enc_l0, -1.0f);
            float right = test_wheel_distance_mm(1, s_host_turn_enc_r0, +1.0f);
            float heading = (right - left) / TEST_TRACK_WIDTH_MM;
            uint8_t done = 0u;

            if ((s_host_turn_enc_target > 0.0f) && (heading >= s_host_turn_enc_target)) { done = 1u; }
            if ((s_host_turn_enc_target < 0.0f) && (heading <= s_host_turn_enc_target)) { done = 1u; }
            if ((now - s_host_turn_tick) > HOST_TURN_TIMEOUT_MS) { done = 1u; }

            if (done != 0u) {
                chassis->stop(chassis);
                s_host_motion = HOST_MOTION_IDLE;
                printf("DONE %s %.1f ENC\r\n",
                       (s_host_turn_is_left != 0u) ? "L" : "R",
                       (double)fabsf(s_host_turn_angle));
            } else {
                chassis->set_velocity(chassis, 0.0f, 0.0f,
                                      (s_host_turn_is_left != 0u) ? 1.0f : -1.0f);
            }
            break;
        }

        /* phase 3：yaw 闭环 */
        if (test_yaw_ready() == 0u) {
            chassis->stop(chassis);
            break;
        }
        err = test_wrap_deg(s_host_turn_target - g_imu_snapshot.yaw_deg);
        if (fabsf(err) <= HOST_TURN_TOL_DEG) {
            chassis->stop(chassis);
            s_host_motion = HOST_MOTION_IDLE;
            printf("DONE %s %.1f\r\n",
                   (s_host_turn_is_left != 0u) ? "L" : "R",
                   (double)fabsf(s_host_turn_angle));
            break;
        }
        if ((now - s_host_turn_tick) > HOST_TURN_TIMEOUT_MS) {
            chassis->stop(chassis);
            s_host_motion = HOST_MOTION_IDLE;
            printf("DONE %s TIMEOUT\r\n", (s_host_turn_is_left != 0u) ? "L" : "R");
            break;
        }
        {
            float limit = (fabsf(err) > HOST_TURN_COARSE_ERR)
                          ? HOST_TURN_COARSE_LIMIT : HOST_TURN_FINE_LIMIT;
            float wz = s_host_yaw_dir * HOST_TURN_KP * (err * 3.14159265f / 180.0f);

            if (fabsf(wz) < HOST_TURN_MIN_WZ) {
                wz = ((s_host_yaw_dir * err) >= 0.0f) ? HOST_TURN_MIN_WZ : -HOST_TURN_MIN_WZ;
            }
            if (wz > limit)  { wz = limit; }
            if (wz < -limit) { wz = -limit; }
            chassis->set_velocity(chassis, 0.0f, 0.0f, wz);
        }
        break;
    }

    default:
        break;
    }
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

    /* UART1 上位机通信初始化（115200 8N1） */
    host_uart_init();

    // 循环：10ms 周期解析上位机指令、更新动作，实现“新指令实时打断”
    {
        uint32_t host_boot_tick = HAL_GetTick();

        for(;;) {
            uint32_t now = HAL_GetTick();

            host_uart_poll();

            if (s_host_ready == 0u) {
                /* 上电后先让 IMU 静止校准（约 2s）；校准期间收到的最后一条指令保留，READY 后执行 */
                chassis->stop(chassis);

                if (test_yaw_ready() != 0u) {
                    s_host_ready = 1u;
                    s_host_last_ready_tick = now;
                    printf("READY\r\n");
                } else if ((now - host_boot_tick) > 8000u) {
                    s_host_ready = 1u;
                    s_host_last_ready_tick = now;
                    printf("READY NOYAW\r\n");   /* IMU 异常时仍允许前进/后退，转向自动回退编码器 */
                }
                osDelay(10);
                continue;
            }

            /* 上位机可能在板子启动后才打开串口：第一条命令之前每 2s 补发一次 READY */
            if ((s_host_got_cmd == 0u) &&
                ((uint32_t)(now - s_host_last_ready_tick) >= 2000u)) {
                s_host_last_ready_tick = now;
                printf("READY\r\n");
            }

            /* 新指令优先：立即停车并切换到最新动作 */
            host_apply_pending();

            /* 执行当前动作（前进/后退/闭环转向） */
            host_motion_update();

            /* 上位机无动作时，保留手柄/蓝牙字符控制 */
            if (s_host_motion == HOST_MOTION_IDLE) {
                if (osMessageQueueGet(moving_ctrl_queueHandle, &msg, &msg_prio, 0) == osOK) {
                    tankblack_control(msg);
                    s_host_manual_active = 1u;
                    s_host_manual_tick = now;
                } else if ((s_host_manual_active != 0u) &&
                           ((uint32_t)(now - s_host_manual_tick) > 150u)) {
                    chassis->stop(chassis);
                    s_host_manual_active = 0u;
                }
            }

            osDelay(10);
        }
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

