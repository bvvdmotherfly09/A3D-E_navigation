/**
 * @file display_info.c
 * @brief 240x240 SPI 状态屏（ST7789）驱动 + 小车状态 UI
 *
 * 硬件：接在 RRC 的 display 接口上（SPI2：SCK=PB13，MOSI=PC3；CS=PD12，
 *       DC=PD13，RES=PD14，BLK=PD11），与厂家 160x80 ST7735 屏共用同一组引脚。
 *
 * 显示内容：左右电机目标/实际转速、PWM 脉宽、编码器计数、IMU 加速度/角速度、
 *           电池电压、使能/按键 IO、系统状态与运行时间。
 * 异常值（未初始化/超范围/NaN/Inf/数据过期）统一显示 "NaN" 并用红色标出。
 *
 * 实现方式：复用 freertos.c 里已创建的 gui_task（Low 优先级，6KB 栈），
 *           用强符号覆盖 gui_task_entry()，不新增任务、不改 CubeMX 文件。
 */
#include "main.h"
#include "spi.h"
#include "cmsis_os2.h"
#include "encoder_motor.h"

#include <math.h>
#include <stdio.h>
#include <string.h>
#include <stdint.h>

#include "display_font.h"
#include "display_info.h"

/* ------------------------------------------------------------------------- */
/* 屏幕参数                                                                   */
/* ------------------------------------------------------------------------- */
#define LCD_WIDTH            240u
#define LCD_HEIGHT           240u
#define LCD_LINE_HEIGHT      16u
#define UI_REFRESH_MS        30u     /* 整屏约 90 ms 发送，实际刷新约 7~8 Hz */

/* 屏幕接口（7 pin 模块：SCL/SDA/RES/DC/BLK，**没有 CS 引脚**，模块内部 CS 已接地）
 *   SCL = PB13 (SPI2_SCK)
 *   SDA = PC3  (SPI2_MOSI)
 *   RES = PD14
 *   DC  = PD13
 *   BLK = PD12
 * 注意：厂家 160x80 屏的定义是 PD12=CS、PD11=BLK，与本屏不同，不能混用。
 */
#define LCD_PIN_RES_PORT     GPIOD
#define LCD_PIN_RES          GPIO_PIN_14
#define LCD_PIN_DC_PORT      GPIOD
#define LCD_PIN_DC           GPIO_PIN_13
#define LCD_PIN_BLK_PORT     GPIOD
#define LCD_PIN_BLK          GPIO_PIN_12

/* SPI2 时钟 = 42 MHz / 分频：2→21MHz，4→10.5MHz，8→5.25MHz（线长时用更大分频） */
#define LCD_SPI_PRESCALER    SPI_BAUDRATEPRESCALER_4

/* 实测结论：本模块必须用 SPI 模式 3（CPOL=1, CPHA=1）；用模式 0 时完全不显示。
 * 2026-10-24 诊断固件测试：模式 0（红）无显示，模式 3（绿）正常显示。 */
#define LCD_SPI_CPOL         SPI_POLARITY_HIGH
#define LCD_SPI_CPHA         SPI_PHASE_2EDGE

/* 调试日志：1 = 通过 USART1(115200) 打印屏幕初始化进度，排查时可看串口 */
#define DISP_DEBUG_LOG       1
#if DISP_DEBUG_LOG
#define DISP_LOG(...)        printf(__VA_ARGS__)
#else
#define DISP_LOG(...)        do { } while (0)
#endif

/* 诊断模式：1 = 上电自动尝试 4 种配置并各刷一种专属颜色（见 gui_task_entry）；
 * 2026-10-24 已确认本模块使用 SPI 模式 3，故关闭诊断，直接正常显示状态页 */
#define DISP_DIAG_TRY_CONFIGS   0

/* 板上原 160x80 屏的 BLK 脚（PD11），现空闲：若模块带 CS，可把 CS 接到 PD11，
 * 这里把它拉低当作片选（未接也不影响） */
#define LCD_CS_BOARD_PORT    GPIOD
#define LCD_CS_BOARD_PIN     GPIO_PIN_11

/* RGB565 颜色 */
#define COLOR_BLACK          0x0000u
#define COLOR_WHITE          0xFFFFu
#define COLOR_GRAY           0x8410u
#define COLOR_RED            0xF800u
#define COLOR_GREEN          0x07E0u
#define COLOR_BLUE           0x001Fu
#define COLOR_YELLOW         0xFFE0u
#define COLOR_TITLE_BG       0x0339u

/* 有效值范围（超出即视为异常，显示 NaN） */
#define MOTOR_RPS_LIMIT      20.0f
#define MOTOR_PULSE_LIMIT    1500
#define ACCEL_LIMIT          200.0f   /* m/s^2 */
#define GYRO_LIMIT           100.0f   /* rad/s */
#define IMU_STALE_MS         2000u    /* 超过 2s 没有新数据视为失效 */
/* 注意：battery_volt 的单位是 mV（厂家 battery_handle.c 的约定），不是 V */
#define BATTERY_MIN_MV       500.0f
#define BATTERY_MAX_MV       30000.0f

/* UI 行号（每行 16 像素） */
#define LINE_TITLE           0
#define LINE_MOTOR_L         1
#define LINE_MOTOR_R         5
#define LINE_ACCEL           9
#define LINE_GYRO            10
#define LINE_BATTERY         11
#define LINE_IO              12
#define LINE_STATUS          13
#define LINE_UPTIME          14

/* 外部对象 */
extern SPI_HandleTypeDef hspi2;
extern EncoderMotorObjectTypeDef *motors[4];
extern float battery_volt;

/* IMU 快照（由 Hiwonder/Portings/imu_porting.c 更新） */
ImuSnapshotTypeDef g_imu_snapshot;

/* 一行像素缓冲：240 x 16 x RGB565 = 7680 字节 */
static uint8_t s_line_buf[LCD_WIDTH * LCD_LINE_HEIGHT * 2u];

/* ------------------------------------------------------------------------- */
/* 底层：SPI + ST7789                                                         */
/* ------------------------------------------------------------------------- */
static uint32_t s_spi_error_count = 0u;

static void lcd_write(const uint8_t *data, uint16_t len)
{
    HAL_StatusTypeDef status = HAL_SPI_Transmit(&hspi2, (uint8_t *)data, len, 1000u);

    if (status != HAL_OK) {
        if (s_spi_error_count < 5u) {
            s_spi_error_count++;
            DISP_LOG("[DISP] SPI tx error=%d state=%d len=%u\r\n",
                     (int)status, (int)hspi2.State, (unsigned)len);
        }
    }
}

/* 当前使用的 DC/RES 引脚（诊断模式可在两种接线间切换） */
static GPIO_TypeDef *s_dc_port  = LCD_PIN_DC_PORT;
static uint16_t      s_dc_pin   = LCD_PIN_DC;
static GPIO_TypeDef *s_res_port = LCD_PIN_RES_PORT;
static uint16_t      s_res_pin  = LCD_PIN_RES;

static void lcd_dc(uint8_t level)
{
    HAL_GPIO_WritePin(s_dc_port, s_dc_pin, level ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

/* 背光：本屏 BLK 接 PD12（原厂 160x80 屏在此脚上是 CS） */
static void lcd_backlight(uint8_t on)
{
    HAL_GPIO_WritePin(LCD_PIN_BLK_PORT, LCD_PIN_BLK, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

/* 重新配置 SPI2 的时钟极性/相位（诊断用） */
static void lcd_spi_config(uint32_t cpol, uint32_t cpha)
{
    hspi2.Init.BaudRatePrescaler = LCD_SPI_PRESCALER;
    hspi2.Init.CLKPolarity = cpol;
    hspi2.Init.CLKPhase = cpha;
    if (HAL_SPI_Init(&hspi2) != HAL_OK) {
        DISP_LOG("[DISP] HAL_SPI_Init fail\r\n");
        Error_Handler();
    }
}


/* 本屏没有 CS 引脚（模块内部 CS 固定接地），所有传输都不需要片选 */
static void lcd_cmd(uint8_t cmd)
{
    lcd_dc(0);
    lcd_write(&cmd, 1);
}

static void lcd_data(const uint8_t *data, uint16_t len)
{
    lcd_dc(1);
    lcd_write(data, len);
}

static void lcd_data_byte(uint8_t value)
{
    lcd_data(&value, 1);
}

static void lcd_set_window(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1)
{
    uint8_t buf[4];

    buf[0] = (uint8_t)(x0 >> 8);
    buf[1] = (uint8_t)(x0 & 0xFF);
    buf[2] = (uint8_t)(x1 >> 8);
    buf[3] = (uint8_t)(x1 & 0xFF);
    lcd_cmd(0x2A); /* CASET */
    lcd_data(buf, 4);

    buf[0] = (uint8_t)(y0 >> 8);
    buf[1] = (uint8_t)(y0 & 0xFF);
    buf[2] = (uint8_t)(y1 >> 8);
    buf[3] = (uint8_t)(y1 & 0xFF);
    lcd_cmd(0x2B); /* RASET */
    lcd_data(buf, 4);

    lcd_cmd(0x2C); /* RAMWR */
}

/* 全屏填充（分块发送，避免大缓冲） */
static void lcd_fill(uint16_t color)
{
    uint8_t chunk[512];
    uint32_t remain = LCD_WIDTH * LCD_HEIGHT * 2u;
    uint16_t i;

    for (i = 0; i < sizeof(chunk); i += 2u) {
        chunk[i] = (uint8_t)(color >> 8);
        chunk[i + 1u] = (uint8_t)(color & 0xFF);
    }

    lcd_set_window(0, 0, LCD_WIDTH - 1u, LCD_HEIGHT - 1u);
    lcd_dc(1);
    while (remain > 0u) {
        uint16_t n = (remain > sizeof(chunk)) ? (uint16_t)sizeof(chunk) : (uint16_t)remain;
        lcd_write(chunk, n);
        remain -= n;
    }
}

static void lcd_hw_reset(void)
{
    lcd_dc(1);
    HAL_GPIO_WritePin(s_res_port, s_res_pin, GPIO_PIN_RESET);
    HAL_Delay(20);
    HAL_GPIO_WritePin(s_res_port, s_res_pin, GPIO_PIN_SET);
    HAL_Delay(120);
}

/**
 * @brief ST7789 240x240 初始化（通用 1.3 寸 IPS 模块参数）
 * @note  若屏幕是 GC9A01 等其他驱动 IC，需要替换本函数的初始化序列。
 */
static void lcd_panel_init(void)
{
    uint8_t data[16];

    lcd_hw_reset();
    DISP_LOG("[DISP] hw reset done\r\n");

    lcd_cmd(0x01); /* SWRESET */
    HAL_Delay(150);
    DISP_LOG("[DISP] SWRESET\r\n");
    lcd_cmd(0x11); /* SLPOUT */
    HAL_Delay(120);
    DISP_LOG("[DISP] SLPOUT\r\n");

    lcd_cmd(0x3A); /* COLMOD: 16bit/pixel */
    lcd_data_byte(0x55);

    lcd_cmd(0x36); /* MADCTL: 正常方向，RGB 顺序 */
    lcd_data_byte(0x00);

    lcd_cmd(0xB2); /* porch 控制 */
    data[0] = 0x0C; data[1] = 0x0C; data[2] = 0x00; data[3] = 0x33; data[4] = 0x33;
    lcd_data(data, 5);

    lcd_cmd(0xB7); lcd_data_byte(0x35);          /* gate 控制 */
    lcd_cmd(0xBB); lcd_data_byte(0x19);          /* VCOM */
    lcd_cmd(0xC0); lcd_data_byte(0x2C);          /* LCM 控制 */
    lcd_cmd(0xC2); lcd_data_byte(0x01);          /* VDV/VRH 使能 */
    lcd_cmd(0xC3); lcd_data_byte(0x12);          /* VRH */
    lcd_cmd(0xC4); lcd_data_byte(0x20);          /* VDV */
    lcd_cmd(0xC6); lcd_data_byte(0x0F);          /* 帧率 */
    lcd_cmd(0xD0);                                /* 电源控制 */
    data[0] = 0xA4; data[1] = 0xA1;
    lcd_data(data, 2);

    lcd_cmd(0xE0); /* 正极性 gamma */
    data[0] = 0xD0; data[1] = 0x04; data[2] = 0x0D; data[3] = 0x11;
    data[4] = 0x13; data[5] = 0x2B; data[6] = 0x3F; data[7] = 0x54;
    data[8] = 0x4C; data[9] = 0x18; data[10] = 0x0D; data[11] = 0x0B;
    data[12] = 0x1F; data[13] = 0x23;
    lcd_data(data, 14);

    lcd_cmd(0xE1); /* 负极性 gamma */
    data[0] = 0xD0; data[1] = 0x04; data[2] = 0x0C; data[3] = 0x11;
    data[4] = 0x13; data[5] = 0x2C; data[6] = 0x3F; data[7] = 0x44;
    data[8] = 0x51; data[9] = 0x2F; data[10] = 0x1F; data[11] = 0x1F;
    data[12] = 0x20; data[13] = 0x23;
    lcd_data(data, 14);

    lcd_cmd(0x21); /* INVON：1.3 寸 IPS 常见需要反显，若颜色反了改成 0x20 */
    lcd_cmd(0x13); /* NORON */
    lcd_cmd(0x29); /* DISPON */
    HAL_Delay(50);
    DISP_LOG("[DISP] DISPON, fill black\r\n");

    lcd_fill(COLOR_BLACK);
    DISP_LOG("[DISP] panel init done, spi_err=%lu\r\n", (unsigned long)s_spi_error_count);
}

/* 默认接线/模式下的完整初始化（DC=PD13、RES=PD14、SPI 模式 0） */
static void lcd_init(void)
{
    /* 背光：BLK 接 PD12，保持高电平（原厂屏此脚是 CS，若沿用会导致背光闪烁） */
    lcd_backlight(1);

    /* 若模块带 CS 且接到板上原 BLK 脚 PD11，这里拉低选中（未接无影响） */
    HAL_GPIO_WritePin(LCD_CS_BOARD_PORT, LCD_CS_BOARD_PIN, GPIO_PIN_RESET);

    s_dc_port = LCD_PIN_DC_PORT;
    s_dc_pin = LCD_PIN_DC;
    s_res_port = LCD_PIN_RES_PORT;
    s_res_pin = LCD_PIN_RES;

    lcd_spi_config(LCD_SPI_CPOL, LCD_SPI_CPHA);
    DISP_LOG("[DISP] lcd_init start, mode3, SPI2 state=%d\r\n", (int)hspi2.State);

    lcd_panel_init();
}

/* 诊断：用指定 DC/RES 引脚组合和 SPI 模式初始化一次，然后整屏刷一种颜色 */
#if DISP_DIAG_TRY_CONFIGS
static void lcd_diag_try(GPIO_TypeDef *dc_port, uint16_t dc_pin,
                         GPIO_TypeDef *res_port, uint16_t res_pin,
                         uint32_t cpol, uint32_t cpha,
                         uint16_t color, const char *tag)
{
    s_dc_port = dc_port;
    s_dc_pin = dc_pin;
    s_res_port = res_port;
    s_res_pin = res_pin;

    lcd_spi_config(cpol, cpha);
    lcd_panel_init();

    DISP_LOG("[DISP] DIAG %s -> fill color\r\n", tag);
    lcd_fill(color);
    HAL_Delay(1000);
}
#endif /* DISP_DIAG_TRY_CONFIGS */

/* ------------------------------------------------------------------------- */
/* 文本渲染（8x16 ASCII + 16x16 中文）                                        */
/* ------------------------------------------------------------------------- */
static void put_pixel(uint16_t x, uint16_t y, uint16_t color)
{
    uint32_t index;

    if ((x >= LCD_WIDTH) || (y >= LCD_LINE_HEIGHT)) {
        return;
    }
    index = ((uint32_t)y * LCD_WIDTH + x) * 2u;
    s_line_buf[index] = (uint8_t)(color >> 8);
    s_line_buf[index + 1u] = (uint8_t)(color & 0xFF);
}

static uint16_t utf8_next(const char **str)
{
    const uint8_t *s = (const uint8_t *)(*str);
    uint16_t cp;
    uint8_t extra;

    if (s[0] < 0x80u) {
        *str = (const char *)(s + 1);
        return s[0];
    }
    if ((s[0] & 0xE0u) == 0xC0u) {
        cp = (uint16_t)(((uint16_t)(s[0] & 0x1Fu) << 6) | (s[1] & 0x3Fu));
        extra = 1;
    } else if ((s[0] & 0xF0u) == 0xE0u) {
        cp = (uint16_t)(((uint16_t)(s[0] & 0x0Fu) << 12) |
                        ((uint16_t)(s[1] & 0x3Fu) << 6) | (s[2] & 0x3Fu));
        extra = 2;
    } else if ((s[0] & 0xF8u) == 0xF0u) {
        cp = (uint16_t)(((uint16_t)(s[0] & 0x07u) << 12) | ((uint16_t)(s[1] & 0x3Fu) << 6) |
                        (s[2] & 0x3Fu));
        extra = 3;
    } else {
        *str = (const char *)(s + 1);
        return '?';
    }
    *str = (const char *)(s + 1 + extra);
    return cp;
}

static const uint8_t *ascii_glyph(uint16_t cp)
{
    if ((cp < 0x20u) || (cp > 0x7Eu)) {
        cp = '?';
    }
    return font8x16_ascii[cp - 0x20u];
}

static const uint8_t *cjk_glyph(uint16_t cp)
{
    uint16_t i;
    for (i = 0; i < FONT16X16_CJK_COUNT; i++) {
        if (font16x16_cjk[i].codepoint == cp) {
            return font16x16_cjk[i].bitmap;
        }
    }
    return NULL;
}

static uint16_t text_width_px(const char *str)
{
    uint16_t width = 0;
    while (*str != '\0') {
        uint16_t cp = utf8_next(&str);
        width += (cp < 0x80u) ? 8u : 16u;
    }
    return width;
}

/* 在行缓冲内绘制字符串，返回绘制结束的 x 坐标（y 为行内偏移 0..15） */
static uint16_t draw_text(uint16_t x, uint16_t y, const char *str, uint16_t color)
{
    while (*str != '\0') {
        uint16_t cp = utf8_next(&str);
        if (cp < 0x80u) {
            const uint8_t *glyph = ascii_glyph(cp);
            uint8_t row;
            for (row = 0; row < 16u; row++) {
                uint8_t bits = glyph[row];
                uint8_t col;
                for (col = 0; col < 8u; col++) {
                    if ((bits & (0x80u >> col)) != 0u) {
                        put_pixel((uint16_t)(x + col), (uint16_t)(y + row), color);
                    }
                }
            }
            x += 8u;
        } else {
            const uint8_t *glyph = cjk_glyph(cp);
            uint8_t row;
            if (glyph != NULL) {
                for (row = 0; row < 16u; row++) {
                    uint16_t bits = (uint16_t)(((uint16_t)glyph[row * 2u] << 8) | glyph[row * 2u + 1u]);
                    uint8_t col;
                    for (col = 0; col < 16u; col++) {
                        if ((bits & (0x8000u >> col)) != 0u) {
                            put_pixel((uint16_t)(x + col), (uint16_t)(y + row), color);
                        }
                    }
                }
            }
            x += 16u;
        }
    }
    return x;
}

static void line_begin(uint16_t y, uint16_t background)
{
    uint32_t i;
    for (i = 0; i < LCD_WIDTH * LCD_LINE_HEIGHT; i++) {
        s_line_buf[i * 2u] = (uint8_t)(background >> 8);
        s_line_buf[i * 2u + 1u] = (uint8_t)(background & 0xFF);
    }
    lcd_set_window(0, y, LCD_WIDTH - 1u, (uint16_t)(y + LCD_LINE_HEIGHT - 1u));
}

static void line_flush(void)
{
    lcd_dc(1);
    lcd_write(s_line_buf, (uint16_t)sizeof(s_line_buf));
}

/* ------------------------------------------------------------------------- */
/* 数值格式化：异常/超范围统一为 "NaN" 并返回 0                               */
/* ------------------------------------------------------------------------- */
static uint8_t fmt_signed(char *buf, size_t len, float value, uint8_t ok, uint8_t precision)
{
    if ((ok == 0u) || !isfinite(value)) {
        snprintf(buf, len, "NaN");
        return 0u;
    }
    snprintf(buf, len, "%+.*f", (int)precision, (double)value);
    return 1u;
}

static uint8_t fmt_pulse(char *buf, size_t len, int value, uint8_t ok)
{
    if ((ok == 0u) || (value > MOTOR_PULSE_LIMIT) || (value < -MOTOR_PULSE_LIMIT)) {
        snprintf(buf, len, "NaN");
        return 0u;
    }
    snprintf(buf, len, "%+d", value);
    return 1u;
}

static uint8_t fmt_counter(char *buf, size_t len, int64_t value, uint8_t ok)
{
    if (ok == 0u) {
        snprintf(buf, len, "NaN");
        return 0u;
    }
    if (value < 0) {
        snprintf(buf, len, "-%09llu", (unsigned long long)(-value));
    } else {
        snprintf(buf, len, "+%09llu", (unsigned long long)value);
    }
    return 1u;
}

static uint8_t fmt_unsigned(char *buf, size_t len, float value, uint8_t ok, uint8_t precision)
{
    if ((ok == 0u) || !isfinite(value)) {
        snprintf(buf, len, "NaN");
        return 0u;
    }
    snprintf(buf, len, "%.*f", (int)precision, (double)value);
    return 1u;
}

/* 无效值用红色显示 */
static uint16_t draw_value(uint16_t x, uint16_t y, const char *text, uint8_t ok)
{
    return draw_text(x, y, text, (ok != 0u) ? COLOR_WHITE : COLOR_RED);
}

/* ------------------------------------------------------------------------- */
/* 各显示行                                                                   */
/* ------------------------------------------------------------------------- */
static void draw_title(void)
{
    const char *title = "RRC-M4 履带车";
    uint16_t width = text_width_px(title);

    line_begin(0, COLOR_TITLE_BG);
    draw_text((uint16_t)((LCD_WIDTH - width) / 2u), 0, title, COLOR_WHITE);
    line_flush();
}

/* 一组 4 行：目标转速、实际转速、PWM 脉宽、编码器计数 */
static void draw_motor_block(uint16_t y, uint8_t motor_index, const char *side, int *bad)
{
    char label[40];
    char value[24];
    uint16_t x;
    uint8_t ok;
    float target;
    int pulse;
    int64_t counter;

    ok = (motors[motor_index] != NULL) ? 1u : 0u;

    /* 目标转速 */
    snprintf(label, sizeof(label), "电机%s 目标 ", side);
    target = (ok != 0u) ? motors[motor_index]->pid_controller.set_point : 0.0f;
    ok = (ok != 0u) && isfinite(target) && (fabsf(target) <= MOTOR_RPS_LIMIT) ? 1u : 0u;
    if (fmt_signed(value, sizeof(value), target, ok, 2u) == 0u) { (*bad)++; }
    line_begin(y, COLOR_BLACK);
    x = draw_text(4, 0, label, COLOR_GRAY);
    x = draw_value(x, 0, value, ok);
    draw_text(x, 0, " rps", COLOR_GRAY);
    line_flush();

    /* 实际转速 */
    ok = (motors[motor_index] != NULL) ? 1u : 0u;
    target = (ok != 0u) ? motors[motor_index]->rps : 0.0f;
    ok = (ok != 0u) && isfinite(target) && (fabsf(target) <= MOTOR_RPS_LIMIT) ? 1u : 0u;
    if (fmt_signed(value, sizeof(value), target, ok, 2u) == 0u) { (*bad)++; }
    line_begin((uint16_t)(y + 16u), COLOR_BLACK);
    x = draw_text(4, 0, "电机", COLOR_GRAY);
    x = draw_text(x, 0, side, COLOR_GRAY);
    x = draw_text(x, 0, " 实际 ", COLOR_GRAY);
    x = draw_value(x, 0, value, ok);
    draw_text(x, 0, " rps", COLOR_GRAY);
    line_flush();

    /* PWM 脉宽 */
    ok = (motors[motor_index] != NULL) ? 1u : 0u;
    pulse = (ok != 0u) ? motors[motor_index]->current_pulse : 0;
    if (fmt_pulse(value, sizeof(value), pulse, ok) == 0u) { (*bad)++; }
    if (ok != 0u) { ok = (fabsf((float)pulse) <= (float)MOTOR_PULSE_LIMIT) ? 1u : 0u; }
    line_begin((uint16_t)(y + 32u), COLOR_BLACK);
    x = draw_text(4, 0, "电机", COLOR_GRAY);
    x = draw_text(x, 0, side, COLOR_GRAY);
    x = draw_text(x, 0, " 脉宽 ", COLOR_GRAY);
    draw_value(x, 0, value, ok);
    line_flush();

    /* 编码器计数 */
    ok = (motors[motor_index] != NULL) ? 1u : 0u;
    counter = (ok != 0u) ? motors[motor_index]->counter : 0;
    if (fmt_counter(value, sizeof(value), counter, ok) == 0u) { (*bad)++; }
    line_begin((uint16_t)(y + 48u), COLOR_BLACK);
    x = draw_text(4, 0, "电机", COLOR_GRAY);
    x = draw_text(x, 0, side, COLOR_GRAY);
    x = draw_text(x, 0, " 编码 ", COLOR_GRAY);
    draw_value(x, 0, value, ok);
    line_flush();
}

/* 一行 3 轴数据 */
static void draw_three_axes(uint16_t y, const char *label, const volatile float *axes,
                            float limit, uint8_t precision, uint8_t fresh, int *bad)
{
    char value[16];
    uint16_t x;
    uint8_t axis;
    uint8_t ok;

    line_begin(y, COLOR_BLACK);
    x = draw_text(4, 0, label, COLOR_GRAY);
    for (axis = 0; axis < 3u; axis++) {
        float v = axes[axis];
        ok = (fresh != 0u) && isfinite(v) && (fabsf(v) <= limit) ? 1u : 0u;
        if (fmt_signed(value, sizeof(value), v, ok, precision) == 0u) { (*bad)++; }
#if DISP_DEBUG_LOG
        {
            static uint8_t dbg_axes = 0;
            if (dbg_axes < 12u) {
                dbg_axes++;
                DISP_LOG("[DISP] axes %s fresh=%u v=%+.3f ok=%u str=%s\r\n",
                         label, (unsigned)fresh, (double)v, (unsigned)ok, value);
            }
        }
#endif
        x = draw_value(x, 0, value, ok);
        x = draw_text(x, 0, " ", COLOR_GRAY);
    }
    line_flush();
}

static void ui_render(void)
{
    static const char *const side_l = "左";
    static const char *const side_r = "右";
    char value[24];
    char status[24];
    uint16_t x;
    uint32_t now = HAL_GetTick();
    uint8_t imu_fresh;
    uint8_t ok;
    int bad = 0;
    uint8_t enable_pin;
    uint8_t key1_pressed;
    uint8_t key2_pressed;
    uint32_t seconds;
    uint16_t status_color;

    /* 标题 */
    draw_title();

    /* 电机（本车为双电机履带：0=左，1=右） */
    draw_motor_block((uint16_t)(LINE_MOTOR_L * LCD_LINE_HEIGHT), 0u, side_l, &bad);
    draw_motor_block((uint16_t)(LINE_MOTOR_R * LCD_LINE_HEIGHT), 1u, side_r, &bad);

    /* IMU 数据新鲜度
     * 注意：不能在 ui_render() 开头取 now 再和 tick_ms 比！
     * 画电机块耗时较长，期间 IMU 任务可能把 tick_ms 更新为更大的值，
     * 用“旧的 now - 新的 tick_ms”会得到巨大的无符号数，导致 fresh 永远为 0、屏幕一直 NaN。
     * 这里在画 IMU 前重新取时间，并用有符号差值容忍几毫秒的竞争。 */
    {
        int32_t imu_age = (int32_t)((int32_t)HAL_GetTick() - (int32_t)g_imu_snapshot.tick_ms);
        imu_fresh = ((g_imu_snapshot.valid != 0u) && (imu_age >= -1000) &&
                     (imu_age < (int32_t)IMU_STALE_MS)) ? 1u : 0u;
    }

    draw_three_axes((uint16_t)(LINE_ACCEL * LCD_LINE_HEIGHT), "加速度 ",
                    g_imu_snapshot.accel, ACCEL_LIMIT, 2u, imu_fresh, &bad);
    draw_three_axes((uint16_t)(LINE_GYRO * LCD_LINE_HEIGHT), "陀螺仪 ",
                    g_imu_snapshot.gyro, GYRO_LIMIT, 3u, imu_fresh, &bad);

    /* 电池电压（battery_volt 单位为 mV，显示时换算成 V） */
    ok = (isfinite(battery_volt) && (battery_volt >= BATTERY_MIN_MV) &&
          (battery_volt <= BATTERY_MAX_MV)) ? 1u : 0u;
    if (fmt_unsigned(value, sizeof(value), battery_volt / 1000.0f, ok, 2u) == 0u) { bad++; }
#if DISP_DEBUG_LOG
    {
        static uint8_t dbg_batt = 0;
        if (dbg_batt < 3u) {
            dbg_batt++;
            DISP_LOG("[DISP] batt raw_mV=%.1f ok=%u str=%s\r\n",
                     (double)battery_volt, (unsigned)ok, value);
        }
    }
#endif
    line_begin((uint16_t)(LINE_BATTERY * LCD_LINE_HEIGHT), COLOR_BLACK);
    x = draw_text(4, 0, "电池 ", COLOR_GRAY);
    x = draw_value(x, 0, value, ok);
    draw_text(x, 0, " V", COLOR_GRAY);
    line_flush();

    /* 电机使能 / 板载按键 */
    enable_pin = (HAL_GPIO_ReadPin(MOTOR_ENABLE_GPIO_Port, MOTOR_ENABLE_Pin) == GPIO_PIN_SET) ? 1u : 0u;
    key1_pressed = (HAL_GPIO_ReadPin(KEY1_GPIO_Port, KEY1_Pin) == GPIO_PIN_RESET) ? 1u : 0u;
    key2_pressed = (HAL_GPIO_ReadPin(KEY2_GPIO_Port, KEY2_Pin) == GPIO_PIN_RESET) ? 1u : 0u;
    line_begin((uint16_t)(LINE_IO * LCD_LINE_HEIGHT), COLOR_BLACK);
    x = draw_text(4, 0, "使能 ", COLOR_GRAY);
    snprintf(value, sizeof(value), "%u", enable_pin);
    x = draw_text(x, 0, value, COLOR_WHITE);
    x = draw_text(x, 0, " 键1 ", COLOR_GRAY);
    snprintf(value, sizeof(value), "%u", key1_pressed);
    x = draw_text(x, 0, value, COLOR_WHITE);
    x = draw_text(x, 0, " 键2 ", COLOR_GRAY);
    snprintf(value, sizeof(value), "%u", key2_pressed);
    draw_text(x, 0, value, COLOR_WHITE);
    line_flush();

    /* 系统状态 */
    if ((motors[0] == NULL) || (motors[1] == NULL)) {
        snprintf(status, sizeof(status), "启动中");
        status_color = COLOR_WHITE;
    } else if (bad == 0) {
        snprintf(status, sizeof(status), "正常");
        status_color = COLOR_GREEN;
    } else {
        snprintf(status, sizeof(status), "异常(%d)", bad);
        status_color = COLOR_RED;
    }
    line_begin((uint16_t)(LINE_STATUS * LCD_LINE_HEIGHT), COLOR_BLACK);
    x = draw_text(4, 0, "状态 ", COLOR_GRAY);
    draw_text(x, 0, status, status_color);
    line_flush();

    /* 运行时间 */
    seconds = now / 1000u;
    snprintf(value, sizeof(value), "%02lu:%02lu:%02lu",
             (unsigned long)((seconds / 3600u) % 100u),
             (unsigned long)((seconds / 60u) % 60u),
             (unsigned long)(seconds % 60u));
    line_begin((uint16_t)(LINE_UPTIME * LCD_LINE_HEIGHT), COLOR_BLACK);
    x = draw_text(4, 0, "运行 ", COLOR_GRAY);
    draw_text(x, 0, value, COLOR_WHITE);
    line_flush();
}

/* 上电自检：红/绿/蓝/白纯色，便于确认接线和驱动 IC 是否正常（非诊断模式下使用） */
#if !DISP_DIAG_TRY_CONFIGS
static void lcd_boot_test(void)
{
    DISP_LOG("[DISP] self-test RED\r\n");
    lcd_fill(COLOR_RED);
    HAL_Delay(500);
    DISP_LOG("[DISP] self-test GREEN\r\n");
    lcd_fill(COLOR_GREEN);
    HAL_Delay(500);
    DISP_LOG("[DISP] self-test BLUE\r\n");
    lcd_fill(COLOR_BLUE);
    HAL_Delay(500);
    DISP_LOG("[DISP] self-test WHITE\r\n");
    lcd_fill(COLOR_WHITE);
    HAL_Delay(500);
    lcd_fill(COLOR_BLACK);
    DISP_LOG("[DISP] self-test done\r\n");
}
#endif /* !DISP_DIAG_TRY_CONFIGS */

/* LED 心跳：LED_SYS(PE10) 低电平点亮 */
static void disp_led_heartbeat_init(void)
{
    int i;
    for (i = 0; i < 3; i++) {
        HAL_GPIO_WritePin(LED_SYS_GPIO_Port, LED_SYS_Pin, GPIO_PIN_RESET);
        HAL_Delay(80);
        HAL_GPIO_WritePin(LED_SYS_GPIO_Port, LED_SYS_Pin, GPIO_PIN_SET);
        HAL_Delay(120);
    }
}

/* ------------------------------------------------------------------------- */
/* 任务入口：复用 freertos.c 中已创建的 gui_task                               */
/* ------------------------------------------------------------------------- */
void gui_task_entry(void *argument)
{
    uint32_t frames = 0;
    uint32_t last_led_tick = 0;

    (void)argument;

    DISP_LOG("\r\n[DISP] gui_task start, tick=%lu\r\n", (unsigned long)HAL_GetTick());

    /* 先快闪 3 次 LED：确认任务与显示流程真的执行到了这里 */
    disp_led_heartbeat_init();
    DISP_LOG("[DISP] led heartbeat done, tick=%lu\r\n", (unsigned long)HAL_GetTick());

#if DISP_DIAG_TRY_CONFIGS
    /* 一次烧录自动尝试 4 种配置，每种配置刷一种专属颜色：
     *   A = 红色 : DC=PD13, RES=PD14, SPI 模式 0（当前接线的最可能情况）
     *   B = 绿色 : DC=PD13, RES=PD14, SPI 模式 3
     *   C = 蓝色 : DC=PD14, RES=PD13, SPI 模式 0（DC/RES 接反的情况）
     *   D = 白色 : DC=PD14, RES=PD13, SPI 模式 3
     * 只要某一种配置下能看到对应颜色，就说明数据链路是通的，只是配置不对。
     */
    DISP_LOG("[DISP] DIAG start: A=RED B=GREEN C=BLUE D=WHITE\r\n");
    lcd_backlight(1);
    HAL_GPIO_WritePin(LCD_CS_BOARD_PORT, LCD_CS_BOARD_PIN, GPIO_PIN_RESET);
    lcd_diag_try(LCD_PIN_DC_PORT, LCD_PIN_DC, LCD_PIN_RES_PORT, LCD_PIN_RES,
                 SPI_POLARITY_LOW, SPI_PHASE_1EDGE, COLOR_RED,
                 "A DC=PD13 RES=PD14 mode0=RED");
    lcd_diag_try(LCD_PIN_DC_PORT, LCD_PIN_DC, LCD_PIN_RES_PORT, LCD_PIN_RES,
                 SPI_POLARITY_HIGH, SPI_PHASE_2EDGE, COLOR_GREEN,
                 "B DC=PD13 RES=PD14 mode3=GREEN");
    lcd_diag_try(LCD_PIN_RES_PORT, LCD_PIN_RES, LCD_PIN_DC_PORT, LCD_PIN_DC,
                 SPI_POLARITY_LOW, SPI_PHASE_1EDGE, COLOR_BLUE,
                 "C DC=PD14 RES=PD13 mode0=BLUE");
    lcd_diag_try(LCD_PIN_RES_PORT, LCD_PIN_RES, LCD_PIN_DC_PORT, LCD_PIN_DC,
                 SPI_POLARITY_HIGH, SPI_PHASE_2EDGE, COLOR_WHITE,
                 "D DC=PD14 RES=PD13 mode3=WHITE");
    /* 恢复默认配置；如果 A 是对的，下面会正常显示状态页 */
    lcd_init();
#else
    lcd_init();
    lcd_boot_test();
#endif

    DISP_LOG("[DISP] SPI2 CR1=0x%08lX CR2=0x%08lX SR=0x%08lX\r\n",
             (unsigned long)hspi2.Instance->CR1,
             (unsigned long)hspi2.Instance->CR2,
             (unsigned long)hspi2.Instance->SR);

    for (;;) {
        ui_render();
        frames++;

        if ((uint32_t)(HAL_GetTick() - last_led_tick) >= 500u) {
            last_led_tick = HAL_GetTick();
            HAL_GPIO_TogglePin(LED_SYS_GPIO_Port, LED_SYS_Pin);
        }

        if ((frames % 50u) == 0u) {
            DISP_LOG("[DISP] frame=%lu tick=%lu spi_err=%lu imu=%u age=%lu acc=%.2f,%.2f,%.2f gyro=%.2f,%.2f,%.2f yawv=%u yaw=%.1f batt=%.2f\r\n",
                     (unsigned long)frames, (unsigned long)HAL_GetTick(),
                     (unsigned long)s_spi_error_count,
                     (unsigned)g_imu_snapshot.valid,
                     (unsigned long)(HAL_GetTick() - g_imu_snapshot.tick_ms),
                     (double)g_imu_snapshot.accel[0],
                     (double)g_imu_snapshot.accel[1],
                     (double)g_imu_snapshot.accel[2],
                     (double)g_imu_snapshot.gyro[0],
                     (double)g_imu_snapshot.gyro[1],
                     (double)g_imu_snapshot.gyro[2],
                     (unsigned)g_imu_snapshot.yaw_valid,
                     (double)g_imu_snapshot.yaw_deg,
                     (double)battery_volt);
        }

        osDelay(UI_REFRESH_MS);
    }
}
