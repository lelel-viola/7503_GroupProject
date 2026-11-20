/*
 * chassis_serial — the same mecanum chassis as chassis_firmware, but instead of
 * speaking micro-ROS/XRCE it speaks a tiny ASCII protocol on UART0, which the
 * Raspberry Pi reaches through the board's on-board CP2102 (/dev/esp32).
 *
 * Why: the micro-ROS ESP-IDF component has to build libmicroros from source
 * (colcon + a dozen GitHub repos); the Pi has no colcon and GitHub runs at
 * ~70 KB/s here.  The chassis only needs velocity in / velocity out / one servo,
 * so a 60-line codec replaces the whole middleware for this build.  The
 * micro-ROS app is kept untouched in ../chassis_firmware for reference.
 *
 * Protocol (ASCII lines, 921600 8N1, '\n' terminated)
 *   Pi  -> ESP   V <vx> <vy> <wz>   body velocity, m/s m/s rad/s (300 ms timeout -> stop)
 *                S <angle>         lift servo S1 angle, degrees, -90..100
 *                Z                 brake now
 *   ESP -> Pi    O <vx> <vy> <wz>   measured body velocity, 20 Hz
 *                L <angle>         servo angle, sent when it changes
 *                B <version>       boot banner, sent once at start-up
 *
 * Logs go to the native USB-Serial/JTAG console (see sdkconfig.defaults), so
 * UART0 carries nothing but the protocol above.
 */
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <math.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/uart.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_attr.h"

#include "motor.h"
#include "encoder.h"
#include "driver/gpio.h"
#include "pwm_motor.h"
#include "car_motion.h"
#include "servo.h"

#define TAG "chassis_serial"

#define LINK_VERSION      "1.0"
#define LINK_UART         UART_NUM_0
#define LINK_BAUD         921600
#define LINK_TX_PIN       43
#define LINK_RX_PIN       44
#define CMD_TIMEOUT_MS    300
#define TICK_MS           20      /* 50 Hz control loop */
#define ODOM_EVERY_N      2       /* publish measured velocity every 40 ms (25 Hz) */

static char  s_line[128];
static size_t s_len = 0;

static int64_t s_last_cmd_us = 0;
static bool    s_moving = false;
static int8_t  s_servo_angle = SERVO_S1_DEF_ANGLE;
static int8_t  s_servo_sent = -128;
static float   s_last_vx, s_last_vy, s_last_wz;

static void link_write(const char *s)
{
    uart_write_bytes(LINK_UART, s, strlen(s));
}

static void link_writef(const char *fmt, float a, float b, float c)
{
    char buf[64];
    int n = snprintf(buf, sizeof(buf), fmt, a, b, c);
    if (n > 0) {
        uart_write_bytes(LINK_UART, buf, (size_t)n);
    }
}


/* ---------- pin scout -------------------------------------------------------
 * The board may route the 310 motors' encoder lines to different GPIOs than the
 * ESP-IDF demo assumes.  While the wheels turn, sample every candidate GPIO for
 * edges: whatever pin toggles is an encoder line, whatever stays quiet is not.
 * Skips the PWM pins, UART0, the servo pin and the flash/PSRAM pins.
 */

/* ---------- independent edge counter ---------------------------------------
 * The PCNT path returns 0 even though the same pins show 600-1000 edges/s when
 * polled.  So count the A/B lines with plain GPIO interrupts as well: whatever
 * this counter reports is what the hardware is actually delivering.
 */
static const int k_enc_a[4] = {6, 47, 11, 1};
static const int k_enc_b[4] = {7, 48, 12, 2};
static volatile int32_t s_isr_count[4];

static void IRAM_ATTR enc_isr(void *arg)
{
    int i = (int)(intptr_t)arg;
    int a = gpio_get_level(k_enc_a[i]);
    int b = gpio_get_level(k_enc_b[i]);
    if (a == b) {
        s_isr_count[i]++;
    } else {
        s_isr_count[i]--;
    }
}

static void enc_isr_init(void)
{
    uint64_t mask = 0;
    for (int i = 0; i < 4; i++) {
        mask |= (1ULL << k_enc_a[i]) | (1ULL << k_enc_b[i]);
    }
    gpio_config_t io = {
        .pin_bit_mask = mask,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_ANYEDGE,
    };
    gpio_config(&io);
    gpio_install_isr_service(0);
    for (int i = 0; i < 4; i++) {
        gpio_isr_handler_add(k_enc_a[i], enc_isr, (void *)(intptr_t)i);
    }
}

static void scout_pins(void)
{
    static const int candidates[] = {
        0, 1, 2, 3, 6, 7, 11, 12, 17, 18,
        21, 22, 23, 24, 25, 38, 39, 40, 41, 42, 47, 48
    };
    const int n = (int)(sizeof(candidates) / sizeof(candidates[0]));
    char buf[48];

    /* Slow, PID-free spin so the encoder lines actually toggle while we look.
       Direct duty, not Motion_Ctrl: the PID would saturate in ~50 ms. */
    Motor_Stop(false);
    for (int m = 0; m < 4; m++) {
        PwmMotor_Set_Speed(MOTOR_ID_M1 + m, 60);
    }
    int len = snprintf(buf, sizeof(buf), "PS %d\n", n);
    uart_write_bytes(LINK_UART, buf, (size_t)len);

    for (int i = 0; i < n; i++) {
        int pin = candidates[i];
        if (pin == k_enc_a[0] || pin == k_enc_a[1] || pin == k_enc_a[2] || pin == k_enc_a[3] ||
            pin == k_enc_b[0] || pin == k_enc_b[1] || pin == k_enc_b[2] || pin == k_enc_b[3]) {
            continue;               /* these are the encoder lines: already counted */
        }
        gpio_config_t io = {
            .pin_bit_mask = 1ULL << pin,
            .mode = GPIO_MODE_INPUT,
            .pull_up_en = GPIO_PULLUP_ENABLE,
            .pull_down_en = GPIO_PULLDOWN_DISABLE,
            .intr_type = GPIO_INTR_DISABLE,
        };
        if (gpio_config(&io) != ESP_OK) {
            continue;
        }
        int last = gpio_get_level(pin);
        int edges = 0;
        int64_t t0 = esp_timer_get_time();
        while (esp_timer_get_time() - t0 < 30000) {     /* 30 ms per pin */
            int v = gpio_get_level(pin);
            if (v != last) {
                edges++;
                last = v;
            }
        }
        if (edges > 2) {
            len = snprintf(buf, sizeof(buf), "P %d %d\n", pin, edges);
            uart_write_bytes(LINK_UART, buf, (size_t)len);
        }
    }
    for (int m = 0; m < 4; m++) {
        PwmMotor_Set_Speed(MOTOR_ID_M1 + m, 0);
    }
    Motor_Stop(false);
    uart_write_bytes(LINK_UART, "PE\n", 3);
}

static void stop_now(void)
{
    if (s_moving) {
        Motion_Stop(false);
        s_moving = false;
    }
}

static void handle_line(char *line)
{
    /* tolerate trailing \r and leading spaces */
    while (*line == ' ' || *line == '\t' || *line == '\r') line++;
    if (*line == '\0') return;

    char cmd = line[0];
    char *rest = line + 1;

    switch (cmd) {
    case 'V':
    case 'v': {
        float vx = 0.0f, vy = 0.0f, wz = 0.0f;
        if (sscanf(rest, "%f %f %f", &vx, &vy, &wz) == 3) {
            /* hard clamp: a malformed command must never drive the motors flat out */
            if (vx >  1.0f) vx =  1.0f;
            if (vx < -1.0f) vx = -1.0f;
            if (vy >  1.0f) vy =  1.0f;
            if (vy < -1.0f) vy = -1.0f;
            if (wz >  3.0f) wz =  3.0f;
            if (wz < -3.0f) wz = -3.0f;
            Motion_Ctrl(vx, vy, wz);
            s_last_vx = vx;
            s_last_vy = vy;
            s_last_wz = wz;
            s_last_cmd_us = esp_timer_get_time();
            s_moving = true;
        }
        break;
    }
    case 'S':
    case 's': {
        int ang = 0;
        if (sscanf(rest, "%d", &ang) == 1) {
            if (ang < SERVO_S1_MIN_ANGLE) ang = SERVO_S1_MIN_ANGLE;
            if (ang > SERVO_S1_MAX_ANGLE) ang = SERVO_S1_MAX_ANGLE;
            s_servo_angle = (int8_t)ang;
        }
        break;
    }
    case 'W':
    case 'w': {
        /* W <motor 1..4> <speed m/s>: spin ONE wheel, for trimming the four
         * wheel constants against each other (see tools/wheel_trim.py). */
        int m = 0;
        float v = 0.0f;
        if (sscanf(rest, "%d %f", &m, &v) == 2 && m >= 1 && m <= 4) {
            float sp[4] = {0.0f, 0.0f, 0.0f, 0.0f};
            if (v >  0.5f) v =  0.5f;
            if (v < -0.5f) v = -0.5f;
            sp[m - 1] = v;
            Motor_Set_Speed(sp[0], sp[1], sp[2], sp[3]);
            s_moving = false;          /* the 300 ms timeout must not fight it */
            s_last_cmd_us = esp_timer_get_time();
            char buf[48];
            int n = snprintf(buf, sizeof(buf), "W %d %.3f\n", m, v);
            uart_write_bytes(LINK_UART, buf, (size_t)n);
        }
        break;
    }
    case 'Z':
    case 'z':
        stop_now();
        s_last_cmd_us = 0;
        break;
    case 'D':
    case 'd': {
        /* what we asked for, and what that works out to per wheel */
        char buf[128];
        int n = snprintf(buf, sizeof(buf), "D %.4f %.4f %.4f %.4f %.4f %.4f %.4f\n",
                         s_last_vx, s_last_vy, s_last_wz,
                         s_last_vx - s_last_vy - s_last_wz * ROBOT_APB,
                         s_last_vx + s_last_vy + s_last_wz * ROBOT_APB,
                         s_last_vx + s_last_vy - s_last_wz * ROBOT_APB,
                         s_last_vx - s_last_vy + s_last_wz * ROBOT_APB);
        uart_write_bytes(LINK_UART, buf, (size_t)n);
        break;
    }
    case 'C':
    case 'c':
        scout_pins();
        break;
    case 'E':
    case 'e': {
        /* raw quadrature counts: if these never change the encoders are dead,
           if they change but O stays 0 the kinematics/units are wrong */
        char buf[96];
        int n = snprintf(buf, sizeof(buf), "E %d %d %d %d I %d %d %d %d\n",
                         Encoder_Get_Count_M1(), Encoder_Get_Count_M2(),
                         Encoder_Get_Count_M3(), Encoder_Get_Count_M4(),
                         (int)s_isr_count[0], (int)s_isr_count[1],
                         (int)s_isr_count[2], (int)s_isr_count[3]);
        uart_write_bytes(LINK_UART, buf, (size_t)n);
        break;
    }
    default:
        ESP_LOGD(TAG, "ignoring frame '%c'", cmd);
        break;
    }
}

static void drain_uart(void)
{
    uint8_t chunk[128];
    int n = uart_read_bytes(LINK_UART, chunk, sizeof(chunk), 0);
    for (int i = 0; i < n; i++) {
        char c = (char)chunk[i];
        if (c == '\n') {
            s_line[s_len] = '\0';
            handle_line(s_line);
            s_len = 0;
        } else if (s_len < sizeof(s_line) - 1) {
            s_line[s_len++] = c;
        } else {
            s_len = 0;   /* overflow: drop the frame, never block the loop */
        }
    }
}

static void link_init(void)
{
    uart_config_t cfg = {
        .baud_rate  = LINK_BAUD,
        .data_bits  = UART_DATA_8_BITS,
        .parity     = UART_PARITY_DISABLE,
        .stop_bits  = UART_STOP_BITS_1,
        .flow_ctrl  = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    ESP_ERROR_CHECK(uart_driver_install(LINK_UART, 2048, 0, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(LINK_UART, &cfg));
    ESP_ERROR_CHECK(uart_set_pin(LINK_UART, LINK_TX_PIN, LINK_RX_PIN,
                                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
    uart_flush_input(LINK_UART);
}

void app_main(void)
{
    ESP_LOGI(TAG, "chassis_serial %s: UART%d %d 8N1 (TX%d RX%d), 50 Hz loop",
             LINK_VERSION, (int)LINK_UART, LINK_BAUD, LINK_TX_PIN, LINK_RX_PIN);

    Motor_Init();      /* encoder + PWM + the 1 kHz PID task inside the driver */
    enc_isr_init();    /* second, independent counter on the same A/B lines */
    Servo_Init();
    Servo_Set_Angle(SERVO_ID_S1, s_servo_angle);
    s_servo_sent = s_servo_angle;

    link_init();
    link_write("B " LINK_VERSION "\n");

    car_motion_t speed;
    int tick = 0;

    while (true) {
        drain_uart();

        /* command watchdog: the Pi dies / the cable is pulled -> coast, not run */
        if (s_moving && s_last_cmd_us != 0) {
            int64_t age_ms = (esp_timer_get_time() - s_last_cmd_us) / 1000;
            if (age_ms > CMD_TIMEOUT_MS) {
                stop_now();
                ESP_LOGW(TAG, "no velocity command for %lld ms, stopping", (long long)age_ms);
            }
        }

        if (s_servo_angle != s_servo_sent) {
            Servo_Set_Angle(SERVO_ID_S1, s_servo_angle);
            s_servo_sent = s_servo_angle;
            char buf[24];
            int n = snprintf(buf, sizeof(buf), "L %d\n", (int)s_servo_angle);
            uart_write_bytes(LINK_UART, buf, (size_t)n);
        }

        if (++tick % ODOM_EVERY_N == 0) {
            Motion_Get_Speed(&speed);
            link_writef("O %.4f %.4f %.4f\n", speed.Vx, speed.Vy, speed.Wz);
        }

        vTaskDelay(pdMS_TO_TICKS(TICK_MS));
    }
}
