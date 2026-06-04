#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "esp_log.h"
#include "driver/mcpwm_prelude.h"

/*
 * ESP32-S3 控制好盈天行者电调
 *
 * 接线：
 * ESP32-S3 GPIO36  -> 电调信号线，通常是白色/黄色/橙色
 * ESP32-S3 GND     -> 电调 GND，通常是黑色/棕色
 * 电调红色 BEC 线  -> 初次调试先不要接，包好
 *
 * 重要：
 * 1. 第一次测试不要装桨
 * 2. 电调必须单独接电池
 * 3. ESP32 和电调必须共地
 */

#define ESC_GPIO                36

#define ESC_PWM_FREQ_HZ         50
#define ESC_PERIOD_US           20000

// 好盈天行者默认油门行程
#define ESC_MIN_PULSE_US        1000
#define ESC_MAX_PULSE_US        1940

// 自动校准时，高油门保持时间
// 如果进入参数设定模式，把它改小一点，比如 2800 或 3000
// 如果还没听到最高点确认音就切低油门，把它改大一点，比如 4000
#define CAL_HIGH_TIME_MS        6000

static const char *TAG = "ESC";

static mcpwm_timer_handle_t timer = NULL;
static mcpwm_oper_handle_t oper = NULL;
static mcpwm_cmpr_handle_t comparator = NULL;
static mcpwm_gen_handle_t generator = NULL;

static uint32_t clamp_u32(uint32_t value, uint32_t min, uint32_t max)
{
    if (value < min) {
        return min;
    }

    if (value > max) {
        return max;
    }

    return value;
}

static void esc_set_pulse_us(uint32_t pulse_us)
{
    pulse_us = clamp_u32(pulse_us, ESC_MIN_PULSE_US, ESC_MAX_PULSE_US);

    ESP_ERROR_CHECK(mcpwm_comparator_set_compare_value(comparator, pulse_us));

    ESP_LOGI(TAG, "Pulse = %lu us", (unsigned long)pulse_us);
}

static void esc_set_throttle_percent(uint32_t percent)
{
    if (percent > 100) {
        percent = 100;
    }

    uint32_t pulse_us = ESC_MIN_PULSE_US +
                        percent * (ESC_MAX_PULSE_US - ESC_MIN_PULSE_US) / 100;

    esc_set_pulse_us(pulse_us);

    ESP_LOGI(TAG,
             "Throttle = %lu%%, Pulse = %lu us",
             (unsigned long)percent,
             (unsigned long)pulse_us);
}

static void esc_init(void)
{
    ESP_LOGI(TAG, "Create MCPWM timer");

    mcpwm_timer_config_t timer_config = {
        .group_id = 0,
        .clk_src = MCPWM_TIMER_CLK_SRC_DEFAULT,
        .resolution_hz = 1000000,       // 1MHz，1 tick = 1us
        .period_ticks = ESC_PERIOD_US,  // 20000us = 20ms
        .count_mode = MCPWM_TIMER_COUNT_MODE_UP,
    };

    ESP_ERROR_CHECK(mcpwm_new_timer(&timer_config, &timer));

    ESP_LOGI(TAG, "Create MCPWM operator");

    mcpwm_operator_config_t operator_config = {
        .group_id = 0,
    };

    ESP_ERROR_CHECK(mcpwm_new_operator(&operator_config, &oper));

    ESP_ERROR_CHECK(mcpwm_operator_connect_timer(oper, timer));

    ESP_LOGI(TAG, "Create MCPWM comparator");

    mcpwm_comparator_config_t comparator_config = {
        .flags.update_cmp_on_tez = true,
    };

    ESP_ERROR_CHECK(mcpwm_new_comparator(oper, &comparator_config, &comparator));

    ESP_LOGI(TAG, "Create MCPWM generator on GPIO%d", ESC_GPIO);

    mcpwm_generator_config_t generator_config = {
        .gen_gpio_num = ESC_GPIO,
    };

    ESP_ERROR_CHECK(mcpwm_new_generator(oper, &generator_config, &generator));

    /*
     * 每个 20ms 周期开始时输出高电平；
     * 计数到 comparator 值时输出低电平。
     *
     * comparator = 1100，高电平就是 1100us
     * comparator = 1940，高电平就是 1940us
     */

    ESP_ERROR_CHECK(mcpwm_generator_set_action_on_timer_event(
        generator,
        MCPWM_GEN_TIMER_EVENT_ACTION(
            MCPWM_TIMER_DIRECTION_UP,
            MCPWM_TIMER_EVENT_EMPTY,
            MCPWM_GEN_ACTION_HIGH
        )
    ));

    ESP_ERROR_CHECK(mcpwm_generator_set_action_on_compare_event(
        generator,
        MCPWM_GEN_COMPARE_EVENT_ACTION(
            MCPWM_TIMER_DIRECTION_UP,
            comparator,
            MCPWM_GEN_ACTION_LOW
        )
    ));

    // 默认输出最低油门
    ESP_ERROR_CHECK(mcpwm_comparator_set_compare_value(comparator, ESC_MIN_PULSE_US));

    ESP_ERROR_CHECK(mcpwm_timer_enable(timer));
    ESP_ERROR_CHECK(mcpwm_timer_start_stop(timer, MCPWM_TIMER_START_NO_STOP));

    ESP_LOGI(TAG, "MCPWM started on GPIO%d", ESC_GPIO);
}

static void print_help(void)
{
    printf("\n");
    printf("Commands:\n");
    printf("  1100~1940  : set pulse width directly, unit = us\n");
    printf("  p0~p100    : set throttle percent, example: p20\n");
    printf("  arm        : output minimum throttle 1100us\n");
    printf("  min        : output minimum throttle 1100us\n");
    printf("  max        : output maximum throttle 1940us\n");
    printf("  cal        : automatic ESC throttle calibration\n");
    printf("  help       : show this help\n");
    printf("\n");
}

/*
 * 逐字符读取串口命令。
 * 解决 ESP-IDF monitor 里 fgets 只能读到一个字符的问题。
 */
static int read_command_line(char *buf, size_t buf_size)
{
    size_t len = 0;

    while (1) {
        int c = getchar();

        if (c == EOF) {
            vTaskDelay(pdMS_TO_TICKS(20));
            continue;
        }

        // 回车或换行
        if (c == '\r' || c == '\n') {
            if (len == 0) {
                continue;
            }

            buf[len] = '\0';
            printf("\n");
            fflush(stdout);
            return 1;
        }

        // 退格键
        if (c == 0x08 || c == 0x7F) {
            if (len > 0) {
                len--;
                printf("\b \b");
                fflush(stdout);
            }
            continue;
        }

        // 普通字符
        if (len < buf_size - 1) {
            buf[len++] = (char)c;
            putchar(c);
            fflush(stdout);
        }
    }
}

/*
 * 等待用户按回车。
 */
static void wait_enter(void)
{
    while (1) {
        int c = getchar();

        if (c == EOF) {
            vTaskDelay(pdMS_TO_TICKS(20));
            continue;
        }

        if (c == '\r' || c == '\n') {
            printf("\n");
            fflush(stdout);
            return;
        }
    }
}

/*
 * 自动油门行程校准
 *
 * 使用方法：
 * 1. 电调电池断开
 * 2. 串口输入 cal
 * 3. 看到提示后按回车
 * 4. 程序输出 1940us
 * 5. 马上接电调电池
 * 6. 程序 3.5 秒后自动切到 1100us
 * 7. 等待电调提示音完成
 */
static void esc_calibration_auto(void)
{
    printf("\n");
    printf("=====================================\n");
    printf("ESC AUTO CALIBRATION\n");
    printf("=====================================\n");
    printf("REMOVE PROPELLER FIRST!\n");
    printf("\n");
    printf("Step 1: Disconnect ESC battery now.\n");
    printf("Step 2: Keep ESP32 powered by USB.\n");
    printf("Step 3: Press ENTER when you are ready.\n");
    printf("Step 4: Program will output MAX throttle: %d us.\n", ESC_MAX_PULSE_US);
    printf("Step 5: Connect ESC battery immediately.\n");
    printf("Step 6: After %d ms, program will switch to MIN throttle: %d us.\n",
           CAL_HIGH_TIME_MS,
           ESC_MIN_PULSE_US);
    printf("\n");
    printf("Press ENTER to start calibration...\n");

    wait_enter();

    printf("Output MAX throttle now: %d us\n", ESC_MAX_PULSE_US);
    esc_set_pulse_us(ESC_MAX_PULSE_US);

    printf("CONNECT ESC BATTERY NOW!\n");
    printf("Auto switch to MIN throttle after %d ms...\n", CAL_HIGH_TIME_MS);

    vTaskDelay(pdMS_TO_TICKS(CAL_HIGH_TIME_MS));

    printf("Switch to MIN throttle now: %d us\n", ESC_MIN_PULSE_US);
    esc_set_pulse_us(ESC_MIN_PULSE_US);

    printf("Waiting for ESC confirmation beeps...\n");
    vTaskDelay(pdMS_TO_TICKS(7000));

    printf("\n");
    printf("Calibration sequence finished.\n");
    printf("If you heard battery cell beeps and one long beep, calibration succeeded.\n");
    printf("Now disconnect ESC battery, then restart normally with arm.\n");
    printf("\n");
}

static void process_command(char *line)
{
    if (strcmp(line, "help") == 0) {
        print_help();
    }
    else if (strcmp(line, "arm") == 0) {
        esc_set_pulse_us(ESC_MIN_PULSE_US);
    }
    else if (strcmp(line, "min") == 0) {
        esc_set_pulse_us(ESC_MIN_PULSE_US);
    }
    else if (strcmp(line, "max") == 0) {
        esc_set_pulse_us(ESC_MAX_PULSE_US);
    }
    else if (strcmp(line, "cal") == 0) {
        esc_calibration_auto();
    }
    else if (line[0] == 'p' || line[0] == 'P') {
        int percent = atoi(&line[1]);

        if (percent < 0) {
            percent = 0;
        }

        if (percent > 100) {
            percent = 100;
        }

        esc_set_throttle_percent((uint32_t)percent);
    }
    else {
        errno = 0;

        char *endptr = NULL;
        long pulse = strtol(line, &endptr, 10);

        if (errno == 0 && endptr != line && *endptr == '\0') {
            if (pulse < ESC_MIN_PULSE_US || pulse > ESC_MAX_PULSE_US) {
                printf("Out of range. Use %d~%d us.\n",
                       ESC_MIN_PULSE_US,
                       ESC_MAX_PULSE_US);
            } else {
                esc_set_pulse_us((uint32_t)pulse);
            }
        } else {
            printf("Unknown command: %s\n", line);
            print_help();
        }
    }
}

void app_main(void)
{
    char line[64];

    esc_init();

    // 程序启动后先输出最低油门
    esc_set_pulse_us(ESC_MIN_PULSE_US);

    printf("\n");
    printf("=====================================\n");
    printf("ESP32-S3 ESC CONTROL STARTED\n");
    printf("=====================================\n");
    printf("GPIO: %d\n", ESC_GPIO);
    printf("PWM frequency: %d Hz\n", ESC_PWM_FREQ_HZ);
    printf("PWM period: %d us\n", ESC_PERIOD_US);
    printf("Pulse range: %d~%d us\n", ESC_MIN_PULSE_US, ESC_MAX_PULSE_US);
    printf("Default output: %d us\n", ESC_MIN_PULSE_US);
    printf("Keep minimum throttle for 3 seconds...\n");
    printf("=====================================\n");

    vTaskDelay(pdMS_TO_TICKS(3000));

    print_help();

    while (1) {
        printf("ESC> ");
        fflush(stdout);

        read_command_line(line, sizeof(line));

        process_command(line);
    }
}