// Self-balancing robot: ESP-IDF port of the working Arduino sketch.
// MPU6050 (new i2c_master driver) + MCPWM step generators + 200 Hz control task.
// All tuning values and control maths are copied unchanged from the Arduino code.

#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include <math.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/mcpwm_prelude.h"
#include "driver/i2c_master.h"
#include "driver/uart.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_timer.h"
#include "esp_err.h"

#define MPI 3.14159265358979323846f

// ---------------- Pins ----------------
#define DIR_1_PIN   GPIO_NUM_26
#define STEP_1_PIN  GPIO_NUM_25
#define MS1_1       GPIO_NUM_19
#define MS2_1       GPIO_NUM_4
#define MS3_1       GPIO_NUM_13

#define STEP_2_PIN  GPIO_NUM_32
#define DIR_2_PIN   GPIO_NUM_33
#define MS1_2       GPIO_NUM_16
#define MS2_2       GPIO_NUM_17
#define MS3_2       GPIO_NUM_18

#define BATT_PIN    GPIO_NUM_34      // ADC1_CH6
#define LED_BATT    GPIO_NUM_2

#define SDA_PIN     GPIO_NUM_21
#define SCL_PIN     GPIO_NUM_22
#define MPU_ADDR    0x68

// ---------------- Robot constants (same as Arduino) ----------------
#define WHEEL_RADIUS   0.0375f
#define MICROSTEP      16
#define STEPS_PER_REV  (200.0f * MICROSTEP)
#define MIN_STEP_FREQ  20.0f
#define MAX_STEP_FREQ  9000.0f

#define MAX_TILT_DEG   15.0f
#define REARM_DEG      2.0f
#define MAX_VELOCITY   0.60f

#define I2C_HZ         100000
#define I2C_TIMEOUT_MS 5             // same as Wire.setTimeOut(5)
#define TRIM_LIMIT     2.5f
#define MAX_OUTER      0.087f
#define LOOP_US        5000UL        // 200 Hz
#define ALPHA          0.98f

#define OUTPUT_SIGN    (1.0f)
#define GYRO_SIGN      (1.0f)
#define DIR_INVERT     false
#define AUTO_ZERO_AT_BOOT  false

// ---------------- Tunables (change live via serial) ----------------
static float Kp = 18.0f;
static float Kd = 1.45f;
static float Kv = 0.65f;
static float Kx = 0.18f;
static float pos = 0;
static float angleLP = 0;
static float Kt = 0.03f;
static float trimCenterDeg = 0;
static float angleOffsetDeg = 1.4f;

// ---------------- State ----------------
static float pitchDeg = 0, gyroBiasY = 0, gyroYdps = 0;
static float lastGy = 0;
static uint32_t glitchCount = 0;
static int badStreak = 0;
static uint32_t gMag = 0, gBig = 0, gJump = 0;
static float statSumSq = 0, statMaxPos = 0;
static uint32_t statN = 0, statLast = 0;
static float satTime = 0;
static float velocity = 0;
static bool  armed = false;
static int   lastDir = -1;
static float lastFreq = 0;
static uint32_t lastPrint = 0;

// ---------------- Time helpers ----------------
static inline uint32_t micros(void) { return (uint32_t)esp_timer_get_time(); }
static inline uint32_t millis(void) { return (uint32_t)(esp_timer_get_time() / 1000); }
static void delay_us(uint32_t us) { uint32_t t = micros(); while (micros() - t < us) { } }
static void delay_ms(uint32_t ms) { vTaskDelay(pdMS_TO_TICKS(ms) ? pdMS_TO_TICKS(ms) : 1); }

// ---------------- MCPWM step generator ----------------
#define STEP_TIMER_RES_HZ  1000000U       // 1 us ticks. 20 Hz -> 50000 ticks (fits 16-bit)

typedef struct {
    gpio_num_t            step_pin;
    mcpwm_timer_handle_t  timer;
    mcpwm_oper_handle_t   oper;
    mcpwm_cmpr_handle_t   cmpr;
    mcpwm_gen_handle_t    gen;
} stepper_t;

static stepper_t stp[2] = {
    { .step_pin = STEP_1_PIN },
    { .step_pin = STEP_2_PIN },
};
static bool stepsStopped = true;

static void stepper_channel_init(stepper_t *s) {
    mcpwm_timer_config_t timer_cfg = {
        .group_id = 0,
        .intr_priority = 0,
        .clk_src = MCPWM_TIMER_CLK_SRC_DEFAULT,
        .resolution_hz = STEP_TIMER_RES_HZ,
        .period_ticks = STEP_TIMER_RES_HZ / 1000,
        .count_mode = MCPWM_TIMER_COUNT_MODE_UP,
        .flags.update_period_on_empty = true,
    };
    ESP_ERROR_CHECK(mcpwm_new_timer(&timer_cfg, &s->timer));

    mcpwm_operator_config_t oper_cfg = {
        .group_id = 0,
        .intr_priority = 0,
    };
    ESP_ERROR_CHECK(mcpwm_new_operator(&oper_cfg, &s->oper));
    ESP_ERROR_CHECK(mcpwm_operator_connect_timer(s->oper, s->timer));

    mcpwm_comparator_config_t cmpr_cfg = {
        .intr_priority = 0,
        .flags.update_cmp_on_tez = true,
    };
    ESP_ERROR_CHECK(mcpwm_new_comparator(s->oper, &cmpr_cfg, &s->cmpr));
    ESP_ERROR_CHECK(mcpwm_comparator_set_compare_value(s->cmpr, (STEP_TIMER_RES_HZ / 1000) / 2));

    mcpwm_generator_config_t gen_cfg = {
        .gen_gpio_num = s->step_pin,
        .flags.invert_pwm = false,
    };
    ESP_ERROR_CHECK(mcpwm_new_generator(s->oper, &gen_cfg, &s->gen));
    ESP_ERROR_CHECK(mcpwm_generator_set_action_on_timer_event(
        s->gen, MCPWM_GEN_TIMER_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, MCPWM_TIMER_EVENT_EMPTY, MCPWM_GEN_ACTION_HIGH)));
    ESP_ERROR_CHECK(mcpwm_generator_set_action_on_compare_event(
        s->gen, MCPWM_GEN_COMPARE_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, s->cmpr, MCPWM_GEN_ACTION_LOW)));

    // start with the output held low (= no pulses)
    ESP_ERROR_CHECK(mcpwm_generator_set_force_level(s->gen, 0, true));

    ESP_ERROR_CHECK(mcpwm_timer_enable(s->timer));
    ESP_ERROR_CHECK(mcpwm_timer_start_stop(s->timer, MCPWM_TIMER_START_NO_STOP));
}

static void stepInit(void) {
    stepper_channel_init(&stp[0]);
    stepper_channel_init(&stp[1]);
    stepsStopped = true;
    lastFreq = 0;
}

static void stepStop(void) {
    if (!stepsStopped) {
        for (int i = 0; i < 2; i++)
            ESP_ERROR_CHECK_WITHOUT_ABORT(mcpwm_generator_set_force_level(stp[i].gen, 0, true));
        stepsStopped = true;
    }
    lastFreq = 0;
}

static void stepSetFreq(float f) {
    if (f < MIN_STEP_FREQ) { stepStop(); return; }
    if (f > MAX_STEP_FREQ) f = MAX_STEP_FREQ;
    if (fabsf(f - lastFreq) < 1.0f && lastFreq > 0) return;   // avoid needless reconfig

    uint32_t period = (uint32_t)((float)STEP_TIMER_RES_HZ / f + 0.5f);
    uint32_t cmp = period / 2;
    for (int i = 0; i < 2; i++) {
        // period first, then compare (compare must stay below the period)
        ESP_ERROR_CHECK_WITHOUT_ABORT(mcpwm_timer_set_period(stp[i].timer, period));
        ESP_ERROR_CHECK_WITHOUT_ABORT(mcpwm_comparator_set_compare_value(stp[i].cmpr, cmp));
    }
    if (stepsStopped) {
        for (int i = 0; i < 2; i++)
            ESP_ERROR_CHECK_WITHOUT_ABORT(mcpwm_generator_set_force_level(stp[i].gen, -1, true));   // release hold
        stepsStopped = false;
    }
    lastFreq = f;
}

// velocity in m/s. Negative = forward
static void setVelocity(float v) {
    float f = fabsf(v) * STEPS_PER_REV / (2.0f * MPI * WHEEL_RADIUS);
    if (f < MIN_STEP_FREQ) { stepStop(); return; }

    int dir = (v < 0.0f) ? 0 : 1;
    if (DIR_INVERT) dir = !dir;
    if (dir != lastDir) {
        stepStop();
        gpio_set_level(DIR_1_PIN, dir);
        gpio_set_level(DIR_2_PIN, !dir);   // motors face opposite ways
        lastDir = dir;
    }
    stepSetFreq(f);
}

// ---------------- MPU6050 ----------------
static i2c_master_bus_handle_t bus_handle = NULL;
static i2c_master_dev_handle_t dev_handle = NULL;

static bool mpuWrite(uint8_t reg, uint8_t val) {
    uint8_t buf[2] = { reg, val };
    return i2c_master_transmit(dev_handle, buf, sizeof(buf), 100) == ESP_OK;
}

static bool mpuRead(float *ax, float *ay, float *az, float *gy_dps) {
    uint8_t reg = 0x3B;
    uint8_t b[14];
    esp_err_t ret = i2c_master_transmit_receive(dev_handle, &reg, 1, b, sizeof(b), I2C_TIMEOUT_MS);
    if (ret != ESP_OK) {
        if (ret == ESP_ERR_TIMEOUT) i2c_master_bus_reset(bus_handle);   // recover a hung bus
        return false;
    }
    *ax = (int16_t)((b[0] << 8) | b[1])  / 16384.0f;
    *ay = (int16_t)((b[2] << 8) | b[3])  / 16384.0f;
    *az = (int16_t)((b[4] << 8) | b[5])  / 16384.0f;
    *gy_dps = (int16_t)((b[10] << 8) | b[11]) / 65.5f;
    return true;
}

static float accelPitchDeg(float ax, float ay, float az) {
    return atan2f(-ax, sqrtf(ay * ay + az * az)) * 180.0f / MPI;
}

static bool mpuInit(void) {
    i2c_master_bus_config_t bus_cfg = {
        .i2c_port = I2C_NUM_0,
        .sda_io_num = SDA_PIN,
        .scl_io_num = SCL_PIN,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .intr_priority = 0,
        .flags.enable_internal_pullup = true,
    };
    ESP_ERROR_CHECK(i2c_new_master_bus(&bus_cfg, &bus_handle));

    if (i2c_master_probe(bus_handle, MPU_ADDR, 100) != ESP_OK) return false;

    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = MPU_ADDR,
        .scl_speed_hz = I2C_HZ,
    };
    ESP_ERROR_CHECK(i2c_master_bus_add_device(bus_handle, &dev_cfg, &dev_handle));

    mpuWrite(0x6B, 0x01);               // wake, PLL with gyro X
    delay_ms(100);
    mpuWrite(0x1A, 0x02);               // DLPF ~94 Hz
    mpuWrite(0x19, 0x00);               // 1 kHz sample rate
    mpuWrite(0x1B, 0x08);               // gyro +-500 dps (65.5 LSB/dps)
    mpuWrite(0x1C, 0x00);               // accel +-2g
    delay_ms(50);
    return true;
}

// ---------------- Battery ADC ----------------
static adc_oneshot_unit_handle_t adc_handle = NULL;
static adc_channel_t batt_chan;

static void battInit(void) {
    adc_unit_t unit;
    ESP_ERROR_CHECK(adc_oneshot_io_to_channel(BATT_PIN, &unit, &batt_chan));
    adc_oneshot_unit_init_cfg_t unit_cfg = { .unit_id = unit, .ulp_mode = ADC_ULP_MODE_DISABLE };
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&unit_cfg, &adc_handle));
    adc_oneshot_chan_cfg_t chan_cfg = { .atten = ADC_ATTEN_DB_12, .bitwidth = ADC_BITWIDTH_DEFAULT };
    ESP_ERROR_CHECK(adc_oneshot_config_channel(adc_handle, batt_chan, &chan_cfg));
}

static int battRead(void) {
    int raw = 0;
    adc_oneshot_read(adc_handle, batt_chan, &raw);
    return raw;
}

// ---------------- Serial tuning ----------------
static void handleSerial(void) {
    uint8_t c;
    while (uart_read_bytes(UART_NUM_0, &c, 1, 0) == 1) {
        switch (c) {
            case 'q': Kp += 1.0f; break;
            case 'a': Kp -= 1.0f; if (Kp < 0) Kp = 0; break;
            case 'w': Kd += 0.1f; break;
            case 's': Kd -= 0.1f; if (Kd < 0) Kd = 0; break;
            case 'e': angleOffsetDeg += 0.1f; trimCenterDeg = angleOffsetDeg; break;
            case 'd': angleOffsetDeg -= 0.1f; trimCenterDeg = angleOffsetDeg; break;
            case 'z': angleOffsetDeg = pitchDeg; trimCenterDeg = angleOffsetDeg; break;   // hold robot upright, then send 'z'
            case 'r': Kv += 0.05f; break;
            case 'f': Kv -= 0.05f; if (Kv < 0) Kv = 0; break;
            case 't': Kt += 0.05f; break;
            case 'g': Kt -= 0.05f; if (Kt < 0) Kt = 0; break;
            case 'i': Kx += 0.02f; break;
            case 'k': Kx -= 0.02f; if (Kx < 0) Kx = 0; break;
            case 'x': break;
            default: continue;
        }
        printf("Kp=%.1f Kd=%.2f Kv=%.2f Kx=%.2f Kt=%.2f offset=%.2f deg\n", Kp, Kd, Kv, Kx, Kt, angleOffsetDeg);
    }
}

// ---------------- Control task (200 Hz) ----------------
static TaskHandle_t control_task_handle = NULL;

static void loop_timer_cb(void *arg) {
    xTaskNotifyGive(control_task_handle);
}

static void control_task(void *arg) {
    uint32_t lastLoop = micros();

    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);     // wakes every LOOP_US

        uint32_t now = micros();
        float dt = (now - lastLoop) * 1e-6f;
        lastLoop = now;
        if (dt > 0.02f) dt = 0.02f;

        float ax, ay, az, gy;
        if (!mpuRead(&ax, &ay, &az, &gy)) {
            stepStop();                      // never keep driving on stale data
            continue;
        }

        // Reject corrupted I2C samples (bus glitches) instead of acting on them
        float mag = sqrtf(ax * ax + ay * ay + az * az);
        bool magBad  = (mag < 0.6f || mag > 1.6f);
        bool bigBad  = fabsf(gy) > 450.0f;
        bool jumpBad = fabsf(gy - lastGy) > 250.0f;
        bool bad = bigBad || jumpBad;
        if (magBad) gMag++;
        if (bigBad) gBig++;
        if (jumpBad) gJump++;
        if (bad && badStreak < 3) { badStreak++; glitchCount++; continue; }
        badStreak = 0;
        lastGy = gy;

        gyroYdps = (gy - gyroBiasY) * GYRO_SIGN;
        if (magBad) pitchDeg += gyroYdps * dt;
        else        pitchDeg = ALPHA * (pitchDeg + gyroYdps * dt) + (1.0f - ALPHA) * accelPitchDeg(ax, ay, az);

        float angleDeg = pitchDeg - angleOffsetDeg;
        float angle = angleDeg * (MPI / 180.0f);
        float rate  = gyroYdps * (MPI / 180.0f);

        // Arm / disarm
        if (armed && fabsf(angleDeg) > MAX_TILT_DEG) {
            armed = false;
            velocity = 0;
            pos = 0;
            stepStop();
            printf("Fell over - disarmed. Stand it upright to re-arm.\n");
        }
        if (!armed) {
            if (fabsf(angleDeg) < REARM_DEG) {
                armed = true;
                velocity = 0;
                pos = 0;
                angleLP = 0;
                satTime = 0;
                printf("ARMED\n");
            }
        }

        if (armed) {
            float outer = Kv * velocity + Kx * pos;
            if (outer >  MAX_OUTER) outer =  MAX_OUTER;
            if (outer < -MAX_OUTER) outer = -MAX_OUTER;
            float accel = OUTPUT_SIGN * (Kp * (angle + outer) + Kd * rate);
            velocity += accel * dt;
            if (velocity >  MAX_VELOCITY) velocity =  MAX_VELOCITY;
            if (velocity < -MAX_VELOCITY) velocity = -MAX_VELOCITY;

            // Runaway guard
            if (fabsf(velocity) >= MAX_VELOCITY - 0.001f) satTime += dt; else satTime = 0;
            if (satTime > 1.0f) {
                armed = false; velocity = 0; pos = 0; satTime = 0;
                stepStop();
                printf("Runaway at speed limit - disarmed. Stand it upright to re-arm.\n");
                continue;
            }
            pos += velocity * dt;

            // Slow auto-trim (only learns while things are calm)
            if (fabsf(angleDeg) < 3.0f && fabsf(gyroYdps) < 40.0f) {
                angleLP += 0.02f * (angleDeg - angleLP);
                angleOffsetDeg += Kt * angleLP * dt;
                if (angleOffsetDeg > trimCenterDeg + TRIM_LIMIT) angleOffsetDeg = trimCenterDeg + TRIM_LIMIT;
                if (angleOffsetDeg < trimCenterDeg - TRIM_LIMIT) angleOffsetDeg = trimCenterDeg - TRIM_LIMIT;
            }

            setVelocity(velocity);
        }

        handleSerial();

        // 5-second summary
        if (armed) {
            statSumSq += angleDeg * angleDeg; statN++;
            if (fabsf(pos) > statMaxPos) statMaxPos = fabsf(pos);
        }
        if (millis() - statLast > 5000) {
            statLast = millis();
            if (statN > 0) printf("[5s] rms=%.2f deg  max|pos|=%.3f m  offset=%.2f  rejects: accel=%lu gyro>450=%lu jump=%lu\n",
                                  sqrtf(statSumSq / statN), statMaxPos, angleOffsetDeg,
                                  (unsigned long)gMag, (unsigned long)gBig, (unsigned long)gJump);
            statSumSq = 0; statN = 0; statMaxPos = 0;
        }

        // Throttled debug print (~5 Hz)
        if (millis() - lastPrint > 200) {
            lastPrint = millis();
            int batt = battRead();
            printf("angle=%6.2f deg  rate=%7.2f dps  vel=%6.3f  pos=%6.3f  armed=%d  batt=%d  glitch=%lu\n",
                   angleDeg, gyroYdps, velocity, pos, (int)armed, batt, (unsigned long)glitchCount);
        }
    }
}

// ---------------- Setup ----------------
void app_main(void) {
    delay_ms(300);
    printf("\nSelf-balancing robot test\n");

    // Serial RX for live tuning (console stays on UART0 @ 115200)
    ESP_ERROR_CHECK(uart_driver_install(UART_NUM_0, 256, 0, 0, NULL, 0));

    // Output pins: DIR, microstep select, LED
    gpio_config_t out_cfg = {
        .pin_bit_mask = (1ULL << DIR_1_PIN) | (1ULL << DIR_2_PIN) | (1ULL << LED_BATT) |
                        (1ULL << MS1_1) | (1ULL << MS2_1) | (1ULL << MS3_1) |
                        (1ULL << MS1_2) | (1ULL << MS2_2) | (1ULL << MS3_2),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&out_cfg));

    // MS1=1, MS2=1, MS3=1 -> 1/16 ; MS3=0 -> 1/8
    int ms3 = (MICROSTEP == 16) ? 1 : 0;
    gpio_set_level(MS1_1, 1); gpio_set_level(MS2_1, 1); gpio_set_level(MS3_1, ms3);
    gpio_set_level(MS1_2, 1); gpio_set_level(MS2_2, 1); gpio_set_level(MS3_2, ms3);

    stepInit();
    battInit();

    if (!mpuInit()) {
        printf("MPU6050 NOT found! Check wiring (SDA=21, SCL=22).\n");
        while (true) {
            gpio_set_level(LED_BATT, !gpio_get_level(LED_BATT));
            delay_ms(100);
        }
    }
    printf("MPU6050 OK. Keep the robot STILL, calibrating gyro...\n");

    // Gyro bias
    float sum = 0, ax, ay, az, gy;
    int n = 0, fails = 0;
    while (n < 500 && fails < 100) {
        if (mpuRead(&ax, &ay, &az, &gy)) { sum += gy; n++; }
        else fails++;
        delay_us(2000);
    }
    if (n < 500) printf("Calibration failed (I2C errors).\n");
    else gyroBiasY = sum / n;

    // Initial angle from accelerometer
    {
        float pSum = 0; int pN = 0;
        for (int i = 0; i < 200; i++) {
            if (mpuRead(&ax, &ay, &az, &gy)) { pSum += accelPitchDeg(ax, ay, az); pN++; }
            delay_us(2000);
        }
        if (pN > 0) pitchDeg = pSum / pN;
    }
    if (AUTO_ZERO_AT_BOOT) {
        angleOffsetDeg = pitchDeg;
        printf("Auto-zero: offset set to %.2f deg\n", angleOffsetDeg);
    }

    printf("Gyro bias Y: %.2f dps | Start pitch: %.2f deg\n", gyroBiasY, pitchDeg);
    printf("Hold the robot upright. It arms when within +-2 deg of balance.\n");
    printf("Commands: q/a Kp, w/s Kd, e/d offset, z zero, r/f Kv, t/g Kt, i/k Kx, x print\n");

    trimCenterDeg = angleOffsetDeg;   // anchor for auto-trim (set once)

    // 200 Hz control loop: task on core 1, woken by a high-resolution timer
    xTaskCreatePinnedToCore(control_task, "balance", 6144, NULL, 10, &control_task_handle, 1);

    const esp_timer_create_args_t timer_args = {
        .callback = loop_timer_cb,
        .dispatch_method = ESP_TIMER_TASK,
        .name = "loop200",
    };
    esp_timer_handle_t loop_timer;
    ESP_ERROR_CHECK(esp_timer_create(&timer_args, &loop_timer));
    ESP_ERROR_CHECK(esp_timer_start_periodic(loop_timer, LOOP_US));
}