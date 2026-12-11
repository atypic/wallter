#define BOARD_TYPE BOARD_TYPE_ARCTIC_CYTRON
#include "accel.hpp"
#include "boards.h"

#include "driver/i2c.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include <math.h>
#include <atomic>

namespace wallter::accel {

static const char *TAG = "accel";

// BMA400 registers
static constexpr uint8_t REG_CHIPID      = 0x00;
static constexpr uint8_t REG_ACC_DATA_0  = 0x04;  // X_LSB..Z_MSB (6 bytes)
static constexpr uint8_t REG_ACC_CONFIG0 = 0x19;  // filter BW + power mode (bits[1:0]: 00=sleep 10=normal)
static constexpr uint8_t REG_ACC_CONFIG1 = 0x1A;  // osr[7:6] | range[5:4] | odr[3:0]

static constexpr uint8_t BMA400_CHIP_ID  = 0x90;

static constexpr i2c_port_t kPort = (i2c_port_t)BMA400_I2C_PORT;

static bool g_initialized = false;
static float g_filtered_angle = 0.0f;
static bool g_filter_seeded = false;
static int16_t g_last_ay = 0;
static int16_t g_last_az = 0;
static std::atomic<float> g_angle_offset{0.0f};
static AngleSample g_last_sample{};

// Final EMA smoothing weight. Lower = heavier smoothing / more lag.
static constexpr float kAlpha = 0.2f;

// Median pre-filter window. Odd size; rejects isolated impulsive spikes
// (e.g. vibration transients) that an EMA would smear instead of remove.
static constexpr int kMedianN = 5;
static float g_med_win[kMedianN] = {0};
static int g_med_count = 0;
static int g_med_idx = 0;

// ±4g range, 12-bit signed (±2048 LSB) -> 512 LSB per g.
static constexpr float kLsbPerG = 512.0f;
// Reject samples whose acceleration magnitude deviates from 1g by more than
// this fraction: they are contaminated by linear acceleration (vibration,
// impact) and do not represent pure tilt.
static constexpr float kGateFrac = 0.25f;

static esp_err_t write_reg(uint8_t reg, uint8_t val) {
    i2c_cmd_handle_t cmd = i2c_cmd_link_create();
    esp_err_t err = i2c_master_start(cmd);
    if (err == ESP_OK) err = i2c_master_write_byte(cmd, (BMA400_I2C_ADDR << 1) | I2C_MASTER_WRITE, true);
    if (err == ESP_OK) err = i2c_master_write_byte(cmd, reg, true);
    if (err == ESP_OK) err = i2c_master_write_byte(cmd, val, true);
    if (err == ESP_OK) err = i2c_master_stop(cmd);
    if (err == ESP_OK) err = i2c_master_cmd_begin(kPort, cmd, pdMS_TO_TICKS(50));
    i2c_cmd_link_delete(cmd);
    return err;
}

static esp_err_t read_regs(uint8_t reg, uint8_t *buf, size_t len) {
    i2c_cmd_handle_t cmd = i2c_cmd_link_create();
    esp_err_t err = i2c_master_start(cmd);
    if (err == ESP_OK) err = i2c_master_write_byte(cmd, (BMA400_I2C_ADDR << 1) | I2C_MASTER_WRITE, true);
    if (err == ESP_OK) err = i2c_master_write_byte(cmd, reg, true);
    if (err == ESP_OK) err = i2c_master_start(cmd);
    if (err == ESP_OK) err = i2c_master_write_byte(cmd, (BMA400_I2C_ADDR << 1) | I2C_MASTER_READ, true);
    if (err == ESP_OK) err = i2c_master_read(cmd, buf, len, I2C_MASTER_LAST_NACK);
    if (err == ESP_OK) err = i2c_master_stop(cmd);
    if (err == ESP_OK) err = i2c_master_cmd_begin(kPort, cmd, pdMS_TO_TICKS(50));
    i2c_cmd_link_delete(cmd);
    return err;
}

esp_err_t init() {
    i2c_config_t conf = {};
    conf.mode = I2C_MODE_MASTER;
    conf.sda_io_num = BMA400_SDA_PIN;
    conf.scl_io_num = BMA400_SCL_PIN;
    conf.sda_pullup_en = GPIO_PULLUP_ENABLE;
    conf.scl_pullup_en = GPIO_PULLUP_ENABLE;
    conf.master.clk_speed = BMA400_I2C_CLOCK_HZ;

    esp_err_t err = i2c_param_config(kPort, &conf);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "i2c_param_config: %s", esp_err_to_name(err));
        return err;
    }
    err = i2c_driver_install(kPort, I2C_MODE_MASTER, 0, 0, 0);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "i2c_driver_install: %s", esp_err_to_name(err));
        return err;
    }

    vTaskDelay(pdMS_TO_TICKS(10));

    // BMA400 needs a dummy read of CHIPID on first access to leave suspend mode
    uint8_t chip_id = 0;
    read_regs(REG_CHIPID, &chip_id, 1);
    vTaskDelay(pdMS_TO_TICKS(2));
    err = read_regs(REG_CHIPID, &chip_id, 1);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "CHIPID read failed: %s", esp_err_to_name(err));
        return err;
    }
    if (chip_id != BMA400_CHIP_ID) {
        ESP_LOGE(TAG, "CHIPID mismatch: got 0x%02X expected 0x%02X", chip_id, BMA400_CHIP_ID);
        return ESP_ERR_NOT_FOUND;
    }
    ESP_LOGI(TAG, "BMA400 found (0x%02X)", chip_id);

    // ACC_CONFIG0: enter Normal power mode, filt1_bw=0.48*ODR, osr_lp=0
    // bits[1:0]=10(normal) bit[7]=0(0.48*ODR) → 0x02
    err = write_reg(REG_ACC_CONFIG0, 0x02);
    if (err != ESP_OK) return err;
    vTaskDelay(pdMS_TO_TICKS(2));   // mode transition <1.5 ms

    // ACC_CONFIG1: acc_range=±4g, osr=3 (max hardware oversampling), acc_odr=100 Hz
    // bits[7:6]=01(±4g) bits[5:4]=11(osr=3) bits[3:0]=1000(100Hz) → 0x78
    err = write_reg(REG_ACC_CONFIG1, 0x78);
    if (err != ESP_OK) return err;
    vTaskDelay(pdMS_TO_TICKS(20));  // wait 2/ODR = 20 ms for filter to settle

    g_initialized = true;
    ESP_LOGI(TAG, "BMA400 initialized: 100 Hz, ±4 g, OSR3");
    return ESP_OK;
}

static bool read_accel(int16_t &ax, int16_t &ay, int16_t &az) {
    // 6 bytes: X_LSB, X_MSB, Y_LSB, Y_MSB, Z_LSB, Z_MSB
    uint8_t raw[6] = {};
    if (read_regs(REG_ACC_DATA_0, raw, 6) != ESP_OK) {
        ESP_LOGW(TAG, "ACC_DATA read failed");
        return false;
    }
    // Each axis: 12-bit 2's-complement, right-aligned in [MSB[3:0] | LSB[7:0]]
    ax = (int16_t)(((uint16_t)(raw[1] & 0x0F) << 8) | raw[0]);
    ay = (int16_t)(((uint16_t)(raw[3] & 0x0F) << 8) | raw[2]);
    az = (int16_t)(((uint16_t)(raw[5] & 0x0F) << 8) | raw[4]);
    if (ax & 0x0800) ax |= (int16_t)0xF000;
    if (ay & 0x0800) ay |= (int16_t)0xF000;
    if (az & 0x0800) az |= (int16_t)0xF000;
    return true;
}

static float median_of(const float *src, int n) {
    float t[kMedianN];
    for (int i = 0; i < n; ++i) t[i] = src[i];
    for (int i = 1; i < n; ++i) {
        float k = t[i];
        int j = i - 1;
        while (j >= 0 && t[j] > k) { t[j + 1] = t[j]; --j; }
        t[j + 1] = k;
    }
    return t[n / 2];
}

bool update() {
    if (!g_initialized) return false;

    int16_t ax, ay, az;
    if (!read_accel(ax, ay, az)) return false;
    g_last_ay = ay;
    g_last_az = az;

    // 1g gate: drop samples corrupted by linear acceleration / vibration.
    float mag = sqrtf((float)ax * ax + (float)ay * ay + (float)az * az);
    if (fabsf(mag - kLsbPerG) > kGateFrac * kLsbPerG) {
        return false;  // keep previous filtered value
    }

    // X is the axis of rotation → only Y and Z carry tilt information.
    // atan2(az, ay): at home (retracted) gravity is mostly in +Y, giving a small
    // angle. As the board extends, az grows and ay shrinks, increasing the angle.
    float sensor_deg = atan2f((float)az, (float)ay) * (180.0f / (float)M_PI);
    float raw = sensor_deg + g_angle_offset.load(std::memory_order_relaxed);
    g_last_sample = {sensor_deg, raw};

    // Stage 1: median window rejects isolated spikes.
    g_med_win[g_med_idx] = raw;
    g_med_idx = (g_med_idx + 1) % kMedianN;
    if (g_med_count < kMedianN) ++g_med_count;
    float med = median_of(g_med_win, g_med_count);

    if (!g_filter_seeded) {
        g_filtered_angle = med;
        g_filter_seeded = true;
        return true;
    }

    // Stage 2: EMA smoothing.
    g_filtered_angle = kAlpha * med + (1.0f - kAlpha) * g_filtered_angle;

    // Throttled debug log.
    static uint32_t s_log_tick = 0;
    if (++s_log_tick >= 10) {
        s_log_tick = 0;
        ESP_LOGI(TAG, "ay=%d az=%d med=%.2f filt=%.2f",
                 (int)ay, (int)az, (double)med, (double)g_filtered_angle);
    }
    return true;
}

float read_angle_deg() {
    return g_filtered_angle;
}

AngleSample last_sample() {
    return g_last_sample;
}

void set_angle_offset(float offset_deg) {
    g_angle_offset.store(offset_deg, std::memory_order_relaxed);
    ESP_LOGI(TAG, "Angle offset set to %.1f°", (double)offset_deg);
}

} // namespace wallter::accel
