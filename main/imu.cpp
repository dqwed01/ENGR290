#ifndef F_CPU
#define F_CPU 16000000UL
#endif

#include <avr/io.h>
#include <util/delay.h>
#include <util/twi.h>
#include <math.h>

#include "src/imu.h"
#include "src/global.h"
#include "src/timer.h"

enum MPU6050GyroRange {
    MPU6050_GYRO_250_DPS = 0,
    MPU6050_GYRO_500_DPS,
    MPU6050_GYRO_1000_DPS,
    MPU6050_GYRO_2000_DPS
};

enum MPU6050AccelRange {
    MPU6050_ACCEL_2G = 0,
    MPU6050_ACCEL_4G,
    MPU6050_ACCEL_8G,
    MPU6050_ACCEL_16G
};

struct MPU6050Raw {
    int16_t ax, ay, az;
    int16_t temperature;
    int16_t gx, gy, gz;
};

struct MPU6050Sample {
    float ax_g, ay_g, az_g;
    float gx_dps, gy_dps, gz_dps;
    float temperature_c;
};

struct MPU6050GyroBias {
    float x_dps, y_dps, z_dps;
};

namespace {
MPU6050Status mpu6050_init(uint8_t address = 0x68);

MPU6050Status mpu6050_set_gyro_range(MPU6050GyroRange range);
MPU6050Status mpu6050_set_accel_range(MPU6050AccelRange range);

MPU6050Status mpu6050_set_sample_rate(uint8_t dlpf, uint8_t divider);

MPU6050Status mpu6050_data_ready(bool *ready);
MPU6050Status mpu6050_read_raw(MPU6050Raw *sample);
MPU6050Status mpu6050_read(MPU6050Sample *sample);

MPU6050Status mpu6050_calibrate_gyro(uint16_t samples = 200);

void mpu6050_clear_gyro_bias();

bool mpu6050_accel_tilt(const MPU6050Sample *sample,
                       float *roll_deg, float *pitch_deg);
}

namespace {
const uint8_t REG_SAMPLE_DIV = 0x19;
const uint8_t REG_CONFIG = 0x1A;
const uint8_t REG_GYRO_CONFIG = 0x1B;
const uint8_t REG_ACCEL_CONFIG = 0x1C;
const uint8_t REG_INT_ENABLE = 0x38;
const uint8_t REG_INT_STATUS = 0x3A;
const uint8_t REG_ACCEL_X_HIGH = 0x3B;
const uint8_t REG_POWER_1 = 0x6B;
const uint8_t REG_POWER_2 = 0x6C;
const uint8_t REG_WHO_AM_I = 0x75;

uint8_t device_address = 0x68;

bool initialized = false;
float gyro_scale = 131.0f;
float accel_scale = 16384.0f;

MPU6050GyroBias gyro_bias = {0.0f, 0.0f, 0.0f};

// Bound bus waits so a sensor fault cannot stall the control loop.
MPU6050Status wait_for_twi() {
    for (uint16_t attempt = 0; attempt < 2500; ++attempt) {
        if (TWCR & _BV(TWINT)) return MPU6050_OK;
        _delay_us(2);
    }
    return MPU6050_TIMEOUT;
}

MPU6050Status finish_transaction(MPU6050Status result) {
    // Release arbitration without stopping another master's transaction.
    if ((TWSR & 0xF8) == TW_MT_ARB_LOST) {
        TWCR = _BV(TWEN);
        return result;
    }
    TWCR = _BV(TWINT) | _BV(TWEN) | _BV(TWSTO);
    for (uint16_t attempt = 0; attempt < 2500; ++attempt) {
        if (!(TWCR & _BV(TWSTO))) return result;
        _delay_us(2);
    }

    TWCR = 0;
    TWCR = _BV(TWEN);
    return result == MPU6050_OK ? MPU6050_TIMEOUT : result;
}

MPU6050Status start_transaction(bool read) {
    TWCR = _BV(TWINT) | _BV(TWSTA) | _BV(TWEN);
    MPU6050Status result = wait_for_twi();
    if (result != MPU6050_OK) return result;
    uint8_t status = TWSR & 0xF8;
    if (status != TW_START && status != TW_REP_START) return MPU6050_BUS_ERROR;

    TWDR = (device_address << 1) | (read ? TW_READ : TW_WRITE);
    TWCR = _BV(TWINT) | _BV(TWEN);
    result = wait_for_twi();
    if (result != MPU6050_OK) return result;
    status = TWSR & 0xF8;
    if (status == (read ? TW_MR_SLA_ACK : TW_MT_SLA_ACK)) return MPU6050_OK;
    if (status == TW_MR_SLA_NACK || status == TW_MT_SLA_NACK) return MPU6050_NACK;
    return MPU6050_BUS_ERROR;
}

MPU6050Status send_byte(uint8_t value) {
    TWDR = value;
    TWCR = _BV(TWINT) | _BV(TWEN);
    MPU6050Status result = wait_for_twi();
    if (result != MPU6050_OK) return result;
    uint8_t status = TWSR & 0xF8;
    if (status == TW_MT_DATA_ACK) return MPU6050_OK;
    return status == TW_MT_DATA_NACK ? MPU6050_NACK : MPU6050_BUS_ERROR;
}

MPU6050Status write_register(uint8_t reg, uint8_t value) {
    MPU6050Status result = start_transaction(false);
    if (result == MPU6050_OK) result = send_byte(reg);
    if (result == MPU6050_OK) result = send_byte(value);
    return finish_transaction(result);
}

MPU6050Status read_registers(uint8_t reg, uint8_t *bytes, uint8_t count) {
    MPU6050Status result = start_transaction(false);
    if (result == MPU6050_OK) result = send_byte(reg);

    if (result == MPU6050_OK) result = start_transaction(true);
    for (uint8_t i = 0; i < count && result == MPU6050_OK; ++i) {
        bool last = i == count - 1;

        TWCR = _BV(TWINT) | _BV(TWEN) | (last ? 0 : _BV(TWEA));
        result = wait_for_twi();
        if (result == MPU6050_OK) {
            if ((TWSR & 0xF8) != (last ? TW_MR_DATA_NACK : TW_MR_DATA_ACK))
                result = MPU6050_BUS_ERROR;
            else
                bytes[i] = TWDR;
        }
    }
    return finish_transaction(result);
}

int16_t signed_word(const uint8_t *bytes) {
    uint16_t value = (static_cast<uint16_t>(bytes[0]) << 8) | bytes[1];
    return value < 0x8000U ? static_cast<int16_t>(value)
                         : static_cast<int16_t>(static_cast<int32_t>(value) - 65536L);
}

MPU6050Status configuration_result(MPU6050Status result) {
    uint8_t ignored;
    if (result == MPU6050_OK) result = read_registers(REG_INT_STATUS, &ignored, 1);

    if (result != MPU6050_OK) initialized = false;
    return result;
}

MPU6050Status mpu6050_init(uint8_t address) {
    if (address != 0x68 && address != 0x69) return MPU6050_BAD_ARGUMENT;
    initialized = false;
    device_address = address;

    TWCR = 0;
    TWSR = 0;
    TWBR = static_cast<uint8_t>((F_CPU / 100000UL - 16UL) / 2UL);
    TWCR = _BV(TWEN);
    _delay_ms(100);

    uint8_t identity;
    MPU6050Status result = read_registers(REG_WHO_AM_I, &identity, 1);
    if (result != MPU6050_OK) return result;

    if (identity != 0x68) return MPU6050_WRONG_ID;

    result = write_register(REG_POWER_1, 0x80);
    if (result != MPU6050_OK) return result;
    _delay_ms(100);
    const uint8_t settings[][2] = {
        {REG_POWER_1, 0x01},
        {REG_POWER_2, 0x00},
        {REG_CONFIG, 3},
        {REG_SAMPLE_DIV, 9},
        {REG_GYRO_CONFIG, 0x00},
        {REG_ACCEL_CONFIG, 0x00},
        {REG_INT_ENABLE, 0x01}
    };
    for (uint8_t i = 0; i < sizeof(settings) / sizeof(settings[0]); ++i) {
        result = write_register(settings[i][0], settings[i][1]);
        if (result != MPU6050_OK) return result;
    }
    _delay_ms(50);
    gyro_scale = 131.0f;
    accel_scale = 16384.0f;

    mpu6050_clear_gyro_bias();
    initialized = true;
    return MPU6050_OK;
}

MPU6050Status mpu6050_set_gyro_range(MPU6050GyroRange range) {
    if (!initialized) return MPU6050_NOT_INITIALIZED;
    if (range < MPU6050_GYRO_250_DPS || range > MPU6050_GYRO_2000_DPS)
        return MPU6050_BAD_ARGUMENT;
    MPU6050Status result = write_register(REG_GYRO_CONFIG, static_cast<uint8_t>(range) << 3);
    if (result == MPU6050_OK) {
        const float scales[] = {131.0f, 65.5f, 32.8f, 16.4f};
        gyro_scale = scales[range];
    }
    return configuration_result(result);
}

MPU6050Status mpu6050_set_accel_range(MPU6050AccelRange range) {
    if (!initialized) return MPU6050_NOT_INITIALIZED;
    if (range < MPU6050_ACCEL_2G || range > MPU6050_ACCEL_16G)
        return MPU6050_BAD_ARGUMENT;
    MPU6050Status result = write_register(REG_ACCEL_CONFIG, static_cast<uint8_t>(range) << 3);
    if (result == MPU6050_OK) {
        const float scales[] = {16384.0f, 8192.0f, 4096.0f, 2048.0f};
        accel_scale = scales[range];
    }
    return configuration_result(result);
}

MPU6050Status mpu6050_set_sample_rate(uint8_t dlpf, uint8_t divider) {
    if (!initialized) return MPU6050_NOT_INITIALIZED;
    if (dlpf > 6) return MPU6050_BAD_ARGUMENT;
    MPU6050Status result = write_register(REG_CONFIG, dlpf);
    if (result == MPU6050_OK) result = write_register(REG_SAMPLE_DIV, divider);

    return configuration_result(result);
}

MPU6050Status mpu6050_data_ready(bool *ready) {
    if (!ready) return MPU6050_BAD_ARGUMENT;
    if (!initialized) return MPU6050_NOT_INITIALIZED;
    uint8_t status;
    MPU6050Status result = read_registers(REG_INT_STATUS, &status, 1);
    if (result == MPU6050_OK) *ready = (status & 0x01) != 0;
    return result;
}

MPU6050Status mpu6050_read_raw(MPU6050Raw *sample) {
    if (!sample) return MPU6050_BAD_ARGUMENT;
    if (!initialized) return MPU6050_NOT_INITIALIZED;
    uint8_t bytes[14];
    MPU6050Status result = read_registers(REG_ACCEL_X_HIGH, bytes, sizeof(bytes));
    if (result != MPU6050_OK) return result;

    MPU6050Raw value = {signed_word(bytes), signed_word(bytes + 2),
        signed_word(bytes + 4), signed_word(bytes + 6), signed_word(bytes + 8),
        signed_word(bytes + 10), signed_word(bytes + 12)};
    *sample = value;
    return MPU6050_OK;
}

MPU6050Status mpu6050_read(MPU6050Sample *sample) {
    if (!sample) return MPU6050_BAD_ARGUMENT;
    MPU6050Raw raw;
    MPU6050Status result = mpu6050_read_raw(&raw);
    if (result != MPU6050_OK) return result;
    sample->ax_g = raw.ax / accel_scale;
    sample->ay_g = raw.ay / accel_scale;
    sample->az_g = raw.az / accel_scale;
    sample->gx_dps = raw.gx / gyro_scale - gyro_bias.x_dps;
    sample->gy_dps = raw.gy / gyro_scale - gyro_bias.y_dps;
    sample->gz_dps = raw.gz / gyro_scale - gyro_bias.z_dps;
    sample->temperature_c = raw.temperature / 340.0f + 36.53f;
    return MPU6050_OK;
}

MPU6050Status mpu6050_calibrate_gyro(uint16_t samples) {
    if (!initialized) return MPU6050_NOT_INITIALIZED;
    if (samples == 0) return MPU6050_BAD_ARGUMENT;
    bool ready;
    MPU6050Status result = mpu6050_data_ready(&ready);
    if (result != MPU6050_OK) return result;
    int32_t sum_x = 0, sum_y = 0, sum_z = 0;
    for (uint16_t i = 0; i < samples; ++i) {
        ready = false;
        for (uint16_t wait_ms = 0; wait_ms < 1000; ++wait_ms) {
            result = mpu6050_data_ready(&ready);
            if (result != MPU6050_OK) return result;
            if (ready) break;
            _delay_ms(1);
        }
        if (!ready) return MPU6050_TIMEOUT;
        MPU6050Raw raw;
        result = mpu6050_read_raw(&raw);
        if (result != MPU6050_OK) return result;
        sum_x += raw.gx;
        sum_y += raw.gy;
        sum_z += raw.gz;
    }

    float divisor = static_cast<float>(samples) * gyro_scale;
    gyro_bias.x_dps = sum_x / divisor;
    gyro_bias.y_dps = sum_y / divisor;
    gyro_bias.z_dps = sum_z / divisor;
    return MPU6050_OK;
}

void mpu6050_clear_gyro_bias() {
    gyro_bias.x_dps = gyro_bias.y_dps = gyro_bias.z_dps = 0.0f;
}

bool mpu6050_accel_tilt(const MPU6050Sample *sample, float *roll_deg, float *pitch_deg) {
    if (!sample || !roll_deg || !pitch_deg) return false;
    float yz_squared = sample->ay_g * sample->ay_g + sample->az_g * sample->az_g;
    if (yz_squared < 0.000001f) return false;
    const float radians_to_degrees = 57.2957795f;
    *roll_deg = atan2f(sample->ay_g, sample->az_g) * radians_to_degrees;
    *pitch_deg = atan2f(-sample->ax_g, sqrtf(yz_squared)) * radians_to_degrees;
    return true;
}
}

static uint32_t last_imu_ms = 0;
static float last_w = 0;
static bool have_last_w = false;
static float yaw_rate_filt_dps = 0;

static float up_x = 0, up_y = 0, up_z = 1, up_mag = 1;
static float acc_filt_x = 0, acc_filt_y = 0, acc_filt_z = 1;
static bool have_acc_filt = false;
static float fwd_accel_g = 0;

MPU6050Status imu_init(){
    MPU6050Status result = mpu6050_init();

    // Use +/-500 deg/s, +/-2 g, 20 Hz filtering and 100 samples/s.
    if (result == MPU6050_OK) result = mpu6050_set_gyro_range(MPU6050_GYRO_500_DPS);
    if (result == MPU6050_OK) result = mpu6050_set_accel_range(MPU6050_ACCEL_2G);

    if (result == MPU6050_OK) result = mpu6050_set_sample_rate(4, 9);
    if (result == MPU6050_OK) {
        _delay_ms(2000); // Let the craft settle before gyro calibration.
        result = mpu6050_calibrate_gyro(500);
    }

    last_imu_ms = timer_millis();
    have_last_w = false;
    yaw_rate_filt_dps = 0;
    return result;
}

bool imu_read(float* p_yaw_deg, float* p_roll_deg, float* p_pitch_deg, float* p_ax, float* p_ay, float* p_az, float* p_dt){
    MPU6050Sample s = {0, 0, 0, 0, 0, 0, 0};
    bool ready = false;
    if(mpu6050_data_ready(&ready) == MPU6050_OK && ready){
        if(mpu6050_read(&s) == MPU6050_OK){
            // Integrate yaw using the elapsed time between fresh samples.
            uint32_t imu_now = timer_millis();
            *p_dt = (imu_now - last_imu_ms) *0.001f;
            (*p_yaw_deg) += s.gz_dps * (*p_dt);
            last_imu_ms = imu_now;

            // Correct acceleration for the IMU offset from the centre of mass.
            const float deg_to_rad = 0.0174532925f;
            const float inv_g = 1.0f / 9.80665f;
            float w = s.gz_dps * deg_to_rad;
            float alpha = 0;
            if (have_last_w && *p_dt > 0) alpha = (w - last_w) / *p_dt;
            last_w = w;
            have_last_w = true;
            yaw_rate_filt_dps += IMU_RATE_ALPHA * (s.gz_dps - yaw_rate_filt_dps);
            s.ax_g += IMU_OFFSET_X_M * w * w * inv_g;
            s.ay_g -= IMU_OFFSET_X_M * alpha * inv_g;

            if (!have_acc_filt) {
                acc_filt_x = s.ax_g; acc_filt_y = s.ay_g; acc_filt_z = s.az_g;
                have_acc_filt = true;
            } else {
                acc_filt_x += IMU_LEVEL_ALPHA * (s.ax_g - acc_filt_x);
                acc_filt_y += IMU_LEVEL_ALPHA * (s.ay_g - acc_filt_y);
                acc_filt_z += IMU_LEVEL_ALPHA * (s.az_g - acc_filt_z);
            }

            {
                // Rotate the gravity vector with the craft, then restore its magnitude.
                float wx = s.gx_dps * deg_to_rad * (*p_dt);
                float wy = s.gy_dps * deg_to_rad * (*p_dt);
                float wz = s.gz_dps * deg_to_rad * (*p_dt);
                float nx = up_x + (up_y * wz - up_z * wy);
                float ny = up_y + (up_z * wx - up_x * wz);
                float nz = up_z + (up_x * wy - up_y * wx);
                float m = sqrtf(nx * nx + ny * ny + nz * nz);
                if (m > 0) {
                    float k = up_mag / m;
                    up_x = nx * k; up_y = ny * k; up_z = nz * k;
                }
            }

            fwd_accel_g = s.ax_g - up_x;

            mpu6050_accel_tilt(&s, p_roll_deg, p_pitch_deg);
            *p_ax = s.ax_g;
            *p_ay = s.ay_g;
            *p_az = s.az_g;
        }
        else{
            ready = false;
        }
    }
    return ready;
}

float imu_yaw_rate_dps(){
    return yaw_rate_filt_dps;
}

void imu_level_anchor(){
    up_x = acc_filt_x;
    up_y = acc_filt_y;
    up_z = acc_filt_z;
    up_mag = sqrtf(up_x * up_x + up_y * up_y + up_z * up_z);
    if (up_mag <= 0) { up_x = 0; up_y = 0; up_z = 1; up_mag = 1; }
    fwd_accel_g = 0;
}

float imu_forward_accel_g(){
    return fwd_accel_g;
}

float imu_forward_slope_g(){
    return -up_x;
}
