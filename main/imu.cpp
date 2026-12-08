#ifndef F_CPU
#define F_CPU 16000000UL
#endif

#include <avr/io.h>
#include <util/delay.h>
#include <util/twi.h>

#include "src/imu.h"
#include "src/timer.h"

// ---- MPU6050 driver (private to this file) --------------------------------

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
    float ax_g, ay_g, az_g;        // includes gravity
    float gx_dps, gy_dps, gz_dps;  // bias corrected
};

namespace {
// Register addresses, from the MPU6050 register map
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
float gyro_scale = 131.0f;     // LSB per deg/s
float accel_scale = 16384.0f;  // LSB per g
float gyro_bias_x = 0, gyro_bias_y = 0, gyro_bias_z = 0;  // deg/s

// Every wait is bounded so a wiring fault can't hang the program
MPU6050Status wait_for_twi() {
    for (uint16_t attempt = 0; attempt < 2500; ++attempt) {
        if (TWCR & _BV(TWINT)) return MPU6050_OK;
        _delay_us(2);
    }
    return MPU6050_TIMEOUT;
}

MPU6050Status finish_transaction(MPU6050Status result) {
    // After arbitration loss, release the bus without sending STOP
    if ((TWSR & 0xF8) == TW_MT_ARB_LOST) {
        TWCR = _BV(TWEN);
        return result;
    }
    TWCR = _BV(TWINT) | _BV(TWEN) | _BV(TWSTO);
    for (uint16_t attempt = 0; attempt < 2500; ++attempt) {
        if (!(TWCR & _BV(TWSTO))) return result;
        _delay_us(2);
    }
    // Stuck bus: reset the TWI peripheral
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
    // Repeated START switches to reading from the selected register
    if (result == MPU6050_OK) result = start_transaction(true);
    for (uint8_t i = 0; i < count && result == MPU6050_OK; ++i) {
        bool last = i == count - 1;
        // ACK every byte but the last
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

// The sensor sends the high byte first
int16_t signed_word(const uint8_t *bytes) {
    uint16_t value = (static_cast<uint16_t>(bytes[0]) << 8) | bytes[1];
    return value < 0x8000U ? static_cast<int16_t>(value)
                         : static_cast<int16_t>(static_cast<int32_t>(value) - 65536L);
}

// After a configuration write: clear the old data-ready flag so a sample in
// the old range isn't read with the new scale
MPU6050Status configuration_result(MPU6050Status result) {
    uint8_t ignored;
    if (result == MPU6050_OK) result = read_registers(REG_INT_STATUS, &ignored, 1);
    if (result != MPU6050_OK) initialized = false;
    return result;
}

// 100 kHz TWI, check WHO_AM_I, reset and wake the sensor, then +/-250 deg/s,
// +/-2 g, 42 Hz DLPF, 100 samples/s. Takes ~0.25 s
MPU6050Status mpu6050_init(uint8_t address = 0x68) {
    if (address != 0x68 && address != 0x69) return MPU6050_BAD_ARGUMENT;
    initialized = false;
    device_address = address;
    // SCL = F_CPU / (16 + 2 * TWBR), prescaler 1
    TWCR = 0;
    TWSR = 0;
    TWBR = static_cast<uint8_t>((F_CPU / 100000UL - 16UL) / 2UL);
    TWCR = _BV(TWEN);
    _delay_ms(100);  // sensor power-on

    uint8_t identity;
    MPU6050Status result = read_registers(REG_WHO_AM_I, &identity, 1);
    if (result != MPU6050_OK) return result;
    if (identity != 0x68) return MPU6050_WRONG_ID;

    result = write_register(REG_POWER_1, 0x80);  // device reset
    if (result != MPU6050_OK) return result;
    _delay_ms(100);
    const uint8_t settings[][2] = {
        {REG_POWER_1, 0x01},       // wake, X gyro PLL as clock
        {REG_POWER_2, 0x00},       // all axes on
        {REG_CONFIG, 3},           // DLPF: 42 Hz gyro / 44 Hz accel
        {REG_SAMPLE_DIV, 9},       // 1000 / (1 + 9) = 100 Hz
        {REG_GYRO_CONFIG, 0x00},   // +/-250 deg/s
        {REG_ACCEL_CONFIG, 0x00},  // +/-2 g
        {REG_INT_ENABLE, 0x01}     // data-ready flag (polled, no INT wire)
    };
    for (uint8_t i = 0; i < sizeof(settings) / sizeof(settings[0]); ++i) {
        result = write_register(settings[i][0], settings[i][1]);
        if (result != MPU6050_OK) return result;
    }
    _delay_ms(50);  // gyro settling
    gyro_scale = 131.0f;
    accel_scale = 16384.0f;
    gyro_bias_x = gyro_bias_y = gyro_bias_z = 0;
    initialized = true;
    return MPU6050_OK;
}

MPU6050Status mpu6050_set_gyro_range(MPU6050GyroRange range) {
    if (!initialized) return MPU6050_NOT_INITIALIZED;
    MPU6050Status result = write_register(REG_GYRO_CONFIG, static_cast<uint8_t>(range) << 3);
    if (result == MPU6050_OK) {
        const float scales[] = {131.0f, 65.5f, 32.8f, 16.4f};
        gyro_scale = scales[range];
    }
    return configuration_result(result);
}

MPU6050Status mpu6050_set_accel_range(MPU6050AccelRange range) {
    if (!initialized) return MPU6050_NOT_INITIALIZED;
    MPU6050Status result = write_register(REG_ACCEL_CONFIG, static_cast<uint8_t>(range) << 3);
    if (result == MPU6050_OK) {
        const float scales[] = {16384.0f, 8192.0f, 4096.0f, 2048.0f};
        accel_scale = scales[range];
    }
    return configuration_result(result);
}

// Output rate = (dlpf == 0 ? 8000 : 1000) / (1 + divider) Hz
MPU6050Status mpu6050_set_sample_rate(uint8_t dlpf, uint8_t divider) {
    if (!initialized) return MPU6050_NOT_INITIALIZED;
    if (dlpf > 6) return MPU6050_BAD_ARGUMENT;
    MPU6050Status result = write_register(REG_CONFIG, dlpf);
    if (result == MPU6050_OK) result = write_register(REG_SAMPLE_DIV, divider);
    return configuration_result(result);
}

// Reading INT_STATUS clears the flag
MPU6050Status mpu6050_data_ready(bool *ready) {
    if (!initialized) return MPU6050_NOT_INITIALIZED;
    uint8_t status;
    MPU6050Status result = read_registers(REG_INT_STATUS, &status, 1);
    if (result == MPU6050_OK) *ready = (status & 0x01) != 0;
    return result;
}

// One 14-byte burst, so all values come from the same sample
MPU6050Status mpu6050_read_raw(MPU6050Raw *sample) {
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
    MPU6050Raw raw;
    MPU6050Status result = mpu6050_read_raw(&raw);
    if (result != MPU6050_OK) return result;
    sample->ax_g = raw.ax / accel_scale;
    sample->ay_g = raw.ay / accel_scale;
    sample->az_g = raw.az / accel_scale;
    sample->gx_dps = raw.gx / gyro_scale - gyro_bias_x;
    sample->gy_dps = raw.gy / gyro_scale - gyro_bias_y;
    sample->gz_dps = raw.gz / gyro_scale - gyro_bias_z;
    return MPU6050_OK;
}

// Average `samples` gyro readings while the board is still. The bias is
// only updated if every reading succeeds
MPU6050Status mpu6050_calibrate_gyro(uint16_t samples) {
    if (!initialized) return MPU6050_NOT_INITIALIZED;
    if (samples == 0) return MPU6050_BAD_ARGUMENT;
    bool ready;
    MPU6050Status result = mpu6050_data_ready(&ready);  // discard any old flag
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
    gyro_bias_x = sum_x / divisor;
    gyro_bias_y = sum_y / divisor;
    gyro_bias_z = sum_z / divisor;
    return MPU6050_OK;
}
}  // namespace

// ---- Public interface -----------------------------------------------------

static uint32_t last_imu_ms = 0;
static float last_w = 0;             // previous yaw rate (rad/s), for alpha
static bool have_last_w = false;
static float yaw_rate_filt_dps = 0;  // imu_yaw_rate_dps()
static float ay_peak_max = -10;      // imu_take_ay_peaks(): since the last call
static float ay_peak_min = 10;
static float ax_peak_min = 10;       // imu_take_ax_min_g(): since the last call

MPU6050Status imu_init(){
    MPU6050Status result = mpu6050_init();
    // +/-500 deg/s: the U-turn reaches ~235 deg/s, too close to the
    // +/-250 limit
    if (result == MPU6050_OK) result = mpu6050_set_gyro_range(MPU6050_GYRO_500_DPS);
    if (result == MPU6050_OK) result = mpu6050_set_accel_range(MPU6050_ACCEL_2G);
    // DLPF 4 (20 Hz gyro / 21 Hz accel) filters fan vibration inside the
    // sensor, before sampling. 1000 / (1 + 9) = 100 samples/s
    if (result == MPU6050_OK) result = mpu6050_set_sample_rate(4, 9);
    if (result == MPU6050_OK) {
        _delay_ms(2000);
        result = mpu6050_calibrate_gyro(500);
    }

    last_imu_ms = timer_millis();  // the first imu_read() measures dt from here
    have_last_w = false;
    yaw_rate_filt_dps = 0;
    return result;
}

bool imu_read(float* p_yaw_deg){
    MPU6050Sample s;
    bool ready = false;
    if (mpu6050_data_ready(&ready) != MPU6050_OK || !ready) return false;
    if (mpu6050_read(&s) != MPU6050_OK) return false;

    // Integrate gyro Z over the real time since the last sample
    uint32_t now = timer_millis();
    float dt = (now - last_imu_ms) * 0.001f;
    *p_yaw_deg += s.gz_dps * dt;
    last_imu_ms = now;
    yaw_rate_filt_dps += IMU_RATE_ALPHA * (s.gz_dps - yaw_rate_filt_dps);

    // Move the acceleration from the IMU to the center of mass (see
    // IMU_OFFSET_X_M). alpha needs two samples
    const float deg_to_rad = 0.0174532925f;
    const float inv_g = 1.0f / 9.80665f;
    float w = s.gz_dps * deg_to_rad;
    float alpha = 0;
    if (have_last_w && dt > 0) alpha = (w - last_w) / dt;
    last_w = w;
    have_last_w = true;
    float ax = s.ax_g + IMU_OFFSET_X_M * w * w * inv_g;
    float ay = s.ay_g - IMU_OFFSET_X_M * alpha * inv_g;

    if (ay > ay_peak_max) ay_peak_max = ay;
    if (ay < ay_peak_min) ay_peak_min = ay;
    if (ax < ax_peak_min) ax_peak_min = ax;
    return true;
}

float imu_yaw_rate_dps(){
    return yaw_rate_filt_dps;
}

float imu_take_ax_min_g(){
    float m = ax_peak_min;
    ax_peak_min = 10;
    return m;
}

void imu_take_ay_peaks(float* p_max_g, float* p_min_g){
    *p_max_g = ay_peak_max;
    *p_min_g = ay_peak_min;
    ay_peak_max = -10;
    ay_peak_min = 10;
}
