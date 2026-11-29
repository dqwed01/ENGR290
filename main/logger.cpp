#include <avr/io.h>
#include <avr/eeprom.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "src/logger.h"
#include "src/timer.h"
#include "src/uart.h"

#ifdef EEPROM_LOG

namespace {
// ---- EEPROM layout ---------------------------------------------------------
// Header (8 bytes), then fixed-size records.
constexpr uint16_t ADDR_MAGIC   = 0;
constexpr uint16_t ADDR_VERSION = 1;
constexpr uint16_t ADDR_STATE   = 2;
constexpr uint16_t ADDR_PERIOD  = 3;  // uint16, low byte first
constexpr uint16_t ADDR_COUNT   = 5;  // uint8: one byte, so it updates atomically
constexpr uint16_t ADDR_RECORDS = 8;

constexpr uint8_t MAGIC   = 0xA5;
constexpr uint8_t VERSION = 1;

// Record: yaw, ax, ay, az, ir1, ir2, us (one byte each)
constexpr uint8_t  RECORD_SIZE = 7;
constexpr uint16_t CAPACITY = (E2END + 1 - ADDR_RECORDS) / RECORD_SIZE;
static_assert(CAPACITY <= 255, "record count is stored in one byte");

// Encodings
constexpr float YAW_LSB_DEG  = 360.0f / 256.0f; // uint8, wraps around 360 deg
constexpr float ACCEL_LSB_G  = 1.0f / 64.0f;    // int8, +/-2 g (the IMU's range)
constexpr float US_LSB_CM    = 0.5f;            // uint8, 0..127 cm
constexpr uint8_t NO_READING = 0xFF;            // IR/US byte for a failed read

enum LogState : uint8_t {
    STATE_IDLE      = 0, // Holds a previous log (or none). Never written to.
    STATE_ARMED     = 1, // Erased; recording starts at the next boot.
    STATE_RECORDING = 2, // Recording, or the power went off mid-run.
    STATE_FULL      = 3
};

const char* const STATE_NAMES[] = {"idle", "armed", "recording/interrupted", "full"};

constexpr uint32_t PROMPT_TIMEOUT_MS = 5000;

uint8_t state = STATE_IDLE;
uint8_t count = 0;
uint32_t last_log_ms = 0;

// ---- Non-blocking EEPROM writes -------------------------------------------
// A byte write takes ~3.4 ms. Queue them and start one whenever the EEPROM is
// free, so the main loop never waits. Writes happen in queue order, so a
// record's bytes land before the count that makes it visible.
struct PendingWrite {
    uint16_t addr;
    uint8_t value;
};
constexpr uint8_t QUEUE_SIZE = 16;  // one record + count + state, with spare
PendingWrite queue[QUEUE_SIZE];
uint8_t queue_head = 0;
uint8_t queue_length = 0;

uint8_t queue_free() { return QUEUE_SIZE - queue_length; }

void queue_write(uint16_t addr, uint8_t value) {
    // Callers check queue_free() first.
    queue[(queue_head + queue_length) % QUEUE_SIZE] = {addr, value};
    queue_length++;
}

void eeprom_pump() {
    if (queue_length == 0 || !eeprom_is_ready()) return;
    const PendingWrite& w = queue[queue_head];
    eeprom_write_byte(reinterpret_cast<uint8_t*>(w.addr), w.value);
    queue_head = (queue_head + 1) % QUEUE_SIZE;
    queue_length--;
}

void eeprom_flush() {
    while (queue_length > 0) eeprom_pump();
    eeprom_busy_wait();
}

uint8_t read_byte(uint16_t addr) {
    return eeprom_read_byte(reinterpret_cast<const uint8_t*>(addr));
}

void update_byte(uint16_t addr, uint8_t value) {
    eeprom_update_byte(reinterpret_cast<uint8_t*>(addr), value);
}

// ---- Encoding --------------------------------------------------------------
int16_t round_to_int(float v) {
    return static_cast<int16_t>(v >= 0 ? v + 0.5f : v - 0.5f);
}

uint8_t encode_yaw(float deg) {
    float wrapped = fmodf(deg, 360.0f);
    if (wrapped < 0) wrapped += 360.0f;
    return static_cast<uint8_t>(round_to_int(wrapped / YAW_LSB_DEG)); // 256 wraps to 0
}

int8_t encode_accel(float g) {
    int16_t v = round_to_int(g / ACCEL_LSB_G);
    if (v > 127) v = 127;
    if (v < -128) v = -128;
    return static_cast<int8_t>(v);
}

uint8_t encode_distance(float cm, float lsb_cm) {
    if (cm < 0) return NO_READING;
    int16_t v = round_to_int(cm / lsb_cm);
    return v > 254 ? 254 : static_cast<uint8_t>(v);
}

// ---- Commands --------------------------------------------------------------
uint16_t stored_period_ms() {
    return read_byte(ADDR_PERIOD) | (static_cast<uint16_t>(read_byte(ADDR_PERIOD + 1)) << 8);
}

void print_status() {
    char line[96];
    uint16_t period = stored_period_ms();
    snprintf(line, sizeof(line),
             "log: %s, %u/%u samples, every %u ms (%lu s)\r\n",
             STATE_NAMES[state], count, CAPACITY, period,
             static_cast<unsigned long>(count) * period / 1000UL);
    UART_transmit(line);
}

// Appends ",value" to line, or "," alone for a missing reading.
void append_field(char* line, float value, uint8_t decimals, bool present = true) {
    char num[12];
    strcat(line, ",");
    if (present) {
        dtostrf(value, 1, decimals, num);
        strcat(line, num);
    }
}

void dump() {
    eeprom_flush();
    uint16_t period = stored_period_ms();
    char line[80];
    snprintf(line, sizeof(line), "# hovercraft log v%u, state=%s, samples=%u, period_ms=%u\r\n",
             VERSION, STATE_NAMES[state], count, period);
    UART_transmit(line);
    UART_transmit("t_ms,yaw_deg,ax_g,ay_g,az_g,ir1_cm,ir2_cm,us_cm\r\n");

    for (uint8_t i = 0; i < count; ++i) {
        uint16_t addr = ADDR_RECORDS + static_cast<uint16_t>(i) * RECORD_SIZE;
        uint8_t r[RECORD_SIZE];
        for (uint8_t b = 0; b < RECORD_SIZE; ++b) r[b] = read_byte(addr + b);

        float yaw = r[0] * YAW_LSB_DEG;
        if (yaw > 180.0f) yaw -= 360.0f;

        snprintf(line, sizeof(line), "%lu", static_cast<unsigned long>(i) * period);
        append_field(line, yaw, 1);
        append_field(line, static_cast<int8_t>(r[1]) * ACCEL_LSB_G, 3);
        append_field(line, static_cast<int8_t>(r[2]) * ACCEL_LSB_G, 3);
        append_field(line, static_cast<int8_t>(r[3]) * ACCEL_LSB_G, 3);
        append_field(line, r[4], 0, r[4] != NO_READING);
        append_field(line, r[5], 0, r[5] != NO_READING);
        append_field(line, r[6] * US_LSB_CM, 1, r[6] != NO_READING);
        strcat(line, "\r\n");
        UART_transmit(line);
    }
    UART_transmit("# end\r\n");
}

// Erasing just resets the count: old records are overwritten as the run goes.
void arm() {
    eeprom_flush();
    update_byte(ADDR_PERIOD, static_cast<uint8_t>(LOG_PERIOD_MS));
    update_byte(ADDR_PERIOD + 1, static_cast<uint8_t>(LOG_PERIOD_MS >> 8));
    update_byte(ADDR_COUNT, 0);
    update_byte(ADDR_STATE, STATE_ARMED);
    count = 0;
    state = STATE_ARMED;
    UART_transmit("log: erased and armed. Power-cycle onto battery to record, or q to record now.\r\n");
}

void command_prompt() {
    print_status();
    UART_transmit("log: d=dump, e=erase+arm, q=run. Continuing in 5 s...\r\n");

    uint32_t start = timer_millis();
    bool interactive = false;
    while (true) {
        unsigned char c;
        if (UART_try_receive(&c)) {
            // Only real commands hold the prompt open, so stray bytes on RX
            // can't stop the hovercraft from booting.
            if (c == 'd') dump();
            else if (c == 'e') arm();
            else if (c == 'q') return;
            else continue;
            interactive = true;
            UART_transmit("> ");
        } else if (!interactive &&
                   static_cast<uint32_t>(timer_millis() - start) >= PROMPT_TIMEOUT_MS) {
            return;
        }
    }
}
}

void logger_init() {
    if (read_byte(ADDR_MAGIC) != MAGIC || read_byte(ADDR_VERSION) != VERSION) {
        // Blank or incompatible EEPROM: start with an empty, idle log.
        update_byte(ADDR_STATE, STATE_IDLE);
        update_byte(ADDR_COUNT, 0);
        update_byte(ADDR_PERIOD, static_cast<uint8_t>(LOG_PERIOD_MS));
        update_byte(ADDR_PERIOD + 1, static_cast<uint8_t>(LOG_PERIOD_MS >> 8));
        update_byte(ADDR_VERSION, VERSION);
        update_byte(ADDR_MAGIC, MAGIC);  // last, so a partial init isn't trusted
    }
    state = read_byte(ADDR_STATE);
    count = read_byte(ADDR_COUNT);
    if (state > STATE_FULL) state = STATE_IDLE;
    if (count > CAPACITY) count = CAPACITY;

    if (state != STATE_ARMED) command_prompt();

    if (state == STATE_ARMED) {
        update_byte(ADDR_STATE, STATE_RECORDING);
        state = STATE_RECORDING;
        UART_transmit("log: recording\r\n");
        // First sample is taken on the first logger_update()
        last_log_ms = timer_millis() - LOG_PERIOD_MS;
    }
}

void logger_update(uint32_t now, const LogSample* s) {
    eeprom_pump();
    if (state != STATE_RECORDING) return;
    if (static_cast<uint32_t>(now - last_log_ms) < LOG_PERIOD_MS) return;
    // If the main loop stalled and the queue is still busy, try again next
    // iteration without moving the schedule, so t = index * period holds.
    if (queue_free() < RECORD_SIZE + 2) return;
    last_log_ms += LOG_PERIOD_MS;

    uint16_t addr = ADDR_RECORDS + static_cast<uint16_t>(count) * RECORD_SIZE;
    queue_write(addr + 0, encode_yaw(s->yaw_deg));
    queue_write(addr + 1, static_cast<uint8_t>(encode_accel(s->ax_g)));
    queue_write(addr + 2, static_cast<uint8_t>(encode_accel(s->ay_g)));
    queue_write(addr + 3, static_cast<uint8_t>(encode_accel(s->az_g)));
    queue_write(addr + 4, encode_distance(s->ir1_cm, 1.0f));
    queue_write(addr + 5, encode_distance(s->ir2_cm, 1.0f));
    queue_write(addr + 6, encode_distance(s->us_cm, US_LSB_CM));
    count++;
    queue_write(ADDR_COUNT, count);

    if (count >= CAPACITY) {
        queue_write(ADDR_STATE, STATE_FULL);
        state = STATE_FULL;
    }
}

bool logger_recording() {
    return state == STATE_RECORDING;
}

#endif // EEPROM_LOG
