#include <avr/io.h>
#include <avr/eeprom.h>
#include <avr/pgmspace.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#include "src/logger.h"
#include "src/timer.h"
#include "src/uart.h"

#ifdef EEPROM_LOG
namespace {
// Bytes 0..5 match v3 so old logs can still be read. v4 owns 16 header bytes.
constexpr uint8_t MAGIC = 0xA5, VERSION = 4;
constexpr uint16_t ADDR_MAGIC = 0, ADDR_VERSION = 1, ADDR_STATE = 2;
constexpr uint16_t ADDR_PERIOD = 3, ADDR_COUNT = 5, ADDR_DROPPED = 6;
constexpr uint16_t ADDR_MODE = 7, ADDR_BUILD = 8, ADDR_RUN = 10, ADDR_DURATION = 12;
constexpr uint16_t CAPACITY = (E2END + 1 - LOG_HEADER_BYTES) / LOG_RECORD_BYTES;
constexpr uint8_t LEGACY_CAPACITY = 254;
constexpr uint8_t MISSING = 255;
constexpr float YAW_LSB = 360.0f / 256.0f;
static_assert(LOG_SAMPLES <= CAPACITY && CAPACITY <= 255, "EEPROM capacity exceeded");
static_assert(LOG_PERIOD_MS > 0 && LOG_PERIOD_MS <= 65535UL, "Invalid log period");
static_assert(LOG_DURATION_MS <= 655350UL && LOG_DURATION_MS % LOG_PERIOD_MS == 0,
              "Duration must fit timestamp and contain whole periods");
static_assert(LOG_DURATION_MS / LOG_PERIOD_MS + 1 <= LOG_SAMPLES,
              "Reserve enough records for the whole run including t=0 and end");

enum StorageState : uint8_t { IDLE = 0, ARMED = 1, RECORDING = 2, FULL = 3 };
uint8_t state = IDLE, version = 0, count = 0, dropped = 0;
uint8_t queued_dropped = 0;
uint32_t start_ms = 0;
uint16_t last_slot = 0;
uint8_t observed_state = MISSING;
bool event_pending = false, stop_requested = false;

struct PendingWrite { uint16_t addr; uint8_t value; };
constexpr uint8_t QUEUE_SIZE = 32;
PendingWrite queue[QUEUE_SIZE];
uint8_t queue_head = 0, queue_length = 0;

uint8_t read_byte(uint16_t addr) {
    return eeprom_read_byte(reinterpret_cast<const uint8_t*>(addr));
}
uint16_t read_word(uint16_t addr) {
    return read_byte(addr) | (static_cast<uint16_t>(read_byte(addr + 1)) << 8);
}
void update_byte(uint16_t addr, uint8_t value) {
    eeprom_update_byte(reinterpret_cast<uint8_t*>(addr), value);
}
void update_word(uint16_t addr, uint16_t value) {
    update_byte(addr, static_cast<uint8_t>(value));
    update_byte(addr + 1, static_cast<uint8_t>(value >> 8));
}
void queue_write(uint16_t addr, uint8_t value) {
    queue[(queue_head + queue_length) % QUEUE_SIZE] = {addr, value};
    ++queue_length;
}
void pump() {
    if (!queue_length || !eeprom_is_ready()) return;
    const PendingWrite& w = queue[queue_head];
    // eeprom_write_byte starts the write; readiness above avoids its wait.
    eeprom_write_byte(reinterpret_cast<uint8_t*>(w.addr), w.value);
    queue_head = (queue_head + 1) % QUEUE_SIZE;
    --queue_length;
}
void flush() { // boot/download commands only, fans off
    while (queue_length) pump();
    eeprom_busy_wait();
}
void missed_event() { if (dropped != 255) ++dropped; }

// Keep strings in flash, not in the Nano's 2 KB SRAM. Printing happens only
// at the boot prompt; logging during motion never sends serial text.
void print_P(PGM_P s) {
    char c;
    while ((c = pgm_read_byte(s++))) UART_transmit_char(c);
}
void number(long value) {
    char text[14];
    snprintf(text, sizeof(text), "%ld", value);
    UART_transmit(text);
}
void decimal(float value) {
    char text[14];
    dtostrf(value, 1, 1, text);
    UART_transmit(text);
}
void comma() { UART_transmit_char(','); }
void newline() { print_P(PSTR("\r\n")); }
void storage_name() {
    switch (state) {
    case ARMED: print_P(PSTR("armed")); break;
    case RECORDING: print_P(PSTR("interrupted")); break;
    case FULL: print_P(PSTR("complete")); break;
    default: print_P(PSTR("idle")); break;
    }
}
void state_name(uint8_t value) {
    switch (value) {
    case LOG_MOVE: print_P(PSTR("MOVE")); break;
    case LOG_BRAKE: print_P(PSTR("BRAKE")); break;
    case LOG_TURN: print_P(PSTR("TURN")); break;
    case LOG_STOP: print_P(PSTR("STOP")); break;
    case LOG_CROSS: print_P(PSTR("CROSS")); break;
    case LOG_ADVANCE: print_P(PSTR("ADVANCE")); break;
    case LOG_BAR: print_P(PSTR("BAR")); break;
    case LOG_DONE: print_P(PSTR("DONE")); break;
    case LOG_TRIM: print_P(PSTR("TRIM")); break;
    case LOG_SENSOR: print_P(PSTR("SENSOR")); break;
    default: print_P(PSTR("UNKNOWN")); break;
    }
}
void distance_field(uint8_t cm) { comma(); if (cm != MISSING) number(cm); }
void yaw_field(uint8_t encoded) {
    float yaw = encoded * YAW_LSB;
    decimal(yaw > 180 ? yaw - 360 : yaw);
}

void dump() {
    flush();
    if (version != VERSION && version != 3) {
        print_P(PSTR("# no supported log; existing EEPROM preserved\r\n# end\r\n"));
        return;
    }
    print_P(PSTR("# hovercraft log v")); number(version); newline();
    print_P(PSTR("# log_state=")); storage_name();
    print_P(PSTR(",samples=")); number(count);
    print_P(PSTR(",period_ms=")); number(read_word(ADDR_PERIOD));
    if (version == VERSION) {
        print_P(PSTR(",firmware_id=")); number(read_word(ADDR_BUILD));
        print_P(PSTR(",run_id=")); number(read_word(ADDR_RUN));
        print_P(PSTR(",duration_ms=")); number(static_cast<uint32_t>(read_word(ADDR_DURATION)) * 10UL);
        print_P(PSTR(",dropped_events=")); number(read_byte(ADDR_DROPPED));
        print_P(PSTR(",mode=")); number(read_byte(ADDR_MODE));
    }
    newline();
    if (version == 3) {
        print_P(PSTR("t_ms,servo_deg,yaw_deg,ir1_cm,ir2_cm\r\n"));
        for (uint8_t i = 0; i < count; ++i) {
            uint16_t addr = 8 + static_cast<uint16_t>(i) * 4;
            number(static_cast<uint32_t>(i) * read_word(ADDR_PERIOD)); comma();
            number(static_cast<int8_t>(read_byte(addr))); comma();
            yaw_field(read_byte(addr + 1));
            distance_field(read_byte(addr + 2)); distance_field(read_byte(addr + 3)); newline();
        }
    } else {
        print_P(PSTR("t_ms,state,steer_mode,servo_deg,yaw_deg,yaw_rate_dps,ir1_cm,ir2_cm,us_cm,lift_pwm,thrust_pwm,imu_fresh\r\n"));
        for (uint8_t i = 0; i < count; ++i) {
            uint16_t addr = LOG_HEADER_BYTES + static_cast<uint16_t>(i) * LOG_RECORD_BYTES;
            uint8_t r[LOG_RECORD_BYTES];
            for (uint8_t j = 0; j < LOG_RECORD_BYTES; ++j) r[j] = read_byte(addr + j);
            number((r[0] | (static_cast<uint16_t>(r[1]) << 8)) * 10UL); comma();
            state_name(r[10] & 15); comma(); number((r[10] >> 4) & 3); comma();
            if (r[2] != 128) number(static_cast<int8_t>(r[2]));
            comma();
            yaw_field(r[3]); comma();
            if (r[7] != 128) number(static_cast<int8_t>(r[7]) * 4);
            distance_field(r[4]); distance_field(r[5]); distance_field(r[6]); comma();
            number(r[8]); comma(); number(r[9]); comma(); number((r[10] >> 6) & 1); newline();
        }
    }
    print_P(PSTR("# end\r\n"));
}

void arm() {
    flush();
    uint16_t run_id = version == VERSION ? read_word(ADDR_RUN) + 1 : 1;
    if (!run_id) run_id = 1;
    // Explicitly authorized erase. Invalidate magic until the header is complete.
    update_byte(ADDR_MAGIC, 0);
    update_byte(ADDR_VERSION, VERSION);
    update_byte(ADDR_STATE, ARMED);
    update_word(ADDR_PERIOD, LOG_PERIOD_MS);
    update_byte(ADDR_COUNT, 0);
    update_byte(ADDR_DROPPED, 0);
    #if defined(TRIM_TEST)
    update_byte(ADDR_MODE, 2);
    #elif defined(COURSE_TEST)
    update_byte(ADDR_MODE, 1);
    #else
    update_byte(ADDR_MODE, 0);
    #endif
    update_word(ADDR_BUILD, TEST_BUILD_ID);
    update_word(ADDR_RUN, run_id);
    update_word(ADDR_DURATION, LOG_DURATION_MS / 10UL);
    update_byte(ADDR_MAGIC, MAGIC);
    state = ARMED; version = VERSION; count = 0; dropped = queued_dropped = 0;
    print_P(PSTR("log: erased and armed; run_id=")); number(run_id);
    print_P(PSTR(" firmware_id=")); number(TEST_BUILD_ID); newline();
}

void prompt() {
    print_P(PSTR("log: firmware_id=")); number(TEST_BUILD_ID);
    print_P(PSTR(" stored_version=")); number(version);
    print_P(PSTR(" state=")); storage_name();
    print_P(PSTR(" samples=")); number(count); newline();
    print_P(PSTR("log: d=dump, e=erase+arm, h=hold, q=run. Continuing in 5 s...\r\n"));
    bool interactive = false;
    uint32_t start = timer_millis();
    while (true) {
        unsigned char c;
        if (UART_try_receive(&c)) {
            if (c == 'q') return;
            if (c == 'd') dump();
            else if (c == 'e') arm();
            else if (c == 'h') print_P(PSTR("log: held; fans off until q or power cycle\r\n"));
            else continue;
            interactive = true;
        } else if (!interactive && static_cast<uint32_t>(timer_millis() - start) >= 5000UL) {
            return;
        }
    }
}

uint8_t encode_signed(float value, float scale) {
    if (!isfinite(value)) return 128;
    value /= scale;
    if (value > 127) value = 127;
    if (value < -127) value = -127;
    return static_cast<uint8_t>(static_cast<int8_t>(value >= 0 ? value + .5f : value - .5f));
}
uint8_t encode_distance(float cm) {
    if (!isfinite(cm) || cm < 0) return MISSING;
    if (cm > 254) return 254;
    return static_cast<uint8_t>(cm + .5f);
}
uint8_t encode_yaw(float yaw) {
    if (!isfinite(yaw)) return 0; // imu_fresh flags unusable IMU data
    float wrapped = fmodf(yaw, 360.0f);
    if (wrapped < 0) wrapped += 360;
    return static_cast<uint8_t>(static_cast<uint16_t>(wrapped / YAW_LSB + .5f));
}
}

void logger_init() {
    queue_head = queue_length = 0;
    event_pending = stop_requested = false;
    observed_state = MISSING;
    state = IDLE; version = 0; count = dropped = queued_dropped = 0;
    if (read_byte(ADDR_MAGIC) == MAGIC) {
        version = read_byte(ADDR_VERSION);
        if (version == VERSION || version == 3) {
            state = read_byte(ADDR_STATE);
            if (state > FULL) state = IDLE;
            count = read_byte(ADDR_COUNT);
            uint8_t capacity = version == 3 ? LEGACY_CAPACITY : LOG_SAMPLES;
            if (count > capacity) count = capacity;
            if (version == VERSION) dropped = read_byte(ADDR_DROPPED);
            queued_dropped = dropped;
        }
    }
    // Never initialize/erase EEPROM on a format change. Download old data first.
    prompt();
}

void logger_start(uint32_t now) {
    if (version != VERSION || state != ARMED || count != 0) return;
    // Refuse to label new firmware with metadata armed by an earlier build.
    if (read_word(ADDR_BUILD) != TEST_BUILD_ID ||
        read_word(ADDR_PERIOD) != LOG_PERIOD_MS ||
        static_cast<uint32_t>(read_word(ADDR_DURATION)) * 10UL != LOG_DURATION_MS) return;
    state = RECORDING;
    start_ms = now;
    last_slot = 0;
    observed_state = MISSING;
    event_pending = stop_requested = false;
    queue_write(ADDR_STATE, RECORDING);
}

void logger_stop() { if (state == RECORDING) stop_requested = true; }

void logger_update(uint32_t now, const LogSample* s) {
    pump();
    if (state != RECORDING) return;
    uint32_t elapsed = static_cast<uint32_t>(now - start_ms);
    bool finishing = stop_requested || elapsed >= LOG_DURATION_MS;
    uint16_t slot = elapsed / LOG_PERIOD_MS;
    bool periodic = count == 0 || slot != last_slot;
    if (s->state != observed_state) {
        if (event_pending) missed_event(); // another transition before queue space
        observed_state = s->state;
        event_pending = true;
    }
    if (!periodic && !event_pending && !finishing) return;

    // Reserve all future periodic records, including the end. Events cannot
    // spend those slots and silently truncate the second half of the video.
    uint16_t remaining = finishing ? 0 : (LOG_DURATION_MS - elapsed + LOG_PERIOD_MS - 1) / LOG_PERIOD_MS;
    if (!periodic && !finishing && count + remaining >= LOG_SAMPLES) {
        missed_event();
        event_pending = false;
        return;
    }
    if (static_cast<uint8_t>(QUEUE_SIZE - queue_length) < LOG_RECORD_BYTES + 3U) return;

    uint16_t ticks = elapsed > 655350UL ? 65535 : elapsed / 10UL;
    uint8_t flags = (s->state & 15) | ((s->steer_mode & 3) << 4);
    if (s->imu_fresh && isfinite(s->yaw_deg) && isfinite(s->yaw_rate_dps)) flags |= 64;
    const uint8_t record[LOG_RECORD_BYTES] = {
        static_cast<uint8_t>(ticks), static_cast<uint8_t>(ticks >> 8),
        encode_signed(s->servo_deg, 1), encode_yaw(s->yaw_deg),
        encode_distance(s->ir1_cm), encode_distance(s->ir2_cm), encode_distance(s->us_cm),
        encode_signed(s->yaw_rate_dps, 4), s->lift_pwm, s->thrust_pwm, flags
    };
    uint16_t addr = LOG_HEADER_BYTES + static_cast<uint16_t>(count) * LOG_RECORD_BYTES;
    for (uint8_t i = 0; i < LOG_RECORD_BYTES; ++i) queue_write(addr + i, record[i]);
    ++count;
    // Commit count after the payload. Power loss cannot expose a partial record.
    queue_write(ADDR_COUNT, count);
    if (dropped != queued_dropped) {
        queue_write(ADDR_DROPPED, dropped);
        queued_dropped = dropped;
    }
    last_slot = slot;
    event_pending = false;
    if (finishing || count >= LOG_SAMPLES) {
        queue_write(ADDR_STATE, FULL);
        state = FULL;
    }
}

bool logger_recording() { return state == RECORDING; }
#endif
