#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <deque>
#include <string>
#include "src/logger.h"

static uint8_t memory[1024];
static uint32_t now_ms = 0, write_done_ms = 0;
static bool writing = false, in_update = false;
static uint16_t pending_addr = 0;
static uint8_t pending_value = 0;
static unsigned writes = 0;
static std::deque<char> input;
static std::string output;

static void settle() {
    if (writing && static_cast<int32_t>(now_ms - write_done_ms) >= 0) {
        memory[pending_addr] = pending_value;
        writing = false;
    }
}
uint32_t timer_millis() { return now_ms; }
uint8_t eeprom_read_byte(const uint8_t* ptr) {
    assert(!in_update); // Reading busy EEPROM would stall the flight loop.
    settle();
    assert(!writing);
    uintptr_t addr = reinterpret_cast<uintptr_t>(ptr);
    assert(addr < sizeof(memory));
    return memory[addr];
}
bool eeprom_is_ready() { settle(); return !writing; }
void eeprom_write_byte(uint8_t* ptr, uint8_t value) {
    assert(eeprom_is_ready());
    uintptr_t addr = reinterpret_cast<uintptr_t>(ptr);
    assert(addr < sizeof(memory));
    pending_addr = addr; pending_value = value;
    write_done_ms = now_ms + 4;
    writing = true; ++writes;
}
void eeprom_busy_wait() {
    assert(!in_update);
    if (writing) now_ms = write_done_ms;
    settle();
}
void eeprom_update_byte(uint8_t* ptr, uint8_t value) {
    assert(!in_update);
    eeprom_busy_wait();
    eeprom_write_byte(ptr, value);
    eeprom_busy_wait();
}
void UART_transmit_char(unsigned char c) { output += static_cast<char>(c); }
void UART_transmit(const char* s) { output += s; }
bool UART_try_receive(unsigned char* c) {
    if (input.empty()) { ++now_ms; settle(); return false; }
    *c = input.front(); input.pop_front(); return true;
}
char* dtostrf(double value, signed char width, unsigned char decimals, char* out) {
    std::sprintf(out, "%*.*f", width, decimals, value);
    return out;
}
static void boot(const char* commands) {
    input.clear(); output.clear();
    for (const char* c = commands; *c; ++c) input.push_back(*c);
    logger_init();
}
static void blank() {
    writing = false; writes = 0; now_ms = 0;
    std::memset(memory, 255, sizeof(memory));
}
static LogSample sample() {
    LogSample s = {};
    s.state = LOG_MOVE; s.steer_mode = 2; s.imu_fresh = true;
    s.ir1_cm = 25; s.ir2_cm = 30; s.us_cm = 61;
    s.yaw_deg = -90; s.yaw_rate_dps = -84; s.servo_deg = -13;
    s.lift_pwm = 216; s.thrust_pwm = 127;
    return s;
}
static void update(uint32_t t, const LogSample& s) {
    now_ms = t; settle();
    unsigned before = writes;
    in_update = true;
    logger_update(now_ms, &s);
    in_update = false;
    assert(writes <= before + 1); // at most one EEPROM byte starts per loop
}
static void pump(uint32_t start, unsigned duration, const LogSample& s) {
    for (unsigned t = 0; t < duration; ++t) update(start + t, s);
}
static uint16_t timestamp(unsigned i) {
    unsigned addr = LOG_HEADER_BYTES + i * LOG_RECORD_BYTES;
    return (memory[addr] | (memory[addr + 1] << 8)) * 10;
}
static void no_implicit_erase_and_legacy_download() {
    blank(); boot("dq");
    assert(writes == 0 && memory[0] == 255);
    assert(output.find("no supported log") != std::string::npos);
    memory[0] = 0xA5; memory[1] = 3; memory[2] = 3;
    memory[3] = 60; memory[4] = 0; memory[5] = 1;
    memory[8] = static_cast<uint8_t>(-3); memory[9] = 64;
    memory[10] = 25; memory[11] = 255;
    uint8_t before[1024]; std::memcpy(before, memory, sizeof(memory));
    boot("dq");
    assert(output.find("0,-3,90.0,25,\r\n") != std::string::npos);
    assert(std::memcmp(before, memory, sizeof(memory)) == 0);
    memory[1] = 99; boot("q"); assert(memory[1] == 99 && writes == 0);
}
static void arm_hold_and_actual_timestamp() {
    blank(); boot("heq");
    assert(output.find("held; fans off") != std::string::npos);
    assert(memory[1] == 4 && memory[2] == 1 && memory[5] == 0);
    assert(memory[8] == TEST_BUILD_ID && memory[10] == 1);
    LogSample s = sample();
    uint32_t start = now_ms;
    logger_start(start);
    pump(start, 100, s);
    assert(memory[5] == 1);
    assert(memory[16 + 2] == static_cast<uint8_t>(-13));
    assert(memory[16 + 7] == static_cast<uint8_t>(-21));
    assert((memory[16 + 10] & 64) != 0);
    pump(start + 2350, 100, s); // stall: one actual t=2350 sample, no catch-up burst
    assert(memory[5] == 2 && timestamp(1) == 2350);
    boot("dq");
    assert(output.find("2350,MOVE,2,-13,-90.0,-84,25,30,61,216,127,1") != std::string::npos);
    assert(output.find("log_state=interrupted") != std::string::npos);
}
static void complete_run_and_event_budget() {
    blank(); boot("eq");
    LogSample s = sample();
    uint32_t start = now_ms; logger_start(start);
    for (uint32_t t = 0; t <= LOG_DURATION_MS; ++t) {
        s.state = (t / 100) % 2 ? LOG_BRAKE : LOG_MOVE; // more events than EEPROM can hold
        if (t == LOG_DURATION_MS) { s.state = LOG_DONE; s.lift_pwm = s.thrust_pwm = 0; logger_stop(); }
        update(start + t, s);
    }
    pump(start + LOG_DURATION_MS + 1, 100, s);
    assert(!logger_recording() && memory[2] == 3);
    assert(memory[5] <= LOG_SAMPLES && memory[6] > 0);
    assert(timestamp(memory[5] - 1) == LOG_DURATION_MS);
    unsigned last = LOG_HEADER_BYTES + (memory[5] - 1) * LOG_RECORD_BYTES;
    assert((memory[last + 10] & 15) == LOG_DONE && memory[last + 8] == 0);
    // Every second is still represented, despite the event storm.
    for (uint32_t t = 0; t <= LOG_DURATION_MS; t += LOG_PERIOD_MS) {
        bool found = false;
        for (unsigned i = 0; i < memory[5]; ++i) if (timestamp(i) == t) found = true;
        assert(found);
    }
}
static void interrupted_record_not_committed() {
    blank(); boot("eq");
    LogSample s = sample();
    uint32_t start = now_ms; logger_start(start); pump(start, 100, s);
    assert(memory[5] == 1);
    s.state = LOG_TURN;
    pump(start + 150, 15, s); // only part of record two reached EEPROM
    writing = false; // power loss drops the in-flight byte and RAM queue
    boot("dq");
    assert(memory[5] == 1);
    assert(output.find("150,TURN") == std::string::npos);
    assert(output.find("firmware_id=1,run_id=1") != std::string::npos);
}
static void missing_values_wrap_and_explicit_stop() {
    blank(); boot("eq");
    LogSample s = sample(); s.ir1_cm = -1; s.ir2_cm = NAN; s.us_cm = -1;
    s.yaw_deg = 360; s.yaw_rate_dps = NAN; s.imu_fresh = true;
    uint32_t start = UINT32_MAX - 100; now_ms = start; logger_start(start);
    pump(start, 80, s);
    s.state = LOG_DONE; s.lift_pwm = s.thrust_pwm = 0; logger_stop();
    pump(start + 230, 100, s);
    assert(memory[5] == 2 && timestamp(1) == 230);
    boot("dq");
    assert(output.find("230,DONE,2,-13,0.0,,,,,0,0,0") != std::string::npos);
    unsigned before = writes;
    logger_start(now_ms); assert(!logger_recording() && writes == before);
    boot("eq"); assert(memory[10] == 2 && memory[5] == 0);
}
static void firmware_mismatch_requires_arm() {
    blank(); boot("eq"); memory[8] = TEST_BUILD_ID + 1;
    logger_start(now_ms); assert(!logger_recording());
    assert(memory[2] == 1 && memory[5] == 0);
}
int main() {
    no_implicit_erase_and_legacy_download();
    arm_hold_and_actual_timestamp();
    complete_run_and_event_budget();
    interrupted_record_not_committed();
    missing_values_wrap_and_explicit_stop();
    firmware_mismatch_requires_arm();
    std::puts("Logger tests passed (6 scenarios)");
}
