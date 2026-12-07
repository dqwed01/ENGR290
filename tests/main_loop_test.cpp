#include <cassert>
#include <csetjmp>
#include <cstdio>
#include <stdint.h>
#include <vector>
// Select mode for this harness without rewriting the real config file.
#define GLOBAL_H
#define EEPROM_LOG
#ifndef TEST_SENSOR_MODE
#define COURSE_TEST
#endif
#define main firmware_main
#include "../main/main.ino"
#undef main

volatile uint8_t OCR0A = 0, OCR0B = 0;
static uint32_t fake_ms = 0;
static std::jmp_buf finished;
static float servo_angle = 0;
static unsigned imu_calls = 0, bar_imu_calls = 0, stops = 0;
static uint32_t fan_start = 0, bar_start = 0, bar_end = 0, done_ms = 0;
static bool in_bar = false, done = false, sent_echo = false;
static unsigned fsm_calls = 0;
static uint32_t last_echo_ms = 0;
static std::vector<uint8_t> states;

uint32_t timer_millis() {
    ++fake_ms;
    if (fake_ms > 65000) std::longjmp(finished, 1);
    return fake_ms;
}
void hovercraft_init() {}
void logger_init() {}
void uart_report_init() {}
void logger_start(uint32_t) {}
void logger_stop() { ++stops; }
void logger_update(uint32_t now, const LogSample* s) {
    states.push_back(s->state);
    if (s->state == LOG_BAR) {
        assert(s->lift_pwm == 0 && s->thrust_pwm == 0);
        if (!bar_start) bar_start = now;
        in_bar = true;
    } else if (in_bar) {
        bar_end = now;
        in_bar = false;
    }
    if (s->state == LOG_DONE) {
        if (!done) done_ms = now;
        done = true;
        assert(s->lift_pwm == 0 && s->thrust_pwm == 0);
    }
    if (s->state == LOG_SENSOR) assert(s->lift_pwm == 0 && s->thrust_pwm == 0);
}
void uart_report_update(uint32_t, const LogSample*, float, float) {}
void servo_set_angle(float a) { servo_angle = a; }
float servo_get_angle() { return servo_angle; }
void us_update(uint32_t) {}
bool us_take_reading(float* cm) {
    // Close bar is visible even before RUNNING and after DONE. Neither
    // period may independently start fans. Deliberately one ping /100 ms.
    if (fake_ms - last_echo_ms < 100) return false;
    last_echo_ms = fake_ms;
    *cm = 20;
    sent_echo = true;
    return true;
}
bool imu_read(float*, float*, float*, float*, float*, float*, float*) {
    ++imu_calls;
    if (in_bar) ++bar_imu_calls;
    return true;
}
float imu_yaw_rate_dps() { return 12; }
float ifr_read(uint8_t) { return 25; }
void pwm_set_duty(volatile uint8_t* output, uint8_t, uint8_t percent) {
    if (percent) {
        assert(!done);
        if (!fan_start) fan_start = fake_ms;
        assert(fake_ms >= 3000);
    }
    *output = static_cast<uint8_t>(255U * percent / 100U);
}
void fsm_init(float, uint32_t) {
    pwm_set_duty(&OCR0A, 255, 85);
    pwm_set_duty(&OCR0B, 255, 50);
}
FsmState fsm_update(float, float, float, uint32_t now) {
    // Main may leave Bar and call FSM before that loop's logger sees it.
    if (bar_start && !bar_end) assert(now - bar_start >= 2000);
    ++fsm_calls;
    return FSM_MOVE;
}
SteerMode steer_mode() { return STEER_IR; }
int main() {
    if (setjmp(finished) == 0) firmware_main();
    assert(sent_echo && imu_calls > 1000);
    #ifdef TEST_SENSOR_MODE
    assert(fan_start == 0 && bar_start == 0 && fsm_calls == 0 && stops == 0);
    for (uint8_t state : states) assert(state == LOG_SENSOR);
    puts("Sensor-mode integration passed (fans remain off)");
    #else
    assert(fan_start >= 3000 && bar_start >= fan_start);
    assert(bar_end - bar_start >= 2000 && bar_end - bar_start < 2030);
    assert(bar_imu_calls > 100); // IMU/logging do not freeze during the stop
    assert(fsm_calls > 100 && stops == 1 && done);
    assert(done_ms - fan_start >= 60000 && done_ms - fan_start < 60020);
    puts("Course integration passed (start/bar/end and continued sensing)");
    #endif
}
