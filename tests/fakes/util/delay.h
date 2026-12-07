#ifndef TEST_UTIL_DELAY_H
#define TEST_UTIL_DELAY_H
void fake_delay_us(double microseconds);
#define _delay_us(us) fake_delay_us(us)
#endif
