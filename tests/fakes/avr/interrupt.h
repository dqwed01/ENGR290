#ifndef TEST_AVR_INTERRUPT_H
#define TEST_AVR_INTERRUPT_H
#include <avr/io.h>
#define cli() (SREG &= static_cast<uint8_t>(~0x80U))
#define ISR(vector) void vector()
#endif
