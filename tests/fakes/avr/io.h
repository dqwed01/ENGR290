#ifndef TEST_AVR_IO_H
#define TEST_AVR_IO_H

#include <stdint.h>

extern volatile uint8_t OCR0A, OCR0B;
extern volatile uint8_t DDRB, PORTB, PINB, SREG, PCMSK0, PCIFR, PCICR;

#define PB0 0
#define PB4 4
#define PCIF0 0
#define PCIE0 0

#endif
#define E2END 1023
