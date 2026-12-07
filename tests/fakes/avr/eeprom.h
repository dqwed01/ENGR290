#pragma once
#include <stdint.h>
uint8_t eeprom_read_byte(const uint8_t*);
void eeprom_write_byte(uint8_t*, uint8_t);
void eeprom_update_byte(uint8_t*, uint8_t);
bool eeprom_is_ready();
void eeprom_busy_wait();
