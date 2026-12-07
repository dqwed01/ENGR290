#pragma once
using PGM_P = const char*;
#define PSTR(value) (value)
inline char pgm_read_byte(const char* addr) { return *addr; }
