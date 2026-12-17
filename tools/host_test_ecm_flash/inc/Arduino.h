#pragma once
#include <stdint.h>
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <stddef.h>
#include <stdarg.h>
#include <atomic>
#include <mutex>
#include <deque>
#include <vector>
#include <thread>
#define PROGMEM
#define memcpy_P memcpy
#define pgm_read_word(a) (*(const uint16_t*)(a))
#define pgm_read_byte(a) (*(const uint8_t*)(a))
struct SerialClass { void printf(const char*f,...){ if(!getenv("HVERB")) return; va_list a; va_start(a,f); vprintf(f,a); va_end(a);} void println(const char*s){ if(getenv("HVERB")) puts(s);} };
extern SerialClass Serial;
uint32_t millis();
void delay(uint32_t ms);
