#pragma once
#include <cstdint>
#include <cstddef>
#include <cstdio>
#include <cmath>
#include <vector>
#include <deque>
#include <string>
#define HEX 16
#define OUTPUT 1
#define LOW 0
#define HIGH 1
#define SERIAL_8N1 0x800001c
extern uint64_t g_us;
inline uint32_t micros(){ return (uint32_t)g_us; }
inline uint32_t millis(){ return (uint32_t)(g_us/1000); }
inline void delay(uint32_t ms){ g_us += ms*1000ULL; }
inline void delayMicroseconds(uint32_t us){ g_us += us; }
inline void pinMode(int,int){}
inline void digitalWrite(int,int){}
struct Print {
  virtual size_t write(uint8_t c)=0;
  virtual size_t write(const uint8_t*b,size_t n){ for(size_t i=0;i<n;i++) write(b[i]); return n; }
  void print(const char*s){ while(*s) write((uint8_t)*s++); }
  void print(char c){ write((uint8_t)c); }
  void print(uint8_t v,int){ char b[4]; snprintf(b,4,"%X",v); print(b); }
  void println(){ print("\n"); }
  virtual ~Print(){}
};
struct Stream : Print {
  virtual int available()=0; virtual int read()=0; virtual void flush(){}
};
struct HardwareSerial : Stream { void begin(uint32_t, uint32_t){} };
