/* Arduino.h simulé : l'API Arduino est fournie par le simulateur (simulateur.cpp) */
#ifndef ARDUINO_SIM_H
#define ARDUINO_SIM_H
#include <stdint.h>
#include <stddef.h>
#include <math.h>
#include <cmath>
#include <string.h>
typedef bool boolean;
typedef uint8_t byte;
#define HIGH 1
#define LOW 0
#define INPUT 0
#define OUTPUT 1
#define INPUT_PULLUP 2
#define CHANGE 1
#define FALLING 2
#define RISING 3
#define INTERNAL 3
#define DEFAULT 1
static const uint8_t A0 = 14, A1 = 15, A2 = 16, A3 = 17, A4 = 18, A5 = 19, A6 = 20, A7 = 21;
#define constrain(amt,low,high) ((amt)<(low)?(low):((amt)>(high)?(high):(amt)))
#define digitalPinToInterrupt(p) ((p) == 2 ? 0 : ((p) == 3 ? 1 : -1))
using std::atan2;
void pinMode(uint8_t pin, uint8_t mode);
void digitalWrite(uint8_t pin, uint8_t val);
int digitalRead(uint8_t pin);
void analogWrite(uint8_t pin, int val);
int analogRead(uint8_t pin);
void analogReference(uint8_t mode);
unsigned long millis(void);
unsigned long micros(void);
void delay(unsigned long ms);
void delayMicroseconds(unsigned int us);
void attachInterrupt(uint8_t num, void (*f)(void), int mode);
void sim_attachPCInt(uint8_t pin, void (*f)(void), int mode);
inline void sei() {}
inline void cli() {}
class SimSerial {
public:
  void begin(long) {}
  int available();
  int read();
  void println(double v, int dec = 2);
  void println(const char *s);
  void print(double v, int dec = 2);
  void print(const char *s);
};
extern SimSerial Serial;
#endif
