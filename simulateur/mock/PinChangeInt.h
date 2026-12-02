#ifndef PINCHANGEINT_SIM_H
#define PINCHANGEINT_SIM_H
#include <Arduino.h>
typedef void (*PCIntvoidFuncPtr)(void);
class PCintPort {
public:
  static int8_t attachInterrupt(uint8_t pin, PCIntvoidFuncPtr f, int mode) { sim_attachPCInt(pin, f, mode); return 0; }
};
#define attachPinChangeInterrupt(pin, userFunc, mode) PCintPort::attachInterrupt(pin, &userFunc, mode)
#endif
