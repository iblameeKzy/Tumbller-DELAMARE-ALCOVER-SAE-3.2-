/*
 * interruptions.cpp — seul fichier qui inclut PinChangeInt.h (voir interruptions.h)
 */
#include "interruptions.h"
#include "PinChangeInt.h"

void interruptionBrocheAttacher(uint8_t broche, void (*fonction)(void), int mode)
{
  PCintPort::attachInterrupt(broche, fonction, mode);
}
