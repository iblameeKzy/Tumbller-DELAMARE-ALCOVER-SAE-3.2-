#ifndef MSTIMER2_SIM_H
#define MSTIMER2_SIM_H
namespace MsTimer2 {
  void set(unsigned long ms, void (*f)());
  void start();
  void stop();
}
#endif
