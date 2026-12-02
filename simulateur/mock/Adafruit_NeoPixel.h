/* NeoPixel simulé : mémorise les couleurs affichées (show) */
#ifndef NEOPIXEL_SIM_H
#define NEOPIXEL_SIM_H
#include <Arduino.h>
#define NEO_GRB 0x52
#define NEO_KHZ800 0x0000
void sim_ledsShow(const uint32_t *px, uint16_t n, uint8_t brightness);
class Adafruit_NeoPixel {
public:
  Adafruit_NeoPixel(uint16_t n, uint8_t p = 6, uint16_t t = NEO_GRB + NEO_KHZ800) : n_(n) { (void)p; (void)t; memset(px_, 0, sizeof(px_)); }
  void begin() {}
  void show() { sim_ledsShow(px_, n_, br_); }
  void setBrightness(uint8_t b) { br_ = b; }
  void setPixelColor(uint16_t i, uint32_t c) { if (i < n_ && i < 16) px_[i] = c; }
  void setPixelColor(uint16_t i, uint8_t r, uint8_t g, uint8_t b) { setPixelColor(i, Color(r, g, b)); }
  static uint32_t Color(uint8_t r, uint8_t g, uint8_t b) { return ((uint32_t)r << 16) | ((uint32_t)g << 8) | b; }
  static uint32_t Color(uint8_t r, uint8_t g, uint8_t b, uint8_t w) { return ((uint32_t)w << 24) | ((uint32_t)r << 16) | ((uint32_t)g << 8) | b; }
  uint16_t numPixels() const { return n_; }
private:
  uint16_t n_; uint8_t br_ = 255; uint32_t px_[16];
};
#endif
