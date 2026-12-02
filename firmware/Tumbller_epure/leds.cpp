/*
 * leds.cpp — voir leds.h (repris de Rgb.h, partie signalisation seule)
 */
#include "leds.h"
#include "config.h"
#include "Adafruit_NeoPixel.h"

static Adafruit_NeoPixel s_bandeau(NB_LEDS, PIN_LEDS, NEO_GRB + NEO_KHZ800);
static uint32_t s_couleursAllume[NB_LEDS];   // 1re demi-période
static uint32_t s_couleursEteint[NB_LEDS];   // 2e demi-période (= allumé pour un état fixe)
static uint8_t  s_phase = 0;
static unsigned long s_debutPeriodeMs = 0;

// Couleurs (R, V, B)
#define NOIR  0, 0, 0
#define ROUGE 255, 0, 0
#define BLEU  0, 0, 255

static void definir(uint32_t *tab, uint8_t r0, uint8_t g0, uint8_t b0, uint8_t r1, uint8_t g1, uint8_t b1,
                    uint8_t r2, uint8_t g2, uint8_t b2, uint8_t r3, uint8_t g3, uint8_t b3)
{
  tab[0] = s_bandeau.Color(r0, g0, b0);
  tab[1] = s_bandeau.Color(r1, g1, b1);
  tab[2] = s_bandeau.Color(r2, g2, b2);
  tab[3] = s_bandeau.Color(r3, g3, b3);
}

void ledsInit()
{
  s_bandeau.begin();
  s_bandeau.setBrightness(LUMINOSITE_LEDS);
  s_bandeau.show();
}

void ledsClignoter(unsigned long demiPeriodeMs)
{
  unsigned long ecoule = millis() - s_debutPeriodeMs;
  if (ecoule < demiPeriodeMs && s_phase == 0)
  {
    s_phase = 1;
    for (uint8_t i = 0; i < NB_LEDS; i++) s_bandeau.setPixelColor(i, s_couleursAllume[i]);
    s_bandeau.show();
  }
  else if (ecoule < demiPeriodeMs * 2 && ecoule > demiPeriodeMs && s_phase == 1)
  {
    s_phase = 2;
    for (uint8_t i = 0; i < NB_LEDS; i++) s_bandeau.setPixelColor(i, s_couleursEteint[i]);
    s_bandeau.show();
  }
  else if (ecoule >= demiPeriodeMs * 2)
  {
    s_phase = 0;
    s_debutPeriodeMs = millis();
  }
}

void ledsEteindre()        { definir(s_couleursAllume, NOIR, NOIR, NOIR, NOIR);   definir(s_couleursEteint, NOIR, NOIR, NOIR, NOIR); }
void ledsRougeFixe()       { definir(s_couleursAllume, ROUGE, ROUGE, ROUGE, ROUGE); definir(s_couleursEteint, ROUGE, ROUGE, ROUGE, ROUGE); }
void ledsRougeClignotant() { definir(s_couleursAllume, ROUGE, ROUGE, ROUGE, ROUGE); definir(s_couleursEteint, NOIR, NOIR, NOIR, NOIR); }
void ledsBleuAvant()       { definir(s_couleursAllume, NOIR, NOIR, BLEU, BLEU);     definir(s_couleursEteint, NOIR, NOIR, NOIR, NOIR); }
void ledsBleuArriere()     { definir(s_couleursAllume, BLEU, BLEU, NOIR, NOIR);     definir(s_couleursEteint, NOIR, NOIR, NOIR, NOIR); }
void ledsBleuGauche()      { definir(s_couleursAllume, NOIR, BLEU, BLEU, NOIR);     definir(s_couleursEteint, NOIR, NOIR, NOIR, NOIR); }
void ledsBleuDroite()      { definir(s_couleursAllume, BLEU, NOIR, NOIR, BLEU);     definir(s_couleursEteint, NOIR, NOIR, NOIR, NOIR); }
