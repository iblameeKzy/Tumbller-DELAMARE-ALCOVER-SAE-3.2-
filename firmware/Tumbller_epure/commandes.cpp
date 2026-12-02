/*
 * commandes.cpp — voir commandes.h (repris de Command.h)
 */
#include "commandes.h"
#include "config.h"
#include "interruptions.h"

static volatile uint8_t s_nbAppuis = 0;     // incrémenté sous interruption
static uint8_t s_nbAppuisTraites = 0;
static volatile unsigned long s_dernierAppuiMs = 0;

// ISR du bouton (front descendant) avec anti-rebond logiciel
static void isrBouton()
{
  if (millis() - s_dernierAppuiMs > ANTI_REBOND_BOUTON_MS)
  {
    s_dernierAppuiMs = millis();
    s_nbAppuis++;
  }
}

void commandesInit()
{
  pinMode(PIN_BOUTON, INPUT_PULLUP);
  interruptionBrocheAttacher(PIN_BOUTON, isrBouton, FALLING);
}

static bool ordreValide(char c)
{
  return c == 's' || c == 'f' || c == 'b' || c == 'l' || c == 'i' || c == '4' || c == '5';
}

char commandesLire()
{
  char ordre = '\0';

  // Bouton
  if (s_nbAppuis != s_nbAppuisTraites)
  {
    s_nbAppuisTraites = s_nbAppuis;
    ordre = '5';
  }

  // Liaison série (un caractère par tour de loop, prioritaire sur le bouton)
  if (Serial.available())
  {
    char c = Serial.read();
    if (ordreValide(c))
    {
      ordre = c;
    }
  }
  return ordre;
}
