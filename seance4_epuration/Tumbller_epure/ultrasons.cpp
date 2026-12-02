/*
 * ultrasons.cpp — voir ultrasons.h (repris de Ultrasonic.h, partie ultrasons seule)
 */
#include "ultrasons.h"
#include "config.h"
#include "interruptions.h"

volatile double g_distanceCm = 0;

static volatile uint8_t s_etapeMesure = 0;         // 0 : attente front montant, 1 : attente front descendant, 2 : mesure prête
static volatile unsigned long s_debutEchoUs = 0;
static unsigned long s_dernierDeclenchementMs = 0;

// ISR de l'écho : appelée au front montant puis au front descendant
static void isrEcho()
{
  if (s_etapeMesure == 0)
  {
    s_debutEchoUs = micros();
    interruptionBrocheAttacher(PIN_US_ECHO, isrEcho, FALLING);
    s_etapeMesure = 1;
  }
  else if (s_etapeMesure == 1)
  {
    g_distanceCm = (micros() - s_debutEchoUs) * US_CM_PAR_MICROSECONDE;
    s_etapeMesure = 2;
  }
}

void ultrasonsInit()
{
  pinMode(PIN_US_ECHO, INPUT);
  pinMode(PIN_US_TRIG, OUTPUT);
}

void ultrasonsDeclencher()
{
  if (millis() - s_dernierDeclenchementMs > PERIODE_ULTRASONS_MS)
  {
    s_dernierDeclenchementMs = millis();
    s_etapeMesure = 0;
    interruptionBrocheAttacher(PIN_US_ECHO, isrEcho, RISING);
    digitalWrite(PIN_US_TRIG, LOW);
    delayMicroseconds(2);
    digitalWrite(PIN_US_TRIG, HIGH);
    delayMicroseconds(10);
    digitalWrite(PIN_US_TRIG, LOW);
  }
}
