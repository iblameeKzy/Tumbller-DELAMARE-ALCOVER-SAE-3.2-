/*
 * moteurs.cpp — voir moteurs.h
 */
#include "moteurs.h"
#include "config.h"
#include "interruptions.h"

volatile unsigned long g_impulsionsGauche = 0;
volatile unsigned long g_impulsionsDroite = 0;

static void isrCodeurGauche() { g_impulsionsGauche++; }
static void isrCodeurDroit()  { g_impulsionsDroite++; }

void moteursArreter()
{
  digitalWrite(PIN_SENS_GAUCHE, HIGH);
  digitalWrite(PIN_SENS_DROIT, LOW);
  digitalWrite(PIN_PONT_ACTIF, HIGH);
  analogWrite(PIN_PWM_GAUCHE, 0);
  analogWrite(PIN_PWM_DROIT, 0);
}

void moteursAvancerBoucleOuverte(uint8_t pwm)
{
  digitalWrite(PIN_SENS_GAUCHE, 0);
  digitalWrite(PIN_SENS_DROIT, 0);
  analogWrite(PIN_PWM_GAUCHE, pwm);
  analogWrite(PIN_PWM_DROIT, pwm);
}

void moteursReculerBoucleOuverte(uint8_t pwm)
{
  digitalWrite(PIN_SENS_GAUCHE, 1);
  digitalWrite(PIN_SENS_DROIT, 1);
  analogWrite(PIN_PWM_GAUCHE, pwm);
  analogWrite(PIN_PWM_DROIT, pwm);
}

void moteursAppliquer(double pwmGauche, double pwmDroite)
{
  if (pwmGauche < 0)
  {
    digitalWrite(PIN_SENS_GAUCHE, 1);
    analogWrite(PIN_PWM_GAUCHE, -pwmGauche);
  }
  else
  {
    digitalWrite(PIN_SENS_GAUCHE, 0);
    analogWrite(PIN_PWM_GAUCHE, pwmGauche);
  }
  if (pwmDroite < 0)
  {
    digitalWrite(PIN_SENS_DROIT, 1);
    analogWrite(PIN_PWM_DROIT, -pwmDroite);
  }
  else
  {
    digitalWrite(PIN_SENS_DROIT, 0);
    analogWrite(PIN_PWM_DROIT, pwmDroite);
  }
}

void pontActiver(bool actif)
{
  digitalWrite(PIN_PONT_ACTIF, actif ? HIGH : LOW);
}

void moteursInit()
{
  pinMode(PIN_SENS_GAUCHE, OUTPUT);
  pinMode(PIN_SENS_DROIT, OUTPUT);
  pinMode(PIN_PWM_GAUCHE, OUTPUT);
  pinMode(PIN_PWM_DROIT, OUTPUT);
  pinMode(PIN_PONT_ACTIF, OUTPUT);
  moteursArreter();
}

// Appelée par equilibreInit() après l'init de la centrale (même ordre que l'original)
void moteursCodeursDemarrer()
{
  attachInterrupt(digitalPinToInterrupt(PIN_ENCODEUR_GAUCHE), isrCodeurGauche, CHANGE);
  interruptionBrocheAttacher(PIN_ENCODEUR_DROIT, isrCodeurDroit, CHANGE);
}
