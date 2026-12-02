/*
 * batterie.cpp — voir batterie.h (repris de voltage.h)
 */
#include "batterie.h"
#include "config.h"
#include "etat.h"
#include "leds.h"
#include "moteurs.h"

static bool s_tensionBasse = true;          // état initial pessimiste (comme l'original)
static unsigned long s_derniereMesureMs = 0;
static double s_tension = 0;

void batterieInit()
{
  analogReference(INTERNAL);   // ⚠ s'applique à toutes les mesures analogiques
}

double batterieTension() { return s_tension; }

void batterieSurveiller()
{
  if (millis() - s_derniereMesureMs > PERIODE_BATTERIE_MS)
  {
    s_derniereMesureMs = millis();
    double tension = (analogRead(PIN_TENSION_BATTERIE) * ADC_REFERENCE_V / ADC_PLEINE_ECHELLE) * ((PONT_R_HAUT_KOHM + PONT_R_BAS_KOHM) / PONT_R_BAS_KOHM);
    s_tension = tension;
    if (tension > BATTERIE_OK_V)
    {
      if (s_tensionBasse)
      {
        ledsEteindre();
        pontActiver(true);
      }
      s_tensionBasse = false;
    }
    else
    {
      if (tension < BATTERIE_VIDE_V)   // batterie vide : on coupe
      {
        g_mouvement = ARRET;
        pontActiver(false);
      }
      if (g_mouvement == EQUILIBRE || g_mouvement == ARRET || g_mouvement == DEMARRAGE)
      {
        ledsRougeClignotant();
      }
      s_tensionBasse = true;
    }
  }
}
