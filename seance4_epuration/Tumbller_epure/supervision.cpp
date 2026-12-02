/*
 * supervision.cpp — voir supervision.h
 * Reprend keyEventHandle() et setMotionState() d'origine, limités aux ordres utiles.
 */
#include "supervision.h"
#include "config.h"
#include "etat.h"
#include "equilibre.h"
#include "moteurs.h"
#include "leds.h"

volatile Mouvement g_mouvement = DEMARRAGE;   // même état initial que l'original (START)

static unsigned long s_debutPhaseMs = 0;      // début de la phase ARRET / DEMARRAGE en cours
static bool s_demarrageAutoFait = false;
static char s_ordreEnAttente = '\0';

static bool angleDansPlageEquilibre()
{
  float a = g_angle;
  return ANGLE_CHUTE_MIN <= a && a <= ANGLE_CHUTE_MAX;
}

void supervisionInit()
{
  s_debutPhaseMs = millis();
}

char supervisionOrdreEnAttente()
{
  char o = s_ordreEnAttente;
  s_ordreEnAttente = '\0';
  return o;
}

void supervisionExecuter(char ordre)
{
  if (ordre == '\0')
  {
    return;
  }
  g_inhiberArretISR = (ordre == '4');

  switch (ordre)
  {
  case 's':
    ledsEteindre();
    g_mouvement = EQUILIBRE;
    break;
  case 'f':
    ledsBleuAvant();
    g_mouvement = AVANCER;
    break;
  case 'b':
    ledsBleuArriere();
    g_mouvement = RECULER;
    break;
  case 'l':
    ledsBleuGauche();
    g_mouvement = TOURNER_GAUCHE;
    break;
  case 'i':
    ledsBleuDroite();
    g_mouvement = TOURNER_DROITE;
    break;
  case '4':
  {
    // Mode rebond d'origine : recul bref et violent pour que le robot se couche.
    // Durée empirique (angle − 30)² / 8 ms (≈ 112 ms robot droit).
    // ⚠ delay() bloquant conservé pour la non-régression ; à remplacer par
    //   un état non bloquant lors du jalon 2.
    g_mouvement = ARRET;
    moteursReculerBoucleOuverte(REBOND_PWM);
    float a = g_angle;
    delay((a - REBOND_ANGLE_REF) * (a - REBOND_ANGLE_REF) / REBOND_DIVISEUR);
    moteursArreter();
    s_debutPhaseMs = millis();
    ledsRougeFixe();
    break;
  }
  case '5':
    // Démarrage / relevage : 2 s de régulation sans coupure à ±22°.
    // Si l'angle < −22° (couché du « mauvais » côté), la tempo n'est pas
    // relancée et la phase se termine aussitôt en ARRET.
    if (millis() - s_debutPhaseMs > ANTI_REPETITION_DEMARRAGE_MS && g_angle >= ANGLE_CHUTE_MIN)
    {
      s_debutPhaseMs = millis();
    }
    g_mouvement = DEMARRAGE;
    break;
  default:
    break;
  }
}

void supervisionMettreAJour()
{
  switch (g_mouvement)
  {
  case AVANCER:
    g_consigneVitesse = VITESSE_AVANCE;
    g_consigneRotation = 0;
    break;
  case RECULER:
    g_consigneVitesse = -VITESSE_AVANCE;
    g_consigneRotation = 0;
    break;
  case TOURNER_GAUCHE:
    g_consigneVitesse = 0;
    g_consigneRotation = VITESSE_ROTATION;
    break;
  case TOURNER_DROITE:
    g_consigneVitesse = 0;
    g_consigneRotation = -VITESSE_ROTATION;
    break;
  case EQUILIBRE:
    g_consigneVitesse = 0;
    g_consigneRotation = 0;
    break;
  case ARRET:
    // Reprise automatique si le robot est remis droit depuis plus de 1 s
    if (millis() - s_debutPhaseMs > DUREE_ARRET_MIN_MS && angleDansPlageEquilibre())
    {
      g_mouvement = EQUILIBRE;
      ledsEteindre();
    }
    break;
  case DEMARRAGE:
    if (millis() - s_debutPhaseMs > DUREE_DEMARRAGE_MS)
    {
      if (angleDansPlageEquilibre())
      {
        g_integraleVitesse = 0;
        g_consigneVitesse = 0;
        g_mouvement = EQUILIBRE;
        ledsEteindre();
      }
      else
      {
        g_mouvement = ARRET;
        moteursArreter();
        ledsRougeFixe();
      }
    }
    break;
  default:
    break;
  }
}

void supervisionSequenceDemarrage()
{
  // Moteurs forcés à l'arrêt pendant les 10 premières ms
  if (millis() < DUREE_ARRET_INITIAL_MS)
  {
    g_mouvement = ARRET;
    moteursArreter();
  }
  // Ordre de démarrage automatique (correction A2 : « >= » + drapeau au lieu de « == 2000 »)
  if (!s_demarrageAutoFait && millis() >= INSTANT_DEMARRAGE_AUTO_MS)
  {
    s_demarrageAutoFait = true;
    s_ordreEnAttente = '5';
  }
}
