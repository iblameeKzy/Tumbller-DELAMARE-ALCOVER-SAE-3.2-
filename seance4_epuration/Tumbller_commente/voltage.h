/*
 * =============================================================================
 *  voltage.h — Surveillance de la tension batterie            [GARDER — sûreté]
 * =============================================================================
 *  Appelée dans loop(), mesure 1 fois par seconde.
 *  Chaîne de mesure : Vbat -> pont diviseur (10 kΩ / 1,5 kΩ) -> A2
 *                     référence ADC interne 1,1 V, ADC 10 bits (1024 pas)
 *  Vbat = N * 1,1 / 1024 * (10 + 1,5) / 1,5   -> pleine échelle ≈ 8,43 V
 *
 *  Seuils : > 7,8 V  batterie OK
 *           < 7,0 V  batterie vide -> STOP + pont en H désactivé (STBY = LOW)
 *  ⚠ Ces seuils (7,0 / 7,8 V) correspondent à un pack 2S (2 × 18650 en série,
 *    7,4 V nominal), pas à une cellule seule de 3,7 V comme écrit dans le CDC.
 *    À VÉRIFIER par mesure en séance 2 (bon point à mettre dans le PV).
 *
 *  À l'épuration : remplacer 1.1, 10, 1.5, 7.8, 7.0 et 1000 par des constantes
 *  nommées ; les LEDs rouges pourront rester comme signal d'alerte.
 * =============================================================================
 */
int low_voltage_flag = 1;              // 1 = tension basse (état initial pessimiste), 0 = OK
unsigned long vol_measure_time = 0;    // horodatage de la dernière mesure (ms)
void voltageInit()
{
  analogReference(INTERNAL);           // référence 1,1 V : s'applique à TOUS les analogRead() du programme
}
void voltageMeasure() //测量电压 (= mesure de tension)
{
  if (millis() - vol_measure_time > 1000) //每1000毫秒测量一次 (= une mesure toutes les 1000 ms)
  {
    vol_measure_time = millis();
    double voltage = (analogRead(VOL_MEASURE_PIN) * 1.1 / 1024) * ((10 + 1.5) / 1.5); //读取电压值 (= conversion N -> volts batterie)
    if (voltage > 7.8)                                                                //电池供电 (= alimenté par batterie, tension correcte)
    {
      if (low_voltage_flag == 1)       // on sort d'un état « tension basse » :
      {
        rgb.lightOff();                //   éteindre l'alerte LED
        digitalWrite(STBY_PIN,HIGH);   //   réactiver le pont en H
      }
      low_voltage_flag = 0; //满电压标志 (= drapeau tension OK)
    }
    else
    {
      if (voltage < 7.0) //The battery is low in power and needs to be charged.
      {
        motion_mode = STOP;            // l'ISR 5 ms coupera les moteurs
        digitalWrite(STBY_PIN,LOW);    // et on désactive physiquement le pont en H
      }
      //待机,停止,自动启动, 启动模式 (= en attente, arrêt ou démarrage : signaler par LED)
      if (motion_mode == STANDBY || motion_mode == STOP || motion_mode == START)
      {
        rgb.flashRedColor();           // clignotement rouge = batterie faible
      }
      low_voltage_flag = 1; //低电压标志 (= drapeau tension basse)
    }
    // Remarque : entre 7,0 et 7,8 V on ne coupe pas, on signale seulement (hystérésis).
  }
}
