"""Compare, scénario par scénario, la trace du firmware d'origine et celle du firmware épuré
(mode « comparaison » : mêmes instants, même bruit). Toutes les colonnes sont comparées :
commandes moteur (sens, PWM, STBY), état physique, angle du firmware, distance, LEDs."""
import subprocess, sys, pandas as pd
SCEN = ["equilibre", "poussee", "deplacements", "rebond", "demarrage_couche", "couche_arriere",
        "batterie_faible", "ultrasons", "virage_puis_avance", "bouton"]
ATTENDU_DIFFERENT = {"virage_puis_avance": "correction A3 (consigne de vitesse remise à 0 en virage, rotation remise à 0 en avance)",
                     "bouton": "bouton redéfini : 1 appui = démarrage/relevage (origine : menu des modes supprimés)"}
lignes = []
for s in SCEN:
    for v, b in (("o", "./sim_origine"), ("e", "./sim_epure")):
        subprocess.run([b, s, "comparaison", f"res/{v}_{s}.csv"], check=True)
    o = pd.read_csv(f"res/o_{s}.csv"); e = pd.read_csv(f"res/e_{s}.csv")
    moteurs = ["sensG", "pwmG", "sensD", "pwmD", "stby"]
    diff_mot = (o[moteurs] != e[moteurs]).any(axis=1)
    diff_tout = (o != e).any(axis=1)
    premier = o.t[diff_tout].iloc[0] if diff_tout.any() else None
    lignes.append((s, len(o), int(diff_mot.sum()), int(diff_tout.sum()), premier, ATTENDU_DIFFERENT.get(s, "")))
print(f"{'scénario':22s} {'ticks 5ms':>9s} {'≠ moteurs':>9s} {'≠ total':>8s}  1re diff  attendu")
ok = True
for s, n, dm, dt, p, att in lignes:
    print(f"{s:22s} {n:9d} {dm:9d} {dt:8d}  {'' if p is None else f'{p:7.3f} s'}  {att}")
    if dt and not att: ok = False
    if not dt and att: print("   (remarque : différence attendue non observée)")
print("RESULTAT :", "NON-RÉGRESSION OK" if ok else "ÉCHEC")
sys.exit(0 if ok else 1)
