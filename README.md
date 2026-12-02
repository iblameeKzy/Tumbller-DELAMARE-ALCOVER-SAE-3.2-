# Tumbller - SAÉ 3.2

Projet de SAÉ 3.2 du BUT GEII (IUT de Rouen), groupe A : Amaury ALCOVER et Mathieu DELAMARE.

Le support du projet est le robot auto-équilibré ELEGOO Tumbller. Il y a trois objectifs : remettre le robot en service en documentant les vérifications et en épurant son code, lui ajouter une fonction de redressement autonome, puis faire coopérer deux robots en maître/suiveur avec des modules ESP32.

## Contenu du dépôt

| Dossier | Contenu |
|---|---|
| [documents](documents) | Cahier des charges, manuel ELEGOO, audit du firmware et états d'avancement |
| [code_origine](code_origine) | Code d'origine ELEGOO V1.1, gardé tel quel comme référence |
| [seance4_epuration](seance4_epuration) | Code commenté, code épuré et tests de non-régression (jalon 1) |
| [seance5_redressement](seance5_redressement) | Code avec le redressement autonome (jalon 2) |

Chaque dossier de séance a son propre README, qui explique comment le code fonctionne.

## Documents

- [Cahier des charges SAÉ 3.2](documents/Cahier_des_charges_SAE3.2.pdf)
- [Manuel utilisateur Tumbller (ELEGOO, FR)](documents/Manuel_utilisateur_Tumbller_ELEGOO_FR.pdf)
- [Audit du firmware](documents/Audit_firmware_SAE3.2.docx)
- [État d'avancement séance 4 (26/11/2026)](documents/Etat_avancement_seance4_26-11-2026.pdf)
- [État d'avancement séance 5 (01/12/2026)](documents/Etat_avancement_seance5_01-12-2026.pdf)

Pour télécharger un fichier, cliquez dessus puis sur le bouton de téléchargement. Pour récupérer tout le dépôt, utilisez Code > Download ZIP.

Le schéma fonctionnel, le schéma structurel et le procès-verbal de réception sont en cours de rédaction.

## Code officiel

Le code et le tutoriel d'origine sont disponibles sur le dépôt d'ELEGOO :
https://github.com/elegooofficial/ELEGOO-TumbllerV1.1-Self-Balancing-Car-Tutorial
