# AGRI-BOT

Simulation [Webots](https://cyberbotics.com/) R2025a du robot de désherbage mécanique **AGRI-BOT**, projet de Max Andrius HOUNKPATIN (MAX_ADIS) et Loïc.

Dépôt : [Max-Adis/agribot-corn-sim](https://github.com/Max-Adis/agribot-corn-sim), branche `v9b-model`.

## Présentation

Le robot quitte la dalle, parcourt les cinq allées de la parcelle, saisit chaque adventice par la tige, la dépose dans le bac sans contact, puis remonte la dalle en marche arrière.

La parcelle (`worlds/agribot_parcelle.wbt`) fait 14,5 × 9,6 m. Six rangs de 6 m (13 plants tous les 0,50 m) reposent sur des buttes (dessus 25 cm, pied 29 cm, haut 8 cm), à 0,95 m d’axe en axe. Allées à y = 0, ±0,95 et ±1,90 m ; buttes à y = ±0,475, ±1,425 et ±2,375 m. Marge roue–pied de butte (robot centré) : 80 mm de chaque côté. 32 adventices sur les buttes seulement, entre les plants (cinq espèces : gomphrena, acalypha, euphorbia, croton, commelina).

Guidage de mission : odométrie des roues, centrale inertielle (IMU) pour le cap, suivi de rang au lidar RPLIDAR, et recalage latéral par deux capteurs de temps de vol (ToF, type VL53L1X) sous le châssis, en (0, ±0,20, 0,07) m. La saisie utilise une cinématique inverse (IK) analytique (`controllers/agribot_controller/arm_ik.py`) : arrêt à 190 mm de l’adventice, prise de tige 15 mm au-dessus de la butte, dépôt dans le bac. La pose superviseur / GPS sert au journal (écart latéral, distance roue–pied, erreur d’accostage), sauf une correction unique à l’approche de la dalle (voir limites).

## Contenu du dépôt

| Chemin | Rôle |
|---|---|
| `worlds/agribot_parcelle.wbt` | Parcelle clôturée, dock, borne, bac — monde principal |
| `worlds/corn_field.wbt` | Ancien champ (7 rangs, pas 0,85 m), conservé pour essais |
| `worlds/v9b_pose_test.wbt` | Banc d’essai des poses du modèle v9b |
| `controllers/agribot_controller/` | Contrôleur : clavier, manette, mission, IK du bras |
| `controllers/parcelle_drive_test/` | Test de sortie de dalle et entrée d’allée |
| `controllers/v9b_pose_test/` | Test automatique des poses |
| `protos/` | Robot, buttes, plants, adventices, clôture, dock, borne, bac |
| `meshes/` | Maillages STL du robot v9b |
| `tools/gen_parcelle.py` | Génère la parcelle (numpy, Pillow) |
| `tools/plot_mission.py` | Trace la trajectoire à partir du journal |
| `tests/` | Tests de la logique manette, sans Webots |
| `Dockerfile`, `webots.yaml` | Image Webots R2025a (Ubuntu 22.04) et publication webots.cloud |

## Prérequis

- Webots R2025a
- Ubuntu (image de référence du `Dockerfile` : Ubuntu 22.04)
- Python 3, fourni avec Webots pour le contrôleur
- Optionnel : manette PS4 ou Xbox
- Pour régénérer la parcelle : `numpy` et `Pillow`
- Pour tracer la trajectoire : `matplotlib` et `numpy`

Installer Webots R2025a, puis ouvrir le dépôt :

```bash
git clone https://github.com/Max-Adis/agribot-corn-sim.git
cd agribot-corn-sim
git checkout v9b-model
```

## Lancer la simulation

Pilote manuel (clavier ou manette) :

```bash
webots worlds/agribot_parcelle.wbt
```

Mission complète (désherbage des 32 adventices, puis accostage) :

```bash
AGRIBOT_MISSION=1 webots worlds/agribot_parcelle.wbt
```

Même mission, plus rapide, sans rendu — commande qui a produit les résultats ci-dessous (adapter le dossier du journal) :

```bash
mkdir -p captures_mission
AGRIBOT_MISSION=1 AGRIBOT_FAST=1 AGRIBOT_CRUISE=4.0 \
  AGRIBOT_MISSION_DIR=./captures_mission \
  AGRIBOT_LOG=./captures_mission/results.jsonl \
  webots --batch --mode=fast --no-rendering --minimize worlds/agribot_parcelle.wbt
```

Désherbage automatique d’une seule allée, sans lancer toute la mission : `AGRIBOT_AUTO=1`, ou touche P une fois le monde ouvert.

Tests sans Webots :

```bash
python3 -m unittest discover tests
```

Régénérer la parcelle (écrase `worlds/agribot_parcelle.wbt`) :

```bash
python3 tools/gen_parcelle.py
```

### Clavier

| Touche | Action |
|---|---|
| Flèches ou W, A, S, D | Avancer, reculer, tourner |
| Espace | Arrêt |
| Q / E, R / F, T / G, Y / H, U / J | Articulations S1 à S5 (lacet, épaule, coude, poignet, pince) |
| P | Désherbage auto (une allée) |

### Manette (même correspondance que le robot réel)

Brancher la manette **avant** d’ouvrir le monde. La console affiche `Manette détectée` ; sinon, recharger le monde (Ctrl+Maj+R).

| Commande | Mode roues | Mode bras |
|---|---|---|
| **L1** | passer en mode bras | passer en mode roues |
| **R1 maintenu** | homme mort : sans R1, rien ne bouge | idem |
| Stick gauche ↕ | avance / recul | S2 épaule |
| Stick gauche ↔ | — | S1 lacet |
| Stick droit ↕ | — | S3 coude |
| Stick droit ↔ | rotation / virage | S4 poignet |
| Croix / Carré | ouvrir / fermer la pince | idem (S5) |
| Triangle | arrêt, coupe le mode auto | pose repos |
| **Rond** | arrêt d’urgence | arrêt d’urgence |
| PS | mode manuel, réarme l’arrêt d’urgence | idem |
| Share | réarme l’arrêt d’urgence | idem |

En mode bras, le robot ne roule pas. Les roues sont limitées à 60 % (`DRIVE_SCALE`), comme le logiciel embarqué. Réglages et correspondance des boutons : `controllers/agribot_controller/gamepad_config.py`.

## Variables d’environnement

| Variable | Défaut | Rôle |
|---|---|---|
| `AGRIBOT_MISSION=1` | off | Mission parcelle complète |
| `AGRIBOT_AUTO=1` | off | Désherbage auto d’une allée (comme la touche P) |
| `AGRIBOT_FAST=1` | off | N’allume pas la caméra ; le lidar reste allumé en mission |
| `AGRIBOT_NO_LIDAR=1` | off | N’allume pas le lidar |
| `AGRIBOT_CRUISE` | `1.5` | Facteur de vitesse en mode auto / mission (les mesures ci-dessous : `4.0`) |
| `AGRIBOT_MISSION_DIR` | `/workspace/agribot/sim/captures_mission` | Dossier du journal et des rapports |
| `AGRIBOT_LOG` | — | Fichier journal (une ligne JSON par arrachage) |
| `AGRIBOT_CAPTURE_DIR` | — | Dossier des images ; avec `AGRIBOT_CAPTURE_MODE=mission`, paires suivi / vue zénithale |
| `AGRIBOT_DROP_REMOVE` | `1` | Après un atterrissage vérifié dans le bac, retire l’adventice de la physique (évite qu’elle bloque les roues) |
| `AGRIBOT_GAMEPAD_DEBUG=1` | off | Affiche les numéros bruts des boutons et axes |
| `AGRIBOT_GAMEPAD_REPLAY` | — | Rejeu d’un fichier, ex. `tests/gamepad_replay.json` |

Diagnostic de mission (`AGRIBOT_MISSION=1` obligatoire) : `AGRIBOT_MISSION_DEBUG` vaut `uturn`, `uturn2`, `lcB`, `rear`, `ridge`, `ridgeD`, `final`, `dock`, `radius` ou `ds`. Autres interrupteurs de mise au point : `AGRIBOT_NO_RIDGE`, `AGRIBOT_NO_PROBE`, `AGRIBOT_ROW_DS_OLD`, `AGRIBOT_RIDGE_TRACE`, `AGRIBOT_DOCK_TRACE`, `AGRIBOT_NO_CONTACTS`, `AGRIBOT_CONTACT_DUMP`.

## Résultats de la mission

Essai validé (sans rendu, `AGRIBOT_CRUISE=4.0`) : stratégie « fourrière arrière seulement » — passage A vers +X, demi-tour arrière, passages B à E vers −X avec transits en marche arrière et décalages en S ; pas de virage côté dalle.

Critères d’un arrachage réussi : erreur au bec ≤ 5 mm, jeu bras / bac ≥ 8,6 mm, adventice dans le bac, sans contact. Les 32 y satisfont. Mesuré : erreur au bec ≤ 0,07 mm, jeu ≥ 11,8 mm.

| Indicateur | Valeur |
|---|---|
| Adventices enlevées | 32 / 32 |
| Durée simulée | 1653,89 s |
| Contacts (plants, buttes, clôture, dock) | 0 |
| Min. distance roue–pied de butte | 46,7 mm (budget 80 mm ; aucune alerte < 40 mm) |
| Erreur d’accostage | 17,9 mm en x, 0,0 mm en y, cap 0° |

Écart latéral par passage (max / RMS) et minimum roue–pied :

| Passage | Allée y (m) | Cap | Prises | Écart max (mm) | Écart RMS (mm) | Min. roue–pied (mm) |
|---|---:|---|---:|---:|---:|---:|
| A | 0,00 | +X | 13 / 13 | 0,0 | 0,0 | 80,0 |
| B | +0,95 | −X | 3 / 3 | 0,2 | 0,1 | 79,8 |
| C | +1,90 | −X | 3 / 3 | 25,2 | 20,4 | 54,2 |
| D | −1,90 | −X | 7 / 7 | 2,9 | 0,7 | 77,7 |
| E | −0,95 | −X | 6 / 6 | 33,2 | 26,7 | 46,7 |

Les écarts des passages C et E dépassent l’objectif de 10 mm.

À la fermeture, Webots peut se terminer avec le code 139 (`simulationQuit`) : observé, sans effet sur le résultat.

## Limites actuelles et prochaines étapes

- **Accostage.** Une fois devant la dalle, l’odométrie est recalée une fois sur la position réelle fournie par le simulateur (vérité terrain), comme une balise de test. Sur le robot réel, il faudra un AprilTag (code visuel imprimé) sur le panneau au fond de la dalle, lu par la caméra avant.
- **Capteurs ToF.** Les deux VL53L1X sont dans le modèle ; il reste à les ajouter à la nomenclature du robot réel.
- **Parcours en zigzag.** Pas encore dans ce dépôt ; à tester (départ d’un côté, boucles larges en bout de rang, accostage en marche arrière).
- **Autonomie capteurs.** La mission actuelle prend la liste et la position des adventices dans le simulateur. La reconnaissance caméra des cinq adventices, et un usage plus poussé du lidar, restent à faire.
- La caméra avant (`front_camera`, 640 × 480) est déjà dans le modèle, mais elle n’est pas allumée avec `AGRIBOT_FAST=1`.

## Médias

Ce dépôt ne contient pas les captures de la mission (vues, vidéo, tracé de trajectoire). Seules les textures des protoscènes sont versionnées, dans `protos/textures/`.
