# Hypothèses du simulateur (P1)

État au 03/12/2026, sur `main` (`c4242de`). Ce tableau liste les valeurs supposées du simulateur. **Aucune valeur du code ni du classeur n'a été modifiée.** La dernière colonne est vide : y écrire la nouvelle valeur et sa source quand elle est connue, puis reporter la valeur dans le fichier indiqué.

## Retours Safran du 02/12 à prendre en compte

Source : `suivi/02_ETAT_ACTUEL.md` (PR #1).

| Retour | Hypothèses concernées |
|---|---|
| Cas de référence = **incendie** | Facteurs fumée (H30, H36, H46, H48), panache et niveau de fumée (H12, H13) |
| Courte portée : **~30 m** est un bon ordre de grandeur | Exigences (H85), seuil « danger » (H07) |
| Architecture cible : **radar ~100 m** + capteurs ~30 m | SER (H19 à H21), portées radar (H22, H23) |
| Démarrer **bas coût** ; coût, masse et consommation = critères explicites | Prix, masses, puissances (H38, H52, H71, H80, H82, H83) |
| La fonction de **levage** réduit le budget de la perception | Part d'intégration et batterie (H80, H81) ; plafond non connu (Q4) |
| **Orin NX écarté** ; pistes Orin Nano, Qualcomm | Règle de choix du calculateur (H70), architectures (H72) |

## Lecture du tableau

- **Source** : « hyp. » = valeur supposée, sans source ; « calée » = réglée pour retrouver une autre hypothèse.
- **Impact** : fort / moyen / faible sur les résultats. Un astérisque (*) signale un impact chiffré au § « Sensibilité » ou dans la doc citée ; les autres sont des jugements.
- **Qui confirme** : Safran, constructeur, mesure (essai), équipe (choix interne). Q1 à Q17 : `suivi/03_QUESTIONS_CLIENT.md` (PR #1).
- **Classeur** = `docs/specs_capteurs_lidar_camera.xlsx`. Les cellules jaunes sont regroupées par grandeur, une ligne ici pour tous les capteurs concernés. Ignorées, car ce ne sont pas des hypothèses : lignes d'exemple, compositions d'architectures de « Prix catalogue projet ».

## 1. Plateau et enveloppe de collision

| N° | Paramètre | Fichier | Valeur actuelle | Unité | Source | Impact | Qui confirme | Nouvelle valeur / source |
|---|---|---|---|---|---|---|---|---|
| H01 | Vitesse de l'essaim | `init/exigences.m` (`V`) ; `init/init_platform.m`, `scenario_config` | 50 | km/h | **Novalta 08/12** (base des exigences) | fort | – | |
| H02 | Trajectoire : ligne droite, palier, attitude fixe (ni balancement ni vibrations) | `init/init_platform.m` | imposée | – | Décision 26/11 | moyen | Safran, mesure | |
| H03 | Dimensions du plateau | `init/init_platform.m` (`dims`) | 1,0 × 1,0 × 0,8 | m | hyp. | faible | Safran | |
| H04 | Rayon de l'essaim (orbite 10 m + demi-envergure 3 m), volume « essaim » (option depuis 16/12) | `init/init_platform.m` (`rayon_essaim`) | 13 | m | hyp. | faible (option) | Safran (Q9, Q27) | |
| H05 | Hauteur des drones au-dessus du plateau | `init/init_platform.m` (`h_drones`) | 1,2 | m | hyp. (ancien équilibre) | moyen | Safran (Q3) | |
| H06 | Marge de sécurité autour de l'essaim, volume « essaim » (option depuis 16/12) | `init/init_platform.m` (`marge`) | 5 | m | hyp. | faible (option) | Safran | |
| H07 | Seuils d'alerte en temps avant le volume : danger / alerte / information | `functions/perception/collision_envelope.m` | 2,2 / 4 / 7,2 | s | danger = préavis exigé (arrêt 4 s + latence, `exigences`) ; 4 s : hyp. ; 7,2 s = 100 m | moyen | Safran | |
| H08 | Horizon de prédiction ; vitesse sous laquelle un objet est dit immobile | `functions/perception/collision_envelope.m` | 10 ; 1,5 | s ; m/s | hyp. | moyen | équipe | |

## 2. Monde et scénarios

| N° | Paramètre | Fichier | Valeur actuelle | Unité | Source | Impact | Qui confirme | Nouvelle valeur / source |
|---|---|---|---|---|---|---|---|---|
| H09 | Forêt : nombre d'arbres tirés, hauteur, rayon | `init/init_world.m` | 250 ; 15–30 ; 2–4 | – ; m ; m | hyp. | moyen | Safran | |
| H10 | Ligne HT : hauteur des conducteurs (forêt / montagne), 3 fils espacés de 4 m, flèche négligée | `init/init_world.m` | 38 / 25 | m | hyp. | moyen | mesure | |
| H11 | Diamètre d'un conducteur | `init/init_world.m` (`r` = 0,015) | 30 | mm | hyp. | fort | mesure | |
| H12 | Panache d'incendie : rayon, densité, sommet | `init/init_world.m` (`smoke_zones`) | 70 ; 0,8 ; 150 | m ; – ; m | hyp. | fort | Safran | |
| H13 | Niveau de fumée des campagnes (échelle 0–1, sans visibilité en mètres associée) | `scenarios/run_mc_campaign.m` | 0,7 | – | hyp. | fort* | Safran | |
| H14 | Altitude du plateau en S2 / S3 / S3b | `scenarios/scenario_config.m` | 51,8 / 98,8 / 58,8 | m | Choisie pour créer la menace | moyen | Safran (Q8) | |
| H15 | S3, drone intrus : vitesse, rayon, instant de collision | `scenarios/scenario_config.m` | 10 ; 0,6 ; 20 | m/s ; m ; s | hyp. | moyen | Safran | |
| H16 | S3b, goélands : nombre, vitesse, rayon | `scenarios/scenario_config.m` | 8 ; 6–12 ; 0,4 | – ; m/s ; m | hyp. | faible | équipe | |
| H17 | Relief, mâts, véhicules et navires | `init/init_world.m` | voir fichier | – | hyp. | faible | équipe | |
| H18 | Scènes 3D (chantier, forêt) : géométrie et réflectivités des matériaux | `lidar_study/scene_btp.m`, `scene_foret.m`, `classes_scene.m` | voir fichiers | – | hyp. | moyen | mesure | |

## 3. Radars

| N° | Paramètre | Fichier | Valeur actuelle | Unité | Source | Impact | Qui confirme | Nouvelle valeur / source |
|---|---|---|---|---|---|---|---|---|
| H19 | SER d'un conducteur de ligne HT | Classeur « Paramètres » (`SER_ligne`) | 0,1 | m² | hyp., calée sur le radar générique | fort* | constructeur, mesure | |
| H20 | SER arbre et pylône | Classeur « Paramètres » | 4 et 4 | m² | hyp., calée | moyen | constructeur, mesure | |
| H21 | SER drone / oiseau / véhicule | Classeur « Paramètres » | 0,5 / 0,03 / 10 | m² | Drone : cohérent avec Echodyne ; reste : hyp. | moyen | constructeur, mesure | |
| H22 | Portée ∝ SER^(1/4), identique dans tout le champ et de 24 à 77 GHz | `init/radar_catalog_entry.m` | – | – | Équation radar, simplifiée | moyen | constructeur | |
| H23 | SER de la cible des fiches (ARS 548, DRVEGRD / IWR6843 / EchoFlight) | Classeur « Radar » (`SER_cible`) | 10 / 1 / 0,5 | m² | hyp. | fort | constructeur | |
| H24 | DRVEGRD 152 : cadence, portée sur voiture, précisions | Classeur « Radar » | 18 ; 130 ; voir feuille | Hz ; m | hyp. | moyen | constructeur | |
| H25 | IWR6843AOP : cadence, portée, précisions, masse, puissance | Classeur « Radar » | 20 ; 15 ; – ; 0,08 ; 3 | Hz ; m ; – ; kg ; W | hyp. | faible | constructeur | |
| H26 | MR72 : précision azimut / site / vitesse | Classeur « Radar » | 2 / 4 / 0,2 | ° ; ° ; m/s | hyp. | faible | constructeur | |
| H27 | EchoFlight : voit les obstacles fixes ; précision distance / vitesse | Classeur « Radar » | oui ; 0,5 / 0,2 | – ; m ; m/s | hyp. | moyen (R4) | constructeur | |
| H28 | Probabilité de détection proche ; fausses alarmes | Classeur « Radar » (`pd_near`, `far_rate`) | 0,90–0,95 ; 0,5–1 | – ; 1/s | hyp. | moyen | constructeur, mesure | |
| H29 | Latence des capteurs (toutes familles) | Catalogues (`latency`) | 0,005–0,11 | s | hyp. | faible : non utilisée par la chaîne | constructeur | |
| H30 | Facteur de portée dans la fumée dense | `init/radar_catalog_entry.m` (`SMOKE`) | 0,95 | – | hyp. | fort | constructeur, mesure | |
| H31 | Radars génériques (60 GHz, 77 GHz, grand angle) : portées par classe | `init/sensor_catalog.m` | 77 GHz : 200/200/80/120/60/250 | m | hyp. ; sert au calage de H19 à H21 | moyen | constructeur | |

## 4. LiDAR

| N° | Paramètre | Fichier | Valeur actuelle | Unité | Source | Impact | Qui confirme | Nouvelle valeur / source |
|---|---|---|---|---|---|---|---|---|
| H32 | Réflectivité d'un conducteur | `init/lidar_catalog_entry.m` (`RHO`) | 0,10 | – | hyp. | fort* | mesure | |
| H33 | Réflectivité arbre, pylône, oiseau / drone / véhicule | `init/lidar_catalog_entry.m` (`RHO`) | 0,30 / 0,20 / 0,40 | – | hyp. | moyen | mesure | |
| H34 | Divergence du faisceau (0 = rayon idéal) | `init/lidar_catalog_entry.m` (`BEAM_DIV`) | 0 | rad | Non publiée | fort* | constructeur, mesure | |
| H35 | Impacts nécessaires pour détecter | `init/lidar_catalog_entry.m` (`MIN_PTS`) | 2 | – | hyp. | moyen | mesure | |
| H36 | Facteur de portée dans la fumée dense | `init/lidar_catalog_entry.m` (`smoke`) | 0,3 | – | hyp. | fort* | mesure | |
| H37 | Grille de tir : limites en site, cadence, portée min, précision, résolution absentes des fiches | Classeur « LiDAR » (cellules jaunes) | voir feuille | – | hyp. | moyen | constructeur | |
| H38 | Masse et puissance non publiées (M2, MX, EM4, EMX, E2) | `init/make_lidar_rs_catalog.m` (`HYP`) | 0,20–0,93 ; 5–20 | kg ; W | hyp. | moyen (R3) | constructeur | |
| H39 | Fausses alarmes | `init/lidar_catalog_entry.m` (`far_rate`) | 0,2 | 1/s | hyp. | faible | mesure | |
| H40 | LiDAR génériques (Mid-360, Avia) : portées par classe, Avia à 20 Hz | `init/sensor_catalog.m` | voir fichier | m ; Hz | hyp. | faible | constructeur | |
| H41 | Montage des capteurs (toutes familles) : position, site ; aucun masquage par le plateau, les câbles ou les drones | `init/*_catalog_entry.m`, `init/sensor_architecture.m` | frontal −5°, dôme −30°, télé 0° | ° | hyp. | moyen | Safran (Q3) | |

## 5. Caméras et télémètres

| N° | Paramètre | Fichier | Valeur actuelle | Unité | Source | Impact | Qui confirme | Nouvelle valeur / source |
|---|---|---|---|---|---|---|---|---|
| H42 | Pixels sur cible exigés pour un conducteur, et sa taille | Classeur « Paramètres » (ligne) | 1 ; 22 | px ; mm | hyp., calée sur la télé générique | fort* | mesure | |
| H43 | Taille et pixels exigés, autres classes | Classeur « Paramètres » | 0,4–1,5 ; 11–22 | m ; px | hyp., calée | moyen | mesure | |
| H44 | Largeur d'image traitée par le calculateur | Classeur « Paramètres » (`W_traitement`) | 1920 | px | hyp. | moyen | mesure | |
| H45 | Gain de portée d'une thermique, par classe | Classeur « Paramètres » (`Kth`) | 1,5–3,0 | – | hyp., calée | faible | mesure | |
| H46 | Facteur fumée, caméras visibles | Classeur « Caméras » (`smoke`) | 0,15 | – | hyp. | fort* | mesure | |
| H47 | Facteur nuit, caméras visibles | Classeur « Caméras » (`night`) | 0,2 | – | hyp. | moyen | Safran (Q7), mesure | |
| H48 | Facteur fumée, thermiques (1 = insensible) ; Hadron 640R | Classeur « Caméras » (`smoke`) | 1,0 ; 0,6 | – | hyp. | moyen | constructeur, mesure | |
| H49 | Probabilité de détection proche ; fausses alarmes ; erreur de distance (mono / thermique) | Classeur « Caméras » | 0,90–0,95 ; 0,3 ; 15 / 20 | – ; 1/s ; % | hyp. | moyen | mesure | |
| H50 | Stéréo : bruit de disparité ; barre de 50 cm rigide et calibrée (V3) | Classeur « Paramètres » (`Sigma_disparite`) | 0,4 | px | Calée sur Stereolabs | moyen (V3) | mesure | |
| H51 | Cadence retenue des caméras | Classeur « Caméras » (`rate`) | 30 | Hz | hyp. | moyen | mesure | |
| H52 | Masses et puissances non publiées (objectif compris) | Classeur « Caméras » (cellules jaunes) | voir feuille | g ; W | hyp. | faible | constructeur | |
| H53 | Événementielle : facteur de portée, mouvement minimal, cadence (famille écartée le 02/12) | Classeur « Paramètres » et « Caméras » | 1 ; 0,5 ; 200 | – ; °/s ; Hz | hyp. | faible | constructeur | |
| H54 | Télémètres : réflectivités, précision, fumée 0,3 ; divergence SF45/B | Classeur « Paramètres » et « Caméras » | voir feuilles | – | hyp. | faible | constructeur | |
| H55 | Distorsion optique nulle, obturateur, focale, taille de pixel supposés | Classeur « Caméras » | 0 ; voir feuille | – | hyp. | faible | constructeur | |
| H56 | Caméras génériques : portées par classe (télé : 150/200/80/150/80/250) | `init/sensor_catalog.m` | voir valeur | m | hyp. ; sert au calage de H42, H43, H45 | fort | mesure | |

## 6. Localisation du plateau

| N° | Paramètre | Fichier | Valeur actuelle | Unité | Source | Impact | Qui confirme | Nouvelle valeur / source |
|---|---|---|---|---|---|---|---|---|
| H57 | GNSS sans RTK : précision horizontale / verticale / vitesse, cadence | `init/init_sensor_params.m` (`gnss`) | 1,5 / 3,0 / 0,05 ; 10 | m ; m ; m/s ; Hz | Type NEO-M9N | moyen | Safran (Q14), constructeur | |
| H58 | IMU : bruits et biais résiduels | `init/init_sensor_params.m` (`imu`) | voir fichier | – | Type ICM-42688-P ; biais : hyp. | moyen | constructeur | |
| H59 | Magnétomètre : fer dur résiduel ; supposé calibré par le filtre | `init/init_sensor_params.m`, `estimate_platform_pose.m` | 0,5 / −0,3 / 0,4 | µT | hyp. | fort sur le suivi des mobiles | mesure | |
| H60 | Réglage du filtre : bruit GNSS × 3 (position) et × 10 (vitesse) ; erreur initiale 2 m et 10° | `functions/perception/estimate_platform_pose.m` | voir valeur | – | Réglage empirique 26/11 | moyen | équipe | |
| H61 | Lieu (Toulouse) et champ magnétique | `init/init_sensor_params.m` | 43,60° N, 1,44° E ; 47 µT | – | hyp. | faible | Safran | |
| H62 | Kit hérité de S1 (baromètre, ToF, ultrason, caméras, Mid-360) | `init/init_sensor_params.m` | voir fichier | – | hyp. | faible : non utilisé par la chaîne | équipe | |

## 7. Regroupement, suivi et évaluation

| N° | Paramètre | Fichier | Valeur actuelle | Unité | Source | Impact | Qui confirme | Nouvelle valeur / source |
|---|---|---|---|---|---|---|---|---|
| H63 | Regroupement : distance de liaison ; liaison statistique max | `run_tracker.m` (`eps`), `cluster_detections.m` | 2,5 ; 15 | m | hyp. | moyen | équipe | |
| H64 | Pistes : seuils d'association, confirmation, suppression | `functions/perception/run_tracker.m` | 50 / 300 ; 3 sur 5 ; 20 sur 25 | – | hyp. | moyen | équipe | |
| H65 | Accélération non modélisée des obstacles (filtre CV) | `functions/perception/run_tracker.m` | 0,7 | m/s² | hyp. | moyen | équipe | |
| H66 | Tri du sol et de la canopée : 3 m sous l'enveloppe ; rayon de suivi 250 m | `scenarios/run_perception_scenario.m` | 3 ; 250 | m | hyp. | fort en forêt (fausses pistes) | équipe | |
| H67 | Étendue d'un objet ajoutée à l'incertitude ; plancher de fusion | `platform_sensor_detections.m`, `cluster_detections.m` | 0,3 ; 0,5 | m | hyp. | faible | équipe | |
| H68 | Métriques : distance piste–objet, coupure GOSPA | `evaluation/perception_metrics.m` | 15 ; 10 | m | hyp. | faible | équipe | |
| H69 | Période de fusion en mode décentralisé (option) | `functions/perception/run_tracker.m` (`fuse_dt`) | 0,2 | s | hyp. | faible | Safran (Q5, Q6) | |

## 8. Calculateur

| N° | Paramètre | Fichier | Valeur actuelle | Unité | Source | Impact | Qui confirme | Nouvelle valeur / source |
|---|---|---|---|---|---|---|---|---|
| H70 | Règle de choix automatique du calculateur | `init/choisir_calculateur.m` (`sensor_architecture`, `sl_bilan`) | Orin Nano jusqu'à 1,5 Mpts/s de LiDAR et 4 caméras ; AGX Orin au-delà (signalé, Q20) ; Orin NX jamais (règle « historique » en option) | – | hyp. (classification des seules zones désignées par le LiDAR) ; corrigé 16/12 | fort | mesure (P4), Safran (Q20) | |
| H71 | Masse et puissance : Orin Nano / NX / AGX | `init/sensor_catalog.m` | 0,18 ; 12 / 0,25 ; 20 / 0,65 ; 40 | kg ; W | Ordres de grandeur fiches | moyen | constructeur | |
| H72 | Calculateur des architectures | `init/sensor_architecture.m` (`choisir_calculateur`) | règle H70 ; ancien choix gardé dans `A.computer_ancien` | – | corrigé 16/12 (Orin NX écarté) | fort | mesure (P4) | |
| H73 | Débit de points du MX, estimé depuis sa grille | `simulink/sl_bilan.m` | calculé | pts/s | hyp. | faible | constructeur | |

## 9. Vitesse maximale sûre

| N° | Paramètre | Fichier | Valeur actuelle | Unité | Source | Impact | Qui confirme | Nouvelle valeur / source |
|---|---|---|---|---|---|---|---|---|
| H74 | Décélération de l'essaim avec la charge | `init/exigences.m` (`decel`) ; `simulink/sl_bilan.m`, `SL_VitesseMax` ; classeur « Paramètres » (ancienne valeur 1,5) | 3,47 | m/s² | **Novalta 08/12** : arrêt en 4 s depuis 50 km/h | fort* | – | |
| H75 | Délai identification → freinage et latence de traitement | `init/exigences.m` (`latence`, `t_reaction`) ; `sl_bilan`, `SL_VitesseMax` | 0,2 + 0 | s | hyp. (2 trames à 10 Hz ; Q28 : 1 s avant freinage ?) | moyen* | Safran (Q28), mesure | |
| H76 | Volume protégé : rayon, haut, bas | `init/exigences.m` (`R_vol`, `H_vol`) ; `collision_envelope`, `sl_bilan`, `sl_schema_champs` ; classeur (ancienne valeur 18 m) | 10 ; +7,5 ; −7,5 | m | **Novalta 08/12** (cylindre R 10 m, H 15 m, charge au centre) | moyen* | Safran (Q27 : 10 ou 13 m) | |
| H77 | Rafraîchissement exigé (fonction complète, par obstacle suivi) | `init/exigences.m` (`f_min`, `f_cible`) ; `sl_bilan`, `sensor_budget`, `perception_metrics` | 5 (cible 10) | Hz | **Novalta 08/12** | faible* | – | |
| H78 | Classes retenues : arbre, pylône, ligne, drone (ni oiseau ni véhicule) | `simulink/sl_bilan.m` (`classes`) | 4 classes | – | hyp. | moyen | Safran | |
| H79 | L'essaim s'arrête devant l'obstacle, il ne le contourne pas | `simulink/sl_bilan.m` | – | – | hyp. | moyen | Safran | |

## 10. Budget et exigences

| N° | Paramètre | Fichier | Valeur actuelle | Unité | Source | Impact | Qui confirme | Nouvelle valeur / source |
|---|---|---|---|---|---|---|---|---|
| H80 | Fixations, câbles, conversion d'énergie | `evaluation/sensor_budget.m`, `simulink/sl_bilan.m` | +20 | % (masse et puissance) | hyp. | moyen | Safran (Q4), mesure | |
| H81 | Batterie dédiée : énergie massique, durée ; IMU + GNSS | `init/exigences.m` ; `evaluation/sensor_budget.m` | 200 ; 1 ; 0,05 kg et 1 W | Wh/kg ; h | hyp. | moyen (plafond 5 kg) | Safran (Q4) | |
| H82 | Prix estimés (Helios 32, EchoFlight, Boson 18°, stéréo maison, radar coin, télé générique…) | Classeur (cellules jaunes des prix) | voir feuilles | € HT | Estimation | moyen | constructeur | |
| H83 | Prix manquants (E2, DRVEGRD 152 et 169) | Classeur | – | € HT | Non publié | faible | constructeur | |
| H84 | Taux de change et TVA | Classeur « Paramètres », `init/sensor_catalog.m` | 1,14 $ ; 0,87 £ ; 20 % | pour 1 € | Indicatif nov. 2026 | faible | équipe | |
| H85 | Exigences : identification, axe, fréquence, préavis | `init/exigences.m` ; `sensor_budget`, `perception_metrics`, `lidar_benchmark` | 40 (30 du bord) / 50 ; 5–10 ; 2,2 | m ; Hz ; s | **Novalta 08/12** (anciennes valeurs 30 / 100 m, 20 Hz : `EXIG.ancien`) | fort | Safran (Q25) | |
| H86 | Cibles de comparaison des LiDAR (piéton, voiture, distances) | Classeur « Paramètres » | voir feuille | m | hyp. | faible | équipe | |

## Sensibilité

Vitesse max sûre recalculée avec `sl_bilan` en changeant **une seule** valeur, sur une copie temporaire du code. Les valeurs testées servent à mesurer l'effet : ce ne sont pas des propositions.

| Changement | V1 (Airy + télé) | C_ARS548 | ARS 548 seul | R3 |
|---|---|---|---|---|
| **Valeurs actuelles** | **52,3 km/h** | **49,6 km/h** | **49,6 km/h** | **78,9 km/h** |
| Conducteur : 2 px exigés au lieu de 1 (H42) | **16,9** | 49,6 | 49,6 | 78,9 |
| SER de la ligne 0,01 m² au lieu de 0,1 (H19) | 52,3 | 44,0 | **31,9** | 78,9 |
| Réflectivité du conducteur 0,05 au lieu de 0,10 (H32) | 52,3 | 49,6 | 49,6 | **64,1** |
| Décélération 1,0 m/s² au lieu de 1,5 (H74) | 43,5 | 41,2 | 41,2 | 65,2 |
| Décélération 2,0 m/s² au lieu de 1,5 (H74) | 59,6 | 56,4 | 56,4 | 90,2 |
| Réaction 2 s au lieu de 1 (H75) | 47,7 | 45,0 | 45,0 | 74,0 |
| Rayon de l'enveloppe 13 m au lieu de 18 (H76) | 54,0 | 51,3 | 51,3 | 80,0 |
| Rafraîchissement 20 Hz au lieu de 10 (H77) | 52,3 | 49,6 | 49,6 | 78,9 |

La ligne électrique est la classe limitante dans tous les cas. Pour V1 avec 2 px, la télé ne verrait le fil que vers 52 m. À cette distance, son champ vertical ne couvre plus toute l'enveloppe : il ne reste que les 30 m de l'Airy.

`sl_bilan` ne tient pas compte de la fumée. Résultats existants :

- **Fumée 0,7** (H13, H46) : V1 passe de 61 à 31 km/h, C_ARS548 de 57 à 56 km/h (`docs/cameras_reelles.md`).
- **Divergence de 1 mrad** (H34) : le M1 Plus voit la ligne à 98 m au lieu de 179 m (`docs/lidar_robosense.md`).

### Les 5 plus sensibles

1. **H42** : pixels exigés pour voir un conducteur à la caméra.
2. **H19** : SER d'un conducteur de ligne HT.
3. **H46, H36, H13** : effet de la fumée sur les caméras et les LiDAR, décisif pour le cas incendie.
4. **H74** : décélération de l'essaim avec la charge.
5. **H34, H32** : divergence du faisceau LiDAR et réflectivité du conducteur.

## Incohérences relevées (non corrigées)

1. **Diamètre d'un conducteur** : 30 mm dans `init_world`, 25 mm dans `scene_btp`, 22 mm dans le classeur.
2. ~~**Rafraîchissement exigé** : 10 Hz dans `sl_bilan`, 20 Hz dans `sensor_budget`.~~ Corrigé 16/12 : 5 Hz (cible 10 Hz) partout, depuis `init/exigences.m`.
3. ~~**Orin NX** : écarté le 02/12, mais toujours choisi par `sl_bilan` et `sensor_architecture`.~~ Corrigé 16/12 : `init/choisir_calculateur.m`.
4. **Priorité à la fumée** : `docs/cameras_reelles.md` la dit non prioritaire ; le cas de référence est l'incendie.
5. **Valeurs recopiées à plusieurs endroits**, à changer ensemble : réflectivités (`lidar_catalog_entry`, classeur), taux de change (`sensor_catalog`, classeur). Depuis le 16/12, vitesse, volume, décélération, réaction et fréquence viennent de `init/exigences.m` ; il reste à mettre à jour le classeur « Paramètres » (18 m, 1,5 m/s², 1 s) et les blocs déjà posés dans `simulink/perception_charge_lib.slx` (valeurs enregistrées), après avoir prévenu l'autre membre.

## Questions client

Déjà posées (`suivi/03_QUESTIONS_CLIENT.md`, PR #1) : voir les renvois Q3 à Q16 du tableau. Nouvelles questions, à ajouter à ce fichier :

- **[QUESTION CLIENT À LOGGER] À quelle vitesse l'essaim chargé peut-il freiner ?** (H74, H75, H79)
  A : Safran fournit un ordre de grandeur. B : nous gardons 1,5 m/s² et donnons les résultats pour plusieurs valeurs.
- **[QUESTION CLIENT À LOGGER] Dans quelle fumée l'essaim doit-il voler ?** (H12, H13)
  A : près du panache, avec une visibilité typique donnée par Safran. B : panache contourné, fumée légère seulement.
- **[QUESTION CLIENT À LOGGER] L'Orin NX étant écarté, un calculateur plus puissant (AGX Orin) l'est-il aussi ?** (H70, H72)
  A : oui, tout doit tenir sur une carte de type Orin Nano ou Qualcomm. B : non, acceptable si le budget le permet.

## Identification (classement des obstacles, docs\identification.md)

1. **H87** : pixels sur la taille caractéristique pour une qualité de 0,9 : 20 px (`P.N_ident`). Qualité σ(n) = 1 − exp(−ln10 (n/N)²). Tailles caractéristiques du catalogue : arbre 0,5 m, pylône 0,6 m, drone 0,5 m, oiseau 0,4 m, véhicule 1,5 m, ligne 0,022 m (`init/identification_params.m`, `init/sensor_catalog*.m`).
2. **H88** : seuil d'identité, probabilité a posteriori de la bonne classe : 0,9 (`P.p_seuil`).
3. **H89** : rattachement d'une piste au groupe de détections le plus proche : 5 m (`P.gate`), méthode « a posteriori » seulement (option depuis 16/12). Sensibilité : 1 à 5 m, sans effet sur les fausses identités (voir docs\identification.md).
4. **H90** : seuls les capteurs monoscopiques et stéréo de jour classent. LiDAR, radar, télémètre, thermique, événementiel et ToF ne classent pas.
5. **H91** : une mauvaise étiquette est tirée uniformément parmi les K−1 autres classes ; prior uniforme ; observations indépendantes d'un pas à l'autre (optimiste : corrélation non modélisée).
6. **H92** : rattachement d'une étiquette de caméra mono à un objet mesuré en distance : rayon de visée à moins de 2 m + 0,02 × distance de l'objet (`run_tracker`, `cam_gate`) ; premier objet sur le rayon (masquage).
7. **H93** : matrice de confusion d'une détection : q(n) sur la diagonale, (1 − q)/(K − 1) ailleurs (fusion de classe Bayes de `trackerGNN`, poids de la classe 0,7 par défaut toolbox).
8. **H94** : identification d'une ligne HT = identification d'un de ses deux pylônes (Novalta : câbles déduits des pylônes) ; distance comptée jusqu'au conducteur.
9. **H95** : scénario unique (Novalta 16/12, géométrie [ML], `docs/scenario_unique.md`) + un grand arbre de 46 m en lisière sur la route (ajout [RK], seule menace « arbre » : les autres arbres sont sous la tranche de vol) (`scenario_config('SU')`).
10. **H96** : objectifs M12 5 mm / 6 mm sur les OV9782 du kit Arducam B0331 ; champ calculé pour un capteur 3,84 × 2,40 mm sans distorsion (`sensor_catalog_camera_kits`, `docs/kit_arducam.md`).
11. **H97** : kit Arducam : 0,06 kg et 0,7 W par caméra (carte Camarray comprise), ~300 $ le kit + 15 € par objectif ; détection, bruit, latence = RPi GS.
12. **H98** : calculateur Raspberry Pi 5 8 Go + AI HAT+ 26 TOPS : 0,10 kg, 10 W, 190 $ ; suffisant si ≤ 1,5 Mpts/s LiDAR et ≤ 4 caméras (`choisir_calculateur(A,'pi5')`), à mesurer.
