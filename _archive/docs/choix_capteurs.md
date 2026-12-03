# Choix des capteurs : configuration retenue et justification

> **Historique (avant le 26/11/2026).** Ce document décrit l'étude faite avec les capteurs montés sur les drones en orbite. Depuis le 26/11/2026, les capteurs sont sur le plateau fixe (la charge) et la dynamique des drones n'est plus simulée : voir `plateau_capteurs.md`. Le catalogue capteurs, le modèle de détection et les algorithmes de suivi restent valables ; les chiffres de couverture, de revisite et de budget par drone ne le sont plus. Résultats archivés dans `evaluation\archive_capteurs_drones\`.

Statut : avant-projet. Les capteurs sont des modèles plausibles tirés de fiches publiques (`init\sensor_catalog.m`), pas encore les références Safran.
Les chiffres viennent du simulateur interne :
- (M) : mesuré dans le simulateur ;
- (R) : raisonné, non simulé.

Pour reproduire :

```matlab
startup_sim
run_mc_campaign('capteurs')   % à relancer jusqu'à « RESTANT 0 » (tranches de 4 min)
mc_summary('capteurs')        % tableau, evaluation\mc\capteurs_synthese.csv, figure
```

Figures :
- `evaluation\figures\mc_capteurs.png` : variantes de C, Monte-Carlo ;
- `evaluation\figures\campagne_perception.png` : architectures A/B/C/D, un tirage ;
- `evaluation\figures\S2_pylone_fumee07_archC_*.png` et `S3_intrus_archB_*.png` : scènes.

## 1. Exigences et lien avec la soutenance 1

| Exigence | Valeur | Origine |
|---|---|---|
| Portée de détection | ≥ 30 m, cible 100 m, au-delà inutile | client |
| Fréquence de mise à jour | 20 à 50 Hz | client |
| Temps d'alerte à 13,9 m/s | ≥ 2,2 s (30 m), cible 7,2 s (100 m) | déduit |
| Capteurs | environ 3 par drone, secteurs directionnels acceptés | client |
| Obstacles | statiques, et mobiles plus lents que l'essaim | client |
| Environnements | forêt, montagne, mer ; fumée (incendie), nuit | client |
| Masse / consommation | à prendre en compte (pas de budget donné) | client |

Les **familles de capteurs** présentées en soutenance 1 sont toutes représentées dans le simulateur :
- actifs à mesure de distance : radar 60 / 77 GHz, LiDAR ;
- passifs : caméra visible (téléobjectif, stéréo), thermique, événementielle.

Le choix suit l'**architecture « deux vitesses »** :
- une **boucle rapide** longue portée (20 Hz : détection, suivi, alerte), portée par les capteurs des drones, qui fait l'objet de ce document ;
- une **boucle lente** de cartographie (dépose, carte d'élévation), qui peut s'appuyer sur la charge instrumentée (§ 4).

## 2. Étape 1 : quatre familles d'architectures (1 tirage par cas, M)

| Arch. | Par drone | kg / W par drone | Ligne HT (clair / fumée / nuit) | Drone intrus | Oiseaux (pire) | Fantômes |
|---|---|---|---|---|---|---|
| A | stéréo + thermique + radar 60 GHz | 0,73 / 34 | 32 / 29 / 32 m | 96 m | 55 m | faible |
| B | LiDAR Avia + stéréo + radar 60 GHz | 1,30 / 43 | 75 / 38 / 72 m | 123 m | 59 m | faible |
| **C** | **radar 77 GHz + caméra télé + thermique** | **1,36 / 52** | **106 / 104 / 95 m** | **189 m** | **85 m** | **faible** |
| D | LiDAR Avia + radar 77 GHz + caméra événementielle | 1,87 / 61 | 100 / 94 / 94 m | 154 m | 71 m | élevé (8 à 10 pistes) |

**A et B sont éliminées** : elles voient la ligne HT trop tard (≤ 75 m) et s'effondrent dans la fumée (≤ 40 m), alors que la mission vise la lutte contre l'incendie.

**D est écartée.** Elle n'apporte rien de plus que C, coûte +0,5 kg et +9 W par drone, et produit 8 à 10 pistes fantômes : la caméra événementielle ne mesure pas la distance.

## 3. Étape 2 : variantes de C (Monte-Carlo, 6 tirages par cas, M)

Chaque tirage fixe deux graines :
- le bruit des capteurs (`seed`) ;
- la géométrie de la scène (`scene`) : cap d'arrivée de l'intrus à ±60° en S3, vol d'oiseaux en S3b.

Les tableaux donnent la moyenne ± l'écart-type.

| Variante | Ce qui change | kg / W par drone |
|---|---|---|
| **C** | radar 77 GHz 100° + télé 30° + thermique 50°, axés vers l'avant | 1,36 / 52 |
| C_LARGE | radar « coin » 150° (portée −40 %) à la place du radar 100° | 0,94 / 38 |
| C4_EXT | C + 4e capteur : radar grand angle tourné vers l'extérieur de l'orbite | 1,78 / 62 |
| C4_2R | C + 2e radar 77 GHz longue portée décalé de 60° | 2,20 / 76 |
| C_R20 | C, mais conception R 20 m / 15 kW au lieu de R 10 m / 20 kW | 1,36 / 52 |
| C_CHARGE | C + charge instrumentée (LiDAR Mid-360, IMU, GNSS, ToF, sonar) | 1,36 / 52 + 0,87 kg / 14,5 W sur la charge |

**Distance de 1re détection** (médiane des menaces) :

| Variante | S2 ligne HT | S2 fumée 0,7 | S3 intrus | S3b oiseaux |
|---|---|---|---|---|
| C | 105 ± 3 m | 100 ± 2 m | 182 ± 20 m | 98 ± 4 m |
| C_LARGE | 100 ± 3 m | **67 ± 4 m** | 178 ± 19 m | 97 ± 3 m |
| C4_EXT | 103 ± 2 m | 101 ± 3 m | 179 ± 18 m | 99 ± 2 m |
| C4_2R | 110 ± 1 m | 105 ± 4 m | 178 ± 19 m | 98 ± 3 m |
| C_R20 | 113 ± 3 m | 110 ± 2 m | 180 ± 18 m | 100 ± 2 m |
| C_CHARGE | 105 ± 3 m | 100 ± 2 m | 182 ± 20 m | 98 ± 4 m |

**Temps d'alerte de la pire menace** (niveau ≥ 1) et part des menaces alertées ≥ 2,2 s :

| Variante | S2 ligne HT | S2 fumée | S3 intrus | S3b oiseaux |
|---|---|---|---|---|
| C | 4,6 ± 0,4 s (100 %) | 3,9 ± 0,4 s (100 %) | 6,7 ± 0,7 s (100 %) | 2,2 ± 0,2 s (92 %) |
| C_LARGE | 3,5 ± 0,5 s (100 %) | **1,9 ± 0,5 s (61 %)** | 7,6 ± 3,0 s (100 %) | 1,9 ± 0,4 s (90 %) |
| C4_EXT | 4,2 ± 0,7 s (100 %) | 4,2 ± 0,4 s (100 %) | 7,1 ± 1,2 s (100 %) | 2,2 ± 0,2 s (96 %) |
| C4_2R | 4,2 ± 1,0 s (100 %) | 3,8 ± 0,6 s (100 %) | 6,9 ± 0,4 s (100 %) | 2,3 ± 0,3 s (96 %) |
| C_R20 | **0 s (69 %)** | **0 s (67 %)** | 7,5 ± 2,1 s (100 %) | 2,1 ± 0,2 s (85 %) |
| C_CHARGE | identique à C | identique à C | identique à C | identique à C |

**Fréquence effective par objet**, c'est-à-dire la part des pas de 50 ms où l'objet est vu :

| Variante | S2 ligne HT | S2 fumée | S3 intrus | S3b oiseaux |
|---|---|---|---|---|
| C | 10,1 ± 0,8 Hz | 12,8 ± 0,7 Hz | 14,9 ± 1,6 Hz | 14,1 ± 0,6 Hz |
| C_LARGE | 11,0 Hz | 15,2 Hz | 12,6 Hz | 12,3 Hz |
| C4_EXT | **15,0 ± 0,5 Hz** | 15,4 Hz | 15,2 Hz | 14,1 Hz |
| C4_2R | **16,8 ± 0,4 Hz** | **17,3 Hz** | **16,5 Hz** | **15,4 Hz** |
| C_R20 | 10,1 Hz | 11,6 Hz | 15,0 Hz | 13,4 Hz |

Pistes fantômes en alerte, S2 en air clair : 5 à 8 pour toutes les variantes, contre 0 à 2 ailleurs. Il s'agit très probablement d'arbres et du pylône mal placés en distance par la caméra mono (erreur de 15 à 25 %), donc à plus de 15 m de l'objet vrai. Cette origine reste à confirmer.

### Lecture

1. **Le radar 77 GHz longue portée est indispensable.**
   - Avec le radar grand angle (C_LARGE), la ligne HT n'est plus vue qu'à 67 m dans la fumée.
   - Il n'y a alors plus que 1,9 s d'alerte : sous l'exigence de 2,2 s pour 39 % des menaces.
   - Le gain de 0,4 kg et 14 W par drone ne compense pas cette perte.
2. **Un 4e capteur augmente la fréquence, pas l'alerte.**
   - C4_EXT et C4_2R font passer la fréquence sur la ligne HT de 10 à 15–17 Hz (+50 à +65 %).
   - Le temps d'alerte, lui, ne change pas : il est fixé par la portée du radar sur les câbles, pas par la couverture.
   - Aucune variante n'atteint 20 Hz par objet. Il faudrait une couverture continue et redondante de chaque direction.
3. **R 20 m dégrade la perception.**
   - L'enveloppe de l'essaim passe d'un rayon de 18 m à 27 m (R + demi-envergure + 5 m de marge).
   - Des conducteurs d'une seconde portée et un pylône deviennent alors des menaces : ils frôlent le bord de l'enveloppe.
   - Le CPA de ces conducteurs reste trop proche de la marge : l'un d'eux n'est jamais alerté (31 % des menaces sans alerte suffisante).
   - L'orbite plus large décale les capteurs vers l'extérieur et gagne 5 à 10 m de détection, mais cela ne compense pas.
4. **La charge instrumentée n'apporte rien en croisière.**
   - Son LiDAR porte à environ 40 m : les résultats sont identiques à C.
   - Elle sert à la dépose : carte d'élévation à 0,3 m RMSE avec une pose vraie, 1,4 m avec une pose estimée (S1).

## 4. Configuration retenue

**Par drone : architecture C, soit radar imageur 77 GHz (100°, longue portée), caméra visible téléobjectif (30°) et caméra thermique (50°), axés vers l'avant, plus un calculateur Orin NX.**
Cela représente **1,36 kg et 52 W par drone**, soit 5,4 kg et 209 W pour l'essaim N4. C'est 2,7 % de la masse d'un drone et 0,26 % de sa puissance propulsive.

**Conception de l'orbite : R 10 m / 20 kW** (préréglage par défaut). Elle est préférée à R 20 m pour la perception.

Pourquoi ce choix :

| Critère | C (M sauf mention) |
|---|---|
| Portée ligne HT (cas le plus dangereux pour une charge suspendue) | 105 m en air clair, 100 m dans la fumée : seule configuration à 3 capteurs au-delà de 100 m en fumée |
| Exigence 30 m / 2,2 s | respectée sur 100 % des menaces S2 / S3, 92 % en S3b (oiseaux) |
| Robustesse incendie / nuit | radar quasi insensible à la fumée et à la nuit ; la thermique voit de nuit et à travers la fumée légère |
| Redondance (R) | trois principes physiques indépendants : ondes millimétriques (distance + vitesse Doppler), visible (résolution angulaire, classification), infrarouge |
| Qualité de prédiction | prédiction à 3 s de 8,8 ± 1,4 m sur l'intrus, grâce au Doppler |
| Fausses pistes | 0 à 0,7 alerte fantôme hors forêt |
| Coût | 1,36 kg / 52 W par drone : le budget ne discrimine pas les architectures |
| Consigne « environ 3 capteurs » | respectée |

**Options** à activer selon les réponses de Safran :
- **C4_EXT** (+0,42 kg, +10 W par drone) si l'exigence « 20 Hz » s'entend **par objet**. C'est le meilleur gain de fréquence par watt : de 10 à 15 Hz sur la ligne HT.
- **C4_2R** (+0,84 kg, +24 W par drone) pour aller à 17 Hz et gagner 5 m de portée.
- **Charge instrumentée** (+0,87 kg, +14,5 W) pour la **phase de dépose** seulement : boucle lente, cartographie.

## 5. Limites

- **7,2 s d'alerte non atteint** sur la ligne HT (4 à 5 s) ni sur les oiseaux (2,2 s). Il faudrait voir les câbles à environ 120 m.
  Pistes :
  - radar à plus haute résolution ;
  - caméra à plus longue focale ;
  - réduire la vitesse de l'essaim dans les zones à lignes ou à oiseaux.
- **20 Hz par objet non atteint** : 10 à 17 Hz selon la variante. Les secteurs avant ne voient chaque direction qu'une partie de chaque tour d'orbite.
- Modèle de détection au niveau de l'objet :
  - portées et Pd par classe supposées ;
  - pas de masquage d'un obstacle par un autre ;
  - câbles droits, sans flèche.
- Statistique modeste : 6 tirages par cas. Les écarts inférieurs à environ 1 écart-type ne sont pas significatifs, par exemple le temps d'alerte de C4_EXT contre C.
- Fusion supposée centralisée et idéale : pas de biais d'étalonnage entre drones, pas de latence radio. Voir `choix_algorithmes.md`.

## 6. Hypothèses à confirmer avec Safran

1. « 20 Hz » : par capteur ou par objet suivi ? C'est ce qui décide entre C et C4_EXT.
2. Références réelles des capteurs, et surtout la **portée de détection des lignes électriques par le radar 77 GHz**. L'hypothèse actuelle est de 80 m (diffusion de Bragg) ; tout le choix en dépend.
3. Budgets de masse et de puissance par drone, et calculateur cible.
4. Pondération des critères : portée, robustesse, masse, coût, certifiabilité.
5. Vitesse admissible en zone à risque (oiseaux, lignes) si le temps d'alerte reste < 7 s.
6. Choix R 10 m / R 20 m côté dynamique : la perception préfère R 10 m, mais la dynamique est plus tendue à 10 m (accélération centripète de 10 à 15 g, voir `modele.md`).
