# Choix des algorithmes : chaîne retenue et justification

> **Historique (avant le 26/11/2026).** Ce document décrit l'étude faite avec les capteurs montés sur les drones en orbite. Depuis le 26/11/2026, les capteurs sont sur le plateau fixe (la charge) et la dynamique des drones n'est plus simulée : voir `plateau_capteurs.md`. Le catalogue capteurs, le modèle de détection et les algorithmes de suivi restent valables ; les chiffres de couverture, de revisite et de budget par drone ne le sont plus. Résultats archivés dans `evaluation\archive_capteurs_drones\`.

Statut : avant-projet. Toutes les comparaisons utilisent l'architecture capteurs C (`choix_capteurs.md`).
Les chiffres viennent du simulateur interne :
- (M) : mesuré ;
- (R) : raisonné, non simulé.

Pour reproduire :

```matlab
startup_sim
run_mc_campaign('algos')   % à relancer jusqu'à « RESTANT 0 »
mc_summary('algos')        % tableau, evaluation\mc\algos_synthese.csv, figure
```

Figure : `evaluation\figures\mc_algos.png`.

## 1. Protocole

**Scénarios**
- **S3** : drone intrus, montagne. Cap d'arrivée tiré à ±60°, plus un drone en attente.
- **S3b** : 8 goélands, mer. Trajectoires tirées.
- **S2** : ligne HT et pylône, forêt. Scène dense en fausses détections : arbres, canopée.

**Tirages.** 8 tirages par cas sur S3 et S3b, 4 sur S2, avec des graines fixées. Les mêmes détections sont rejouées pour chaque algorithme : la comparaison est appariée.

**Métriques** (`perception_metrics`)
- La vérité d'une piste est l'objet le plus proche à moins de 15 m. Cette association est **géométrique**, donc indépendante de l'algorithme.
- **RMS de suivi** et **erreur de prédiction à 1 s et 3 s** sur les objets mobiles.
- **GOSPA** (p = 2, c = 10 m) sur les mobiles à moins de 100 m. Ce nombre unique pénalise à la fois l'erreur, les objets manqués et les fausses pistes.
- **Fausses pistes** : pistes confirmées jamais associées à un objet réel.
- **Ruptures** : un objet mobile suivi par plusieurs pistes successives.
- **Temps d'alerte**, comme pour les capteurs.
- **Calcul par pas de 50 ms**, mesuré dans MATLAB : objets System, non compilé. Seules les valeurs **relatives** comptent ; en C++ embarqué, l'ordre de grandeur serait 10 à 100 fois plus faible (R).

## 2. Résultats (moyenne ± écart-type, M)

| Cas | Variante | RMS [m] | Préd. 1 s / 3 s [m] | GOSPA [m] | Fausses pistes | Ruptures | Alerte pire menace [s] | Calcul [ms/pas] |
|---|---|---|---|---|---|---|---|---|
| S3 intrus | GNN + CV | 2,7 ± 0,5 | 4,8 / 11,8 | 6,3 | 0,5 | 3,9 | 6,7 | 14 |
| | **GNN + IMM** | 2,4 ± 0,5 | 4,1 / 9,6 | 6,2 | 0,5 | 3,5 | 6,6 | 54 |
| | JPDA + IMM | **1,9 ± 0,8** | **3,3 / 8,3** | **6,0** | **0,1** | **1,9** | 6,5 | 56 |
| S3b oiseaux | GNN + CV | 2,1 ± 0,4 | 5,2 / 13,2 | 7,7 | 0,5 | 7,5 | 2,1 | 12 |
| | **GNN + IMM** | **1,5 ± 0,3** | **4,1 / 13,1** | **7,0** | 0,6 | **4,8** | 2,2 | 50 |
| | JPDA + IMM | 1,7 ± 0,4 | 5,9 / 17,8 (± 8) | 7,2 | **0,3** | 6,9 | 2,3 | 53 |
| S2 forêt | GNN + CV | – | – | 5,5 | 8,0 | 0 | 4,7 | **42** |
| | GNN + IMM | – | – | 5,2 | 6,8 | 0 | 4,5 | 191 |
| | JPDA + IMM | – | – | **4,6** | **0,8** | 0 | 4,5 | 215 |

En S2, il n'y a pas de menace mobile : RMS et prédiction sont sans objet.

**Fusion centralisée ou décentralisée** (3 tirages, même fenêtre autour des menaces, GNN + IMM)

| Cas | Fusion | RMS [m] | Préd. 3 s [m] | GOSPA [m] | Ruptures | Alerte [s] | Calcul [ms/pas] |
|---|---|---|---|---|---|---|---|
| S3 | **centralisée** (détections de l'essaim → 1 pisteur) | **2,6** | **10,6** | **7,3** | 3,0 | 6,5 | **73** |
| S3 | décentralisée (1 pisteur par drone + `trackFuser`) | 3,8 | 15,0 | 8,7 | 2,3 | 6,6 | 262 |
| S3b | **centralisée** | **1,6** | **12,5** | **10,6** | 4,7 | 1,8 | **91** |
| S3b | décentralisée | 4,3 | 16,5 | 12,4 | 4,7 | 1,5 | 315 |

La fusion de pistes se fait à 5 Hz, la cadence plausible d'une liaison radio, par **intersection de covariances**. La variante « covariances croisées » faisait se créer une nouvelle piste fusionnée à chaque passage de secteur.

## 3. Choix par brique

### 3.1 Fusion entre drones : **centralisée au niveau des détections**

Pipeline : regroupement euclidien + test χ² (15 m), puis fusion par moyenne pondérée par l'information.

- **Pourquoi.** Elle est meilleure sur tous les indicateurs (M) : RMS −30 à −60 %, prédiction à 3 s −25 à −30 %, GOSPA −15 %, calcul ÷ 3,5.
  - Chaque drone ne voit un objet qu'une partie du temps, son secteur tournant avec l'orbite. Un pisteur local voit donc ses pistes s'interrompre.
  - La fusion des détections de l'essaim donne à un pisteur unique toutes les mesures.
- **Rôle du décentralisé.** On le garde comme **mode dégradé** en cas de perte de la liaison radio : chaque drone conserve un pisteur local (R). Il fournit alors des alertes encore proches (6,6 s contre 6,5 s en S3).
- **Limites.** On suppose une liaison radio parfaite (débit, latence, synchronisation) et pas de biais d'étalonnage entre drones. C'est à simuler ensuite.

### 3.2 Association : **GNN** retenu, **JPDA** en option

- **Gains de JPDA** (M) :
  - S3 : RMS −20 %, ruptures de piste −45 % ;
  - S2 : fausses pistes confirmées 6,8 → 0,8 ;
  - surcoût limité à +3 à +13 % de calcul.
- **Pourquoi GNN pour la v1.**
  1. Le **temps d'alerte**, l'indicateur de sécurité, est identique à ±0,2 s pour tous les algorithmes. Ce sont les capteurs qui limitent, pas l'association.
  2. JPDA n'est pas meilleur sur les oiseaux, le cas dense. Sa prédiction à 3 s est plus mauvaise et plus dispersée (17,8 ± 8 m contre 13,1 m), et il produit plus d'alertes fantômes (1,5 contre 0,9).
  3. GNN est **déterministe**, à **coût borné et prévisible** : une affectation par pas. JPDA énumère des hypothèses jointes dont le nombre croît avec la densité.
- **Lien avec la soutenance 1** (architecture **Simplex**, certifiabilité) :
  - GNN + filtres de Kalman + CPA/TTC forment le **canal sûr**, simple et à calcul borné ;
  - JPDA, et plus tard une détection par apprentissage, peuvent former le **canal haute performance** surveillé par ce canal sûr.
- **Alternatives non retenues** (R) :
  - MHT : coût encore supérieur ;
  - filtres PHD / GM-PHD : pas d'identité de piste.

### 3.3 Filtre : **IMM (CV / CA / virage) pour les mobiles**, **CV pour les objets statiques**

- **Gains de l'IMM** par rapport au CV seul (M) :
  - RMS −10 % (intrus) et −30 % (oiseaux) ;
  - prédiction à 1 s −15 à −20 % ;
  - ruptures de piste −40 % sur les oiseaux, qui manœuvrent.
- **Pas de gain sur les obstacles statiques** (forêt, GOSPA 5,2 contre 5,5), pour un coût × 4,5.
- **Proposition** : CV pour les pistes classées statiques ou lentes (< 1,5 m/s), IMM pour les autres (R : à implémenter). Elle garde le gain sur les mobiles et le coût du CV sur la majorité des pistes, qui sont les arbres, pylônes et lignes.
- **Non retenus** (R) : UKF et filtre particulaire. Les mesures sont déjà converties en positions, la non-linéarité est faible, et le coût serait non borné pour le particulaire.

### 3.4 Prédiction et risque : **CPA / TTC par rapport à l'enveloppe de l'essaim**, conservés

L'enveloppe est un cylindre de rayon R + demi-envergure + 5 m, qui contient les drones, les câbles et la charge.

- **Pourquoi** :
  - les seuils sont reliés directement aux exigences : 7,2 s (100 m), 4 s, 2,2 s (30 m) ;
  - l'enveloppe protège **la charge et les câbles**, pas seulement les drones ;
  - le calcul est analytique, en O(nombre de pistes), donc compatible avec le canal sûr de Simplex.
- **Mesures** (M) :
  - 100 % des menaces S2 / S3 alertées à plus de 2,2 s, 92 % en S3b ;
  - le seuil « objet immobile si v < 1,5 m/s » supprime les fausses routes de collision dues au bruit de vitesse sur les obstacles fixes.
- **Limite** : extrapolation à vitesse constante. Pour les oiseaux, l'erreur à 3 s atteint 13 m.
- **Non retenus** (R) :
  - distance seule : elle ignore la vitesse de rapprochement ;
  - champs de potentiel : ils relèvent de l'évitement, hors périmètre ;
  - prédiction par intention ou apprentissage : sans objet pour des obstacles plus lents que l'essaim.

### 3.5 Localisation : **EKF INS + GNSS** par drone, VIO / LIO en option (R, en partie M)

| Besoin | Proposition | Pourquoi |
|---|---|---|
| Pose de chaque drone (boucle rapide) | EKF **INS + GNSS**, RTK si possible | Vol extérieur à 50 km/h, ciel dégagé : c'est la solution standard, certifiable et à calcul borné |
| Secours en vallée, sous fumée ou en cas de brouillage | **VIO** sur la caméra télé ou thermique déjà embarquée | Aucun capteur à ajouter |
| Pose relative des drones | Échange INS + GNSS par radio, plus la géométrie connue de l'orbite | Condition de la fusion centralisée (§ 3.1) |
| Pose de la charge | Déduite des drones et des câbles, IMU en option | L'EKF IMU + magnétomètre + GNSS de la charge seule plafonne vers 8,5° RMS d'attitude, car la charge tourne à environ 4 rad/s (M, S1) |
| Cartographie à la dépose (boucle lente) | **LIO** / carte d'élévation, avec le LiDAR de la charge en option | M (S1) : 0,3 m RMSE avec une pose vraie, 1,4 m avec une pose estimée. La qualité de pose est le facteur limitant |
| SLAM complet | Non retenu en croisière | Coût de calcul, et aucune fermeture de boucle utile sur un trajet linéaire |

## 4. Chaîne retenue (synthèse)

```
Boucle rapide, 20 Hz (canal sûr, calcul borné)
  détections des 4 drones (radar 77 GHz, télé, thermique)
  → regroupement + fusion centralisée (χ², information)
  → filtre : sol et canopée sous la tranche de vol ; > 250 m
  → GNN + filtres (CV statiques / IMM mobiles), confirmation 3/5, suppression 20/25
  → CPA / TTC par rapport à l'enveloppe → 3 niveaux d'alerte
Boucle lente, 1 à 10 Hz
  INS + GNSS (+ VIO) → poses ; LIO / carte d'élévation à la dépose
Options : JPDA (canal haute performance) ; pisteurs locaux par drone (mode dégradé radio)
```

## 5. Limites

- Temps de calcul mesurés dans MATLAB : seule la comparaison relative vaut. Le budget de 50 ms est à vérifier sur le calculateur cible, en code compilé.
- 3 à 8 tirages par cas. Les écarts inférieurs à 1 écart-type, par exemple sur les temps d'alerte, ne sont pas significatifs.
- Liaison radio idéale en centralisé. Le décentralisé n'a été testé qu'avec la fusion par intersection de covariances, à 5 Hz.
- Pas de classification des objets : le choix CV / IMM par piste est proposé, pas simulé.
- Pas de rejeu de données réelles : les fausses alarmes suivent un modèle de Poisson uniforme.

## 6. Hypothèses à confirmer avec Safran

1. Calculateur cible et budget de calcul ; niveau de certification visé (DAL), qui conditionne JPDA, ou plus tard l'apprentissage, dans le canal sûr.
2. Débit et latence de la liaison entre drones : centralisé ou mode dégradé.
3. Taux de fausses alertes acceptable, qui fixe les seuils de confirmation et le niveau d'alerte « information ».
4. Disponibilité du GNSS (RTK ?) dans les zones visées : vallées, mer, fumée.
5. Besoin de classification (oiseau, drone, câble) pour adapter le filtre et la réponse.
