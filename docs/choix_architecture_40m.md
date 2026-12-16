# Choix d'architecture sur l'exigence 40 m (Novalta, 09/12/2026)

Statut : banc de simulation connecté ; mise à jour du 16/12 au § 8 bis (MATLAB R2026b). Résultats M issus de `evaluation/choix_40m/choix_40m_synthese.csv` (banc du 09/12, 18:13). Les valeurs (R) sont des calculs de cette note ; (hyp.) = hypothèse à valider.

Repères : (M) mesuré dans le simulateur ; (R) calcul de cette note ; (hyp.) hypothèse à valider.

## 1. Exigences retenues

Base de conception : exigence Novalta (réponse du 08/12), avec les hypothèses larges demandées.

| Exigence | Valeur retenue | Source |
|---|---|---|
| Vitesse de l'essaim | 50 km/h (13,9 m/s) | Novalta |
| Arrêt | 4 s depuis 50 km/h, soit ≈ 3,5 m/s² et 27,8 m | Novalta (R) |
| Identification | à ≥ 40 m de la charge (30 m du bord du volume) | Novalta, Q25 (35 ou 40 m ?) |
| Volume protégé | cylindre R 10 m, H 15 m, charge au centre ; **R 13 m** en test (envergure des drones) | Novalta ; Q27 |
| Latence de traitement | 0,2 s, soit 2,8 m parcourus (2 trames à 10 Hz) | hyp. |
| Champ | H ±60° autour de l'avant ; V −30° / +10° (sens à confirmer, Q26) | Novalta |
| Fréquence | 5 Hz min, 10 Hz visés, par obstacle suivi | Novalta |
| Fonction | détecter ; **identifier et caractériser (obligatoire)** : bâtiments, arbres, objets conséquents ; câbles déduits des pylônes | Novalta |
| Optionnel | fumée, obstacles mobiles (nuées d'oiseaux), tour d'horizon, axe au-delà de ~50 m | Novalta |
| Environnement | jour seulement (pas de nuit, thermique écartée) | Novalta |
| Types de capteurs | 2 au plus ; plusieurs capteurs d'un même type autorisés ; stéréo = caméra | Novalta |
| Masse | système complet (capteurs, IMU, batteries, calculateurs) < 5 kg | Novalta |

### Budget de distance (R)

Distance d'identification requise (à partir du centre de la charge) = rayon du volume + distance d'arrêt + distance parcourue pendant la latence.

| Rayon du volume | Arrêt | Latence | Requis |
|---|---|---|---|
| 10 m (Novalta) | 27,8 m | 2,8 m | **40,6 m** |
| 13 m (envergure) | 27,8 m | 2,8 m | **43,6 m** |
| 10 m + réaction 1 s (stress) | 27,8 m + 13,9 m | 2,8 m | **54,5 m** |

Conséquence : le 40 m de Novalta suffit de justesse avec un rayon de 10 m et une latence de 0,2 s. Il ne suffit plus avec un volume de 13 m. La base retenue est 41 m (cas 10 m), avec test à 44 m (cas 13 m).

## 2. Correction : le dôme Airy voit l'avant, pas 360°

Dans les notes précédentes, le LiDAR Airy était décrit comme voyant « dans toutes les directions ». C'est inexact. Dans le simulateur (`init/lidar_catalog_entry.m`, `init/sensor_catalog_lidar_rs.m`) :
- le dôme est monté en « dome » avec un pitch de −120° ; couverture catalogue az −180..180°, el 0..90° ;
- la couverture horizon utile vaut 50 % dans `sensor_budget` ;
- le dôme ne couvre donc pas 360° : il suffit à H ±60° × V −30° / +10° (R), sous réserve de vérifier le sens vertical (Q26).

## 3. Détection : LiDAR Airy (M, banc du 09/12)

- Pylône (S2), Airy seul : distance de détection mini 29,2 m, préavis 0,84 s.
- Le chiffre de 52 m (de `cameras_reelles.md` et `lidar_robosense.md`) relève d'une autre métrique. L'écart n'est pas réconcilié (§ 9).
- Ligne HT : 30 m (range10 du catalogue). Inutile dès que les câbles sont déduits des pylônes.
- Arbre : pas de métrique séparée dans le banc.

## 4. Classification : ce que le simulateur ne mesure pas

Le simulateur mesure une **détection** (nombre de pixels de l'objet, M). L'exigence porte sur une **identification** (classer l'objet), qui demande plus de pixels. Hypothèse retenue (hyp.) : **20 pixels sur la plus petite dimension de l'objet** pour classer un arbre ou un pylône. Cette valeur n'est pas modélisée dans le simulateur ; elle est à valider (§ 6).

Pixels sur l'objet à 44 m, et distance où la classification devient possible (R, sur hyp. 20 px) :

| Caméra | Champ H | Pixels H | Arbre 0,5 m, px à 44 m | Distance de classification (arbre) | Pylône 0,6 m (distance) |
|---|---|---|---|---|---|
| **RPi Global Shutter 6 mm** | 45° | 1456 | **21** | **46 m** | 56 m |
| RPi GS 16 mm | 18° | 1456 | 53 | 116 m | 139 m |
| Blackfly S 25 mm | 19° | 1920 | 66 | 145 m | 174 m |
| RPi HQ 16 mm | 22° | 1920 | 57 | 125 m | 150 m |
| Hadron 640R (visible) | 67° | 1920 | 19 | 41 m | 49 m |
| ZED X 4 mm (stéréo) | 80° | 1920 | 16 | 34 m | 41 m |
| SIYI A8 mini | 81° | 1920 | 15 | 34 m | 41 m |
| OAK-D LR | 82° | 1920 | 15 | 34 m | 40 m |
| ZED X Mini (stéréo) | 110° | 1920 | 11 | 25 m | 30 m |

Lecture : pour couvrir H ±60° (120°) avec une caméra de classification, il faut **3 caméras à 45°** (couverture −67° à +67°). Les caméras grand angle (≥ 67°) classent trop loin : leur distance de classification tombe sous 46 m.

## 5. Comparaison des architectures

Critères : types ≤ 2 ; H ±60° et V −30/+10 couverts ; classification à 44 m ; distance d'identification ≥ 40 m (cas 10 m) ; masse < 5 kg ; jour ; 10 Hz.

**Calculateur** : le composeur `sensor_architecture` met **Orin NX** par défaut sur les architectures composées ; les V1, V2, V4 utilisent l'Orin Nano. Les valeurs ci-dessous indiquent le calculateur utilisé (kg / W / k€).

| Architecture | Types | Couverture ±60° | Classification à 44 m | Distance d'identif. (arbre) | kg / W / k€ | Verdict |
|---|---|---|---|---|---|---|
| A, B, D (LiDAR/stéréo/radar, + thermique) | 3 | — | — | — | — | **Exclues** : 3 types, thermique |
| C (radar + télé + thermique) | 3 | caméra ±9° | axe seul | — | 1,36 / 52 / 6,9 | **Exclue** : 3 types, thermique |
| C sans thermique (radar ARS548 + télé) | 2 | radar ±50° : ±60° non couvert | axe seul | — | ≈ 1,1 / ≈ 49 / ≈ 2,6 (hyp.) | **Exclue** : couverture |
| L1 (2 × M1 Plus) | 1 | ±60° (LiDAR) | **aucune** | — | 1,96 / 60 / 5,5 | **Exclue** : pas de sémantique |
| L2 / R3 (radar + 2 × EMX) | 2 | ±60° | **aucune** | — | 2,6 / 84 / 8,4 | **Exclues** : pas de caméra |
| L3 (EM4 + 2 × E1R) | 1 | — | **aucune** | — | 2,7 / 96 / 8,8 | **Exclue** : pas de caméra |
| L4 (M2 + Fairy 96) | 1 | ±60° (LiDAR) | **aucune** | — | 1,55 / 54 / 5,7 | **Exclue** : pas de caméra |
| V1 (Airy + GS 16 mm) | 2 | Airy ±60° ; caméra ±9° | axe seul | 116 m (axe, R) | 0,59 / 21 / 1,3 (Nano, M) | **Exclue** : sémantique hors axe |
| V7 (Airy + GS 16 + ZED X 4 mm) | 2 | ZED ±40° | 34 m | 34 m | 1,07 / 37 / 2,4 | **Exclue** : classification < 40 m |
| Airy + ZED X Mini (110°) | 2 | ±55° | 25 m | 25 m | ≈ 0,64 / 25 / 1,7 | **Exclue** : classification |
| Airy + 2 × Hadron 640R (67°) | 2 | ±67° | 41 m | 41 m | ≈ 0,60 / 28 / 8,2 | **Exclue** : classification, coût |
| **LIDAR_AIRY + 3 × GS 6 mm** | **2** | **±67°** ; V ≈ −27° / +7° | **46 m (arbre), 56 m (pylône)** (R, hyp.) | **43,6 m à la sortie du traitement** (R) | **0,76 / 31 / 1,95 (NX, M)** ; 0,69 / 23 / 1,42 avec Nano (R) | **Retenue** : marge +3 m (rayon 10 m), 0 m (rayon 13 m) |
| Airy + 3 × GS 6 mm + GS 16 mm (axe) | 2 | idem + axe | axe 116 m | idem | à recalculer (`sensor_budget`) | **Option** : vue au-delà de 50 m dans l'axe |
| 2 × ARS 548 (±20°) + 3 × GS 6 mm | 2 | radar ±70° ; V ±14° | 46 m | 43,6 m | ≈ 1,6 / 55 / 5,0 (hyp.) | Possible, mais ≈ 2 fois plus lourde et ≈ 3,5 fois plus chère ; gain = Doppler et fumée (désormais optionnelle) |

Note : `C_ARS548` du banc donne 0,96 kg / 41,5 W / 6,95 k€ (M), soit un ordre de grandeur cohérent avec la ligne ci-dessus.

### Résultats du banc (M, 09/12, `camera_benchmark`)

Trois scénarios de menace : S2 pylône (ligne HT), S3 drone intrus, S3b nuée d'oiseaux (optionnel). Chiffres = distance de détection mini (dmin) / préavis.

| Architecture | kg / W / k€ | S2 pylône | S3 drone | S3b oiseaux | Menaces vues |
|---|---|---|---|---|---|
| LIDAR_AIRY (NX) | 0,48 / 28 / 1,75 | 29,2 m / 0,84 s | 42,1 m / 1,44 s | 50,0 m / 1,34 s | 12/12 |
| LIDAR_AIRY + 3 × GS6 (NX) | 0,76 / 31 / 1,95 | **48,7 m / 2,26 s** | **100,3 m / 4,84 s** | 50,0 m / 1,34 s | 12/12 |
| V1 (Airy + GS16, Nano) | 0,59 / 21 / 1,31 | 130,2 m / 8,12 s | 42,1 m / 1,44 s | 51,0 m / 1,49 s | 12/12 |
| C_ARS548 | 0,96 / 41,5 / 6,95 | 116,4 m / 7,10 s | 184,2 m / 9,75 s | 81,3 m / 3,54 s | 12/12 |

Caméras seules, S2 pylône (dmin, vues sur 12) : GS6 46,2 m (9/12) ; GS16 124,9 m (7/12) ; Blackfly 25 mm 160,9 m (7/12) ; HQ16 139,0 m ; ZED X 4 mm 37,2 m ; ZED X Mini 25,9 m ; Hadron 45,5 m ; SIYI 33,9 m ; OAK-D 37,0 m ; D455 22,0 m.

Lecture :
- Airy + 3 × GS6 double le préavis sur le pylône par rapport à l'Airy seul (2,26 s contre 0,84 s) et le triple sur le drone (4,84 s contre 1,44 s). C'est le gain de la couverture caméra, indépendamment de la classification.
- V1 voit le pylône le plus loin dans l'axe, mais ne couvre pas l'avant à ±60° : son avantage ne vaut que pour la bande étroite.
- Le banc ne mesure pas la classification. Le 46 m GS6 (classification, R) et le 46,2 m GS6 (dmin de détection, M) sont deux métriques différentes ; la coïncidence n'est pas une validation.
- Le plafond 50 m observé sur S3b (oiseaux) pour l'Airy et l'Airy + 3 × GS6 est à vérifier (limite de scénario ou de portée).

Détail du calcul de la distance d'identification de la solution retenue (R) :
- classification à 46,3 m (arbre, hyp. 20 px) ;
- sortie après latence : 46,3 − 2,8 = **43,5 m**, soit 43,6 m arrondi ;
- exigence (rayon 10 m) : 40,6 m → **marge +3 m** ;
- exigence (rayon 13 m) : 43,6 m → **marge nulle**.

## 6. Vitesse max sûre, sensibilités, hypothèses

Vitesse max sûre de la solution retenue (R), à partir de la distance d'identification (arbre, cas la plus défavorable) :

| Cas | Vitesse max (rayon 10 m) | Vitesse max (rayon 13 m) |
|---|---|---|
| réaction 0 s | ≈ 55 km/h | ≈ 52 km/h |
| réaction 1 s (stress) | ≈ 44 km/h | ≈ 42 km/h |

Sensibilités, dans l'ordre d'importance :

1. **Seuil de classification (20 px, hyp.)** : à 18 px, la distance de classification tombe à 41,6 m, soit une sortie à 38,8 m, sous les 40,6 m requis. La valeur doit être validée sur des images réelles ou un test de classification (§ 7).
2. **Rayon du volume (10 ou 13 m, Q27)** : à 13 m, la marge est nulle. Il faut environ +7 % de pixels pour retrouver 3 m de marge.
3. **Réaction de 1 s (Q28)** : il faut alors 57 m de distance de classification, soit environ **+25 % de pixels** sur les 45° (ou un objectif plus long). Aucune architecture de cette liste ne tient sans cela.
4. **Latence de traitement** : 0,1 s au lieu de 0,2 s gagne 1,4 m.

Hypothèses à ajouter dans `docs/hypotheses.md` (à faire après validation) :
- latence de traitement 0,2 s ;
- seuil de classification 20 px sur l'objet (arbre, pylône) ;
- décélération 3,5 m/s² (4 s d'arrêt) ;
- rayon du volume 10 m (Novalta) ou 13 m (test) ;
- prix GS 6 mm 66 € HT (catalogue, 65,8 €) ;
- calculateur Orin NX par défaut sur les architectures composées (catalogue : 876,3 €, 20 W, 0,25 kg).

## 7. Décisions et questions

Décision proposée : passer à la base **LIDAR_AIRY + 3 × caméra RPi GS 6 mm** (LiDAR + caméra, 2 types), avec **GS 16 mm dans l'axe** en option. Retenir la version radar uniquement si la fumée ou le Doppler redeviennent exigés.

Questions à poser à Novalta (à ajouter dans `03`) :
- **Q25** (existante) : identification à 35 ou 40 m de la charge ?
- **Q27** (existante) : le volume protégé a-t-il 10 m de rayon (centre de la charge) ou 13 m (envergure des drones) ?
- **Q28** (existante) : la réaction de 1 s est-elle comptée avant freinage ?
- **Q29** (nouvelle) : quelle résolution minimale demandez-vous pour identifier un arbre ou un pylône à 40 m (ordre de grandeur en pixels ou en centimètres) ?
- **Q30** (nouvelle) : la classification doit-elle couvrir les 120° horizontaux, ou seulement la détection ?

Fait sur le poste (09/12) :
1. Composition `sensor_architecture('LIDAR_AIRY+cam_rpi_gs6@0@-10+cam_rpi_gs6@45@-10+cam_rpi_gs6@-45@-10')` : OK (lidar_rs_airy pitch −120 ; 3 caméras yaw 0 / 45 / −45, pitch −10 ; cpu_orin_nx).
2. `sensor_budget` sur LIDAR_AIRY, LIDAR_AIRY+3GS6, V1, V1+3GS6, V7, C_ARS548, L2, C.
3. `camera_benchmark` sur LIDAR_AIRY, LIDAR_AIRY+3GS6, V1, C_ARS548 (nom `choix_40m`). Un premier appel a dépassé 140 s côté MATLAB ; le run a bien abouti et écrit les CSV. Ne pas relancer sans vérifier les fichiers de sortie.

À faire (branche + PR, pas de push direct, car c'est du `.m`) :
- nouvelle architecture `V8` : Airy + 3 × GS 6 mm (+ GS 16 mm en option) dans `init/sensor_architecture.m` ;
- métrique « pixels sur l'objet à 44 m » et « distance de classification » dans le banc caméra (hyp. 20 px) ;
- `sensor_budget` : exigences 5/10 Hz (aujourd'hui 20 Hz), identification 40 m du bord (40,6 m du centre), latence 0,2 s, temps de sortie du volume (R 10 m / 13 m) ; aujourd'hui 30/100 m ;
- enveloppe de collision R 10 m, H 15 m ;
- correction du commentaire « dôme pour le proche dans toutes les directions » dans `sensor_architecture.m` et `cameras_reelles.md`.

## 8. Points ouverts

1. Réconcilier la portée pylône : 29,2 m (banc, Airy seul, dmin) contre 52 m (`cameras_reelles.md`, `lidar_robosense.md`).
2. Le classement caméra (20 px) n'est pas simulé.
3. `sensor_budget` filtre encore sur 20 Hz et 30/100 m, en contradiction avec l'exigence Novalta.
4. `warning_time` = portée / V_essaim : incohérent avec la définition du volume protégé.
5. Le calculateur composé par défaut est l'Orin NX ; le choix Nano est à valider côté masse et puissance.
6. Option GS 16 mm dans l'axe : masse, puissance et coût à recalculer.

## 8 bis. Mise à jour du 16/12 : scénario unique Novalta, simulateur aligné

Depuis le 16/12, le simulateur applique les exigences ci-dessus (`init/exigences.m`) et le scénario unique demandé par Novalta (`scenario_config('SU')`, `docs/scenario_unique.md` : forêt avec ligne HT, puis chantier ; + grand arbre ; 5 menaces). La base proposée existe sous le nom **V8** (et V8_AXE avec la télé dans l'axe). Calculateur : Orin Nano (Orin NX n'est plus choisi).

| Architecture | Masse banc (kg) | Système (kg, IMU + batterie 1 h) | Dernière menace détectée | Préavis | Identifiées à ≥ 40 m |
|---|---|---|---|---|---|
| Airy seul | 0,41 | 0,67 | 29 m | 1,4 s (non conforme) | — (pas de caméra) |
| V1 (Airy + GS 16 mm) | 0,59 | 0,88 | 130 m | 8,7 s | 2/5 (pylône hors du champ télé) |
| **V8 (Airy + 3 × GS 6 mm)** | **0,69** | **1,02** | **47 m** | **2,7 s** | **5/5 (44–52 m)** |
| V8_AXE (V8 + GS 16 mm) | 0,87 | 1,24 | 130 m | 8,7 s | 5/5 (44–53 m) |
| C_ARS548 (radar + télé + thermique, 3 types) | 0,89 | 1,32 | 112 m | 7,3 s | non évalué (3 types) |

Sources : `evaluation/scenario_unique/` (banc de détection), `evaluation/identification/identification_SU.csv` (identification, méthode guidée), `sensor_budget` (masse système). La masse « banc » est sans les 20 % d'intégration.

Lecture :
- **V8 tient les exigences du scénario unique** (identification à ≥ 40 m des 5 menaces, préavis 2,7 s ≥ 2,2 s, ~1 kg sur 5 kg), avec une marge étroite : 4 à 12 m sur l'identification, 0,5 s sur le préavis (la dernière menace détectée est un conducteur, vu vers 47 m).
- **La télé dans l'axe** allonge la détection (130 m) mais pas l'identification : elle ne classe que les objets que le LiDAR mesure. Option à garder si Novalta veut voir loin dans l'axe (facultatif au-delà de ~50 m).
- **V1** échoue sur la ligne : le pylône est à 25 m de la route, hors des ±9° de la télé.
- Les chiffres d'identification dépendent de l'hypothèse de 20 px (H87, Q29) ; la matrice de confusion d'un vrai classifieur ([ML], images AirSim) les remplacera.

## 9. Sources

- `docs/cameras_reelles.md` : champs, pixels, masses, prix, portées de détection des caméras.
- `docs/architectures_lidar.md` : résultats L1–L4, C.
- `docs/lidar_robosense.md` : LiDAR, dôme Airy, portées.
- `docs/radars_reels.md` : ARS 548, portées, fausses pistes en forêt.
- `init/lidar_catalog_entry.m` : montage du dôme Airy.
- `init/sensor_catalog_lidar_rs.m` : Airy (10 Hz, range_max 60, range10 30, mass 0,23, power 8, price 876).
- `init/sensor_architecture.m` : architectures V1–V7, syntaxe de composition.
- `evaluation/choix_40m/choix_40m_synthese.csv` et `_details.csv` : résultats du banc du 09/12.
- `suivi/03_QUESTIONS_CLIENT.md`, réponses Novalta du 08/12/2026 (via l'équipe).
