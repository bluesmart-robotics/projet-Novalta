# Caméras, caméras thermiques, événementielles et télémètres réels dans le simulateur

Ajout du 03/12/2026, sur le modèle des LiDAR RoboSense (`docs\lidar_robosense.md`) et des radars (`docs\radars_reels.md`). Les capteurs sont décrits dans la feuille **« Caméras »** du classeur `docs\specs_capteurs_lidar_camera.xlsx` (specs, colonnes de simulation, portée par classe, vitesse max sûre du capteur seul, prix). `make_camera_catalog` en tire `init\sensor_catalog_camera.m`, que `sensor_catalog` ajoute au catalogue. Les caméras génériques (`cam_tele`, `cam_stereo`, `cam_thermal`, `cam_event`) restent les références des architectures A à D et R1 à R4 : les résultats existants sont inchangés.

Contexte : après la réunion avec Safran, la piste est une solution **légère et sobre**, de type Airy, complétée par une caméra ou un LiDAR pour voir plus loin, quitte à **ralentir** ; la fumée et la nuit ne sont pas prioritaires. L'étude cherche donc d'abord le meilleur « œil lointain » à poser à côté de l'Airy, et mesure tout en **vitesse max sûre**.

## 1. Capteurs du tableau

24 capteurs, en 5 familles. Clés du catalogue : `cam_<identifiant>` (caméras) et `telem_<identifiant>` (télémètres).

| Catalogue | Référence | Champ (H × V) | Px traités | Cadence | Masse / puissance | Prix indicatif |
|---|---|---|---|---|---|---|
| **Visible mono** | | | | | | |
| `cam_rpi_gs6` | Raspberry Pi Global Shutter (IMX296) + 6 mm | 45° × 35° | 1456 | 30 Hz | 94 g / 1 W | 66 € HT |
| `cam_rpi_gs16` | Raspberry Pi Global Shutter + 16 mm | 18° × 13° | 1456 | 30 Hz | 175 g / 1 W | 88 € HT |
| `cam_rpi_hq16` | Raspberry Pi HQ (IMX477) + 16 mm | 22° × 17° | 1920 (2028 en binning) | 30 Hz | 176 g / 1,2 W | 88 € HT |
| `cam_bfs_51s5c_25` | Teledyne FLIR Blackfly S 5 Mpx + 25 mm | 19° × 16° | 1920 | 30 Hz | 106 g / 3 W | 1 369 € HT (objectif estimé) |
| `cam_siyi_a8` | SIYI A8 mini (nacelle 3 axes) | 81° × 51° | 1920 | 30 Hz | 95 g / 5 W | 250 € HT |
| `cam_hadron640r` | Teledyne FLIR Hadron 640R (64 Mpx + thermique) | 67° × 53° | 1920 | 30 Hz | 56 g / 1,8 W | 3 502 € HT |
| **Stéréo, ToF** | | | | | | |
| `cam_zedx_mini` | Stereolabs ZED X Mini 2,2 mm (base 5 cm) | 110° × 80° | 1920 | 30 Hz | 150 g / 1,5 W | 482 € HT |
| `cam_zedx_4mm` | Stereolabs ZED X 4 mm (base 12 cm) | 80° × 52° | 1920 | 30 Hz | 240 g / 1,5 W | 599 € HT |
| `cam_oakd_lr` | Luxonis OAK-D LR (base 15 cm, IA embarquée) | 82° × 56° | 1920 | 30 Hz | 415 g / 5 W | 683 € HT |
| `cam_d455` | Intel RealSense D455 (base 9,5 cm) | 87° × 58° | 1280 | 30 Hz | 105 g / 3,5 W | 430 € HT |
| `cam_stereo_gs16_b50` | Stéréo maison : 2 × GS 16 mm, base 50 cm | 18° × 13° | 1456 | 30 Hz | 250 g / 2 W | 228 € HT (estimation) |
| `cam_flexx2` | pmd flexx2 (temps de vol, 4 m) | 56° × 44° | 224 | 30 Hz | 13 g / 0,7 W | 350 € HT |
| **Thermique LWIR** | | | | | | |
| `cam_boson640_50` | Teledyne FLIR Boson 640, 50° | 50° × 40° | 640 | 30 Hz | 36 g / 1 W | 3 600 € HT |
| `cam_bosonp640_32` | Boson+ 640, 32° | 32° × 26° | 640 | 30 Hz | 28 g / 1 W | 4 500 € HT |
| `cam_boson640_18` | Boson 640, 18° (24 mm) | 18° × 14° | 640 | 30 Hz | 52 g / 1 W | 4 825 € HT (estimation) |
| `cam_lepton35` | Lepton 3.5 + carte PureThermal | 57° × 44° | 160 | 8,7 Hz | 6 g / 0,65 W | 325 € HT |
| **Événementielle** | | | | | | |
| `cam_evk4_hd` | Prophesee EVK4 HD (Sony IMX636) | 42° × 25° | 1280 | 200 Hz | 70 g / 1,5 W | 5 000 € HT |
| `cam_triton2_evs` | LUCID Triton2 EVS (IMX636, IP67) | 42° × 25° | 1280 | 200 Hz | 120 g / 4,5 W | 1 311 € HT |
| `cam_genx320` | Prophesee GenX320 (module CN1) | 47° × 47° | 320 | 200 Hz | 10 g / 0,3 W | 263 € HT |
| `cam_dvxplorer_micro` | iniVation DVXplorer Micro | 51° × 40° | 640 | 200 Hz | 21 g / 0,7 W | 2 400 € HT (tarif académique) |
| **Télémètres laser** | | | | | | |
| `telem_lw20c` | LightWare LW20/C (100 m) | faisceau 0,3° | – | 50 Hz | 20 g / 0,65 W | 245 € HT |
| `telem_tf03_180` | Benewake TF03-180 (70 m à 10 %) | faisceau 0,5° | – | 100 Hz | 77 g / 0,9 W | 201 € HT |
| `telem_lidarlite_v3hp` | Garmin LIDAR-Lite v3HP (40 m) | faisceau 0,46° | – | 100 Hz | 38 g / 0,43 W | 149 € HT |
| `telem_sf45b` | LightWare SF45/B (balayage 2D, 50 m) | 320° × 0,3° | – | 5 balayages/s | 58 g / 1 W | 394 € HT |

Le détail est dans la feuille « Caméras » : une colonne par grandeur, la fiche source (colonne E), les hypothèses (cellules jaunes, avec un commentaire), le prix et sa source. Code couleur commun aux feuilles : sans couleur = fiche constructeur, orange = autre source web, jaune = hypothèse, bleu = calcul. Les colonnes A à AJ (intrinsèques pour AirSim) restent lues par `charger_capteurs`.

## 2. Portée par classe de cible

### Caméras : « pixels sur cible »

Un détecteur d'objets (réseau de neurones sur le calculateur) a besoin d'un nombre minimal de pixels sur l'objet. La portée d'une caméra pour une classe est :

R = S ÷ (N × IFOV), avec IFOV = champ horizontal ÷ min(largeur utile, W_traitement)

- **S** : taille caractéristique de la classe, **N** : pixels exigés (feuille « Paramètres ») ;
- **W_traitement** = 1920 px : largeur d'image que le calculateur traite. C'est elle qui limite les capteurs très définis : la voie visible de 64 Mpx du Hadron, traitée en 1920 px sur 67°, ne voit pas plus loin qu'une caméra HD grand angle ;
- **largeur utile** : largeur disponible à la cadence retenue (la HQ Camera doit passer en binning 2028 px pour tenir 30 img/s).

| Classe | S (taille) | N (pixels) | Thermique : gain Kth | Télémètres : réflectivité |
|---|---|---|---|---|
| terrain / arbre | 0,5 m | 12 | 2,0 | 30 % |
| pylône / mât | 0,6 m | 11 | 1,5 | 30 % |
| conducteur de ligne | 22 mm | 1 | 1,5 | 10 % |
| drone | 0,5 m | 12 | 2,3 | 20 % |
| oiseau | 0,4 m | 18 | 3,0 | 30 % |
| véhicule | 1,5 m | 22 | 2,4 | 40 % |

Comme les SER des radars, ces valeurs sont **calées** : la caméra télé générique (30°, 1920 px traités) retrouve exactement ses portées (150 / 200 / 80 / 150 / 80 / 250 m), et la Boson 640 50° retrouve celles de la thermique générique (60 / 60 / 25 / 70 / 50 / 120 m). Un conducteur doit couvrir au moins 1 pixel ; la littérature sur la détection de fils (NASA, CMU) souligne que leur image ne fait souvent qu'un ou deux pixels de large, d'où l'importance de la focale. Les autres familles :

- **thermique** : × Kth (une cible chaude se détache avec moins de pixels) ;
- **événementielle** : même règle (K_event = 1), mais l'objet doit en plus bouger dans l'image ou grossir (§ 6) ;
- **ToF** : plafonnée à sa profondeur max (4 m pour la flexx2) ;
- **stéréo** : la détection suit la même règle ; la distance est mesurée jusqu'à la « profondeur à 10 % près » 0,1 × f × b ÷ σd, avec σd = 0,4 px. Cette valeur redonne les profondeurs publiées par Stereolabs (8 m pour la ZED X Mini, 34 m pour la ZED X 4 mm, contre 35 m annoncés).

### Télémètres : équation LiDAR

R = R_fiche × √(réflectivité de la classe ÷ réflectivité de la cible de la fiche), plafonnée à la portée max. Pour un conducteur plus fin que la tache du faisceau, l'écho ne vient que de la part de la tache qu'il couvre : R = (ρ × S × R_fiche² ÷ (ρ_fiche × divergence))^(1/3). Le TF03 (70 m à 10 %) voit ainsi un arbre à 121 m mais un conducteur de 22 mm à 23 m seulement.

### Portées et vitesse max sûre de chaque capteur seul

Vitesse max sûre : plus grande vitesse qui permet de s'arrêter avant que l'obstacle n'entre dans l'enveloppe (18 m + v × 1 s + v² ÷ (2 × 1,5 m/s²) ≤ portée utile), sur les classes arbre, pylône, ligne et drone, avec la règle de couverture du § 7.

| Capteur | Arbre | Pylône | Ligne | Drone | Profondeur 10 % | Vitesse max seul |
|---|---|---|---|---|---|---|
| Blackfly S 25 mm | 239 m | 313 m | **126 m** | 239 m | – | **59,6 km/h** |
| RPi HQ 16 mm | 206 m | 270 m | 109 m | 206 m | – | 54,3 km/h |
| RPi GS 16 mm | 195 m | 256 m | 103 m | 195 m | – | 52,3 km/h |
| Stéréo GS base 50 cm | 195 m | 256 m | 103 m | 195 m | **581 m** | 52,3 km/h |
| Boson 640 18° | 170 m | 167 m | 67 m | 195 m | – | 38,6 km/h |
| RPi GS 6 mm | 77 m | 100 m | 40 m | 77 m | – | 24,3 km/h |
| Boson+ 640 32° | 95 m | 94 m | 38 m | 110 m | – | 23,0 km/h |
| EVK4 HD / Triton2 EVS | 72 m | 94 m | 38 m | 72 m | – | 23,0 km/h |
| Hadron 640R | 68 m | 90 m | 36 m | 68 m | – | 21,6 km/h |
| SIYI A8 mini | 57 m | 74 m | 30 m | 57 m | – | 16,9 km/h |
| ZED X 4 mm | 57 m | 75 m | 30 m | 57 m | 34 m | 16,9 km/h |
| OAK-D LR | 56 m | 73 m | 30 m | 56 m | 41 m | 16,9 km/h |
| Boson 640 50° | 61 m | 60 m | 24 m | 70 m | – | 10,8 km/h |
| ZED X Mini | 42 m | 55 m | 22 m | 42 m | 8 m | 8,2 km/h |
| RealSense D455 | 35 m | 46 m | 19 m | 35 m | 16 m | 2,8 km/h |
| DVXplorer Micro, GenX320, flexx2, Lepton 3.5 | ≤ 39 m | | ≤ 16 m | | | 0 |
| Télémètres (LW20/C, TF03, LIDAR-Lite, SF45/B) | 26–121 m | | 9–23 m | | | 0 (faisceau trop étroit) |

Pour comparaison, l'Airy seul est à 16,9 km/h (ligne à 30 m).

## 3. Modifier ou ajouter un capteur

1. Ouvrir `docs\specs_capteurs_lidar_camera.xlsx`, feuille « Caméras ».
2. Modifier une valeur, ou remplir une nouvelle ligne sous les autres : identifiant sans espace (colonne A), specs, puis au minimum les colonnes « Simulation MATLAB » `kind` (`mono`, `stereo`, `tof`, `thermal`, `event` ou `telemetre`), `rate`, `W_utile` (caméras) ou `range_ref`, `rho_ref`, `beam_div_deg` (télémètres), et les hypothèses (`latency`, `pd_near`, `far_rate`, `smoke`, `night`). Portées, vitesse max seul et prix en € HT se calculent seuls. Ne rien écrire sous le tableau.
3. Enregistrer le classeur (Excel ou LibreOffice).
4. Dans MATLAB :

```matlab
startup_sim
make_camera_catalog                 % régénère init\sensor_catalog_camera.m
sensor_budget('CAM_MACAMERA')       % la nouvelle caméra seule
clear sl_catalogue, construire_bibliotheque     % nouveau bloc Simulink
```

Les paramètres du modèle (W_traitement, S, N, Kth, réflectivités, σ disparité, enveloppe, réaction, décélération) sont dans la feuille « Paramètres », bloc « Caméras » : `make_camera_catalog` les relit.

## 4. Architectures légères V1 à V7

Toutes partent de l'**Airy** (dôme sous la charge, monté par défaut) pour le proche, et ajoutent un capteur de vision pour voir loin devant, axe sur l'horizon :

| Nom | Composition | Idée |
|---|---|---|
| `V1` | Airy + RPi GS 16 mm | l'œil lointain le moins cher (100 $) |
| `V2` | Airy + Blackfly S 25 mm | version industrielle de V1 (SDK, trigger, qualité d'image) |
| `V3` | Airy + stéréo maison base 50 cm | mesurer la distance au loin, pas seulement détecter |
| `V4` | Airy + RPi GS 16 mm + TF03 | télé + distance exacte dans l'axe |
| `V5` | Airy + Hadron 640R | jour et nuit dans un seul boîtier de 56 g |
| `V6` | Airy + RPi GS 16 mm + GenX320 | ajout d'une événementielle très sobre pour la réactivité |
| `V7` | Airy + RPi GS 16 mm + ZED X 4 mm (80°) | V1 + une stéréo grand angle pour les menaces qui arrivent par le côté |

Compositions libres : `'LIDAR_AIRY+cam_bfs_51s5c_25'`, `'V1+telem_tf03_180@0@0'`, `'CAM_RPI_GS16'` (caméra seule), `'TELEM_TF03_180'`.

### Bilan du plateau et vitesse max sûre (`comparer_architectures`, figure `simulink\figures\comparaison_architectures.png`)

Plateau = capteurs + calculateur + 20 % de frais (fixations, câbles). Portée « utile » au sens du § 7 (section de l'enveloppe entière vue à 10 Hz). Le calculateur est choisi automatiquement : Orin Nano tant qu'il y a au plus une caméra et moins de 1,5 Mpts/s de LiDAR, Orin NX au-delà.

| Architecture | Calculateur | Plateau | Prix HT | Ligne utile | Pylône utile | Vitesse max sûre |
|---|---|---|---|---|---|---|
| Airy seul (rappel) | Nano | 0,49 kg / 24 W | 1,2 k€ | 30 m | 52 m | 16,9 km/h |
| **V1** : Airy + RPi GS 16 mm | Nano | 0,70 kg / 25 W | **1,3 k€** | 103 m | 256 m | **52,3 km/h** |
| **V2** : Airy + Blackfly S 25 mm | Nano | 0,62 kg / 28 W | 2,6 k€ | **126 m** | 313 m | **59,6 km/h** |
| V3 : Airy + stéréo b 50 cm | Nano (*) | 0,79 kg / 26 W | 1,5 k€ | 103 m | 256 m | 52,3 km/h |
| V4 : V1 + télémètre TF03 | Nano | 0,79 kg / 26 W | 1,5 k€ | 103 m | 256 m | 52,3 km/h |
| V5 : Airy + Hadron 640R | Nano (*) | 0,56 kg / 26 W | 4,7 k€ | 36 m | 90 m | 21,6 km/h |
| V6 : V1 + GenX320 | NX | 0,80 kg / 35 W | 2,1 k€ | 103 m | 256 m | 52,3 km/h |
| V7 : V1 + ZED X 4 mm | NX | 1,07 kg / 37 W | 2,4 k€ | 103 m | 256 m | 52,3 km/h |
| Airy + RPi HQ 16 mm | Nano | 0,70 kg / 25 W | 1,3 k€ | 109 m | 270 m | 54,3 km/h |
| Airy + 2 RPi GS 16 mm (±8°) | NX | 1,00 kg / 36 W | 1,9 k€ | 103 m | 256 m | 52,3 km/h |
| Airy + Boson 640 18° | Nano | 0,55 kg / 25 W | 6,1 k€ | 67 m | 167 m | 38,6 km/h |
| Airy + ZED X 4 mm | Nano | 0,78 kg / 26 W | 1,8 k€ | 30 m | 75 m | 16,9 km/h |
| Airy + SIYI A8 mini | Nano | 0,61 kg / 30 W | 1,5 k€ | 30 m | 74 m | 16,9 km/h |
| Airy + TF03 | Nano | 0,58 kg / 25 W | 1,4 k€ | 30 m | 52 m | 16,9 km/h |
| RPi GS 16 mm seule (sans LiDAR) | Nano | 0,43 kg / 16 W | 0,4 k€ | 103 m | 256 m | 52,3 km/h |
| *Rappels : Airy + caméra télé générique* | Nano | 0,61 kg / 27 W | 1,4 k€ | 80 m | 200 m | 44,0 km/h |
| *Airy + MX frontal* | NX | 1,18 kg / 46 W | 5,3 k€ | 200 m | 200 m | 78,9 km/h |
| *R3 : ARS 548 + 2 EMX* | NX | 2,38 kg / 82 W | 8,4 k€ | 200 m | 300 m | 78,9 km/h |

(*) Dans les architectures de simulation (`sensor_architecture`), V3 et V5 sont mises par prudence sur Orin NX (appariement stéréo dense ; deux voies du Hadron), comme l'Airy seul, V6 et V7 : +0,5 k€ et +10 W environ. C'est ce qui explique les puissances un peu différentes de la campagne Monte-Carlo (§ 5). Pour imposer un calculateur dans le bilan : `sl_bilan(A, struct('calculateur', 'cpu_orin_nx'))`.

La ligne reste partout la classe limitante. La caméra seule « vaut » 52 km/h dans ce bilan parce qu'il ne regarde que l'obstacle fixe devant, à la distance d'arrêt ; elle ne voit ni dessous, ni les côtés, ni de près : l'Airy reste indispensable, et le § 5 montre ce que l'étroitesse du champ coûte face aux menaces mobiles.

## 5. Lancer les simulations

```matlab
startup_sim
camera_benchmark                                 % banc sans pisteur : chaque capteur seul + Airy, V1 à V7, C_ARS548
run_camera_detection_study                       % Monte-Carlo niveau détection, tranches de 4 min : relancer jusqu'à « RESTANT 0 »
mc_summary('cameras_detection')                  % tableau, CSV et figure
runtests('tests/test_cameras.m')                 % 9 tests (catalogue, portées, modèle, vitesse max, Simulink)
% Simulink
cd simulink, construire_bibliotheque, comparer_architectures
open_system('banc_architectures')                % 10 emplacements, dont thermique, événementielle et télémètre
```

### Banc sans pisteur (`evaluation\camera_benchmark\`)

Mêmes scénarios que le banc LiDAR et radar, vol à 50 km/h, pose vraie : distance et préavis de la première détection de la menace vue **le plus tard** (0 = jamais vue).

| Architecture | S2 ligne HT / pylône | S3 drone intrus | S3b oiseaux | Prix HT |
|---|---|---|---|---|
| Airy seul | 29 m (0,8 s) | 42 m (1,4 s) | 50 m (1,3 s) | 1,8 k€ |
| V1 | 130 m (8,1 s) | 42 m (1,4 s) | 51 m (1,5 s) | 1,3 k€ |
| **V2** | **162 m (10,4 s)** | 42 m (1,4 s) | 51 m (1,5 s) | 2,6 k€ |
| V3, V4, V6 | 130 m (8,1 s) | 42 m (1,4 s) | 51 m (1,5 s) | 1,5 à 2,1 k€ |
| V5 | 44 m (1,9 s) | 42 m (1,4 s) | 50 m (1,3 s) | 5,3 k€ |
| **V7** | 130 m (8,1 s) | **73 m (3,3 s)** | 51 m (1,5 s) | 2,4 k€ |
| C_ARS548 (rappel radar) | 116 m (7,1 s) | 184 m (9,7 s) | 81 m (3,5 s) | 6,9 k€ |

(Prix du banc : capteurs + calculateur de `sensor_architecture`, sans les 20 % de frais.)

Capteurs seuls, ligne HT / pylône (S2) : Blackfly 25 mm 161 m, RPi HQ 16 mm 139 m, RPi GS 16 mm et stéréo maison 125 m, Boson 18° 80 m, EVK4 / Triton2 48 m, RPi GS 6 mm 46 m, Hadron 45 m, Boson+ 32° 44 m, ZED X 4 mm et OAK-D LR 37 m, SIYI A8 34 m, ZED X Mini et Boson 50° 26 m, D455 22 m, DVXplorer 21 m ; flexx2, Lepton, GenX320 et télémètres jamais. Le drone intrus (S3), qui arrive de côté, n'est vu que par les grands angles : ZED X 4 mm 70 m, OAK-D LR 67 m, SIYI A8 64 m, ZED X Mini 54 m, D455 42 m ; jamais par une télé. Le TF03 ne voit qu'une menace sur douze (un oiseau passé dans son faisceau, à 60 m).

### Campagne Monte-Carlo niveau détection (`evaluation\mc\cameras_detection\`, figure `evaluation\figures\mc_cameras_detection.png`)

144 tirages : 9 variantes × 4 cas × 4 graines (bruit, fausses alarmes, menaces des scénarios), architecture complète simulée. Moyennes ; « préavis ≥ 30 m » = part des menaces vues au moins 2,2 s avant (30 m à 50 km/h). Vitesse « empirique » : vitesse max sûre recalculée à partir de la distance de première détection simulée.

| Variante | S2 clair : 1re détection, préavis, vitesse | S2 fumée 0,7 : 1re détection, vitesse | S3 intrus : 1re détection, préavis, part ≥ 30 m | S3b oiseaux : pire préavis | Fausses dét. /s (< 250 m) | Plateau simulé |
|---|---|---|---|---|---|---|
| Airy seul | 30 m, 0,9 s, 16 km/h | jamais | 42 m, 1,8 s, 25 % | 1,4 s | 0,1 à 0,2 | 0,58 kg / 34 W |
| V1 | 129 m, 8,0 s, **61 km/h** | 52 m, 31 km/h | 42 m, 1,8 s, 25 % | 1,6 s | 0,4 à 0,6 | 0,70 kg / 25 W |
| **V2** | **158 m, 10,1 s, 69 km/h** | 63 m, 37 km/h | 42 m, 1,8 s, 25 % | 1,7 s | 0,4 à 0,5 | 0,62 kg / 28 W |
| V3 | comme V1 | comme V1 | comme V1 | 1,6 s | 0,4 à 0,6 | 0,88 kg / 36 W |
| V4 | comme V1 | comme V1 | comme V1 | 1,6 s | 0,4 à 0,6 | 0,79 kg / 26 W |
| V5 | 44 m, 1,9 s, 27 km/h | 30 m, 17 km/h | 62 m, 2,9 s, 75 % | 1,4 s | 0,4 à 0,6 | 0,64 kg / 36 W |
| V6 | comme V1 | comme V1 | comme V1 | 1,6 s | **2,4 à 2,5** | 0,80 kg / 35 W |
| **V7** | comme V1 | comme V1 | **65 m, 3,1 s, 100 %** | 1,6 s | 0,7 à 0,8 | 1,07 kg / 37 W |
| C_ARS548 (radar) | 118 m, 7,2 s, 57 km/h | **113 m, 56 km/h** | **169 m, 11 s, 100 %** | 1,7 s (un oiseau jamais vu) | 1,0 à 1,3 | 1,15 kg / 50 W |

Le banc et la campagne concordent (écarts de quelques mètres dus au bruit et aux tirages).

### À retenir

1. **L'œil lointain le plus rentable est une caméra télé visible global shutter.** Ajoutée à l'Airy, la RPi GS 16 mm (175 g avec son objectif, 1 W, 88 €) fait passer la vitesse max sûre de 17 à 52 km/h au bilan et de 16 à 61 km/h en simulation, la ligne étant vue à plus de 100 m. **V1** est la base recommandée pour la piste « légère » de Safran : 0,70 kg, 25 W, 1,3 k€ le plateau.
2. **V2 (Blackfly S 25 mm) voit le plus loin** : ligne à 126 m, 60 à 69 km/h, 8 s de plus que l'Airy seul sur la ligne HT, pour +1,3 k€ par rapport à V1 mais 80 g de moins ; c'est la version industrielle (pilote, déclenchement matériel, qualité d'image). La RPi HQ 16 mm (54 km/h, 88 €) est un compromis, mais son obturateur déroulant (rolling shutter) est à vérifier sous vibrations.
3. **Une télé ne voit que devant.** Les menaces mobiles latérales (drone intrus, oiseaux) restent celles de l'Airy : 42 à 50 m, 1,4 à 1,8 s de préavis, 25 % des intrus vus à 30 m. **V7** (ajout d'une ZED X 4 mm, +370 g, +11 W, +1,1 k€) porte l'intrus à 65 à 73 m, 3,1 s, 100 % des cas. Une caméra grand angle plus légère (SIYI A8 mini : 95 g, 250 €, intrus à 64 m au banc) serait à essayer à sa place. Les oiseaux restent vus tard par toutes les architectures légères (≈ 50 m, 1,5 s).
4. **La distance** : la stéréo maison de 50 cm (V3) détecte comme V1 mais mesure la distance à 10 % près jusqu'à plusieurs centaines de mètres (théorie), ce qui aidera le pisteur ; son risque est la rigidité et la calibration de la barre. Le télémètre (V4, TF03 : 77 g, 200 €) donne la distance exacte dans l'axe mais ne protège rien seul.
5. **La thermique** coûte cher pour peu de portée de jour : la Boson 640 18° (ligne 67 m, 39 km/h) coûte 4,8 k€ ; le Hadron 640R (V5) est limité par le traitement en 1920 px sur 67° (ligne 36 m, 22 km/h) mais son grand angle voit mieux l'intrus (62 m). À garder pour le jour où la nuit redevient prioritaire.
6. **L'événementielle** ne sert qu'à la réactivité de près : sans défilement, un obstacle droit devant n'est vu qu'en grossissant, vers 20 m à 50 km/h ; la GenX320 de V6 multiplie par cinq les fausses détections (2,4 /s) sans rien gagner en portée.
7. **Face au radar** (C_ARS548), V1 et V2 font aussi bien ou mieux sur les obstacles fixes de jour (61 à 69 contre 57 km/h) avec 40 % de masse en moins, deux fois moins de puissance et un prix deux à cinq fois plus bas ; le radar reste nettement meilleur sur l'intrus (169 m) et en fumée (113 m contre 52 à 63 m).

## 6. Modèle de détection

Niveau objet (`sensor_model_objet`), comme les radars : point le plus proche de chaque obstacle, dans le champ, à portée de sa classe (× facteurs fumée et nuit), non masqué par le relief, Pd = pd_near ÷ (1 + (r ÷ portée)^8), bruit en distance, azimut et site, fausses alarmes uniformes dans le champ.

- **Mono et thermique** : distance estimée par la taille apparente (15 % et 20 % d'erreur) ; c'est le temps avant contact par grossissement (« looming ») qui permet de décider sans distance exacte.
- **Stéréo** : bruit en distance z² σd ÷ (f b).
- **Événementielle** : l'objet doit défiler dans l'image **ou grossir** d'au moins 0,5 °/s. Le grossissement est nouveau (champ `taille` des capteurs du tableau) : sans lui, un obstacle exactement sur la route ne défile pas et n'était jamais vu. Avec lui, un pylône droit devant est vu à partir de ≈ 20 m à 50 km/h seulement : une événementielle sert à la réactivité de près, pas à voir loin. La caméra événementielle générique (`cam_event`, architecture D) garde l'ancienne règle.
- **Télémètres** : un seul point dans un faisceau de 0,3 à 0,5° ; la SF45/B balaie un plan de 320°.

## 7. Vitesse max sûre : la portée doit couvrir toute l'enveloppe

Avec des capteurs étroits (télé de 18°, faisceau de 0,5°), « voir l'axe de vol » ne suffit plus. Depuis cet ajout, `sl_bilan` (blocs « Vitesse max sûre » et « Bilan du plateau », `comparer_architectures`) prend comme portée utile d'une classe la **plus grande distance d à laquelle toute la section de l'enveloppe est vue** : ±18 m en largeur, de −5,4 à +6,2 m en hauteur (`collision_envelope`), par des capteurs qui portent à d et dont les cadences cumulées atteignent 10 Hz. Pour la ligne, seule la hauteur compte : un fil qui croise la route traverse tout le champ.

- Un télémètre seul ne protège donc rien (vitesse 0) ; il sert à mesurer la distance dans l'axe, en complément d'une caméra.
- Deux capteurs étroits côte à côte se complètent.
- Pour les LiDAR, radars et caméras grand angle des architectures précédentes, le résultat ne change pas (vérifié par les tests sur R3 et l'Airy). L'ancien calcul reste disponible : `sl_bilan(A, struct('couverture', 'axe'))`.
- La feuille « Caméras » applique la même règle au capteur seul (colonnes « Portée utile »).

## 8. Limites

- Le modèle « pixels sur cible » est calé sur des hypothèses (les caméras génériques), pas sur des essais : la détection de fils dépend fortement du fond (ciel, végétation), du contraste et du flou de bougé. C'est l'hypothèse la plus sensible, comme la SER des lignes pour les radars.
- Pas d'image simulée : ni flou, ni éblouissement, ni brume. Le facteur nuit (0,2) et fumée (0,15) des caméras visibles est une hypothèse commune.
- W_traitement = 1920 px pour toutes les caméras : un traitement par tuiles (ou un recadrage central du Hadron 64 Mpx) porterait plus loin, au prix du calcul.
- La stéréo de 50 cm suppose une barre rigide et une calibration tenue en vol (σd = 0,4 px) ; c'est le risque principal de V3.
- Masses : objectif compris quand il est connu ; plusieurs masses et puissances sont des hypothèses (cellules jaunes).
- Les prix sont à l'unité, relevés le 03/12/2026 ; certains sont des tarifs académiques ou d'évaluation.

## 9. Hypothèses à confirmer

1. Portée réelle de détection d'un conducteur par la caméra télé (essai au sol avec une ligne et la RPi GS 16 mm), pour caler N_ligne.
2. Rigidité et dérive de calibration d'une base stéréo de 50 cm sur la charge.
3. Débit de calcul : détecteur à 1920 px et 30 img/s sur Orin Nano (V1, V2, V4) ou Orin NX.
4. Masse des objectifs (Blackfly 25 mm, objectifs M12 de la stéréo maison).
5. Sensibilité réelle des caméras événementielles au mouvement propre de la charge (vibrations).
