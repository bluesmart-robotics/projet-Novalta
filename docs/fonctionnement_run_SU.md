# Comment tourne le scénario unique : `run_SU`, base Airy + 3 caméras GS 6 mm

Rédigé le 16/12/2026 [ML], sur `main` 82ca171 (PR 4 à 7 + lot [RK]). Lecture du code ; chiffres du run du 16/12 sur le PC de [ML] (journal MATLAB, 39 s).
Objet : savoir expliquer en réunion **ce qui tourne, dans quel ordre, avec quelle fonction et quelle toolbox**, et lire les résultats.
Compléments : `docs/scenario_unique.md` (géométrie), `docs/algorithmes.md` (détail `fichier:ligne`), `docs/identification.md`, `docs/demo_reunion_algorithmes.md` (déroulé de démo).

---

## 0. En une phrase

Le plateau (la charge) suit une ligne droite à 50 km/h ; à chaque trame, les capteurs simulés produisent des détections, projetées dans le monde avec la pose **estimée** de la charge ; un pisteur de la Sensor Fusion and Tracking Toolbox les transforme en pistes confirmées, avec une classe ; chaque piste est testée contre le volume protégé (TTC) ; on compare tout à la vérité terrain.

```
init_platform ─┐                              (trajectoire imposée, 50 km/h, palier 51,8 m)
init_world ────┤                              (forêt + ligne HT + chantier + grand arbre)
               ▼
 IMU + magnéto + GNSS ──► insfilterMARG (EKF) ──► pose estimée de la charge
               │                                        │
 Airy (lancer de rayons, 10 Hz) ─┐                      │
 3 × GS 6 mm (modèle objet, 30 Hz)┴─► détections capteur ─► projection monde (pose estimée)
                                                        │
                       identifier_detections : étiquette de classe par détection caméra
                                                        │
             run_tracker, toutes les 50 ms : regroupement χ² ─► trackerGNN + filtre CV
                         (classe fusionnée Bayes, étiquette caméra portée par l'objet LiDAR)
                                                        │
                    identifier_pistes ─► classe de chaque piste confirmée
                    assess_collision_risk ─► TTC, niveau d'alerte
                                                        │
             perception_metrics + identification_metrics ─► tableau console + 2 figures
```

---

## 1. Ce qui tourne, et où

```matlab
startup_sim
run_SU                         % ≈ 40 s ; 2 figures dans evaluation/figures/
```

`scenarios/run_SU.m` ne fait que trois choses :
1. `ARCH = 'LIDAR_AIRY+cam_rpi_gs6@0@-10+cam_rpi_gs6@45@-10+cam_rpi_gs6@-45@-10'` (capteur@lacet@site, en degrés) ;
2. `FILTRE = 'cv'` (`'imm'` possible) ;
3. `R_SU = run_perception_scenario(scenario_config('SU', 'arch', ARCH, 'filter', FILTRE))`.

Tout le reste est dans `scenarios/run_perception_scenario.m` (66 lignes, à ouvrir en réunion) : c'est le chef d'orchestre.

**Le scénario unique tourne uniquement en MATLAB (pas en Simulink).**
- MATLAB = la chaîne complète **dans le temps** (48 s de vol, localisation, pistage, identification, alertes, métriques).
- Simulink (`banc_architectures`, exemples) = **exploration d'architectures sur une trame** : champs de vue, vue 3D, vol animé court, bilan kg / W / €, vitesse max sûre. Pas de pisteur, pas d'identification, pas de localisation.
- Aujourd'hui, le banc Simulink : (a) est réglé sur **V1** (Airy + GS 16 mm) par défaut et n'a que 2 emplacements caméra, donc pas les 3 GS 6 mm ; (b) ses blocs enregistrés gardent l'**ancienne enveloppe** (18 m, réaction 1 s, 1,5 m/s², 10 Hz) ; (c) n'a pas de scène « forêt + chantier » (scènes « Forêt » et « Chantier BTP » séparées). Reconstruction de la bibliothèque prévue [RK] (02, À FAIRE).
- Pour montrer V8 côté « Simulink » **sans toucher aux `.slx`** : les fonctions derrière les blocs acceptent une architecture MATLAB et prennent les exigences Novalta par défaut :

```matlab
A = sensor_architecture('V8');          % mêmes capteurs et angles que run_SU
sl_schema_champs(A);                    % bloc « Schéma des champs »
B = sl_bilan(A); sl_bilan_afficher(B);  % blocs « Bilan » et « Vitesse max » (R 10 m, 3,47 m/s², 0,2 s, 5 Hz)
```

---

## 2. Le scénario `SU` en bref

`scenario_config('SU')` : départ x = 100 m, y = 0, palier 51,8 m, vers l'Est à 50 km/h, **48 s**. Monde `init_world('foret_chantier')` + grand arbre ajouté (46 m, x = 560 m). Jour, sans fumée.

5 menaces (objets qui entrent vraiment dans le volume R 10 m × H 15 m) :

| Menace | Classe | Entrée dans le volume |
|---|---|---|
| conducteurs 1, 2, 3 de la ligne HT (x ≈ 400 m) | ligne | 20,6 / 20,9 / 21,2 s |
| grand arbre (x = 560 m, y = −6 m) | arbre | 32,3 s |
| flèche de grue (x = 715 m) | pylône / mât | 43,5 s |

Le reste (forêt sous la tranche de vol, pylône à 25 m, mât de grue à 18 m, bâtiment, engins) ne doit pas déclencher d'alerte : c'est la source des fausses alertes.

---

## 3. L'architecture : Airy + 3 × RPi GS 6 mm

| Capteur | Montage | Cadence | Modèle de simulation | Ce qu'il apporte |
|---|---|---|---|---|
| LiDAR RoboSense **Airy** (96 lignes, dôme) | dôme tourné vers l'avant, 30° sous l'horizon (±90° à l'horizon) | 10 Hz | `sensor_model_lidar_raycast` : **vrais rayons** de la grille (0,4° × 0,95°), ≥ 2 impacts pour détecter | **distance** précise (σ 1,5 cm) ; ne classe pas |
| 3 × caméra **RPi Global Shutter + 6 mm** | lacet 0°, +45°, −45° ; site −10° (±67° au total) | 30 Hz | `sensor_model_objet` (niveau objet, « pixels sur l'objet ») | **classe** ; direction précise ; distance seulement **estimée à ±15 %** (mono, hyp.) |

Paramètres qui en découlent (calculés par `init/lidar_catalog_entry.m` et `init/camera_catalog_entry.m`, valeurs « hyp. » du classeur) :

| Classe | Portée Airy (ρ, 30 m à 10 %) | Portée GS 6 mm en détection (N px sur S) | Distance où la caméra classe à 0,9 (20 px) |
|---|---|---|---|
| arbre (S 0,5 m) | 52 m | 77 m | 46 m |
| pylône / mât (S 0,6 m) | 52 m | 100 m | 55 m |
| ligne (conducteur 22 mm) | 30 m | 40 m (1 px) | non classable → **déduite des pylônes** (H94) |
| véhicule / bâtiment (S 1,5 m) | 60 m | 125 m | 138 m |

IFOV GS 6 mm = 45,4° / 1456 px = 0,54 mrad. Formules : LiDAR `R = min(60, 30·√(ρ/0,1))` ; caméra `R = S / (N·IFOV)`.
Conséquence à retenir : **au-delà de ~30–50 m, ce sont les caméras qui voient d'abord** (direction sûre, distance floue) ; le LiDAR confirme la distance plus près.

---

## 4. La chaîne, étape par étape

Origine : **TB** = Sensor Fusion and Tracking Toolbox, **MAISON** = notre code.

| # | Étape | Fonction (fichier) | Origine | Paramètres clés |
|---|---|---|---|---|
| 1 | Trajectoire de la charge | `init_platform`, `platform_state` | MAISON | ligne droite, 50 km/h, attitude fixe ; drones non simulés |
| 2 | Monde | `init_world('foret_chantier')`, `make_obstacle` | MAISON | cylindres, segments (câbles), boîtes ; relief gaussien |
| 3 | Mesures IMU + magnéto | `imuSensor` (`functions/sensors/platform_nav_data.m`) | TB | 250 Hz, type ICM-42688-P (hyp.) |
| 4 | Mesures GNSS | `gpsSensor` (idem) | TB | 10 Hz, σ 1,5 m H / 3 m V, sans RTK, erreur corrélée (0,999) |
| 5 | Localisation de la charge | `insfilterMARG` : `predict` / `fusemag` / `fusegps` (`estimate_payload_state.m`, `estimate_platform_pose.m`) | TB réglé | EKF ; bruit GNSS vu par le filtre ×3 (position), ×10 (vitesse) ; erreur initiale 2 m, 10° |
| 6 | Détections LiDAR | `sensor_model_lidar_raycast` | MAISON | rayons tirés seulement vers les obstacles à portée ; premier impact ; fausses alarmes Poisson 0,2 /s |
| 7 | Détections caméras | `sensor_model_objet` | MAISON | Pd = 0,95 / (1 + (r/R)⁸) ; bruit angle 0,5 px ; distance ±15 % ; fausses alarmes 0,3 /s |
| 8 | Projection dans le monde | `platform_sensor_detections` | MAISON | avec la pose **estimée** : covariance = bruit capteur + 0,3 m (étendue) + erreur de position + erreur de cap × distance |
| 9 | Étiquette de classe par détection caméra | `identifier_detections` | MAISON | n = S / (r·IFOV) px ; qualité 1 − exp(−ln10 (n/20)²) ; bonne classe avec q, sinon une autre au hasard |
| 10 | Regroupement des détections | `cluster_detections` (dans `run_tracker`) | MAISON | toutes les 50 ms ; lien si < 2,5 m **ou** χ²₃ ≤ 11,34 (rattache la caméra floue au point LiDAR) ; fusion par information ; sol / canopée sous le volume et > 250 m écartés |
| 11 | Pistage multi-cibles | `trackerGNN` (`run_tracker.m`) | TB réglé | association GNN, seuil 50 ; **confirmation 3 sur 5**, **suppression 20 sur 25** (≈ 1 s sans mesure) ; 1 pisteur central |
| 12 | Filtre de chaque piste | `initcvekf` (défaut) ; `initekfimm` (option `FILTRE = 'imm'`) | TB | CV : vitesse constante, bruit 0,5 ; IMM : CV / CA / virage, pour objets qui manœuvrent |
| 13 | Classe dans le pisteur | `ClassFusionMethod = 'Bayes'` de `trackerGNN` ; rattachement « guidé LiDAR » (`etiquettes_` dans `run_tracker.m`) | TB + MAISON | l'étiquette caméra va à l'objet **mesuré en distance** que croise son rayon de visée (2 m + 0,02 × distance) ; matrice de confusion q / (1 − q)/5 |
| 14 | Identité de chaque piste | `identifier_pistes` | MAISON | classe = max des probabilités du pisteur ; identifiée si p ≥ 0,9 ; ligne identifiée par son pylône |
| 15 | Risque de collision | `collision_envelope`, `assess_collision_risk` | MAISON | cylindre R 10 m × H 15 m ; CPA / TTC à vitesse constante sur 10 s ; objet < 1,5 m/s = immobile ; niveaux : info ≤ 7,2 s, alerte ≤ 4 s, danger ≤ 2,2 s |
| 16 | Métriques | `perception_metrics`, `identification_metrics`, `gospa_metric` | MAISON | vérité d'une piste = objet le plus proche (< 15 m ; < 5 m pour l'identification) |
| 17 | Figures | `plot_perception_scenario` | MAISON | vue de dessus (détections, pistes, alertes) ; TTC estimé vs vrai |

Toutes les exigences (50 km/h, 4 s, R 10 m × H 15 m, 40 m, 2,2 s, 5 / 10 Hz) viennent d'**un seul fichier** : `init/exigences.m`.
Préavis exigé 2,2 s = (distance d'arrêt 27,8 m + 50 km/h × latence 0,2 s hyp.) / 13,9 m/s.

### Points à savoir expliquer

- **Pourquoi regrouper avant le pisteur ?** Le LiDAR renvoie plusieurs points par objet et les 3 caméras se recouvrent : sans regroupement, un arbre créerait plusieurs pistes. Le test χ² rattache une détection caméra (distance floue) au point LiDAR du même objet.
- **Pourquoi GNN + CV ?** Coût borné et déterministe (certifiabilité, Q23) ; les menaces du SU sont fixes. JPDA et IMM restent en option (`scenario_config(..., 'assoc', 'jpda')`, `FILTRE = 'imm'`).
- **Confirmation 3/5** : une piste n'existe pour la suite (alerte, identité) qu'après 3 mises à jour sur 5 pas de 50 ms, soit ≥ 0,15 s. C'est le principal levier entre fausses alertes et préavis (`cfg.confirm`, ex. `[2 3]`).
- **Identification « guidée par le LiDAR »** : une caméra mono ne sait pas où est l'objet en distance ; on donne son étiquette à l'objet que le LiDAR mesure sur son rayon de visée. C'est ce qu'on ferait en vrai avec un détecteur d'objets dans les fenêtres projetées du LiDAR (`docs/charge_calcul.md`).
- **Les conducteurs** sont trop fins pour être classés (1 px à 40 m) : la ligne est identifiée quand un de ses pylônes l'est (demande Novalta), distance comptée jusqu'au conducteur.
- **Les caméras entrent aussi dans le pistage** (`mono_suivi = true`) : sans elles, les conducteurs ne sont suivis qu'à 26–30 m (essai 16/12), car l'Airy ne voit le fil qu'à ~30 m.

---

## 5. Cadences

| Élément | Cadence |
|---|---|
| IMU / GNSS / EKF | 250 Hz / 10 Hz / 250 Hz |
| Airy | 10 Hz (phase aléatoire) |
| Chaque caméra GS 6 mm | 30 Hz |
| Pisteur (regroupement + GNN) | 20 Hz (pas de 50 ms) |
| Exigence Novalta par obstacle suivi | 5 Hz min, 10 Hz cible |

Fréquence « effective » d'une menace (métrique) = part des pas de 50 ms où un groupe de détections de cet objet existe, entre 1re détection et entrée dans le volume.

---

## 6. Résultats du run du 16/12 (PC [ML], `main` 82ca171)

```
localisation (IMU + GNSS) : 1.05 m RMS, cap 5.59° RMS
14600 détections (40 fausses), jusqu'à 13 pistes confirmées simultanées ; suivi 13,2 s (13,2 ms / pas)
menace           classe        entrée  dist dét  dist pis  préavis  t alerte  t niv2  fréq | 40m 5Hz 10Hz préavis
conducteur_1_1   ligne         20.6 s    45 m      49 m    2.8 s    1.6 s    1.6 s   15 Hz | oui oui oui  oui
conducteur_1_2   ligne         20.9 s    51 m      64 m    3.9 s    3.2 s    1.1 s    8 Hz | oui oui NON  oui
conducteur_1_3   ligne         21.2 s    53 m      64 m    3.9 s    1.4 s    1.4 s    6 Hz | oui oui NON  oui
grue_fleche      pylone_mat    43.5 s   128 m     125 m    8.3 s    7.4 s    3.7 s   16 Hz | oui oui oui  oui
grand_arbre      terrain_arbre 32.3 s    97 m      92 m    6.0 s    6.0 s    4.9 s   16 Hz | oui oui oui  oui
Fausses alertes : 6 pistes (7.5 / min) : 2 fausses détections, 4 objets réels proches (arbre ×3, mât de grue)
GOSPA 4.7 m ; fausses pistes 1 ; ruptures 0
Identification : 5/5 identifiées, 4 à >= 40 m, 2 avec mauvaise classe confirmée
  conducteurs 1-3 : 18.15 s, 44 / 48 / 52 m (par pylône) ; flèche de grue 40.55 s, 51 m ; grand arbre 31.45 s, 21 m (NON)
```

Lecture des colonnes :
- **dist dét** : distance (horizontale, au centre de la charge) de la 1re détection ; **dist pis** : de la 1re piste confirmée.
- **préavis** = entrée dans le volume − **1re piste confirmée** (exigence 2,2 s).
- **t alerte** = entrée − 1re fois où cette piste a un TTC ≤ 7,2 s (niveau ≥ 1) ; **t niv2** : TTC ≤ 4 s.

### Trois chiffres différents, à ne pas confondre en réunion

| Instant de référence | Conducteurs | Grand arbre | Grue | Bilan vs 2,2 s |
|---|---|---|---|---|
| 1re piste confirmée (« préavis » de la console) | 2,8 / 3,9 / 3,9 s | 6,0 s | 8,3 s | **5/5** |
| Identification (définition équipe 06/12 du préavis) | ≈ 2,4 / 2,8 / 3,0 s | **≈ 0,9 s** | ≈ 3,0 s | **4/5** (arbre identifié à 21 m) |
| 1re alerte TTC de la piste (niveau ≥ 1) | **1,6 / 3,2 / 1,4 s** | 6,0 s | 7,4 s | **3/5** |

- Le « 5/5 au-dessus de 2,2 s » est vrai **pour la 1re piste confirmée**. La définition retenue le 06/12 (préavis = identification → entrée) donne 4/5 : le grand arbre n'est identifié qu'à 21 m (vu à 97 m, mais classé tard ; pistes multiples sur un objet haut, cf. 02 À FAIRE).
- Les conducteurs sont suivis 2,8–3,9 s avant, mais la piste ne prédit l'entrée dans le volume (TTC) que 1,1–1,6 s avant pour 2 d'entre eux. Cause probable, **non vérifiée** : pistes nées des caméras (distance ±15 %, soit ±7 m à 50 m), donc vitesse estimée bruitée (> 1,5 m/s, l'objet n'est pas traité comme fixe) et trajectoire relative prédite qui passe à côté du cylindre ou hors de la tranche ±7,5 m. À vérifier dans la figure TTC (`R_SU.figs`) avant la réunion.
- Conducteurs 2 et 3 suivis à 8 et 6 Hz : au-dessus de 5 Hz (minimum), sous 10 Hz (cible).
- Localisation : 1,05 m et 5,6° de cap, un peu moins bon que les 0,7–0,9 m / 3–4° cités jusqu'ici (autre trajectoire et autre durée). L'erreur de cap décale un obstacle de ~5 m à 50 m : c'est elle qui gonfle la covariance des détections lointaines.
- Fausses alertes : 4 sur 6 viennent d'objets réels qui frôlent le volume sans y entrer (arbres de lisière, mât de grue à 18 m) : le TTC à vitesse constante sur une piste encore imprécise. Plafond acceptable non connu (Q22).

---

## 7. Toolboxes et ce qu'on leur prend

| Toolbox | Fonctions utilisées dans `run_SU` |
|---|---|
| Sensor Fusion and Tracking | `imuSensor`, `accelparams`, `gyroparams`, `magparams`, `gpsSensor`, `insfilterMARG`, `quaternion`, `objectDetection`, `trackerGNN` (+ fusion de classe), `initcvekf` ; options : `initekfimm`, `trackerJPDA`, `trackFuser`, `fuserSourceConfiguration` |
| MATLAB de base | tout le reste (modèles capteurs, regroupement, risque, métriques, figures) ; pas de Statistics Toolbox (tirage de Poisson et union-find écrits à la main) |
| Simulink | seulement pour les blocs d'exploration (`simulink/`), pas dans `run_SU` |

Pas de compilateur C : tout s'exécute en interprété (blocs Simulink en System objects interprétés).

---

## 8. Où changer quoi

| Pour… | Modifier |
|---|---|
| Autre architecture | `ARCH` dans `run_SU.m` (ou `'V8'`, `'V8_AXE'`, `'V1'`…) |
| IMM au lieu de CV | `FILTRE = 'imm'` dans `run_SU.m` |
| JPDA, confirmation, graine, sans figures | `scenario_config('SU', 'assoc', 'jpda', 'seed', 3, 'figures', false)` ; `cfg.confirm = [2 3]` |
| Exigences (vitesse, volume, 40 m, 2,2 s, Hz) | `init/exigences.m` (seul endroit) |
| Hypothèses d'identification (20 px, 0,9) | `init/identification_params.m` |
| Portées, prix, masses des capteurs | classeur `docs/specs_capteurs_lidar_camera.xlsx` puis `make_*_catalog` (prévenir l'autre avant de toucher au classeur) |
| Seuils du pisteur (porte, 3/5, 20/25, ε 2,5 m) | `run_tracker.m`, structure `def` |

---

## 9. Limites à annoncer franchement

- Pas de dynamique d'essaim : charge sur trajectoire imposée, sans balancement (décision 26/11).
- Caméras au niveau objet : pas d'images, pas de vrai détecteur ; la classe vient du modèle « 20 px » (H87, Q29). Images AirSim prévues pour le remplacer.
- Trajectoire rectiligne en palier, pas d'approche ni de descente sur le chantier ; pas de classe « bâtiment » (bâtiment classé « véhicule »).
- Simulink pas encore aligné (ancienne enveloppe, V1, pas de scène SU) : le dire si on montre le banc.
- Un seul tirage (graine 7) : chiffres indicatifs, à confirmer sur plusieurs graines.

Questions client liées, déjà dans `03` : Q22 (fausses alertes acceptables), Q25 (40 ou 35 m), Q26 (sens du champ vertical), Q28 (délai avant freinage), Q29 (résolution pour identifier), Q30 (identification sur 120° ou dans l'axe). Pas de nouvelle question.
