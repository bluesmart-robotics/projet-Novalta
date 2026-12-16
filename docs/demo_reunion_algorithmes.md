# Démo MATLAB / Simulink pour la réunion Novalta : focus algorithmes

Rédigé le 16/12/2026 [ML]. La prochaine réunion porte sur les **algorithmes** et les **blocs MATLAB / Simulink** utilisés. On montre le simulateur en direct pour faire voir ce qui a été fait et l'expliquer.

**Scénario unique (Airy + 3 × GS 6 mm) expliqué pas à pas, résultats du run du 16/12 sur 82ca171 : `docs/fonctionnement_run_SU.md`.** Ce guide date d'avant `run_SU` (il montre S2).

Sources : `docs/algorithmes.md` (détail de chaque algorithme, `fichier:ligne`, questions probables), `simulink/README.md`, `docs/identification.md`, `docs/choix_architecture_40m.md`.

**Testé le 16/12** (`main` fd3a152) : toutes les commandes du § 3 tournent. Durées : C_ARS548 52 s, IMM 81 s (à lancer avant la séance), JPDA 37 s ; `tester_blocs(false)` 56/56 en 22 s. Refaire une répétition la veille (§ 5).

---

## 1. Fil conducteur (≈ 30 min)

Message principal : **la chaîne détecter → suivre → identifier → décider est complète et paramétrable. La toolbox fait le suivi et la localisation, nos modèles font les capteurs, le risque et les métriques.**

Un seul scénario (décision du 16/12) : l'essaim traverse une forêt avec une ligne HT, puis arrive sur le chantier. Dans le simulateur, il correspond à :
- MATLAB : `S2` (forêt, pylône, ligne HT), architecture au choix ;
- Simulink : scènes « Forêt » puis « Chantier BTP (ligne électrique, grue, bâtiment, arbres) ».

Le scénario unique dédié est à faire ([RK]). En attendant, on montre S2 puis la scène BTP.

| # | Étape | Outil | Durée | Message |
|---|---|---|---|---|
| 1 | La chaîne en une figure | slide ou `docs/algorithmes.md` § 0 | 3 min | Qui fait quoi : toolbox [TB] ou maison [MAISON] |
| 2 | Choisir et orienter les capteurs | Simulink `banc_architectures` | 6 min | Composer une architecture en 1 min, voir les angles morts |
| 3 | Ce que voient les capteurs | Simulink : vue 3D + vol animé | 5 min | Lancer de rayons LiDAR : le fil fin est-il touché ? |
| 4 | Localiser la charge | MATLAB `run_S2_pylone` | 4 min | EKF IMU + GNSS + magnéto, 0,7–0,9 m, 3–4° |
| 5 | Suivre les obstacles | même run | 6 min | Regroupement χ², GNN + IMM, logique 3/5 et 20/25 |
| 6 | Identifier | même run (sorties `TI`, `I`) | 3 min | Classe par caméra, fusion bayésienne par piste |
| 7 | Décider : risque et bilan | même run + bloc Vitesse max | 3 min | CPA / TTC, vitesse max sûre, kg / W / € |

---

## 2. Simulink : blocs à montrer

Lancer `startup_sim` puis `open_system('banc_architectures')`.

| Bloc | Fonction MATLAB derrière | Ce qu'on montre | Ce qu'on dit |
|---|---|---|---|
| Blocs capteurs (bleu LiDAR, orange radar, vert caméra…) | `sl_capteur_bloc`, `sl_catalogue`, `sl_rotation` | Double-clic : liste Modèle, Direction, curseurs lacet / site / roulis | 56 capteurs réels du classeur, un bloc chacun ; changer de capteur = 1 clic |
| Schéma des champs | `sl_schema_champs` | Vues dessus / côté, carte azimut × site, angles morts | Se met à jour en direct ; on voit tout de suite si le secteur exigé est couvert |
| Plateau capteurs | `sl_architecture` | Les entrées = les capteurs montés | Le plateau = la charge (phase 1 : capteurs sur la charge) |
| Scène | `sl_scenes` (`scene_foret`, `scene_btp`) | Forêt, puis chantier avec ligne électrique | Les deux moitiés du scénario unique |
| Vue 3D | `SL_Vue3D`, `sl_trace3d`, `lidar_study/simuler_lidar` | Points LiDAR, détections radar / caméra, points sur les câbles | LiDAR = **lancer de rayons** sur la vraie grille ; radar et caméra = modèle **objet** |
| Vol 3D animé | `SL_Vol3D`, `sl_vol_anime` | La charge traverse la scène ; 1re détection des câbles par capteur | Vidéo MP4 ; à préparer à l'avance (1 à 2 min de calcul) |
| Bilan du plateau | `SL_Budget`, `sl_bilan` | Masse, puissance, prix, calculateur | Capteurs + calculateur + 20 % ; choix du calculateur = règle hyp. (P4) |
| Vitesse max sûre | `SL_VitesseMax`, `sl_bilan` | Valeur affichée | `portée ≥ marge + v·t_réaction + v²/(2a)` sur une trame |

Démonstration conseillée : partir de V1 (défaut du banc), passer la caméra en « (aucun capteur) », montrer que le schéma et la vitesse max changent, remettre la caméra.

**Attention, chiffres pas encore alignés sur le 08/12** (travail [RK] en cours) : le schéma et la vitesse max utilisent encore l'enveloppe de 18 m, 1,5 m/s² et des cercles de 30 / 100 m. Le dire si la question vient : l'alignement sur le cylindre R 10 m, 3,5 m/s² et 40 m est planifié.

---

## 3. MATLAB : la chaîne complète dans le temps

```matlab
startup_sim
R = run_perception_scenario(scenario_config('S2', 'arch', 'C_ARS548'));           % référence radar
A8 = 'LIDAR_AIRY+cam_rpi_gs6@0@-10+cam_rpi_gs6@45@-10+cam_rpi_gs6@-45@-10';      % base proposée 09/12 (Airy + 3 × GS 6 mm)
R = run_perception_scenario(scenario_config('S2', 'arch', A8));                   % chaîne complète
R = run_perception_scenario(scenario_config('S2', 'filter', 'imm'));              % IMM au lieu de CV
R = run_perception_scenario(scenario_config('S2', 'assoc', 'jpda'));              % JPDA au lieu de GNN
```

Les figures sortent de `plot_perception_scenario`. Ordre de présentation et appels à montrer dans le code :

| Brique | Appel | Fichier | Origine | Point à expliquer |
|---|---|---|---|---|
| Mesures IMU, magnéto | `imuSensor` | `functions/sensors/platform_nav_data.m` | TB | Bruits de type ICM-42688-P (hyp.) |
| Mesures GNSS | `gpsSensor` | idem | TB | Erreur corrélée (`DecayFactor` 0,999), sans RTK |
| Localisation | `insfilterMARG` : `predict`, `fusemag`, `fusegps` | `functions/perception/estimate_payload_state.m` | TB réglé | EKF 22 états ; bruit GNSS gonflé ×3 / ×10, sinon l'attitude bascule |
| Modèle capteur objet | `sensor_model_objet` | `functions/sensors/models/` | MAISON | Pd(r) = pd / (1 + (r/R)⁸), bruits en distance / angles, fausses alarmes de Poisson |
| Portée par classe | équation radar R ∝ SER^¼, LiDAR R ∝ √ρ, caméra R = S/(N·IFOV) | `init/*_catalog_entry.m` | MAISON | Hypothèses les plus sensibles (`docs/hypotheses.md`) |
| LiDAR à lancer de rayons | `sensor_model_lidar_raycast` | `functions/sensors/models/` | MAISON | Vraie grille de tir ; ≥ 2 impacts pour détecter |
| Projection monde | `platform_sensor_detections` | `functions/sensors/` | MAISON | L'erreur de cap grossit avec la distance (5–7 m à 100 m) |
| Regroupement | `cluster_detections` | `functions/perception/` | MAISON | Union-find, ε 2,5 m ou χ²₃(99 %) ; fusion par information |
| Pisteur | `trackerGNN` (option `trackerJPDA`) | `run_tracker.m` | TB réglé | Seuil 50 (défaut 30), confirmation 3/5, suppression 20/25 |
| Filtre par piste | `initcvekf` (option `initekfimm`) | `run_tracker.m` | TB | CV : obstacles fixes ; IMM CV/CA/virage : objets qui manœuvrent, coût ×4 |
| Identification | `identifier_detections`, `identifier_pistes` | `functions/perception/` | MAISON | Pixels sur l'objet → qualité → étiquette ; somme des log-vraisemblances par piste |
| Risque | `collision_envelope`, `assess_collision_risk` | `functions/perception/` | MAISON | CPA / TTC analytiques, 3 niveaux d'alerte |
| Métriques | `perception_metrics`, `gospa_metric`, `identification_metrics` | `evaluation/` | MAISON | Distance de 1re détection / identification, GOSPA, fausses pistes |

Point à montrer (16/12, S2, C_ARS548) : le 3e conducteur est alerté trop tard en CV / GNN et en JPDA (−0,6 s, à 10 m), à temps en IMM (3,6 s). Bonne illustration de l'effet du filtre.

Sans figures : `cfg = scenario_config(...); cfg.figures = false; R = run_perception_scenario(cfg);` (l'option n'est pas acceptée par `scenario_config`).

Résultats à citer (déjà calculés, ne pas relancer en séance) :
- localisation : 0,7–0,9 m RMS, cap 3–4° RMS ;
- forêt : JPDA 2,8 fausses pistes contre 6,0 en GNN + IMM ; temps d'alerte presque identique (les capteurs limitent, pas l'algorithme) ;
- identification forêt (09/12) : 8/11 menaces identifiées à ≥ 40 m ; 4/11 avec une mauvaise classe. **Attention** : non retrouvé le 16/12 sur S2 (0/3 conducteurs identifiés, normal car déduits des pylônes) ; ne pas citer sans revoir avec [RK] ;
- caméra + radar (16/12, S2, écartée car trop coûteuse) : CR1 alerte à temps sur 3/3 conducteurs, la base LiDAR sur 1/3 ; piste d'amélioration de la base : caméra télé dans l'axe, IMM (`docs/archi_camera_radar.md`) ;
- base proposée Airy + 3 caméras GS 6 mm : pylône vu à 48,7 m, 0,76 kg, 31 W, 1,95 k€.

---

## 4. Questions probables

Reprendre `docs/algorithmes.md` § 7 (12 questions + réponses). Les plus probables pour cette réunion :
1. Qu'est-ce qui vient de la toolbox, qu'est-ce qui est à vous ? → § 3, colonne Origine.
2. Pourquoi GNN et pas JPDA ou MHT ? → coût borné et déterministe ; JPDA en option, meilleur en forêt.
3. Vos modèles de capteurs sont-ils validés ? → non par des mesures : modèles paramétriques depuis les fiches, hypothèses listées et marquées.
4. Comment identifiez-vous un arbre ou un pylône ? → modèle « pixels sur l'objet » (hyp. 20 px) en attendant un vrai détecteur entraîné sur images AirSim (Q29).
5. Combien de calcul faut-il embarquer ? → pas encore mesuré : règle hyp. ; estimation Orin Nano / Qualcomm en cours (P4).

---

## 5. Préparation (la veille)

1. `git pull` sur `main`, `startup_sim`, `run_all_tests` (noter le résultat).
2. Lancer une fois chaque commande du § 3 ; garder les figures ouvertes ou les enregistrer.
3. Lancer `exemple_V1` (ou le banc) avec la scène BTP pour produire `simulink/figures/*_vol.mp4` ; prévoir la vidéo en secours si le calcul est trop lent en séance.
4. Préparer les fichiers à ouvrir dans l'éditeur : `run_tracker.m`, `estimate_payload_state.m`, `cluster_detections.m`, `sensor_model_objet.m`, `identifier_pistes.m`, `assess_collision_risk.m`.
5. Plan B sans MATLAB : figures de `evaluation/figures/` et `simulink/figures/`, deck soutenance 3 (hors repo).
