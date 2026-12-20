# 02 – ÉTAT ACTUEL (20/12/2026)
Format strict FAIT / EN COURS / À FAIRE / DÉCISIONS PRISES. Télégraphique. Chaque PR met à jour ce fichier.
Initiales entre crochets quand l'auteur est connu : [ML] Maxime Lebrat, [RK] Ro-Khepri.

## FAIT
- Lecture sujet + soutenance 1 ; plan simu ; archi simulateur. AirSim installé + testé (4 drones + charge, LiDAR OK) [ML].
- 26/11 : simulateur « capteurs sur la charge » : plateau à trajectoire imposée (ligne droite 50 km/h) ; localisation IMU + magnéto + GNSS (EKF) ; capteurs perception sur plateau ; enveloppe de collision drones + câbles (hyp.) ; ancienne étude rangée dans `_archive/`.
- Point de branchement modèles capteurs : champ `model` du catalogue (`docs/brancher_modele_capteur.md`).
- Comparaison A/B/C/D sur S2/S3/S3b + Monte-Carlo variantes de C et algos (GNN/JPDA, CV/IMM, centralisé/décentralisé) ; localisation plateau 0,7–0,9 m, cap 3–4° RMS.
- PowerPoint client 19 slides (`docs/Simulateur_perception_charge.pptx`) ; soutenance Safran 02/12 + retours + plan P1–P7.
- 26/11 : LiDAR RoboSense : 17 modèles + prix (classeur `docs/specs_capteurs_lidar_camera.xlsx`), modèle à lancer de rayons, `lidar_benchmark`, archis L1–L4, étude 3D `lidar_study/` (forêt, BTP).
- 30/11 : radars réels (ARS 548, DRVEGRD 152/169, MR72, IWR6843, EchoFlight), `radar_benchmark`, archis mixtes R1–R4, campagnes MC radars + mixtes :
  - C_ARS548 : 1,15 kg / 50 W, ligne HT ~120 m (116 m fumée), ~7 s d'avance en air clair ;
  - R3 (ARS 548 + 2 EMX) meilleur compromis air clair (ligne 200 m) mais 21 fausses pistes en forêt (végétation) ;
  - R4 (ARS 548 + EchoFlight) meilleur en fumée, 15,7 k€ / 104 W.
- Caméras réelles, thermiques, événementielles, télémètres + archis légères V1–V7 + MC caméras (niveau détection) :
  - V1 (Airy + RPi GS 16 mm) : 0,70 kg / 25 W / 1,3 k€, vitesse max sûre 52–61 km/h ; faible en fumée (ligne ~52 m) ;
  - V2 voit le plus loin (126 m) ; thermique chère pour peu de portée de jour.
- Coût (`price_eur`) dans catalogue + budget plateau (P1 partiel). Fiches capteurs dans le classeur (P2 partiel).
- 03/12 : bibliothèque Simulink (`simulink/`) : 56 capteurs en blocs, banc 10 emplacements, vue 3D, bilan kg/W/€, calculateur auto (Orin Nano / NX / AGX, règle hyp.), vitesse max sûre (P6 partiel) ; `comparer_architectures`.
- 03/12 : P1 tableau des hypothèses `docs/hypotheses.md` (86 hyp. ; plus sensibles : pixels sur cible fil, SER lignes, fumée caméras/LiDAR, décélération essaim, réflectivité LiDAR) [ML].
- 03/12 : import du simulateur dans le repo GitHub (1 commit, [RK]) ; dossier `suivi/` + `CLAUDE.md` [ML].
- 03/12 : P5 note algos `docs/algorithmes.md` (lecture seule, fichier:ligne) : toolbox = IMU/GNSS, EKF `insfilterMARG`, `trackerGNN`/`trackerJPDA`, `initcvekf`/`initekfimm`, `trackFuser` ; maison = modèles capteurs, regroupement χ², CPA/TTC, GOSPA, MC, vitesse max ; 12 questions Safran probables + réponses [ML].
- 03/12 : Simulink, orientation et visualisation [RK] :
  - blocs capteurs : liste « Direction » (défaut catalogue, avant, gauche, bas…) + curseurs lacet / site / roulis + x y z ; descripteur 7 colonnes (roulis), ancien format accepté ;
  - bloc « Schéma des champs » : vues dessus / côté, carte azimut × site (angles morts, enveloppe à 30 et 100 m), montage 3D ; mis à jour en direct à chaque réglage, PNG au lancement ;
  - bloc « Vol 3D animé » : trajectoire rectiligne dans la scène, points vus image par image, 1re détection des câbles, vidéo MP4 (V4 : caméra télé 70 m, Airy 30 m) ;
  - tests : `test_simulink_blocs` 6/6, `tester_blocs(false)` 56/56, `test_cameras` 9/9 ; résultats `comparer_architectures` inchangés.
- 06/12 : réponse au mail Novalta (retours 02/12) : définition du préavis, 6 questions (référence des 4 s, champ, fréquence, types de capteurs, masse) [RK].
- 08/12 : réponses Novalta reportées ici (DÉCISIONS PRISES) et dans `03` (Q25–Q28) [RK].

- 09/12 : choix d'architecture sur l'exigence 40 m (`docs/choix_architecture_40m.md`) : base proposée LiDAR Airy + 3 caméras RPi GS 6 mm (2 types, ±67°) ; banc `camera_benchmark` : pylône 48,7 m / 2,26 s, drone 100,3 m / 4,84 s, 12/12 menaces vues ; 0,76 kg / 31 W / 1,95 k€ avec Orin NX (défaut du composeur) [RK].
- 09/12 : modèle d'identification (`docs/identification.md`) : classe observée par détection caméra selon les pixels sur l'objet (hyp. 20 px pour 0,9, H87–H91), fusion d'identité par groupe et par piste (Bayes), métriques d'identification par menace ; scénario forêt : 8/11 menaces identifiées à ≥ 40 m, 4/11 avec mauvaise classe confirmée (cause : association piste–groupe en forêt dense) ; `test_identification` 5/5 [RK].
- 14/12 : deck soutenance 3 « algorithmes » (13 slides + notes) : modèles capteurs, sources des formules, Sensor Fusion Toolbox (GNN/JPDA/IMM, réglages vs défauts), vue multi-capteurs (VIO/LIO non simulés, Q24) ; hors repo (`soutenance3/`) [ML].
- 16/12 : guide de démo réunion `docs/demo_reunion_algorithmes.md` : déroulé 30 min, blocs Simulink et appels MATLAB à montrer (TB / maison), chiffres à citer, préparation ; non testé (pas de MATLAB) [ML].
- 16/12 : `docs/principe_capteurs.md` : principe radar (FMCW, 24 / 60 / 77–79 GHz), LiDAR (rotatif, dôme, MEMS, SPAD, flash), caméra (pixels sur l'objet, stéréo, global shutter) ; coût / masse / conso par solution [ML].
- 16/12 : `docs/archi_camera_radar.md` (papier) : caméra 120° 1,6 Mpx n'identifie pas à 40 m (≈ 10 px sur un pylône, hyp. 20 px) ; archis CR0–CR2 (CR1 = ARS 548 + 3 × GS 6 mm ≈ 1,2 kg / 40 W / 2,8 k€ contre 0,69 kg / 23 W / 1,42 k€ base LiDAR) ; état de l'art fusion (objet, détection type CenterFusion, BEV) ; Q31 [ML].
- 16/12 : `docs/charge_calcul.md` (P4, papier) : la détection d'objets sur image domine ; Orin Nano possible avec YOLOv8n INT8 ou fenêtres guidées par le LiDAR ; pas de réduction à 640 px sans recalcul ; « SED » non identifiée (Q32) [ML].
- 16/12 : calculs MATLAB (S2, `main` fd3a152) : CR1 1,27 kg / 49 W / 3,3 k€, alerte à temps 3/3 conducteurs ; base Airy + 3 × GS 6 mm 0,91 kg / 37 W / 1,95 k€, 1/3 seulement (93 / 39 / 26 m), 5 fausses alertes ; 0/3 conducteurs identifiés (déduits des pylônes) ; « 8/11 à 40 m » non retrouvé sur S2 ; guide de démo : toutes les commandes OK, `tester_blocs(false)` 56/56 ; `scenario_config` ignore 'figures' ; bilan CR2 choisit un Orin Nano (règle incohérente) [ML].
- 16/12 : ménage : doublon `docs/plateau_capteurs-1.md` supprimé ; README (racine, liste des docs) [ML].
- 16/12 : essais base LiDAR sur S2 (3 graines, `docs/resultats_calc_16-12.md`) : Airy + 3 × GS 6 mm tient le préavis 2,2 s sur 2/9 conducteurs, IMM ou confirmation [2 3] n’y changent rien (plus de fausses alertes) ; + caméra GS 16 mm dans l’axe (1,12 kg / 38 W / 2,04 k€) : 9/9, alerte à 50–125 m ; fausses alertes 9–15 / min à traiter ; option `cfg.confirm` ajoutée à `run_perception_scenario` ; `test_perception` 27/27 [ML].
- 16/12 : scénario unique `SU` (`scenario_config('SU')`, `run_SU`, monde `foret_chantier`) : forêt + ligne HT de S2, sans panache, puis chantier (flèche de grue qui coupe la route, mât, bâtiment, engins) ; option `figures` dans `scenario_config` ; test `testScenarioUniqueWorld` ; `docs/scenario_unique.md` [ML].
- 16/12 : simulateur aligné sur Novalta 08/12 + scénario unique (`rk/scenario-unique`) [RK] :
  - `init/exigences.m` = source unique (V 50 km/h, arrêt 4 s → 3,47 m/s², volume R 10 m × H 15 m, identification 40 m de la charge, préavis 2,2 s, 5/10 Hz, champ ±60° / −30° +10°, système < 5 kg) ; branché dans `collision_envelope`, `perception_metrics`, `lidar_benchmark`, `sensor_budget` (masse système avec IMU + batterie, champ exigé, préavis ; anciennes exigences : argument 'ancien'), `sl_bilan`, `SL_VitesseMax`, `sl_schema_champs` ;
  - scénario `SU` de [ML] repris tel quel + grand arbre de 46 m en lisière sur la route (seule menace « arbre ») : 5 menaces ; référence des bancs (`lidar_benchmark` par défaut sur SU) ;
  - architectures `V8` (Airy + 3 × GS 6 mm) et `V8_AXE` (+ GS 16 mm axe) ; `init/choisir_calculateur.m` : Orin NX jamais choisi (Nano ≤ 1,5 Mpts/s et 4 caméras, AGX au-delà signalé) ;
  - banc SU (`evaluation/scenario_unique`) : V8 0,69 kg (système 1,02 kg), dernière menace détectée à 47 m, préavis 2,7 s, 5/5 ; V1 et V8_AXE 130 m ; Airy seul 29 m (non conforme) ;
  - identification : classe dans le pisteur (fusion de classe Bayes de `trackerGNN`), étiquette caméra portée par l'objet mesuré par le LiDAR sur son rayon de visée, ligne identifiée par ses pylônes, vérité géométrique ; `identification_benchmark` sur SU : V8 5/5 menaces identifiées à ≥ 40 m (44–52 m), 2 mauvaises classes (conducteurs), 5 fausses alertes ; V8_AXE pareil mais 16 fausses alertes (la télé ne classe que ce que le LiDAR mesure) ; V1 2/5 (pylône hors champ télé) ; anciennes méthodes : 74–104 m, artefact de la caméra mono (distance ±15 %) : explique le « 8/11 à 40 m » du 09/12 ;
  - tests : `test_exigences` (nouveau), `test_cameras` + V8, `test_perception` (anciennes exigences explicites) ; `run_all_tests` OK, `tester_blocs(false)` 56/56 ; hypothèses H70–H85 mises à jour, H87–H95 (renumérotées : H80–H84 déjà pris).- 17/12 : bloc Simulink « Fusion et suivi » (`SL_FusionSuivi`, `sl_fusion_suivi`, branche `rk/bloc-fusion-suivi`) [RK] :
  - lance la chaîne complète (EKF plateau → détections → classe caméra → regroupement → pisteur → identité → risque → métriques) sur le plateau du modèle ; sortie [identifiées ≥ 40 m, menaces, préavis min, fausses alertes] + `R_fusion` ;
  - listes au double-clic : scénario (SU, S2, S3, S3b), localisation (EKF / vraie), association (GNN / JPDA), filtre (EKF CV / IMM), fusion (centralisée / décentralisée `trackFuser`), classe (Bayes toolbox / aucune), étiquette caméra (guidée LiDAR / groupe 3D), identité (pisteur / a posteriori), seuils pisteur ; combinaison non prise en charge → avertissement + identité a posteriori ;
  - `exemple_V8.slx` (Airy + 3 × GS 6 mm + bloc) ; `construire_bibliotheque({'exemple_V8'})` construit un exemple sans toucher la bibliothèque ; `perception_charge_lib.slx` non modifiée ;
  - `run_perception_scenario` accepte `cfg.tracker`, `cfg.identite`, architecture en struct ; doc `simulink/README.md` ; test `testFusionSuiviBloc`.
- 20/12 : kit caméras Arducam B0331 (4 × OV9782 synchronisées, 1 sortie MIPI) [RK] :
  - `init/sensor_catalog_camera_kits.m` (hors classeur, à reporter après accord) : `cam_ard_ov9782_28` (75°), `_5mm` (42°), `_6mm` (35,5°) ; calculateur `cpu_pi5_hailo8` + règle `choisir_calculateur(A,'pi5')` ;
  - archis K2 (2 × 75°), K3 (3 × 42°), K4 (4 × 35,5°) + Airy, Pi 5 + Hailo-8 ; `scenarios/etude_kit_arducam.m` ;
  - SU (graine 7) : V8 5/5, 2,2 s, 5 FA ; K2 4/5, 1,4 s ; K3 5/5, 2,0 s (< 2,2 s) ; **K4 5/5 à ≥ 40 m, 2,9 s, 4 FA, ident. théorique 52 m, ±70°, 0,68 kg / 25 W / 1,4 k€ (Pi 5)** ; `docs/kit_arducam.md`.
- 20/12 : `docs/architecture_perception.md` : architecture retenue, E/S des blocs, format de la liste d'objets proposé, algo de fusion, hypothèses [RK].


## EN COURS
- Prise en compte retours 02/12 (P1–P7), recentrés sur le scénario unique 16/12.
- Arbitrages client : Q1, Q4, Q9, Q14, Q15, Q20–Q30, Q32.

- Préparer la réunion Novalta (focus algorithmes) : répétition complète sous MATLAB du guide `docs/demo_reunion_algorithmes.md` [ML].

## À FAIRE
Répartition proposée 16/12 [ML] (Antoine = Ro-Khepri [RK]), acceptée par [RK] le 16/12.
- Scénario unique : `SU` fait [ML] + grand arbre [RK] ; reste : classe « bâtiment » au catalogue (à décider ensemble), scène Simulink forêt + chantier [RK].
- Novalta 08/12 : fait en MATLAB [RK] ; reste le classeur « Paramètres » (18 m, 1,5 m/s², 1 s) et les blocs déjà posés dans `perception_charge_lib.slx` / exemples (valeurs enregistrées) : reconstruire la bibliothèque après avoir prévenu l'autre [RK].
- Slide « exigences » du PowerPoint + mise à jour scénario unique [ML].
- Identification sémantique (bâtiments, arbres, objets conséquents ; pylônes → câbles) [RK] :
  - conducteurs : classe « ligne » par la géométrie du nuage LiDAR (2 mauvaises classes restantes sur SU) ; plusieurs pistes par objet haut (grand arbre : 3) ; budget de classification par trame ; bloc Simulink (prévenir l'autre avant `perception_charge_lib.slx`) [RK] ;
  - images de segmentation AirSim du scénario unique (forêt + ligne HT + chantier) pour entraîner / tester un détecteur type YOLO, matrice de confusion à la place de l'hyp. 20 px (hors repo) [ML].
- Filtrage sol/végétation (fausses pistes LiDAR en forêt) : sur SU, V8 0 fausse piste, 5 fausses alertes [RK].
- Base LiDAR + caméras : remonter l'alerte sur les conducteurs HT (1/3 à temps sur S2) : tester REF + GS 16 mm dans l'axe, filtre IMM, logique de confirmation ; sur S2 puis le scénario unique [ML]. Note [RK] 16/12 : sur SU avec les exigences Novalta, V8 a un préavis de 2,7 s sur les conducteurs (exigé 2,2 s).
- P1 suite : remplir la colonne « nouvelle valeur / source » de `docs/hypotheses.md` ; confirmer hyp. sensibles : SER des lignes (radar), « pixels sur cible » (caméras), réflectivités LiDAR, prix manquants (E2, DRVEGRD) [ML].
- P4 suite : mesurer YOLOv8 (TensorRT FP16 / INT8, tuiles pleine résolution) sur une carte Orin Nano si disponible ; remplacer la règle hyp. de `choisir_calculateur` par un budget en images / s (avec [RK]) ; « SED » : Q32 [ML].
- P5 suite (option) : Doppler radar dans le pisteur ; régler P_D / fouillis JPDA et transitions IMM ; comparer `gospa_metric` à `trackGOSPAMetric` (`docs/algorithmes.md` § 8) [ML].
- P6 : vitesse max sûre en simulation temporelle sur le scénario unique (Simulink : vol 3D animé en ligne droite, mais vitesse max encore calculée sur 1 trame) [RK].
- P7 : AirSim caméra de profondeur + limite flux caméra ; décor du scénario unique (forêt, ligne HT, chantier) [ML].
- Bloc « Fusion et suivi » dans `perception_charge_lib.slx` et le banc : reconstruction complète (`construire_bibliotheque`) après accord [ML] (fichier binaire) ; scène Simulink forêt + chantier à brancher dessus [RK].
- Kit Arducam : reporter les caméras OV9782 au classeur (après accord [ML]) ; Monte-Carlo K4 vs V8 ; caméras latérales à −15° (champ V) ; mesurer YOLO 4 × 1280 × 800 à 10 Hz sur Pi 5 + Hailo-8 [RK].
- Interface YOLO : le modèle caméra du simulateur doit sortir le format YOLO brut (boîtes px, class_id, score), rattachement aux objets dans la fusion, pour brancher un vrai YOLO sans rien changer [RK].
- AirSim : acquisition temps réel (surveillance des points décalés) → dataset → calcul des déplacements hors ligne ; cluster Centaure EMSE (nœud visu Quadro P4000, GPU P100/A100) : demander l'accès [ML].
- Roulis des capteurs : aujourd'hui Simulink seulement ; à porter dans `sensor_architecture` et les campagnes MC si besoin [RK].
- Ménage repo suite : fichiers .mat/.log versionnés (décider ensemble : résultats gardés ou non) ; renommer configs capteurs A–D (≠ architectures A–D soutenance 1) [ML].
- Retiré 16/12 (simplification Novalta, gardé en option dans le code) : P3 scénario incendie, cas oiseaux, scénario menace latérale, fumée, nuit.

## DÉCISIONS PRISES
- Cœur = MATLAB ; Simulink = blocs d'exploration d'architectures ; AirSim = complément visuel.
- Toolboxes : mixte (capteurs à la main, Sensor Fusion pour suivi/filtres).
- Valeurs plausibles en attendant Safran, centralisées dans `init/` + classeur, marquées « hyp. ».
- Tout reste paramétrable ; options non retenues gardées dans le simulateur.
- 26/11 : phase 1 = capteurs sur la charge ; drones non simulés ; charge utile hors périmètre.
- Fusion centralisée, GNN + IMM (JPDA option, GNN + CV repli).
- Recommandation actuelle (à revoir après 08/12 et 16/12 : scénario unique sans fumée, jour seul, 2 types de capteurs max, C_ARS548 en compte 3 avec la thermique) : base radar = C_ARS548 ; base légère = V1 ; R3 si masse et filtrage végétation acceptables. Remplace « config C ».
- Intrus plus rapides que l'essaim exclus.
- 02/12 (Safran) : cas de référence = incendie (remplacé le 16/12 par le scénario unique) ; 30 m = bon ordre de grandeur courte portée ; archi cible = radar ~100 m + capteurs ~30 m ; démarrer bas coût ; coût, masse, conso = critères explicites ; caméra événementielle écartée (gardée en option dans le catalogue) ; fonction de levage → budget perception réduit ; calculateur embarquable, Orin NX écarté, pistes Orin Nano, Qualcomm ; pistes capteurs RoboSense Airy, YellowScan.
- 03/12 : référence simulateur = repo GitHub ; suivi dans `suivi/` du repo ; publication mixte : push direct sur main pour suivi/doc, branche + PR relue pour code, Simulink, classeur, résultats.
- 06/12 (équipe, mail Novalta) : distance d'identification = distance obstacle – centre de la charge ; préavis = identification (traitements compris) → entrée dans le volume protégé ; latence = 1re mesure → identification.
- Novalta (mail retours 02/12 + réponses 08/12) :
  - fonctions : détecter ; identifier et caractériser (obligatoire : bâtiments, arbres, objets conséquents ; option : obstacles mobiles type nuées d'oiseaux, fumée) ; câbles HT déduits des pylônes ; localiser par rapport à la charge ;
  - jour seulement : nuit et caméra thermique écartées (gardées en option dans le catalogue) ; validation sur scénarios de jour en zones peu peuplées : rural, forêt, chantier ;
  - 2 types de capteurs max ; plusieurs capteurs d'un même type autorisés ; caméra stéréo = 1 type (hyp. : le type caméra) ;
  - vitesse 50 km/h ; arrêt en 4 s (≈ 3,5 m/s², ≈ 28 m : leurs 27,5 m) ;
  - volume protégé : cylindre R 10 m, H 15 m, charge au centre (remplace l'hyp. 18 m ; Q27) ;
  - identification ≥ 30 m (= 40 m de la charge si comptés depuis le bord ; Novalta écrit 35 m : Q25) ;
  - champ : H ±60° autour de l'avant ; V +10° / −30° (sens : Q26) ; au-delà de ~50 m, axe de vol nécessaire, couverture large facultative ;
  - fréquence de la fonction complète (capteurs, traitement, filtrage) par obstacle suivi : 5 Hz min, 10 Hz cible ;
  - masse du système complet (capteurs, IMU, batteries, calculateurs) < 5 kg ;
  - livrables : principe de chaque type de capteur retenu, coût / masse / conso de chaque solution ; étudier aussi caméra + radar.
- 16/12 (Novalta, rapporté par [ML]) : simulation simplifiée, un seul scénario : l'essaim traverse une forêt avec une ligne HT, puis arrive sur le chantier. Cas oiseaux, incendie / fumée, nuit retirés de l'étude (gardés en option dans le simulateur, non évalués).
- 16/12 (équipe) : prochaine réunion Novalta centrée sur les algorithmes et les blocs MATLAB / Simulink utilisés ; présentation en direct du simulateur pour montrer et expliquer ce qui est fait.
- 16/12 (Novalta, rapporté par [ML]) : base LiDAR + caméras = priorité ; solution caméra + radar écartée (trop coûteuse), gardée en option dans le simulateur et dans `docs/archi_camera_radar.md`.
- 20/12 (équipe, retours Safran rapportés par [RK]) : interface vers l'essaim gérée par Safran, nous proposons la liste d'objets (`docs/architecture_perception.md`) ; câbles HT déduits des pylônes (confirmé) ; caméras = classification seule (détection et localisation par le LiDAR) ; caméras légèrement décalées acceptées, recalage sur l'horloge GPS ; pas de stéréo exigée ; caméras = kit Arducam synchronisé ; calculateur visé Raspberry Pi 5 + NPU, à confirmer par la puissance nécessaire ; calcul centralisé sur la charge.
