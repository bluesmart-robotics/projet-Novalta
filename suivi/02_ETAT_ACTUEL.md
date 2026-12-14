# 02 – ÉTAT ACTUEL (03/12/2026)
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

- 14/12 : deck soutenance 3 « algorithmes » (13 slides + notes) : modèles capteurs, sources des formules, Sensor Fusion Toolbox (GNN/JPDA/IMM, réglages vs défauts), vue multi-capteurs (VIO/LIO non simulés, Q24) ; hors repo (`soutenance3/`) [ML].
## EN COURS
- Prise en compte retours 02/12 (P1–P7).
- Arbitrages client : Q1, Q4, Q7, Q11–Q17.

## À FAIRE
- Interne : répartir les sujets entre Maxime et binôme ; noter le responsable en face de chaque ligne.
- P1 suite : remplir la colonne « nouvelle valeur / source » de `docs/hypotheses.md` ; corriger le choix auto du calculateur (Orin NX écarté mais encore retenu, ex. C_ARS548, R3).
- P3 : scénario incendie dédié (aujourd'hui : panache dans S2 forêt) ; comparer V1 / C_ARS548 / R3 dessus.
- P4 : charge de calcul de la chaîne ramenée à la carte (Orin Nano, Qualcomm) ; remplacer la règle hyp. de choix du calculateur.
- P5 suite (option) : Doppler radar dans le pisteur ; régler P_D / fouillis JPDA et transitions IMM ; comparer `gospa_metric` à `trackGOSPAMetric` (`docs/algorithmes.md` § 8).
- P6 : vitesse max sûre en simulation temporelle (Simulink : vol 3D animé en ligne droite, mais vitesse max encore calculée sur 1 trame).
- P7 : AirSim caméra de profondeur + limite flux caméra.
- Scénario menace latérale (pour juger R1, V7, couverture côtés).
- Filtrage sol/végétation (fausses pistes LiDAR en forêt).
- Alerte vers 7 s ; cas oiseaux (vus tard par toutes les archis légères).
- Confirmer hypothèses sensibles : SER des lignes (radar), « pixels sur cible » (caméras), réflectivités + facteur fumée (LiDAR), prix manquants (E2, DRVEGRD).
- Ménage repo : README (chemin OneDrive périmé), doublon `docs/plateau_capteurs-1.md`, fichiers .mat/.log versionnés.
- Renommer configs capteurs A–D (≠ architectures A–D soutenance 1).
- Préciser « SED » (carte de calcul citée en réunion).
- Roulis des capteurs : aujourd'hui Simulink seulement ; à porter dans `sensor_architecture` et les campagnes MC si besoin [RK].

## DÉCISIONS PRISES
- Cœur = MATLAB ; Simulink = blocs d'exploration d'architectures ; AirSim = complément visuel.
- Toolboxes : mixte (capteurs à la main, Sensor Fusion pour suivi/filtres).
- Valeurs plausibles en attendant Safran, centralisées dans `init/` + classeur, marquées « hyp. ».
- Tout reste paramétrable ; options non retenues gardées dans le simulateur.
- 26/11 : phase 1 = capteurs sur la charge ; drones non simulés ; charge utile hors périmètre.
- Fusion centralisée, GNN + IMM (JPDA option, GNN + CV repli).
- Recommandation actuelle (à valider, voir Q17) : base radar = C_ARS548 ; base légère = V1 ; R3 si masse et filtrage végétation acceptables. Remplace « config C ».
- Intrus plus rapides que l'essaim exclus.
- 02/12 (Safran) : cas de référence = incendie ; 30 m = bon ordre de grandeur courte portée ; archi cible = radar ~100 m + capteurs ~30 m ; démarrer bas coût ; coût, masse, conso = critères explicites ; caméra événementielle écartée (gardée en option dans le catalogue) ; fonction de levage → budget perception réduit ; calculateur embarquable, Orin NX écarté, pistes Orin Nano, Qualcomm ; pistes capteurs RoboSense Airy, YellowScan.
- 03/12 : référence simulateur = repo GitHub ; suivi dans `suivi/` du repo ; publication mixte : push direct sur main pour suivi/doc, branche + PR relue pour code, Simulink, classeur, résultats.
