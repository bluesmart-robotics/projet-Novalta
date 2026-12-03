# Blocs Simulink : explorer les architectures capteurs de la charge

Chaque capteur du catalogue (`sensor_catalog`) est un bloc Simulink. On compose une architecture en reliant des blocs, on lance le modèle, et on obtient :

- la **vue 3D** : cônes de vue et ce que voit chaque capteur dans une scène ;
- la **vue de côté** : sites couverts par chaque capteur ;
- le **bilan du plateau** : masse, puissance, prix ;
- la **vitesse maximale sûre** de l'essaim avec cette architecture.

## Démarrer

```matlab
>> startup_sim                          % ajoute aussi le dossier simulink au chemin
>> open_system('exemple_airy_camera_tele')   % puis Run (temps final 0)
```

Modèles prêts à lancer :

| Modèle | Architecture |
|---|---|
| `banc_architectures` | **banc à 10 emplacements déjà câblés** (3 LiDAR, 2 radars, 2 caméras, 1 thermique, 1 événementielle, 1 télémètre) : on choisit le modèle de chaque emplacement dans sa liste, ou « (aucun capteur) » pour le vider, puis Run. Par défaut : Airy + caméra RPi GS 16 mm (V1) |
| `exemple_airy_seul` | Airy (dôme sous la charge) |
| `exemple_airy_camera_tele` | Airy + caméra télé frontale |
| `exemple_airy_mx` | Airy + LiDAR MX frontal |
| `exemple_R3` | R3 : ARS 548 + 2 EMX empilés (+6° / -6°), pour comparaison |
| `exemple_V1` | V1 : Airy + caméra télé global shutter Raspberry Pi 16 mm |
| `exemple_V3` | V3 : Airy + stéréo longue base maison (2 caméras GS 16 mm, base 50 cm) |
| `exemple_V4` | V4 : Airy + caméra RPi GS 16 mm + télémètre TF03 dans l'axe |

Les figures sont enregistrées dans `simulink\figures\` (`<modèle>_3d.png`, `_cote.png`, `_vitesse.png`). Le détail du bilan s'affiche dans la fenêtre de commande.

## Changer de capteur, en mettre plusieurs

Chaque bloc capteur a une liste « Modèle » qui contient tous les capteurs de sa famille et « (aucun capteur) ». Six familles : 19 LiDAR, 9 radars, 14 caméras (visible, stéréo, ToF), 5 caméras thermiques, 5 caméras événementielles, 4 télémètres laser (les caméras, thermiques, événementielles et télémètres réels viennent de la feuille « Caméras » du classeur, voir `docs\cameras_reelles.md`).

- **Changer de capteur** : double-clic sur le bloc, autre modèle dans la liste, Run. Laisser cochée la case « Montage par défaut du catalogue » : le nouveau capteur prend alors sa pose habituelle (frontal à -5°, dôme vers l'avant et le bas, 360° à plat) sans rien régler.
- **Vider un emplacement** : choisir « (aucun capteur) ». Le bloc reste câblé mais ne compte plus. Cela permet de comparer avec ou sans un capteur sans retoucher le schéma.
- **Plusieurs LiDAR ou radars** : utiliser plusieurs blocs, ou le banc `banc_architectures`. Pour deux capteurs identiques empilés, décocher « montage par défaut » et leur donner des sites différents, par exemple +6 et -6.
- **Blocs « au choix »** (en haut de la bibliothèque) : LiDAR, radar, caméra, thermique, événementielle ou télémètre à choisir dans la liste. Les blocs nommés (Airy, MX, ARS 548, RPi GS 16 mm, Boson 640 18°, TF03…) sont les mêmes, avec un modèle déjà choisi.

## Composer une architecture

Le plus simple est de partir du banc ou d'un exemple et de l'enregistrer sous un autre nom.

1. Ouvrir la bibliothèque : `open_system('perception_charge_lib')`, ou dans le Library Browser, rubrique « Perception de la charge ».
2. Glisser les capteurs voulus (LiDAR en bleu, radars en orange, caméras en vert, thermiques en rose, événementielles en mauve, télémètres en gris).
3. Double-cliquer sur chaque capteur pour régler :
   - **Modèle** : la liste permet de changer de capteur sans changer de bloc ;
   - **Montage par défaut** : coché, la pose du catalogue est utilisée ; décoché, on règle les trois champs suivants ;
   - **Position** [x y z] sur le plateau (m) ;
   - **Lacet** (°) ;
   - **Site** (°).
4. Relier les capteurs au bloc **Plateau capteurs**. Son nombre d'entrées doit être égal au nombre de capteurs (double-clic).
5. Relier le Plateau aux analyses :
   - **Vue 3D**, entrée 1 ; la **Scène** va sur l'entrée 2 ;
   - **Bilan du plateau**, relié à un bloc Display ;
   - **Vitesse max sûre**, reliée à un bloc Display.
6. Régler la simulation sur temps final 0, solveur à pas fixe discret (déjà fait dans les exemples), puis Run.

### Conventions de montage

- **Repère du plateau** : x vers l'avant (sens de vol), y à gauche, z vers le haut. Lacet positif vers la gauche.
- **Site**, selon le type de capteur :
  - capteur frontal (LiDAR avant, radar, caméra, télémètre) : site de la visée, positif vers le haut. Par défaut, les caméras étroites (champ vertical < 30°) et les télémètres visent l'horizon (0°), les autres -5° ;
  - dôme (Airy, Bpearl) : site de l'axe du dôme. -30 = dôme vers l'avant et le bas, -90 = vers le bas ;
  - LiDAR 360° (Fairy, Helios, Ruby, Mid-360) : site de l'axe de rotation. 90 = monté à plat.

## Ce que calculent les blocs

**Vue 3D** (`sl_trace3d`)
- LiDAR : une trame est simulée par lancer de rayons dans la scène (`lidar_study\simuler_lidar`), avec une portée qui dépend de la réflectivité de l'objet touché.
- Radar, caméras et télémètres : modèle au niveau objet, comme `sensor_model_objet`. Chaque élément de la scène dans le champ et à portée pour sa classe donne une détection (losange radar, carré caméra, triangle thermique, rond événementielle, étoile télémètre). Ce modèle ne tient pas compte des masquages ; la scène est immobile, la caméra événementielle y est donc tracée comme une caméra.
- Les cônes sont tracés jusqu'à 55 m, ou jusqu'à la portée du capteur sur une ligne si elle est plus courte.
- Le bas de la figure donne le nombre de points touchés, dont ceux sur les câbles : c'est là qu'on voit si un LiDAR attrape réellement les fils fins.

**Bilan du plateau** (`sl_bilan`)
- Total : capteurs + calculateur + 20 % pour les fixations, câbles et conversion d'énergie (même règle que `sensor_budget`).
- Choix automatique du calculateur (hypothèse) :
  - Orin Nano jusqu'à 1,5 million de points LiDAR par seconde et une caméra (thermique, événementielle et ToF comptent comme des caméras ; un télémètre non) ;
  - Orin NX jusqu'à 6 millions de points par seconde ;
  - AGX Orin au-delà.

**Vitesse max sûre** (`sl_bilan`)
- C'est la plus grande vitesse v telle que `portée >= marge + v × réaction + v² / (2 × décélération)`.
- Paramètres par défaut : marge de 18 m (enveloppe), réaction de 1 s, décélération de 1,5 m/s².
- **Portée utile** d'une classe (depuis le 03/12/2026) : la plus grande distance d à laquelle toute la section de l'enveloppe (±18 m en largeur, de -5,4 à +6,2 m en hauteur) est vue par des capteurs qui portent à d et dont les cadences cumulées atteignent 10 Hz. Pour la ligne, seule la hauteur compte (un fil qui croise la route traverse le champ). Un capteur étroit (télé, télémètre) ne compte donc que là où il couvre l'enveloppe ; deux capteurs côte à côte se complètent ; deux capteurs empilés additionnent leur cadence. Pour les LiDAR, radars et caméras grand angle, le résultat est le même qu'avant (calcul « dans l'axe », toujours disponible : `sl_bilan(A, struct('couverture', 'axe'))`).
- La portée par classe d'obstacle est celle du catalogue (modèle objet).
- On garde la classe la plus limitante parmi terrain / arbre, pylône / mât, ligne et drone.

## Comparer beaucoup d'architectures en quelques secondes

```matlab
>> comparer_architectures
```

Le script fait le même calcul que les blocs Bilan et Vitesse max, sans Simulink. Il produit `figures\comparaison_architectures.png` et un fichier `.csv`. La liste des architectures se modifie en tête du script ; elle contient les architectures légères V1 à V7 et d'autres combinaisons Airy + caméra.

## Ajouter un capteur ou une scène

- **Capteur** : l'ajouter au catalogue (classeur : feuilles « LiDAR », « Radar » ou « Caméras », puis `make_lidar_rs_catalog`, `make_radar_catalog` ou `make_camera_catalog` ; ou `init\sensor_catalog.m`), puis lancer :

  ```matlab
  >> clear sl_catalogue
  >> construire_bibliotheque
  ```

  Le script reconstruit la bibliothèque et les exemples.
- **Scène** : écrire `scene_xxx.m` sur le modèle de `lidar_study\scene_btp.m`, l'ajouter dans `sl_scenes.m`, puis relancer `construire_bibliotheque`.

## Vérifier tous les blocs

```matlab
>> T = tester_blocs        % les 56 capteurs : masque, bilan, vitesse max, vue 3D (≈ 3 min)
>> T = tester_blocs(false) % sans la vue 3D (quelques secondes)
```

## Limites

- **Câbles fins** : la vitesse max utilise la portée du catalogue. Celle-ci ne tient pas compte de la géométrie : un câble de 2,5 cm peut passer entre deux nappes d'un LiDAR peu résolu. C'est la vue 3D qui le montre. Dans la scène BTP, sur une trame, l'Airy touche 6 points sur les câbles, contre environ 400 pour le MX et environ 2 000 pour chaque EMX.
- **Caméras** : les portées viennent du modèle « pixels sur cible » calé sur les caméras génériques (`docs\cameras_reelles.md`). Une caméra mono ne mesure pas la distance : elle l'estime à ±15 %. Elle ne fonctionne que de jour. Un télémètre mesure la distance mais dans un faisceau de 0,5° : seul, il ne protège pas l'enveloppe.
- **Une seule trame, plateau immobile** : il n'y a ni trajectoire, ni suivi, ni balancement. La simulation dans le temps reste dans les scripts MATLAB (`run_mc_campaign`).
- **Données manquantes du catalogue** :
  - prix inconnus (E2, DRVEGRD) ;
  - débit de points manquant pour le MX : il est estimé à partir de la grille de balayage.

## Fichiers

| Fichier | Rôle |
|---|---|
| `perception_charge_lib.slx` | bibliothèque de blocs |
| `banc_architectures.slx` | banc à 10 emplacements câblés |
| `exemple_*.slx` | modèles prêts à lancer |
| `tester_blocs.m` | vérifie chaque bloc capteur |
| `construire_bibliotheque.m` | (re)construit la bibliothèque, le banc et les exemples depuis le catalogue |
| `comparer_architectures.m` | comparaison rapide, figure et tableau |
| `SL_Vue3D.m`, `SL_Budget.m`, `SL_VitesseMax.m` | blocs d'analyse (System objects, exécution interprétée) |
| `sl_catalogue.m`, `sl_capteur_bloc.m`, `sl_montage_defaut.m` | capteurs du catalogue et masque des blocs |
| `sl_scenes.m`, `sl_scene_bloc.m` | scènes 3D |
| `sl_architecture.m`, `sl_bilan.m`, `sl_bilan_afficher.m` | architecture, bilan, vitesse max |
| `sl_trace3d.m`, `sl_figure_vitesse.m` | figures |
| `slblocks.m` | déclaration dans le Library Browser |
