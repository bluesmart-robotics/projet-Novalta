# Caméras : kit Arducam synchronisé (20/12/2026)

## Pourquoi

Les cartes visées (Raspberry Pi 5, Jetson Orin Nano, RUBIK Pi 3) n'ont que 2 entrées caméra MIPI. Or l'identification sur ±60° demande 3 caméras ou plus. Le kit Arducam **B0331** résout ce point :
- 4 caméras couleur global shutter OV9782 (1280 × 800, pixel 3 µm) ;
- une carte Camarray qui assemble les 4 images, **synchronisées par matériel**, en une seule sortie MIPI CSI-2 ;
- débit annoncé : 5120 × 800 à 35 img/s, donc chaque caméra en pleine résolution.

Décision équipe 20/12 : passer au kit Arducam synchronisé. Ce document compare trois façons de l'utiliser à la base V8.

## Variantes simulées (`sensor_architecture('K2' | 'K3' | 'K4')`)

| Archi | Caméras | Objectif (HFOV) | Lacets | Calculateur |
|---|---|---|---|---|
| V8 (base 16/12) | 3 × RPi GS IMX296 (1456 px) | 6 mm (45°) | 0°, ±45° | Orin Nano |
| K2 | 2 × OV9782 | 2,8 mm d'origine (75°) | ±30° | Pi 5 + Hailo-8 |
| K3 | 3 × OV9782 | M12 5 mm (42°, hyp.) | 0°, ±42° | Pi 5 + Hailo-8 |
| K4 | 4 × OV9782 (kit complet) | M12 6 mm (35,5°, hyp.) | ±17,5°, ±52,5° | Pi 5 + Hailo-8 |

Toutes ces variantes gardent le LiDAR Airy, avec des caméras au bord du plateau inclinées de −10°. Les caméras du kit sont décrites dans `init/sensor_catalog_camera_kits.m`, écrit à la main parce que le classeur partagé n'est pas encore modifié : elles sont à y reporter après accord. L'étude se relance avec `scenarios/etude_kit_arducam.m`.

## Résultats (20/12, scénario unique SU, graine 7)

| Archi | Distance d'identification théorique* | Couverture H | Champ V | Identifiées ≥ 40 m (SU) | Préavis min (exig. 2,2 s) | Fausses alertes | Masse / puissance / prix (Pi 5)** |
|---|---|---|---|---|---|---|---|
| V8 | 46 m | ±67,5° | −27° / +7° | 5 / 5 | 2,2 s | 5 | 0,73 kg / 25,2 W / 1 240 € |
| K2 | **24 m** | ±67,5° | −33° / +13° | 4 / 5 | **1,4 s** | 4 | 0,54 kg / 23,3 W / 1 182 € |
| K3 | 44 m | ±63° | −23° / +3° | 5 / 5 | **2,0 s** | 6 | 0,61 kg / 24,1 W / 1 296 € |
| **K4** | **52 m** | **±70°** | −21° / +1° | **5 / 5** | **2,9 s** | **4** | 0,68 kg / 25,0 W / 1 380 € |

\* 20 px sur un arbre de 0,5 m (H80). \*\* Plateau complet par `sl_bilan` : capteurs + calculateur + 20 % de frais, sans IMU ni batterie. Avec l'Orin Nano : +0,1 kg, +2,4 W, +180 € environ. Le fichier `evaluation/kit_arducam.csv` contient les deux bilans.

![Kit Arducam](figures/kit_arducam.png)

## Lecture

- **K2 (objectifs d'origine) est écarté.** Le champ de 75° étale trop les pixels : l'identification tombe vers 24 m, et en simulation une menace n'est pas identifiée et le préavis tombe à 1,4 s.
- **K4 est recommandé.** Les 4 caméras du kit avec des objectifs 6 mm donnent le meilleur compromis : identification théorique à 52 m, ±70° couverts, et dans le SU 5/5 identifiées, 2,9 s de préavis et 4 fausses alertes. Le plateau est même un peu plus léger que V8 avec la Pi 5. Le kit comptant 4 caméras, la quatrième ne coûte presque rien.
- **K3 est juste.** Il identifie 5/5, mais son préavis de 2,0 s est sous l'exigence et sa marge d'identification à 44 m est faible.
- **Champ vertical.** Il est plus étroit qu'avec V8. Avec un site de −10°, K4 couvre −21° à +1°, pour une exigence de −30° / +10°. Le LiDAR Airy (90° vertical) assure la détection en dessous. L'identification sous −21° est hors champ caméra : on peut incliner les caméras latérales à −15°, à vérifier.

## Hypothèses à valider

- **H96 :** objectifs M12 5 mm / 6 mm montés sur les OV9782 du kit. Champ calculé pour un capteur 3,84 × 2,40 mm, sans distorsion. Mise au point et vignettage à vérifier.
- **H97 :** masse 0,06 kg et puissance 0,7 W par caméra, carte Camarray comprise. Prix : ~300 $ le kit (prix constaté du kit monochrome B0267 équivalent), plus 15 € par objectif.
- **H98 :** Pi 5 + AI HAT+ 26 TOPS. 0,10 kg et 10 W (hyp.), 190 $ au prix de liste. Débit YOLO sur 4 × 1280 × 800 à 10 Hz suffisant, à mesurer.
- Résultat obtenu sur un seul tirage (graine 7) : à confirmer en Monte-Carlo.
