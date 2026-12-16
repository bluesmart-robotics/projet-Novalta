# Principe des capteurs étudiés : radar, LiDAR, caméra

Rédigé le 16/12/2026 [ML]. Livrable demandé par Novalta le 08/12 : « principe de chaque type de capteur retenu, coût / masse / conso de chaque solution ».

Chiffres des capteurs : classeur `docs/specs_capteurs_lidar_camera.xlsx` (feuilles LiDAR, Radar, Caméras), `docs/radars_reels.md`, `docs/cameras_reelles.md`. Chiffres des architectures : `docs/choix_architecture_40m.md`. Les ordres de grandeur physiques ci-dessous sont des résultats classiques (manuels radar / LiDAR / vision). Ce qui reste à vérifier est marqué **(à vérifier)**.

Cadre depuis le 16/12 : jour seulement, pas de fumée, 2 types de capteurs au plus, système complet < 5 kg, scénario unique forêt + ligne HT + chantier.

---

## 1. Radar

### 1.1 Principe

Le radar émet une onde radio et mesure l'écho. Les radars étudiés sont des **FMCW** : la fréquence émise monte en rampe (« chirp »), l'écart de fréquence entre l'émis et le reçu donne la distance.

| Grandeur | Formule | Conséquence |
|---|---|---|
| Distance | ΔR = c / (2B), B = largeur de bande du chirp | 1 GHz → 15 cm ; 4 GHz → 3,75 cm ; 250 MHz → 60 cm |
| Vitesse radiale (Doppler) | f_D = 2 v_r / λ | Mesure directe de la vitesse d'approche, sans dériver la position |
| Résolution angulaire | θ ≈ λ / D, D = taille de l'antenne | Plus la fréquence est haute, plus l'antenne est petite à résolution égale |
| Portée | P_reçue ∝ SER / R⁴ ⇒ R ∝ SER^¼ | Doubler la portée demande 16 fois plus de SER ou de puissance |

Forces : mesure directe de la distance **et** de la vitesse, insensible à la lumière, à la poussière et à la fumée. Faiblesses : résolution angulaire de quelques degrés (un obstacle = quelques points), site souvent pauvre, pas d'identification fine (forme, classe), câbles fins à faible SER (hyp. 0,1 m²), sauf en incidence normale.

### 1.2 Pourquoi telle fréquence

| Bande | Largeur utile | λ | Où on la trouve | Pour nous |
|---|---|---|---|---|
| **24 GHz** (24,0–24,25 GHz) | ~250 MHz | 12,5 mm | Radars industriels, anti-drone (Echodyne EchoFlight) | Résolution en distance ~60 cm ; antennes 3 fois plus grandes qu'à 77 GHz pour la même finesse angulaire. EchoFlight : très longue portée mais 0,82 kg, 45 W, ~8,8 k€ |
| **60 GHz** (57–64 GHz) | jusqu'à ~7 GHz | 5 mm | Capteurs de présence, intérieur, module tout-en-un (TI IWR6843AOP) | Très fine en distance, très petit (antenne dans le boîtier), mais faible puissance : ~15 m sur une personne (hyp.) ; absorption par l'oxygène (~15 dB/km). Inutile au-delà de quelques dizaines de mètres |
| **76–77 GHz** | ~1 GHz | 3,9 mm | Radar automobile longue portée (Continental ARS 548, smartmicro DRVEGRD 152, Nanoradar MR72) | Le compromis : 100–300 m, antenne compacte, écosystème automobile (prix, robustesse). Base de toutes nos architectures radar |
| **77–81 GHz** | ~4 GHz | 3,8 mm | Radar automobile courte portée, haute résolution (DRVEGRD 169) | Résolution 3,75 cm, portée plus courte (95 m sur voiture) |

En résumé : **24 GHz** = longue portée mais encombrant ; **60 GHz** = très fin mais courte portée ; **77–79 GHz** = le bon compromis portée / taille / prix pour 40–100 m.

**(à vérifier)** La bande 76–81 GHz est réglementée en Europe pour les véhicules routiers ; son usage sur un aéronef n'est pas couvert par ces textes. À poser à Novalta si le radar est retenu.

### 1.3 Radars du catalogue

| Radar | Bande | Champ | Portée sur ligne HT (hyp. SER 0,1 m²) | Masse / puissance | Prix |
|---|---|---|---|---|---|
| Continental ARS 548 | 76–77 GHz | 100° × 28° | 95 m | 0,53 kg / 18 W | 2 254 € HT |
| smartmicro DRVEGRD 152 | 76–77 GHz | 100° × 20° | 41 m | 0,20 kg / 7 W | sur devis |
| smartmicro DRVEGRD 169 | 77–81 GHz | 130° × 15° | 30 m | 0,19 kg / 5 W | sur devis |
| Nanoradar MR72 | 76–77 GHz | 112° × 14° | 22 m | 0,09 kg / 2,5 W | 143 € HT |
| TI IWR6843AOP | 60–64 GHz | 120° × 120° | 8 m | 0,08 kg / 3 W (hyp.) | 157 € HT |
| Echodyne EchoFlight | 24 GHz | 120° × 80° | 669 m | 0,82 kg / 45 W | ~8 800 € HT (est.) |

---

## 2. LiDAR

### 2.1 Principe

Le LiDAR émet des impulsions laser infrarouges et chronomètre leur retour (temps de vol) : R = c·t / 2. Chaque tir donne un point 3D précis (quelques cm). Un balayage donne un **nuage de points**.

| Grandeur | Formule / ordre de grandeur | Conséquence |
|---|---|---|
| Portée | cible étendue : P_reçue ∝ ρ / R² ⇒ R ∝ √ρ (ρ = réflectivité) | Les fiches donnent la portée à 10 % de réflectivité |
| Objet fin | n'est vu que si un rayon le touche : espacement des rayons à la distance R = R × résolution angulaire | Un câble de 2,5 cm passe entre deux nappes d'un LiDAR peu résolu (Airy : 6 points sur les câbles dans la scène BTP, EMX : ~2 000) |
| Longueur d'onde | 905 / 940 nm (silicium, bon marché) ; 1 550 nm (InGaAs, plus cher, plus de puissance autorisée pour l'œil) | Tous nos RoboSense sont à 905 ou 940 nm |

Forces : géométrie 3D directe et précise, forme des objets, jour et nuit. Faiblesses : portée limitée sur cibles sombres, fils fins selon la résolution, débit de points élevé à traiter, dégradé par fumée / poussière dense (hors cadre depuis le 16/12).

### 2.2 Rotatif contre solid-state

| Technologie | Principe | Exemples (catalogue) | + | − |
|---|---|---|---|---|
| **Mécanique rotatif 360°** | Une colonne de lasers tourne | Helios 16 / 32, Ruby Plus, Fairy | Champ 360°, mature | Pièces tournantes (usure, vibrations), lourd pour les versions longue portée (Ruby Plus 1,9 kg) |
| **Rotatif hémisphérique (dôme)** | Colonne inclinée qui couvre une demi-sphère | **Airy**, Bpearl | Voit tout le proche (sol, côtés, dessous) en un capteur, léger (Airy 230 g, 8 W) | Courte portée (30 m à 10 %), résolution faible au loin |
| **Semi-solide MEMS** | Un micro-miroir oscillant balaie un champ frontal | M1, M1 Plus, M2, MX | Longue portée (150–200 m), champ frontal 120° × 25°, peu de pièces en mouvement | Champ frontal seulement, ~0,7 kg / 15 W |
| **Numérique SPAD + VCSEL** | Matrices d'émetteurs (VCSEL) et de détecteurs à photon unique (SPAD) sur puce | EM4, EMX | Résolution élevée, portée 200–300 m | Prix 2,6–4,4 k€ |
| **Tout solid-state (flash)** | Le champ entier est éclairé d'un coup, sans balayage mécanique | E1, E1R, E2 | Aucune pièce mobile (robuste aux vibrations), compact | L'énergie est répartie sur tout le champ : portée courte (30 m) |

Pour une charge suspendue qui se balance et vibre, le **solid-state** est attractif en robustesse, mais la portée courte limite son rôle au proche. Le dôme Airy reste le meilleur rapport couverture / masse / prix pour le proche.

---

## 3. Caméra (visible, jour)

### 3.1 Principe

La caméra est **passive** : elle mesure la lumière, pas la distance. Chaque pixel voit un angle IFOV = champ / nombre de pixels.

| Grandeur | Formule | Conséquence |
|---|---|---|
| Pixels sur l'objet | n = S / (R · IFOV) | Identifier demande assez de pixels : hyp. 20 px pour 90 % de bonne classe (H80, Q29) |
| Distance (mono) | estimée (taille connue, sol, mouvement) | ±15 % (hyp.) ; la distance précise vient du LiDAR ou du radar |
| Distance (stéréo) | σ_Z = Z² · σ_d / (f · B) | L'erreur croît avec le carré de la distance ; base 50 cm pour viser loin |
| Obturateur | global shutter : tous les pixels exposés en même temps | Pas de déformation des objets en mouvement (vol à 14 m/s, balancement) : choix GS retenu |

Forces : seul capteur qui **identifie** (arbre, pylône, bâtiment) par la forme, la texture, la couleur ; très léger, très bon marché, haute résolution angulaire. Faiblesses : jour seulement (le cadre actuel), pas de distance directe, éblouissement, calcul d'inférence (réseau de type YOLO) sur le calculateur.

### 3.2 Caméras du catalogue utilisées dans les architectures retenues

| Caméra | Champ | Pixels | Masse / puissance | Prix | Pylône identifiable à (hyp. 20 px) |
|---|---|---|---|---|---|
| RPi Global Shutter + 6 mm | 45° × 35° | 1 456 px | 94 g / 1 W | 66 € HT | ~56 m (R, `choix_architecture_40m.md`) |
| RPi Global Shutter + 16 mm | 18° × 13° | 1 456 px | 175 g / 1 W | 88 € HT | ~116 m dans l'axe (R) |

---

## 4. Rôle de chaque capteur dans la chaîne

| Fonction (exigence 08/12) | Radar | LiDAR | Caméra |
|---|---|---|---|
| Détecter | oui, loin | oui, proche à moyen | oui (sans distance) |
| Localiser par rapport à la charge | oui (distance, angle grossier) | oui, précis | angles précis, distance estimée |
| Identifier (arbre, pylône, bâtiment) | non | partiel (forme) | **oui** |
| Câbles HT | faible (SER) | selon résolution | via les pylônes (déduits) |
| Vitesse des mobiles | **directe (Doppler)** | par suivi | par suivi |

Avec 2 types au plus, la caméra est indispensable pour identifier. Le second type sert à mesurer la distance : **LiDAR** (précis, léger avec l'Airy) ou **radar** (Doppler, longue portée, plus lourd et plus cher).

---

## 5. Coût, masse, consommation par solution

Capteurs + calculateur, + 20 % d'intégration sauf mention. Source : `docs/choix_architecture_40m.md` (09/12), `docs/cameras_reelles.md`, `02`.

| Solution | Types | Masse | Puissance | Coût | Statut |
|---|---|---|---|---|---|
| **Airy + 3 × caméra GS 6 mm** (Orin NX) | LiDAR + caméra | 0,76 kg | 31 W | 1,95 k€ | **Base proposée 09/12** |
| idem avec Orin Nano | LiDAR + caméra | 0,69 kg | 23 W | 1,42 k€ | Si la charge de calcul tient (P4) |
| V1 : Airy + caméra GS 16 mm | LiDAR + caméra | 0,70 kg | 25 W | 1,3 k€ | Ancienne base légère ; ne couvre pas ±60° pour identifier |
| 2 × ARS 548 + 3 × GS 6 mm | radar + caméra | ≈ 1,6 kg (hyp.) | ≈ 55 W (hyp.) | ≈ 5,0 k€ (hyp.) | Option caméra + radar (demande 08/12), à simuler |
| C_ARS548 (radar + télé + thermique) | 3 types | 1,15 kg | 50 W | > 5 k€ | Hors cadre 08/12 (3 types, thermique) |

Toutes ces solutions tiennent sous **5 kg**, mais IMU et batterie ne sont pas encore comptées (Q4). La batterie dépend de la durée de vol : à 31 W, chaque heure demande ~31 Wh, soit ~0,2 kg avec une densité de 150–200 Wh/kg (hyp.).
