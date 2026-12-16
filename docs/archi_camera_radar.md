# Architecture caméra + radar : analyse et état de l'art

> **Décision Novalta (16/12) : solution radar écartée, trop coûteuse. La base LiDAR + caméras reste la priorité.** Ce document est gardé comme trace de l'étude demandée le 08/12 ; les architectures CR restent jouables dans le simulateur (option).

Rédigé le 16/12/2026 [ML]. Demande Novalta du 08/12 : étudier aussi une solution **caméra + radar**, sur la base « C_ARS548 sans la thermique + caméra grand angle 120° », et la comparer à LiDAR + caméras. § 1 et le tableau de tête du § 2 sont sur papier ; les résultats MATLAB du 16/12 sont au § 2.

---

## 1. La demande face aux exigences du 08/12

| Exigence | ARS 548 seul | + 1 caméra 120° (1456 px) | Verdict |
|---|---|---|---|
| Champ H ±60° | 100° (±50°) | 120° | Radar : ±50° seulement. Caméra : OK |
| Champ V +10° / −30° (Q26) | 28° (±14°) | selon l'optique | Radar : ne voit pas sous −14° |
| Identifier à 40 m (arbre 0,5 m, pylône 0,6 m) | non (pas de classe) | pylône ≈ 10 px à 40 m, arbre ≈ 9 px | **Non** avec l'hyp. 20 px : identification vers 20 m seulement |
| ≥ 5 Hz, 10 Hz visés | 20 Hz | 30 Hz | OK |
| 2 types max | radar + caméra | | OK |

Calcul « pixels sur l'objet » : IFOV = 120° / 1456 px = 1,44 mrad ; à 40 m, un pixel couvre 5,8 cm ; un pylône de 0,6 m fait ~10 px (hyp. H80 : 20 px pour 90 % de bonne classe).

**Conséquence.** Une seule caméra 120° de 1,6 Mpx ne suffit pas pour identifier à 40 m. Il faut ~2 800 px sur 120° : une caméra 4K (3 840 px, ~27 px sur le pylône) ou 3 caméras de 45° (la solution de la base LiDAR, `docs/choix_architecture_40m.md`). Le catalogue n'a pas de caméra visible mono à 120° : la plus large est la ZED X Mini (stéréo, 110°), puis la SIYI A8 (81°).

---

## 2. Architectures caméra + radar proposées

Calcul papier : capteurs + Orin Nano (0,18 kg / 12 W / ~350 €), + 20 % sur masse et puissance (règle `sensor_budget`), prix sans intégration.

| Nom | Composition | Champ H | Masse | Puissance | Prix | Commentaire |
|---|---|---|---|---|---|---|
| CR0 (demande littérale) | ARS 548 + caméra 4K 120° | radar ±50°, caméra ±60° | ~1,0 kg | ~40 W | ~2,9 k€ (caméra 4K hyp. 300 €) | Caméra à ajouter au classeur (prévenir avant de modifier) ; calcul de détection 4K lourd (§ 3) |
| **CR1** | ARS 548 + 3 × GS 6 mm (0°, ±45°, site −10°) | radar ±50°, caméras ±67° | ~1,2 kg | ~40 W | ~2,8 k€ | Mêmes caméras que la base LiDAR : comparaison directe LiDAR contre radar |
| CR2 | 2 × ARS 548 (±20°) + 3 × GS 6 mm | radar ±70°, caméras ±67° | ~1,8 kg | ~61 W | ~5,1 k€ | Couvre ±60° au radar aussi ; ≈ 2,6 fois plus lourd que la base LiDAR |
| Référence | **Airy + 3 × GS 6 mm** (Orin Nano) | ±67° (caméras), 360° proche (LiDAR) | 0,69 kg | 23 W | 1,42 k€ | Base proposée 09/12 |

### Ce que le radar apporte, ce qu'il coûte

| Pour le radar | Contre le radar |
|---|---|
| Portée : pylône ~239 m, ligne HT ~95 m (hyp. SER) contre ~30 m pour l'Airy | Masse ×1,7 à ×2,6, puissance ×1,7 à ×2,7, prix ×2 à ×3,6 |
| Vitesse radiale directe (Doppler) : utile pour les mobiles | Mobiles et fumée devenus optionnels (08/12, 16/12) |
| Insensible à la lumière (contre-jour) | Résolution angulaire de quelques degrés : séparer arbres et pylône en forêt est difficile ; échos du sol et de la végétation (fouillis) non modélisés physiquement |
| | Ne voit pas sous −14° (sol, cimes sous la trajectoire) : à confirmer avec Q26 |
| | Usage aéroporté de la bande 76–81 GHz à vérifier (`docs/principe_capteurs.md` § 1.2) |

### Résultats MATLAB du 16/12 (S2 forêt + ligne HT, `main` fd3a152, rapport hors repo)

Bilans `sensor_budget` (+20 % d'intégration inclus ; sans marge : 1,06 / 1,52 / 0,76 kg) :

| Archi | Masse | Puissance | Coût | Calculateur choisi |
|---|---|---|---|---|
| CR1 | 1,27 kg | 49 W | 3 327 € | Orin NX |
| CR2 | 1,83 kg | 61 W | 5 054 € | Orin Nano (incohérent : plus de capteurs, plus petit calculateur ; règle à vérifier) |
| REF (Airy + 3 × GS 6 mm) | 0,91 kg | 37 W | 1 950 € | Orin NX |

Banc de détection sans pisteur (`camera_benchmark`, 3 menaces = les 3 conducteurs HT) :

| Archi | 1re détection | Préavis |
|---|---|---|
| CR1 | 116–123 m | 7,1–7,6 s |
| CR2 | 115–122 m | 7,0–7,5 s |
| REF | 49–50 m | 2,3–2,4 s |

Chaîne complète avec suivi et identification (`run_perception_scenario`) :

| Archi | Alerte sur les 3 conducteurs | ≥ 2,2 s | Fausses alertes | Conducteurs identifiés |
|---|---|---|---|---|
| CR1 | 94–102 m (5,5–6,1 s) | 3/3 | 1 (2,1 / min) | 0/3 (1 mauvaise classe confirmée) |
| REF | 93 / 39 / 26 m (5,5 / 1,6 / 0,6 s) | **1/3** | 5 (10,7 / min) | 0/3 (3 mauvaises classes confirmées) |

**Lecture.**
- Sur les câbles HT, le radar fait nettement mieux : préavis ~3 fois plus long sans pisteur, et 3/3 alertes à temps dans la chaîne complète contre 1/3 pour la base LiDAR. La base LiDAR détecte à ~50 m, mais la marge est mangée par la confirmation de piste.
- Prix : +0,36 kg, +12 W, +1,4 k€ pour CR1 par rapport à REF (bilans ci-dessus).
- Aucune des deux n'identifie les conducteurs : normal, Novalta demande de les **déduire des pylônes**. L'identification des pylônes et des arbres reste à évaluer sur le scénario unique.
- Le « 8/11 menaces identifiées à ≥ 40 m » du 09/12 ne se retrouve pas sur S2 : à revoir avec [RK].
- Base LiDAR retenue (16/12) malgré ce résultat : à améliorer sur les conducteurs (caméra télé GS 16 mm dans l'axe, filtre IMM, confirmation de piste). L'argument radar à garder en réserve : préavis ~3 fois plus long sur les câbles.

---

## 3. État de l'art de la fusion caméra + radar

Trois niveaux de fusion, du plus simple au plus lourd :

| Niveau | Principe | Exemples | Pour nous |
|---|---|---|---|
| **Objet (tardive)** | Chaque capteur produit ses objets ; on associe les listes (distance, angle) puis on suit | Pratique industrielle classique (radar auto + caméra) | Simple, coût borné ; c'est ce que fait déjà le simulateur au niveau des pistes |
| **Détection (intermédiaire)** | Les points radar sont projetés dans l'image ; la boîte caméra reçoit la distance et la vitesse du radar | CenterFusion (Nabati et Qi, WACV 2021) : association des points radar aux centres d'objets détectés dans l'image | **Recommandé** : la caméra donne la classe, le radar la distance ; proche de notre regroupement χ² + identification par piste |
| **Caractéristiques (profonde)** | Réseau qui fusionne image et carte radar, souvent en vue de dessus (BEV) | CRF-Net (Nobis et al., 2019), CRN (Kim et al., ICCV 2023) | Meilleures performances sur jeux de données routiers (nuScenes) ; demande des données annotées et un GPU : hors de portée du projet |

Points communs des revues récentes :
- le radar est **épars** (quelques points par objet) et bruité en angle : la fusion repose sur la caméra pour la forme et la classe, le radar pour la distance et la vitesse ;
- l'association radar ↔ image est la difficulté principale (écart d'angle, hauteur inconnue pour un radar 2D) ;
- les jeux de données sont routiers : rien sur des obstacles aériens (pylônes, câbles) vus depuis un aéronef.

Sources :
- [Radar-Camera Fusion for Object Detection and Semantic Segmentation in Autonomous Driving: A Comprehensive Review (arXiv 2304.10410)](https://arxiv.org/abs/2304.10410)
- [Radar and Camera Fusion for Object Detection and Tracking: A Comprehensive Survey (arXiv 2410.19872)](https://arxiv.org/abs/2410.19872)
- [Vision-RADAR fusion for Robotics BEV Detections: A Survey (arXiv 2302.06643)](https://arxiv.org/abs/2302.06643)
- [A Survey of Deep Learning Based Radar and Vision Fusion for 3D Object Detection in Autonomous Driving (arXiv 2406.00714)](https://arxiv.org/abs/2406.00714)

---

## 4. Commandes MATLAB (lancées le 16/12)

Les compositions existent déjà sans modifier le code (`sensor_architecture`, syntaxe `capteur@lacet@site`).

```matlab
startup_sim
CR1  = 'RADAR_ARS548+cam_rpi_gs6@0@-10+cam_rpi_gs6@45@-10+cam_rpi_gs6@-45@-10';
CR2  = 'CAM_RPI_GS6+radar_ars548@20@0+radar_ars548@-20@0+cam_rpi_gs6@45@-10+cam_rpi_gs6@-45@-10';
REF  = 'LIDAR_AIRY+cam_rpi_gs6@0@-10+cam_rpi_gs6@45@-10+cam_rpi_gs6@-45@-10';
sensor_budget(CR1); sensor_budget(CR2); sensor_budget(REF)          % masse, puissance, coût
camera_benchmark('ref', {CR1, CR2, REF}, 'scenarios', {'S2'})          % 1re détection
cfg = scenario_config('S2', 'arch', CR1); cfg.figures = false;          % 'figures' n'est pas accepté par scenario_config
R = run_perception_scenario(cfg);                                      % chaîne complète avec identification
```

Remarque CR2 : la base `CAM_RPI_GS6` place la caméra centrale avec son montage par défaut (pas −10°). Si l'écart compte, ajouter un cas `CR2` dans `init/sensor_architecture.m` (branche + PR).

À comparer : distance d'identification par menace (`identification_metrics`), fausses pistes en forêt, masse / puissance / coût. Puis reprendre sur le scénario unique quand il existera ([RK]).

---

## 5. Questions pour Novalta

Ouvertes et utiles aussi pour la base LiDAR : Q26 (sens du champ vertical), Q29 (résolution pour identifier), Q30 (identifier sur 120° ou seulement dans l'axe). Usage aéroporté de la bande 76–81 GHz : sans objet tant que le radar est écarté.
