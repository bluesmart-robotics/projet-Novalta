# Perception longue portée : capteurs, chaîne de traitement, métriques

> **Historique (avant le 26/11/2026).** Ce document décrit l'étude faite avec les capteurs montés sur les drones en orbite. Depuis le 26/11/2026, les capteurs sont sur le plateau fixe (la charge) et la dynamique des drones n'est plus simulée : voir `plateau_capteurs.md`. Le catalogue capteurs, le modèle de détection et les algorithmes de suivi restent valables ; les chiffres de couverture, de revisite et de budget par drone ne le sont plus. Résultats archivés dans `evaluation\archive_capteurs_drones\`.

## Capteurs (`init\sensor_catalog.m`, `init\sensor_architecture.m`)

Chaque drone porte **3 capteurs à secteur avant**, plus un calculateur. La charge instrumentée est une option (`init_sensor_params(arch, 1)`) : IMU, GNSS, baromètre, LiDAR Mid-360, ToF, ultrason, utilisés en S1.

Toutes les valeurs sont des **hypothèses plausibles** tirées de fiches constructeur publiques. Pour brancher les vraies valeurs, il suffit de modifier `sensor_catalog.m`.

| Capteur | Modèle de référence | Hz | Champ H | Portée drone / ligne / pylône [m] | kg | W | Fumée | Nuit |
|---|---|---|---|---|---|---|---|---|
| lidar_avia | Livox Avia | 20 | 70° | 90 / 60 / 150 | 0,55 | 9 | 0,3 | 1 |
| lidar_mid360 | Livox Mid-360 | 10 | 360° | 25 / 15 / 40 | 0,30 | 6,5 | 0,3 | 1 |
| radar_60g | TI IWR6843AOP | 30 | 120° | 35 / 15 / 60 | 0,08 | 3 | 0,95 | 1 |
| radar_77g | classe ARS548 | 20 | 100° | 120 / 80 / 200 | 0,70 | 20 | 0,95 | 1 |
| cam_stereo | classe ZED X Mini | 30 | 110° | 50 / 20 / 60 | 0,20 | 4 | 0,15 | 0,2 |
| cam_tele | IMX 12 Mpx, 16 mm | 30 | 30° | 150 / 80 / 200 | 0,10 | 2,5 | 0,15 | 0,2 |
| cam_thermal | FLIR Boson 640 | 30 | 50° | 70 / 25 / 60 | 0,08 | 1 | 1 | 1 |
| cam_event | Prophesee IMX636 | 200 | 70° | 50 / 15 / 30 | 0,06 | 1,5 | 0,3 | 0,6 |
| cpu_orin_nx | Jetson Orin NX 16 Go | – | – | – | 0,25 | 20 | – | – |

Architectures, avec 20 % ajoutés pour l'intégration (fixations, câbles, conversion) :

| Arch. | Capteurs par drone | kg / drone | W / drone | Essaim N4 |
|---|---|---|---|---|
| A | stéréo + thermique + radar 60 GHz | 0,73 | 34 | 2,9 kg / 137 W |
| B | LiDAR Avia + stéréo + radar 60 GHz | 1,30 | 43 | 5,2 kg / 172 W |
| C | radar 77 GHz + caméra télé + thermique | 1,36 | 52 | 5,4 kg / 208 W |
| D | LiDAR Avia + radar 77 GHz + caméra événementielle | 1,87 | 61 | 7,5 kg / 242 W |

Même l'architecture D ne représente que 3,7 % de la masse du drone (50 kg) et 0,3 % de sa puissance propulsive (20 kW). Une heure de vol coûte environ 0,3 kg de batterie Li-ion. Ce n'est donc pas le budget qui limite le choix. Pour l'afficher : `sensor_budget('all')`.

## Modèle de détection (`drone_sensor_detections`)

Le modèle travaille au niveau de l'objet : il n'y a ni rendu d'image ni nuage dense. Pour chaque capteur, à sa cadence :

1. **Pose.** Position du drone plus bras de levier. L'axe de visée suit le cap et la pente du drone, plus le montage (lacet, site). Le roulis est supposé compensé.
2. **Point visé.** Pour chaque obstacle, on prend le point le plus proche (`world_closest_points`, vectorisé).
3. **Visibilité.** Le point doit être :
   - dans le champ ;
   - à portée de sa classe, cette portée étant multipliée par le facteur fumée (densité le long de la ligne de visée, `smoke_density`) et par le facteur nuit ;
   - non masqué par le relief.
4. **Détection.** Pd = pd_near / (1 + (r/portée)^8).
5. **Mesure.** Distance, azimut et site sont bruités, puis convertis en position monde avec leur covariance (plus 0,3 m pour l'étendue de l'objet).
   - Stéréo : σ_r = z² σ_d / (f b).
   - Mono, thermique, événementielle : distance estimée par la taille apparente (15 à 25 %).
   - Radar : vitesse radiale en plus.
6. **LiDAR.** Plusieurs points par objet.
7. **Fausses alarmes.** Tirage de Poisson uniforme dans le champ.

Comme les drones tournent à environ 3,8 rad/s, chaque secteur avant balaie tout l'horizon en 1,7 s. C'est ce qui donne une couverture complète sans capteur à 360°.

## Chaîne de perception (`run_tracker`, `assess_collision_risk`)

À chaque pas de 50 ms (20 Hz) :

1. **Regroupement** (`cluster_detections`). Les détections de tous les capteurs et de tous les drones sont regroupées. Deux détections sont liées si elles sont à moins de 2,5 m, ou si elles sont statistiquement compatibles à moins de 15 m. Chaque groupe est fusionné par moyenne pondérée par l'information. C'est la représentation partagée, centralisée.
2. **Segmentation.** Les groupes situés sous la tranche de vol (sol, canopée) ou à plus de 250 m sont écartés.
3. **Suivi.** `trackerGNN` (Sensor Fusion and Tracking Toolbox), avec `initcvekf` (S2) ou IMM `initekfimm` (S3, S3b). Confirmation 3/5, suppression 20/25. Variantes comparables : `trackerJPDA` (`'assoc', 'jpda'`) et mode décentralisé (`'mode', 'decentral'` : un pisteur par drone, fusion de pistes `trackFuser` par intersection de covariances à 5 Hz). Comparaison chiffrée et choix : `docs\choix_algorithmes.md`.
4. **Risque.** Pour chaque piste confirmée, on prédit à vitesse constante. Une piste à moins de 1,5 m/s est considérée immobile. On calcule ensuite le CPA et le TTC par rapport à l'**enveloppe** de l'essaim : un cylindre qui suit le centre, de rayon R + demi-envergure + 5 m, qui va du dessous de la charge − 5 m jusqu'aux drones + 5 m. Il contient les drones, les câbles et la charge.
   - Niveau 1 (information) : TTC ≤ 7,2 s, soit 100 m à 13,9 m/s.
   - Niveau 2 (alerte) : TTC ≤ 4 s.
   - Niveau 3 (danger) : TTC ≤ 2,2 s, soit 30 m.

## Environnements (`init_world`) et scénarios (`scenario_config`)

| Env. | Contenu | Scénario |
|---|---|---|
| foret | 250 arbres de 15 à 30 m, ligne HT (une portée coupe le couloir, pylône à 25 m du trajet), mât de 70 m, engin forestier à 3 m/s, panache de fumée | S2 : pylône et lignes en croisière |
| montagne | vallée entre deux crêtes, sommet sur le trajet, ligne HT, mât, camion à 6 m/s | S3 : drone intrus à 10 m/s et drone en attente |
| mer | mer plate, éolienne de 110 m, navire à 4 m/s | S3b : 8 goélands à 6–12 m/s, trajectoires sinueuses |
| depose | zone de dépose (S1, LiDAR de la charge) | S1 |

Options : `init_world(env, 'smoke', 0.7, 'night', 1)`. Tous les mobiles sont plus lents que l'essaim.

## Métriques (`perception_metrics`) et résultats de la campagne

Une **menace** est un obstacle dont la trajectoire vraie entre dans l'enveloppe, le guidage n'évitant rien. Pour chaque menace, on mesure :
- la distance de première détection ;
- le moment de la première piste confirmée ;
- le temps d'alerte, c'est-à-dire le temps entre la première alerte (niveau ≥ 1) et l'entrée dans l'enveloppe ;
- la fréquence de mise à jour effective.

Pour les mobiles, on mesure aussi le RMS du suivi et l'erreur de prédiction à 1 s et à 3 s.

Les fausses alertes sont séparées en deux catégories : pistes « fantômes » (issues de fausses détections) et quasi-collisions (objets réels qui frôlent l'enveloppe sans y entrer).

Pour reproduire la campagne : `run_perception_campaign('reset')`, puis `run_perception_campaign('S2','clair','ABCD')`, etc., puis `campaign_summary`.

| Cas | A | B | C | D |
|---|---|---|---|---|
| S2 ligne HT, air clair : 1re détection / temps d'alerte | 32 m / −0,2 s | 75 m / 2,9 s | 106 m / 4,8 s | 100 m / 4,4 s |
| S2 dans la fumée (0,7) | 29 m / 0,0 s | 38 m / 0,3 s | 104 m / 3,3 s | 94 m / 4,0 s |
| S2 de nuit | 32 m / 0,4 s | 72 m / 2,6 s | 95 m / 4,2 s | 94 m / 3,9 s |
| S3 drone intrus | 96 m / 3,1 s | 123 m / 4,8 s | 189 m / 6,9 s | 154 m / 6,5 s |
| S3b oiseaux (pire cas) | 55 m / 1,1 s | 59 m / 1,1 s | 85 m / 2,0 s | 71 m / 1,8 s |
| Fréquence effective | 6–13 Hz | 13–15 Hz | 11–14 Hz | 15–16 Hz |
| Pistes fantômes (S2 / S3 / S3b) | 2 / 0 / 3 | 0 / 0 / 1 | 1 / 0 / 0 | 9 / 8 / 10 |
| S3 : RMS, prédiction 1 s / 3 s | 3,5 m, 7,4 / 19,6 m | 3,5 m, 6,4 / 14,5 m | 2,9 m, 3,2 / 6,6 m | 2,7 m, 12,4 / 34,7 m |

**Ce qu'il faut retenir**
- Aucune architecture n'atteint 20 Hz effectifs. Les secteurs avant ne voient un objet donné qu'une partie de chaque tour, d'où 6 à 16 Hz.
- La ligne HT ne déclenche jamais d'alerte 7 s à l'avance. Il faudrait la voir à environ 120 m, alors que les meilleures portées sont de 80 m (radar 77 GHz) et 60 m (LiDAR).
- La vision seule (A) ne voit la ligne qu'à 30 m.
- La fumée élimine les architectures A et B. Le radar 77 GHz (C, D) est presque insensible à la fumée.
- La caméra événementielle (D) produit des pistes fantômes et dégrade la prédiction, faute de mesure de distance.
- Les oiseaux restent le cas le plus dur : petits, vus tard, avec des trajectoires sinueuses.

## Limites connues

- Pas de masquage d'un obstacle par un autre ; seul le relief masque.
- Détection au niveau de l'objet. Les portées et Pd par classe sont des hypothèses, pas des modèles de rendu.
- Les lignes sont des segments droits, sans flèche.
- Pas de biais d'étalonnage entre drones ni de retard de transmission. La fusion est centralisée et idéale.
- Depuis la campagne Monte-Carlo, la vérité d'une piste est l'objet le plus proche à moins de 15 m (association géométrique) ; les chiffres de la campagne A/B/C/D ci-dessus (un tirage) utilisaient la vérité portée par les détections.
- Le guidage n'évite pas les obstacles (hors périmètre) : les menaces traversent l'enveloppe.
