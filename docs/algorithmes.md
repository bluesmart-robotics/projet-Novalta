# Algorithmes du simulateur : recensement et explications

Rédigé le 03/12/2026 [ML] pour préparer les questions Safran (« être solides sur les algorithmes, notamment la Sensor Fusion and Tracking Toolbox »). Répond à P5 (note algos/toolboxes).

**Méthode.** Recensement par **lecture seule** du code de `main` (commit `3fe042c`) : chaque appel cité est à `fichier:ligne`. MATLAB n'a pas été exécuté pour cette note. Les comportements internes des fonctions MathWorks viennent de leur documentation officielle (liens en § 6) ; ce qui n'a pas pu y être vérifié est marqué **(à vérifier)**. Les chiffres de résultats viennent de `evaluation/mc/algos_synthese.csv` (campagne plateau, déjà calculée).

Légende : **[TB]** = boîte noire de la toolbox MathWorks (on règle des paramètres, on ne code pas l'algorithme) ; **[ML]** = fonction de base MATLAB ; **[MAISON]** = codé par nous.

---

## 0. La chaîne en une figure

```
Monde (vérité : relief, arbres, lignes HT, drones, oiseaux, fumée)          [MAISON]
  │
  ├─ Plateau : trajectoire imposée (ligne droite 50 km/h)                    [MAISON]
  │     ├─ IMU + magnétomètre : imuSensor                                   [TB]
  │     ├─ GNSS : gpsSensor                                                 [TB]
  │     └─ Localisation : EKF insfilterMARG (22 états)                      [TB, réglé par nous]
  │
  ├─ Capteurs de perception : modèles maison (objet ; LiDAR à lancer de rayons)  [MAISON]
  │     └─ Projection dans le monde avec la pose ESTIMÉE + covariance        [MAISON]
  │
  ├─ Regroupement (union-find + test χ²) + fusion par information           [MAISON]
  ├─ objectDetection → trackerGNN (ou trackerJPDA)                          [TB]
  │     └─ filtre par piste : initcvekf (EKF vitesse constante) ou initekfimm (IMM CV/CA/virage)  [TB]
  │     (option décentralisée : 1 pisteur par capteur + trackFuser, intersection de covariances)  [TB]
  ├─ Risque : CPA / TTC vers l'enveloppe cylindrique, 3 niveaux d'alerte    [MAISON]
  └─ Métriques : distance de détection, temps d'alerte, GOSPA, fausses pistes ; Monte-Carlo   [MAISON]

Simulink (exploration d'architectures, 1 trame, sans suivi) : portées, kg/W/€, vitesse max sûre  [MAISON]
```

**Message clé pour Safran.** La toolbox sert au **suivi multi-cibles, aux filtres et à la localisation**. Les **modèles de capteurs, le risque de collision et les métriques sont maison** : aucun `radarDataGenerator`, `visionDetectionGenerator`, `lidarPointCloudGenerator`, `trackGOSPAMetric` ni `trackOSPAMetric` n'est appelé (recherche `grep` sur tout le dépôt hors `_archive/`). C'est cohérent avec la décision « toolboxes : mixte (capteurs à la main, Sensor Fusion pour suivi/filtres) » de `02`.

---

## 1. Tableau de recensement

| # | Brique | Appel | Où | Origine | Paramètres réglés (valeurs) |
|---|---|---|---|---|---|
| 1 | Mesures IMU + magnétomètre | `imuSensor('accel-gyro-mag')`, `accelparams`, `gyroparams`, `magparams` | `functions/sensors/platform_nav_data.m:13-23` | TB | 250 Hz ; accéléro 70 µg/√Hz, instabilité biais 40 µg, biais constant ; gyro 2,8 m°/s/√Hz, 5 °/h ; magnéto 0,04 µT/√Hz (`init/init_sensor_params.m:30-43`, hyp. type ICM-42688-P) |
| 2 | Mesures GNSS | `gpsSensor` | `platform_nav_data.m:28-34` | TB | 10 Hz ; σh 1,5 m, σv 3 m, σvitesse 0,05 m/s, `DecayFactor` 0,999 (`init_sensor_params.m:46-50`, hyp. type NEO-M9N sans RTK) |
| 3 | Localisation du plateau | `insfilterMARG` : `predict`, `fusemag`, `fusegps`, `pose` | `functions/perception/estimate_payload_state.m:20-63` ; réglage `estimate_platform_pose.m:22-24` | TB | Bruits déduits des densités capteur (`:22-23`) ; bruit GNSS vu par le filtre ×3 (position) et ×10 (vitesse) ; `GyroscopeBiasNoise` 1e-10 ; covariances initiales (`:37-38`) |
| 4 | Détection « toolbox » | `objectDetection` | `functions/perception/run_tracker.m:71-73` | TB | Mesure = position 3D du groupe, `MeasurementNoise` = covariance fusionnée |
| 5 | Pisteur GNN | `trackerGNN` | `run_tracker.m:125-127` | TB | `AssignmentThreshold` [50 300] ; `ConfirmationThreshold` [3 5] ; `DeletionThreshold` [20 25] ; `MaxNumTracks` 1000 (défauts `:21-23`) |
| 6 | Pisteur JPDA (option) | `trackerJPDA` | `run_tracker.m:129-131` | TB | Mêmes seuils ; `TrackLogic` 'History' ; `ClutterDensity`, `DetectionProbability` **non réglés** (défauts toolbox) |
| 7 | Filtre vitesse constante | `initcvekf` → `trackingEKF` (`constvel`, `cvmeas`) | `run_tracker.m:142-145` | TB | `ProcessNoise` = 0,5·I3 (σ accélération ≈ 0,7 m/s², hyp. H65) |
| 8 | Filtre IMM | `initekfimm` → `trackingIMM` (CV, CA, virage) | `run_tracker.m:147-149` | TB | **Aucun** : réglages par défaut de la fonction |
| 9 | Fusion de pistes (option décentralisée) | `trackFuser`, `fuserSourceConfiguration` | `run_tracker.m:33-41`, `:85-94` | TB | `StateFusion` 'Intersection' ; `AssignmentThreshold` [50 Inf] ; confirmation [2 3] ; fusion toutes les 0,2 s (H69) |
| 10 | Modèle capteur par défaut (radar, caméras, LiDAR générique) | `sensor_model_objet` | `functions/sensors/models/sensor_model_objet.m` | MAISON | Portée par classe, Pd, bruits, taux de fausses alarmes : catalogue `init/sensor_catalog*.m` |
| 11 | Portée par classe à partir des fiches | équation radar, pixels sur cible, équation LiDAR | `init/radar_catalog_entry.m:31`, `init/camera_catalog_entry.m:33-55`, `init/lidar_catalog_entry.m:37` | MAISON | SER, tailles, nb de pixels, réflectivités (hyp., `docs/hypotheses.md`) |
| 12 | LiDAR à lancer de rayons | `sensor_model_lidar_raycast` | `functions/sensors/models/sensor_model_lidar_raycast.m` | MAISON | Grille de tir de la fiche, `MIN_PTS` 2, `MAX_RAYS_OBJ` 1000, `BEAM_DIV` 0 (`lidar_catalog_entry.m:15-21`) |
| 13 | Lancer de rayons de l'étude 3D (hors chaîne) | `lancer_rayons`, `simuler_lidar` | `lidar_study/` | MAISON | Scène primitives, opacité du feuillage |
| 14 | Projection + covariance monde | — | `functions/sensors/platform_sensor_detections.m:54-73` | MAISON | Étendue objet 0,3 m ; erreur de localisation (≥ 0,5 m, ≥ 0,5°) |
| 15 | Regroupement + fusion des détections | `cluster_detections` | `functions/perception/cluster_detections.m` | MAISON | ε = 2,5 m ; χ²₃(99 %) = 11,34 limité à 15 m ; plancher 0,5 m |
| 16 | Filtrage sol / portée | dans `run_tracker` | `run_tracker.m:62-66` ; `scenarios/run_perception_scenario.m:44` | MAISON | z_min = bas de l'enveloppe − 3 m ; r_max = 250 m |
| 17 | Risque de collision | `collision_envelope`, `assess_collision_risk` | `functions/perception/` | MAISON | Seuils TTC 2,2 / 4 / 7,2 s ; horizon 10 s ; « immobile » si < 1,5 m/s |
| 18 | Métriques | `perception_metrics`, `gospa_metric` (+ `matchpairs` [ML]) | `evaluation/` | MAISON | Association piste–objet 15 m ; GOSPA c = 10 m, p = 2, α = 2, mobiles < 100 m |
| 19 | Monte-Carlo | `run_mc_campaign`, `mc_summary` | `scenarios/`, `evaluation/` | MAISON | Graines fixées, 3 à 8 tirages par cas, détections rejouées entre algos |
| 20 | Vitesse max sûre, bilan kg/W/€, calculateur | `sl_bilan`, `SL_VitesseMax` | `simulink/sl_bilan.m` | MAISON | t_réaction 1 s, décélération 1,5 m/s², marge 18 m, f_min 10 Hz ; règle calculateur (hyp.) `:100-110` |
| 21 | Fumée, relief, mouvements des obstacles (vérité) | `smoke_density`, `terrain_height`, `obstacle_state` | `functions/world/` | MAISON | Panaches cylindriques ; mouvements cv / loiter / wander |

---

## 2. Localisation du plateau (toolbox)

### 2.1 Modèles de mesure IMU et GNSS — `imuSensor`, `gpsSensor` [TB]

- **Principe.** À partir de la trajectoire vraie, la toolbox fabrique des mesures réalistes : bruit blanc (densité de bruit), dérive de biais (instabilité de biais), biais constant, saturation. Le GNSS ajoute une erreur de position **corrélée dans le temps** (processus de Gauss-Markov réglé par `DecayFactor` : 0 = bruit blanc, 1 = marche aléatoire ; ici 0,999 ≈ erreur qui dérive lentement, comme un vrai GNSS sans RTK).
- **Équations clés.** σ par échantillon = densité × √(fréquence) ; erreur GNSS : e_k = DecayFactor·e_{k−1} + bruit.
- **Hypothèses / limites.** Plateau à vitesse constante et sans rotation (`platform_nav_data.m:23`, accélération et vitesse angulaire nulles) ; pas de vibrations, pas de perturbation magnétique (moteurs, câbles électriques), pas de masquage GNSS (vallée, fumée). Valeurs = composants grand public (hyp.).
- **Pourquoi.** Modèles standards, documentés, reproductibles (graine fixée), cohérents avec l'EKF de la même toolbox.

### 2.2 EKF de navigation — `insfilterMARG` [TB, réglé par nous]

- **Principe.** Filtre de Kalman étendu à **22 états** : quaternion d'attitude (1:4), position (5:7), vitesse (8:10), biais gyro (11:13), biais accéléro (14:16), champ magnétique terrestre (17:19), biais magnétomètre (20:22) — ordre vérifié dans la doc et repris par `estimate_payload_state.m:29-36`.
  - `predict` à chaque échantillon IMU (250 Hz) : intégration inertielle (gyro → attitude, accéléro → vitesse → position).
  - `fusemag` à 50 Hz : corrige surtout le **cap**.
  - `fusegps` à 10 Hz : corrige position et vitesse, et indirectement l'attitude et les biais.
- **Équations clés (EKF générique).** Prédiction x̂⁻ = f(x̂, u), P⁻ = F P Fᵀ + Q ; correction K = P⁻Hᵀ(HP⁻Hᵀ + R)⁻¹, x̂ = x̂⁻ + K(z − h(x̂⁻)), P = (I − KH)P⁻. F, H = jacobiennes (d'où « étendu »).
- **Réglages maison** (`estimate_platform_pose.m:17-24`, réglage empirique 26/11) : bruit GNSS vu par le filtre ×3 en position et ×10 en vitesse (l'erreur GNSS est corrélée, un EKF la suppose blanche : sans ce gonflement, il fait trop confiance au GNSS et l'attitude bascule) ; fer dur supposé calibré ; incertitude initiale d'attitude élargie. Erreur initiale imposée : 2 m et 10° de cap.
- **Résultat.** 0,7–0,9 m RMS en position, 3–4° RMS en cap (`02`). Cette erreur est **propagée** aux détections (§ 3.4).
- **Hypothèses / limites.**
  - Plateau **sans manœuvre** : biais et assiette peu observables. Le cap repose sur le magnétomètre.
  - Baromètre simulé dans les paramètres mais **non fusionné** (`estimate_payload_state.m:12`).
  - Le balancement réel de la charge sous les câbles n'est pas simulé.
  - Erreur de cap 3–4° ⇒ obstacle décalé de 5–7 m à 100 m (Q14).
- **Pourquoi ce choix.** Solution standard INS/GNSS, calcul borné, déjà dans la toolbox. `insfilterAsync` (capteurs asynchrones) ou `insEKF` (plus modulaire) seraient des alternatives ; non nécessaires ici (cadences multiples entières).

---

## 3. Capteurs de perception (maison)

### 3.1 Modèle « au niveau objet » — `sensor_model_objet` [MAISON]

Utilisé pour radars, caméras, télémètres et le LiDAR générique (pas pour les LiDAR RoboSense, voir § 3.3).

- **Principe** (`sensor_model_objet.m:30-79`), à chaque trame d'un capteur :
  1. pour chaque obstacle, **point le plus proche** du capteur ;
  2. visible si dans le champ (`:46`), à portée de sa classe × facteurs fumée et nuit (`:50-53`), non masqué par le relief (`:62`, 8 points sur la ligne de visée) ;
  3. tirage de détection avec **Pd(r) = pd_near / (1 + (r / R_eff)⁸)** (`:63`) : ≈ pd_near en deçà de la portée, chute brutale au-delà (Pd = pd_near/2 à r = R_eff) ;
  4. mesure bruitée en (distance, azimut, site) : σ_r = a + b·r + c·r² ; **stéréo** σ_r = r²·σ_disp / (f·B) (`:87-91`) ; radar : vitesse radiale Doppler bruitée (`:95-99`) ; LiDAR : 4 points par objet ;
  5. **fausses alarmes** : nombre ~ Poisson(far_rate × période), positions uniformes dans le champ (`:73-79`, tirage de Knuth `:109-113`).
  - Caméra événementielle : ne voit que si le défilement angulaire dépasse un seuil (`:54-61`).
- **Hypothèses / limites** (à dire franchement) :
  - un objet étendu = **un point** (le plus proche) ; pas de forme, pas de taille apparente ;
  - pas de masquage entre obstacles (seulement par le relief) ;
  - pas de multi-trajets radar, pas de fouillis de sol/végétation physique : le fouillis est remplacé par un taux de fausses alarmes uniforme ;
  - pas de traitement d'image : une caméra « détecte » si l'objet couvre assez de pixels (§ 3.2) ;
  - **la vitesse radiale Doppler est simulée mais pas utilisée par le pisteur** (le pisteur ne reçoit que la position, `run_tracker.m:71`).
- **Pourquoi maison.** Contrôle total et transparence des hypothèses ; rapidité (Monte-Carlo de centaines de tirages) ; un même gabarit pour 56 capteurs du classeur ; point de branchement unique (`model`) pour des modèles plus fins (`docs/brancher_modele_capteur.md`).

### 3.2 Portée par classe depuis les fiches [MAISON]

Une fiche donne une portée pour **une** cible. On en déduit la portée pour chaque classe (arbre, pylône, conducteur, drone, oiseau, véhicule) :

| Capteur | Formule | Où | Physique |
|---|---|---|---|
| Radar | R = R_fiche · (SER_classe / SER_fiche)^(1/4) | `radar_catalog_entry.m:18,31` | Équation radar : puissance reçue ∝ SER / R⁴ ; à même Pd, R ∝ SER^¼ |
| LiDAR | R = min(R_max, R₁₀ · √(ρ / 0,1)) | `lidar_catalog_entry.m:37` | Cible étendue lambertienne : puissance reçue ∝ ρ / R² |
| LiDAR, objet fin (option `BEAM_DIV` > 0) | ρ_eff = ρ · min(1, 2r / (R·θ_div)) | `sensor_model_lidar_raycast.m:92-95` | Le fil ne remplit qu'une partie de la tache du faisceau |
| Caméra | R = S / (N · IFOV), IFOV = champ / pixels traités ; × gain thermique ou événementiel | `camera_catalog_entry.m:45-52` | Il faut N pixels sur la taille S de l'objet (critère type Johnson simplifié) |
| Télémètre | R = R_fiche · √(ρ / ρ_fiche) ; fil : R = (ρ·S·R_fiche² / (ρ_fiche·θ))^(1/3) | `camera_catalog_entry.m:37-41` | Idem LiDAR, mono-faisceau |

- **Limites.** SER, réflectivités, « pixels sur cible » sont les hypothèses **les plus sensibles** du projet (`docs/hypotheses.md`). Fumée = facteur multiplicatif de portée (radar 0,95 ; LiDAR 0,3 ; caméras selon catalogue), sans modèle d'extinction physique (Beer-Lambert non codé).

### 3.3 LiDAR à lancer de rayons — `sensor_model_lidar_raycast` [MAISON]

- **Principe.** On tire les **vrais rayons** de la grille du LiDAR (résolution azimut × site, nombre de nappes de la fiche) et on compte ceux qui touchent chaque obstacle (intersection rayon–cylindre / tube / sphère / boîte, `:329+`). Un conducteur fin n'est vu que si la grille est assez serrée : c'est l'intérêt de ce modèle par rapport au § 3.1.
  - Lancer « fenêtré » : rayons tirés seulement dans le cône angulaire de chaque obstacle à portée (rapidité) ; fils fins traités colonne par colonne de façon exacte ; gros objets sous-échantillonnés au-delà de 1000 rayons (poids k²).
  - Premier impact seulement : masquage par les autres obstacles et par le relief (`:97-107`).
  - Objet détecté si **≥ 2 impacts** dans la trame (`:109`, hyp. `MIN_PTS`).
- **Limites.** Pas d'impacts sur le sol, pas de feuillage semi-transparent dans la chaîne (il l'est dans `lidar_study/`), divergence de faisceau nulle par défaut (rayons idéaux), pas de pluie/poussière/multi-échos ; fausses alarmes Poisson uniformes.
- **Étude 3D séparée** (`lidar_study/lancer_rayons.m`, `simuler_lidar.m`) : même principe, scène de primitives avec sol et opacité du feuillage, pour les nuages de points des figures (forêt, BTP). Hors chaîne de suivi.

### 3.4 Projection dans le monde et covariance [MAISON]

- **Principe** (`platform_sensor_detections.m:54-73`). Mesure (r, az, el) → point monde avec la pose **estimée** du plateau. Covariance par linéarisation (jacobienne J = R_capteur→monde · [u, e_az, e_el]) :
  C = J · diag(σ_r², (r·σ_az)² + (r·σ_cap)², (r·σ_el)²) · Jᵀ + 0,3² I + R_nav.
  L'erreur de cap de la localisation agrandit l'incertitude transverse proportionnellement à la distance ; R_nav ajoute l'erreur de position (≥ 0,5 m).
- **Limite.** Le biais de cap est en réalité **corrélé** entre détections (même erreur pour tout le monde) ; ici il est traité comme un bruit indépendant.

---

## 4. Suivi multi-obstacles

### 4.1 Regroupement et fusion des détections — `cluster_detections` [MAISON]

- **Principe.** Toutes les détections de la fenêtre de 50 ms (tous capteurs) sont regroupées : deux détections sont liées si elles sont à moins de **ε = 2,5 m**, **ou** statistiquement compatibles : dᵀ(C_i + C_j)⁻¹d ≤ χ²₃(99 %) = 11,34 (limité à 15 m). Liaison transitive par **union-find** (`:22-40`). Chaque groupe devient une mesure par **fusion par information** (moyenne pondérée par les inverses de covariance) :
  P = (Σ C_i⁻¹)⁻¹, x = P · Σ C_i⁻¹ x_i, puis P + 0,25 I (plancher 0,5 m, étendue de l'objet).
- **Pourquoi.** Un LiDAR rend plusieurs points par objet, et une caméra mesure mal la distance : sans regroupement, un objet ferait plusieurs pistes. Le test χ² rattache une mesure caméra imprécise en distance à la mesure radar/LiDAR du même objet. C'est une **fusion centralisée au niveau détection** (choix retenu, `02`).
- **Limites.** Deux objets à moins de 2,5 m sont fusionnés (vol d'oiseaux serré) ; la fusion par information suppose les erreurs **indépendantes** entre capteurs (faux pour l'erreur de cap commune) ; un conducteur de ligne HT très long reste un point.

### 4.2 Pisteur GNN — `trackerGNN` [TB]

- **Principe.** À chaque pas (20 Hz) :
  1. prédiction de chaque piste au temps courant par son filtre ;
  2. calcul d'un **coût** piste–détection = distance normalisée fournie par le filtre (`distance`) ; **(à vérifier dans la doc `trackingEKF/distance`)** : d = yᵀS⁻¹y + ln|S|, y = innovation, S = covariance d'innovation ;
  3. **fenêtrage** : paire interdite si coût > C1 = 50 ; C2 = 300 = seuil grossier qui évite de calculer le coût exact pour les paires très éloignées (doc trackerGNN) ;
  4. **affectation globale optimale 1-pour-1** (un objet ↔ au plus une détection) qui minimise le coût total ; algorithme par défaut 'MatchPairs' (non modifié) ;
  5. mise à jour des pistes affectées ; les détections non affectées créent des pistes **tentatives** ;
  6. logique d'historique : **confirmée** si ≥ 3 détections sur les 5 derniers pas ; **supprimée** si 20 absences sur les 25 derniers pas (1 s à 20 Hz).
- **Paramètres et défauts toolbox.** Défauts MathWorks : seuil [30 Inf], confirmation [2 3], suppression [5 5]. Nous : [50 300], [3 5], [20 25] (hyp. H64). Le seuil 50 > 30 tolère l'erreur de cap (5–7 m à 100 m) ; la suppression lente (1 s) évite de perdre un objet entre deux balayages d'un capteur lent.
- **Hypothèses / limites.** Décision dure à chaque pas : en cas de croisement serré, une erreur d'affectation est définitive (échange d'identité) ; un objet = au plus une détection par pas (d'où le regroupement préalable) ; la fréquence de confirmation dépend de la cadence des capteurs (3 sur 5 pas de 50 ms).
- **Pourquoi GNN (retenu).** Déterministe, coût **borné et prévisible** (une affectation par pas) : compatible « canal sûr » d'une architecture Simplex. Le temps d'alerte, indicateur de sécurité, ne dépend presque pas de l'association (voir § 4.6).

### 4.3 Pisteur JPDA — `trackerJPDA` [TB, option]

- **Principe.** Au lieu d'une affectation dure, chaque piste est mise à jour avec **toutes** les détections de sa fenêtre, pondérées par leur **probabilité d'association** β_j calculée sur les événements joints compatibles (y compris « aucune détection », qui dépend de la probabilité de détection P_D et de la densité de fouillis). Mise à jour : x = x⁻ + K Σ β_j y_j ; la covariance est agrandie par l'incertitude d'association.
- **Réglages.** Mêmes seuils que GNN ; `ClutterDensity` et `DetectionProbability` **laissés aux défauts toolbox** (à vérifier : 1e-6 et 0,9 dans la doc) alors que P_D réelle des capteurs varie avec la distance. C'est une piste d'amélioration.
- **Résultats (plateau, `algos_synthese.csv`).** S2 forêt : 2,8 fausses pistes contre 6,0 en GNN+IMM ; S3 intrus : prédiction 3 s 11,7 m contre 13,5 m ; S3b oiseaux : pas mieux (prédiction 3 s 28 m contre 25 m) ; calcul +3 % à +4 %.
- **Limites.** Nombre d'événements joints croissant avec la densité (coût non borné en théorie) ; peut fusionner deux pistes proches (« coalescence »).

### 4.4 Filtre vitesse constante — `initcvekf` [TB]

- **Principe.** EKF à 6 états [x vx y vy z vz], modèle **vitesse constante** (`constvel`) ; mesure = position (`cvmeas`). Initialisation à la première détection : position = mesure, vitesse = 0, variance de vitesse 100 (m/s)² (σ = 10 m/s), d'après la doc.
- **Équations.** x_{k+1} = F x_k + G a, F = [1 Δt ; 0 1] par axe, a = accélération non modélisée de variance q ; Q = G q Gᵀ.
- **Réglage.** q = 0,5 (m/s²)² ⇒ σ_a ≈ 0,7 m/s² (`run_tracker.m:144`, H65) ; défaut toolbox ≈ 1 m/s².
- **Limites.** En virage ou accélération, retard et erreur de prédiction ; adapté aux obstacles fixes (arbres, pylônes, lignes) et lents.

### 4.5 Filtre IMM — `initekfimm` [TB]

- **Principe.** Trois EKF en parallèle : **vitesse constante, accélération constante, virage coordonné** (`constvel`, `constacc`, `constturn`). À chaque pas : (1) **mélange** des états selon la matrice de transition entre modèles, (2) prédiction/correction de chaque filtre, (3) mise à jour des **probabilités de modèle** selon la vraisemblance de l'innovation de chacun, (4) estimation = mélange pondéré. Le filtre « bascule » vers le modèle qui explique le mieux les mesures récentes.
- **Réglages.** **Aucun réglage maison** : défauts toolbox (doc `trackingIMM`) : probabilité de rester dans un modèle 0,9, probabilités initiales égales (1/3) ; bruits de processus des trois filtres = ceux de `initcvekf`/`initcaekf`/`initctekf`. Sortie : état [x vx y vy z vz] (doc `initekfimm`) ; le cas 9 états de `run_tracker.m:137-140` est une précaution.
- **Résultats.** S3 intrus : RMS 6,6 m contre 7,0 m (CV), prédiction 3 s 13,5 contre 14,6 m ; S3b oiseaux : RMS 3,7 contre 3,9 m ; calcul ×4 (67 contre 16 ms/pas dans MATLAB non compilé).
- **Pourquoi.** Drones et oiseaux manœuvrent. Le CV reste le **repli** (statiques, coût) : décision « GNN + IMM (JPDA option, GNN + CV repli) ».
- **Limites.** Gain modeste ici car les trajectoires simulées manœuvrent peu ; probabilités de transition non réglées ; coût ×4.

### 4.6 Fusion de pistes décentralisée — `trackFuser` [TB, option]

- **Principe.** Un pisteur par capteur ; leurs pistes confirmées sont fusionnées toutes les 0,2 s (cadence plausible d'une liaison radio, H69) par **intersection de covariances** :
  P⁻¹ = ω P_a⁻¹ + (1−ω) P_b⁻¹, x = P (ω P_a⁻¹ x_a + (1−ω) P_b⁻¹ x_b), ω choisi pour minimiser la taille de P.
  Cette fusion reste **cohérente même si les corrélations entre pistes sont inconnues** (ce qui est le cas : même objet, même erreur de cap). Entre deux fusions, extrapolation à vitesse constante (`run_tracker.m:90-93`).
- **Résultats.** S3 : RMS 6,5 contre 6,7 m (centralisé, même fenêtre) mais calcul ×3 ; S3b : RMS 5,9 contre 4,1 m (moins bon). Centralisé retenu ; décentralisé = mode dégradé.
- **Limites.** Liaison radio idéale (pas de pertes, pas de latence variable).

### 4.7 Ce qui n'est pas utilisé (et pourquoi)

| Non utilisé | Raison (R = raisonné, non simulé) |
|---|---|
| `trackerTOMHT` (MHT) | Garde plusieurs hypothèses d'affectation sur plusieurs pas : meilleur en scène dense, mais coût encore supérieur à JPDA et non borné (R) |
| `trackerPHD`, GM-PHD, `trackerGridRFS` | Estiment une densité d'objets, sans identité de piste native ; utiles pour objets étendus / grilles d'occupation (R). Piste pour la végétation et les lignes HT |
| `trackingUKF`, filtre particulaire | Les mesures sont déjà converties en positions : non-linéarité faible ; particulaire = coût non borné (R) |
| `radarDataGenerator`, `visionDetectionGenerator`, `lidarPointCloudGenerator` | Modèles plus riches (résolution, fouillis, masquages, scène 3D) mais plus lents et liés à un scénario toolbox ; choix d'équipe « capteurs à la main ». Branchables via le champ `model` |
| `trackGOSPAMetric`, `trackOSPAMetric` | GOSPA recodé en 15 lignes, voir § 6 ; non comparé à la version toolbox |
| Doppler dans le pisteur | Mesuré par le radar mais non transmis : piste d'amélioration (initialisation de vitesse plus rapide) |

---

## 5. Risque de collision — `assess_collision_risk` [MAISON]

- **Enveloppe** (`collision_envelope.m`) : cylindre vertical centré sur le plateau, rayon = orbite + demi-envergure + marge 5 m (≈ 18 m), hauteur du dessous du plateau − marge aux drones + marge. Elle contient plateau, câbles et drones (non simulés).
- **Principe.** Pour chaque piste confirmée, mouvement relatif rectiligne uniforme sur 10 s : r(t) = r₀ + v_rel·t.
  - **CPA** (point de rapprochement maximal) : t_cpa = −(r₀·v)/|v|² (plan horizontal), d_min = |r(t_cpa)| (`:25-27`).
  - **TTC** : première racine de |r_h(t)|² = R² (équation du 2nd degré), puis vérification de la tranche d'altitude (`:30-53`).
  - Niveaux : danger TTC ≤ 2,2 s (30 m à 50 km/h), alerte ≤ 4 s, information ≤ 7,2 s (100 m).
  - Objet de vitesse estimée < 1,5 m/s ⇒ supposé immobile (`:19`) : supprime les fausses routes de collision dues au bruit de vitesse sur arbres et pylônes.
- **Pourquoi.** Analytique, O(nombre de pistes), seuils directement reliés aux exigences 30 m / 100 m.
- **Limites.** Extrapolation à vitesse constante (erreur à 3 s : 12–28 m sur intrus/oiseaux) ; incertitude de la piste non prise en compte (pas de probabilité de collision) ; un intrus réellement lent (< 1,5 m/s) est traité comme fixe.

---

## 6. Métriques et Monte-Carlo [MAISON]

- **GOSPA** (`evaluation/gospa_metric.m`, Rahmathullah, García-Fernández, Svensson 2017), p = 2, α = 2, coupure c = 10 m :
  GOSPA = √( Σ_{paires} min(d, c)² + (c²/2)·(nb manqués + nb fausses pistes) ).
  Un seul nombre qui mélange erreur de position, objets ratés et fausses pistes (0 = parfait). Affectation optimale par `matchpairs` [ML]. Appliqué aux **mobiles à moins de 100 m** (`perception_metrics.m:90-96`).
- **Métriques métier** (`perception_metrics.m`) : distance de 1re détection, de 1re piste, de 1re alerte ; **temps d'alerte** avant l'entrée réelle dans l'enveloppe ; fréquence effective par obstacle ; fausses alertes (fantômes / quasi-collisions) ; fausses pistes ; ruptures de piste ; RMS position/vitesse ; erreur de prédiction 1 s et 3 s. La vérité d'une piste = objet le plus proche à moins de 15 m (association **géométrique**, indépendante de l'algorithme testé).
- **Monte-Carlo** (`run_mc_campaign.m`) : graines fixées (bruit capteurs + géométrie : cap de l'intrus, trajectoires d'oiseaux) ; 3 à 8 tirages par cas ; mêmes détections rejouées pour chaque algorithme (comparaison **appariée**). Limite : peu de tirages, écarts < 1 écart-type non significatifs ; temps de calcul mesurés dans MATLAB (seul le relatif compte).
- **Vitesse max sûre** (`simulink/sl_bilan.m:25,161+`) : plus grande v telle que d_détection ≥ marge + v·t_réaction + v²/(2·décélération), avec t_réaction 1 s, décélération 1,5 m/s² (hyp., Q18), marge 18 m ; la portée utile ne compte que si toute la section de l'enveloppe est vue à la fréquence exigée. Une seule trame, plateau immobile (P6 : version temporelle à faire).
- **Choix du calculateur** (`sl_bilan.m:100-110`) : règle **hyp.** sur le débit LiDAR et le nombre de caméras ; ce n'est pas une mesure de charge de calcul (P4).

---

## 7. Questions probables de Safran et réponses

1. **« Qu'est-ce qui vient de la toolbox et qu'est-ce qui est à vous ? »** — Toolbox : mesures IMU/GNSS, EKF de navigation, pisteurs GNN/JPDA, filtres EKF/IMM, fusion de pistes. Maison : modèles de capteurs, regroupement, risque CPA/TTC, métriques, Monte-Carlo, bilan et vitesse max sûre. Tableau § 1.
2. **« Pourquoi GNN et pas JPDA ou MHT ? »** — Le temps d'alerte (sécurité) est quasi identique quel que soit l'algorithme : ce sont les capteurs qui limitent. GNN est déterministe et à coût borné (canal sûr). JPDA réduit les fausses pistes en forêt (6 → 2,8) et reste disponible en option ; MHT plus coûteux encore.
3. **« Comment est calculé le coût d'association / que veut dire le seuil 50 ? »** — Distance normalisée du filtre (Mahalanobis de l'innovation + terme ln|S|, à vérifier), comparée à 50 ; le défaut toolbox est 30, relevé pour tolérer l'erreur de cap. Réglage empirique (H64), à justifier par une étude de sensibilité.
4. **« Pourquoi confirmation 3 sur 5 et suppression 20 sur 25 ? »** — 3/5 = piste confirmée en 0,15 à 0,25 s, filtre les fausses alarmes isolées ; 20/25 = on garde 1 s une piste non revue (capteur lent, masquage). Compromis fausses pistes / réactivité, réglé à la main (hyp.).
5. **« Quelle est la différence entre un EKF et un IMM ? »** — L'EKF suppose un seul modèle de mouvement. L'IMM fait tourner trois modèles et pondère selon celui qui colle aux mesures ; meilleur sur un objet qui manœuvre, ×4 en calcul.
6. **« Pourquoi pas un UKF ? »** — La mesure transmise au pisteur est une position cartésienne : modèle linéaire, l'EKF est exact. L'UKF servirait si on filtrait directement en (distance, azimut, site, Doppler).
7. **« Vos modèles de capteurs sont-ils validés ? »** — Non par des mesures réelles : ce sont des modèles paramétriques à partir des fiches (équation radar, √ρ LiDAR, pixels sur cible) et d'hypothèses listées (`docs/hypotheses.md`). Le LiDAR est par lancer de rayons sur sa vraie grille. Validation sur données réelles = hors périmètre (pas d'essais).
8. **« Comment l'erreur de localisation est-elle prise en compte ? »** — Les détections sont projetées avec la pose estimée par l'EKF (pas la vraie) ; l'erreur de cap est ajoutée à la covariance. 3–4° de cap ⇒ 5–7 m à 100 m : c'est un facteur limitant (Q14).
9. **« Le temps de calcul tient-il sur une carte embarquée ? »** — Non démontré : 16 à 150 ms par pas mesurés dans MATLAB non compilé ; seul le relatif vaut. À faire (P4) sur Orin Nano / Qualcomm.
10. **« Quelle est la fiabilité statistique des résultats ? »** — 3 à 8 tirages par cas, graines fixées, comparaison appariée. Suffisant pour classer des architectures, pas pour une probabilité de non-détection certifiable.
11. **« Qu'est-ce que GOSPA ? »** — § 6. Pénalise ensemble erreur de position, objets ratés et fausses pistes ; c = 10 m fixe la pénalité d'un raté.
12. **« Comment gérez-vous la végétation et le sol ? »** — Aujourd'hui : coupe en altitude (tout ce qui est sous l'enveloppe − 3 m est ignoré) et portée 250 m. Pas de segmentation sol/végétation : d'où 21 fausses pistes de R3 en forêt (À FAIRE).

---

## 8. Limites globales et pistes d'amélioration (sans changement de code ici)

- Doppler radar non exploité par le pisteur.
- `trackerJPDA` : P_D et densité de fouillis à régler sur les capteurs.
- Probabilités de transition IMM non réglées ; choix CV/IMM par piste (statique/mobile) non implémenté.
- Erreur de cap commune traitée comme bruit indépendant (regroupement, fusion par information).
- Pas de modèle de fouillis physique (sol, végétation, mer), ni de masquage entre obstacles dans le modèle objet.
- Pas de probabilité de collision (incertitude des pistes) dans le risque.
- Option : comparer `gospa_metric` à `trackGOSPAMetric` et un modèle maison à `radarDataGenerator` sur un cas, pour valider.

[QUESTION CLIENT À LOGGER] Q21 (modèles capteurs toolbox ou maison), Q22 (taux de fausses alertes acceptable), Q23 (niveau de certification visé) : ajoutées à `suivi/03_QUESTIONS_CLIENT.md`.

---

## 9. Références

Documentation MathWorks (consultée le 03/12/2026) :
- [trackerGNN](https://www.mathworks.com/help/fusion/ref/trackergnn-system-object.html) — seuils [C1 C2], défauts [30 Inf], [2 3], [5 5], affectation 'MatchPairs', logique 'History'.
- [initcvekf](https://www.mathworks.com/help/driving/ref/initcvekf.html) — état [x vx y vy z vz], `constvel`/`cvmeas`, variance de vitesse initiale 100.
- [initekfimm](https://www.mathworks.com/help/fusion/ref/initekfimm.html) et [trackingIMM](https://www.mathworks.com/help/fusion/ref/trackingimm.html) — modèles CV/CA/virage, transition 0,9, probabilités initiales égales.
- [insfilterMARG](https://www.mathworks.com/help/fusion/ref/insfiltermarg.html) — EKF 22 états, `predict`/`fusemag`/`fusegps`.
- [Tuning a Multi-Object Tracker](https://de.mathworks.com/help/fusion/ug/tuning-a-multi-object-tracker.html), [Introduction to Using the Global Nearest Neighbor Tracker](https://www.mathworks.com/help/fusion/ug/introduction-to-using-the-global-nearest-neighbor-tracker.html), [Motion Model, State, and Process Noise](https://www.mathworks.com/help/fusion/ug/motion-model-state-and-process-noise.html).
- Pages non relues pour cette note (à consulter en cas de question précise) : `trackerJPDA`, `trackFuser`, `trackingEKF/distance`, `gpsSensor`, `imuSensor`.

Article : A. S. Rahmathullah, Á. F. García-Fernández, L. Svensson, « Generalized optimal sub-pattern assignment metric », FUSION 2017.
Historique des choix (capteurs sur drones, avant 26/11) : `_archive/docs/choix_algorithmes.md`.
