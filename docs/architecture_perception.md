# Architecture de perception retenue (20/12/2026)

Proposition de l'équipe ESTACA pour Safran / Novalta. Elle s'appuie sur les décisions du 08/12, du 16/12 et du 20/12 (voir `suivi/02_ETAT_ACTUEL.md`) et sur les résultats du simulateur.

## 1. Vue d'ensemble

```
IMU 250 Hz + GNSS 10 Hz (+ PPS) ─► EKF navigation ─► pose + covariance de la charge, horloge GPS
                                                │
LiDAR Airy 10 Hz ──► [A] analyse LiDAR ─────────┤──► détections 3D (pos, cov, taille, statique/mobile)
                                                │     + scène statique (carte d'occupation)
Kit Arducam 4 caméras synchronisées (1 MIPI) ──► [B] YOLO (NPU) ──► boîtes 2D, classe, score
                                                ▼
                                [C] fusion d'objets + suivi (10 Hz, CPU)
                                                ▼
                         liste d'objets (repère charge) ─► essaim (interface Safran)
Calculateur : Raspberry Pi 5 + AI HAT+ (Hailo-8, 26 TOPS) ; référence Jetson Orin Nano
```

Principe pour la certification : la voie de sécurité n'utilise aucun réseau de neurones. Le LiDAR et la géométrie détectent et localisent chaque obstacle, et le pisteur le suit. Les caméras ne font que la classification. Une erreur de YOLO peut donner une mauvaise classe, mais l'obstacle ne disparaît jamais de la liste.

Décisions du 20/12 :
- l'interface vers l'essaim est gérée par Safran ; nous proposons le format de la liste d'objets ;
- les câbles HT sont déduits des pylônes ;
- les caméras servent à la classification seule ;
- les caméras peuvent être un peu décalées dans le temps, recalées sur l'horloge GPS ; le kit Arducam les synchronise par matériel ;
- pas de stéréo ;
- calculateur visé : Raspberry Pi 5 + NPU, à confirmer par la mesure.

## 2. Blocs fonctionnels

| Bloc | Entrées | Traitement | Sorties | Où dans le simulateur |
|---|---|---|---|---|
| Navigation | IMU 250 Hz, GNSS 10 Hz, magnétomètre | EKF `insfilterMARG`, 22 états | pose charge + covariance 6×6, date GPS | `run_perception_scenario` |
| [A] LiDAR | nuage (x, y, z, intensité, t), pose | correction du mouvement (IMU), voxel 0,2 m, retrait du sol, regroupement euclidien, recherche de lignes (RANSAC), carte d'occupation pour séparer statique et mobile | détections 3D `{pos, cov 3×3, taille, nb points, statique/mobile}` | `cluster_detections`, lancer de rayons |
| [B] Caméras | images datées, calibrage, pose | YOLO (NPU), suppression des doublons | **format YOLO brut** : `{cam_id, t, W, H, [x_c y_c w h (px), class_id, score]}` | `identifier_detections` (simulé) |
| [C] Fusion | sorties A et B, pose | voir § 4 | liste d'objets (§ 3) | `run_tracker` (`trackerGNN`) |

**Interface YOLO dans le simulateur (à faire) :** le modèle de caméra doit produire exactement le format brut ci-dessus (boîtes en pixels + `class_id` + score), et non une classe déjà associée à un objet. On pourra alors brancher un vrai YOLO, sur images AirSim ou réelles, sans rien changer en aval. Le passage des boîtes aux angles et au rattachement à un objet LiDAR se fait dans le bloc C.

## 3. Liste d'objets proposée (sortie de la perception, 10 Hz)

```
En-tête
  t_mesure [s, temps GPS]   t_emission [s]   seq
  repere = 'charge_FLU' (x avant, y gauche, z haut, origine centre de la charge)
  pose_charge = [x y z (ENU), quaternion w x y z], cov 6x6
  etat_capteurs = {lidar, cam1..cam4, gnss, imu} ∈ {OK, DEGRADE, HS}
Objet (0..N)
  id                 entier stable dans le temps
  statut             PROVISOIRE | CONFIRME | EXTRAPOLE (non mis à jour à ce pas)
  p_existence        [0..1]
  age, depuis_maj    [s]
  position [x y z]   [m]    vitesse [vx vy vz] [m/s]    cov 6x6
  forme              BOITE [l w h lacet] | POLYLIGNE (ligne HT déduite) [N points]
  classe             {arbre, pylone, ligne, batiment, drone, oiseau, vehicule, inconnu}
  p_classe           vecteur de probabilités ; identifie si max >= 0,9
  mobile             booléen (vitesse au sol > 1 m/s confirmée)
  capteurs           masque {lidar, cam}
  ttc                temps avant entrée dans le volume protégé (R 10 m, H 15 m) [s]
  niveau             INFO (<= 7,2 s) | ALERTE (<= 4 s) | DANGER (<= 2,2 s)
```

Règle : un objet confirmé de classe `inconnu` est **toujours** transmis.

## 4. Algorithme de fusion et de suivi

C'est une fusion centralisée au niveau objet, faite de briques classiques et déterministes, avec un temps de calcul borné :

1. **Date des mesures.** Chaque image et chaque trame LiDAR est datée en temps GPS (PPS). Les mesures sont traitées dans l'ordre de leurs dates : un décalage de quelques dizaines de ms entre caméras ne pose pas de problème.
2. **Prédiction.** Un EKF à vitesse constante par piste, dans le repère monde. Un IMM est prévu en option pour les drones intrus.
3. **Association LiDAR → pistes.** Porte de Mahalanobis (seuil 50 dans le simulateur ; le χ² à 3 ddl à 99 % vaut 11,3). Puis GNN : affectation globale de coût minimal (Munkres). Le JPDA reste en option (plus lourd, moins déterministe).
4. **Association caméra → objets.** Une boîte YOLO est rattachée à l'objet mesuré par le LiDAR sur son rayon de visée (porte de 2 m + 2 % de la distance, hyp. H92).
5. **Mise à jour.**
   - LiDAR : position complète.
   - Caméra : classe seule. La distance donnée par la taille apparente (±15 %) sert seulement à créer une piste provisoire quand le LiDAR ne voit rien.
   - L'erreur de cap de l'EKF de navigation est ajoutée à la covariance de chaque mesure (≈ 4 m à 50 m pour 5°).
6. **Classe.** Mise à jour bayésienne avec une matrice de confusion qui dépend du nombre de pixels sur l'objet (hyp. 20 px pour 90 %, H80, à mesurer sur un vrai YOLO). Une ligne HT est identifiée par ses pylônes (H94).
7. **Vie des pistes.** Confirmation à 3 détections sur 5, suppression après 20 manquées sur 25, probabilité d'existence.
8. **Fiabilité selon l'environnement.** Probabilité de détection, bruit et fausses alarmes de chaque capteur, réglés par type d'environnement (forêt, chantier, rural) avec des campagnes Monte-Carlo du simulateur. On en tire quel capteur est le plus fiable dans chaque cas.

Le bloc Simulink « Fusion et suivi » (`SL_FusionSuivi`) permet de changer chacun de ces choix.

## 5. Localisation

On garde IMU + GNSS (EKF) : c'est simple, déjà certifié dans l'aéronautique, et l'IMU est de toute façon nécessaire pour corriger le mouvement du nuage LiDAR. L'odométrie LiDAR reste une option de secours en cas de perte GNSS : elle est faible en ciel ouvert et au-dessus de la végétation, et elle coûte du calcul.

## 6. Calcul

- **CPU :** le LiDAR, la fusion et la navigation tournent sur le CPU.
- **NPU :** il n'est nécessaire que pour YOLO, sur 3 ou 4 flux 1280 × 800 à 10 Hz.
- **Cible :** Raspberry Pi 5 + AI HAT+ 26 TOPS (règle `choisir_calculateur(A, 'pi5')`, hyp.).
- **À mesurer avant de figer :** images par seconde, latence et puissance réelles, sur Pi 5 + Hailo-8 et sur Orin Nano.

## 7. Hypothèses à valider et points ouverts

- 20 px pour classer (H80) ; matrice de confusion d'un vrai YOLO.
- Objectifs M12 5 mm / 6 mm sur le kit Arducam : distorsion, mise au point, vignettage.
- Débit du kit à 4 caméras sur une seule entrée MIPI, à 10 Hz, sur Pi 5.
- Pilote du kit sous le système retenu.
- Charge CPU de la chaîne LiDAR + pisteur sur Pi 5.
- Niveau de sécurité visé (Q23, inconnu au 20/12).
