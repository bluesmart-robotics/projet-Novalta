# Brancher un modèle réaliste de LiDAR ou de caméra

Le simulateur sépare **ce que voit un capteur** (son modèle) de **ce que la chaîne en fait** (projection dans le monde, regroupement, suivi, risque). On peut donc remplacer le modèle d'un capteur sans toucher au reste.

```
 trajectoire du plateau ──► pose vraie du capteur ──► MODÈLE DU CAPTEUR ──► détections (repère capteur)
                                                      (fonction branchée)          │
 IMU + GNSS ──► pose estimée du plateau ─────────────────────────────────────────► projection monde
                                                                                   │ + covariance
                                                                                   ▼
                                                              regroupement ─► suivi ─► risque
```

## Les 3 étapes

1. **Écrire la fonction du modèle** dans `functions\sensors\models\`, en partant du gabarit `sensor_model_objet.m` (le modèle par défaut) :

   ```matlab
   function M = sensor_model_lidar_xyz(c, ctx)
   % c   : entrée du catalogue (paramètres du capteur, y compris les vôtres)
   % ctx : t, sp (position vraie du capteur), Rs (rotation capteur -> monde),
   %       vs (vitesse), world, rs (générateur aléatoire à utiliser), Tk (période), lidar_pts
   M = struct('r', {}, 'az', {}, 'el', {}, 'sr', {}, 'sa', {}, 'se', {}, 'vr', {}, 'truth', {}, 'class', {});
   % ... votre modèle : quels objets sont vus, avec quel bruit, quelles fausses alarmes ...
   end
   ```

   Le modèle rend une ligne par détection, **dans le repère du capteur** : distance `r`, azimut `az`, site `el` mesurés, leurs écarts-types `sr`, `sa`, `se`, la vitesse radiale `vr` (`NaN` si le capteur ne la mesure pas), et pour l'évaluation l'indice de l'objet vrai `truth` (0 pour une fausse alarme) et sa classe `class`. Les obstacles se lisent avec `world_closest_points(ctx.world, ctx.t, ctx.sp)`, et le relief avec `terrain_height`. La fumée se lit avec `smoke_density`, la nuit avec `ctx.world.night`.

2. **Déclarer le capteur dans `init\sensor_catalog.m`** : une entrée avec ses paramètres (fréquence, champ, masse, puissance...) et le nom du modèle :

   ```matlab
   C.lidar_xyz = C.lidar_avia;                 % partir d'un capteur proche
   C.lidar_xyz.ref = 'Constructeur XYZ';
   C.lidar_xyz.model = 'sensor_model_lidar_xyz';
   C.lidar_xyz.mass = 0.6; C.lidar_xyz.power = 10;   % + vos paramètres propres
   ```

3. **Le monter sur le plateau** dans `init\sensor_architecture.m` : remplacer un capteur d'une architecture, ou créer un nouveau cas. Puis lancer un scénario : `run_perception_scenario(scenario_config('S2', 'arch', 'MON_ARCH'))`.

## Ce qui est fait pour vous

- La pose du capteur (trajectoire du plateau, montage, cadence).
- La projection dans le monde avec la **pose estimée** du plateau, et la covariance de chaque détection : bruit du capteur, étendue de l'objet (0,3 m) et erreur de localisation.
- Le regroupement des points, le suivi multi-cibles, le risque de collision, les métriques et les figures.

## Exemple réel : les LiDAR RoboSense

`sensor_model_lidar_raycast` suit exactement ce schéma : il tire les rayons de la grille de chaque LiDAR (résolution, nombre de lignes, champ) sur les obstacles et compte les impacts. Les 17 LiDAR du tableau `docs\specs_capteurs_lidar_camera.xlsx` sont déclarés dans le catalogue sous les noms `lidar_rs_<modèle>` (fichier généré par `make_lidar_rs_catalog`). On les monte avec `'LIDAR_RS_EM4'` (seul) ou `'C+lidar_rs_m1p'` (ajout à une architecture). Voir `docs\lidar_robosense.md`.

## Exemple : RSim

`sensor_model_rsim` suit le même schéma, mais les rayons sont lancés par RSim (simulateur Rust compatible AirSim, monde en blocs) : `export_rsim` écrit les mêmes grilles, portées et bruits dans le `settings.json` de RSim, et `scenario_config(..., 'lidar_model', 'sensor_model_rsim')` bascule tous les LiDAR du tableau. Le contexte `ctx` porte pour cela la pose du plateau (`pp`, `Rbw`) et le montage (`mount`, `mount_index`). Voir `docs\rsim.md`.

## Vérifier

`run_all_tests` contient un test qui branche un modèle de démonstration (`testCustomSensorModelIsUsed`). Pour un nouveau modèle, le plus simple est de copier `testDetectionsOfASingleObjectAreUnbiased` (un mât devant le plateau, les détections doivent tomber sur sa surface).

Pour un capteur qui produit des images ou des nuages denses (rendu, segmentation), le modèle peut tout faire en interne. Il doit simplement rendre des détections d'objets au format ci-dessus. C'est le niveau d'entrée de la chaîne de suivi.
