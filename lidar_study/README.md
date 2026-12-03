# Étude LiDAR RoboSense (MATLAB pur)

Copie, dans le simulateur, de l'étude faite dans le dossier `lidar` : tableau des 17 LiDAR RoboSense, simulation de nuages de points, scènes 3D d'une charge en vol en forêt et sur un chantier BTP. Aucune toolbox n'est nécessaire.

Le tableau est `docs\specs_capteurs_lidar_camera.xlsx` (specs, simulation, prix). `charger_capteurs` le cherche d'abord dans le dossier parent, puis dans `..\docs`.

| Fichier | Rôle |
|---|---|
| `charger_capteurs` | Lit le classeur : `lidars(k).sim` (grille de tir, portées, bruit), `lidars(k).prix` (€ HT, prix série, type, source), caméras, implantation |
| `grille_lidar`, `simuler_lidar`, `lancer_rayons` | Une trame d'un LiDAR dans une scène de primitives (sol, boîtes, cylindres, ellipsoïdes), portée selon la réflectivité |
| `classes_scene`, `scene_foret`, `scene_btp` | Scènes de l'étude 3D (charge à 22 m en forêt, 18 m sur chantier avec ligne électrique et grue) |
| `demo_drone_3d` | Une figure 3D par LiDAR + planches + synthèse (`figures_drone\`) |
| `demo_comparaison_lidars` | Comparaison 2D rapide (scène route) |
| `tracer_nuage` | Tracé d'un nuage coloré par classe |

Lien avec la chaîne de perception du simulateur : les mêmes LiDAR y sont branchés sous les noms `lidar_rs_<modèle>` (catalogue généré par `make_lidar_rs_catalog`, modèle `sensor_model_lidar_raycast`). Voir `docs\lidar_robosense.md`.

```matlab
startup_sim
lidars = charger_capteurs();         % 17 LiDAR, avec .sim et .prix
demo_drone_3d                        % ~ quelques minutes : figures dans lidar_study\figures_drone
```

Les fichiers de cette étude gardent leurs noms français (étude autonome) ; le code de la chaîne de perception suit la convention du projet (noms anglais).
