# Scénario unique (Novalta, 16/12/2026)

Décision Novalta du 16/12 : simulation simplifiée, **un seul scénario**. L'essaim traverse une forêt avec une ligne HT, puis arrive sur le chantier. Oiseaux, incendie / fumée et nuit sont hors étude ; ils restent jouables dans S2, S3, S3b (options).

## Lancer

```matlab
startup_sim
run_SU                                                          % base Airy + 3 × GS 6 mm
R = run_perception_scenario(scenario_config('SU', 'arch', 'V1', 'figures', false));
```

## Géométrie

| Élément | Position | Rôle |
|---|---|---|
| Départ | x = 100 m, y = 0, altitude 51,8 m (comme S2), vers l'Est à 50 km/h, 48 s | |
| Forêt | arbres de 15 à 30 m (même tirage que S2) | fausses pistes LiDAR, identification « arbre » |
| Ligne HT | x ≈ 400 m : 3 conducteurs à ~52 m qui coupent la route ; pylône à 25 m | **menace** (câbles à déduire des pylônes) |
| Mât télécom, engin forestier | comme S2 | |
| Chantier (clairière, x ≈ 700 m) | | |
| – flèche de grue | x = 715 m, de y = 18 à −22 m, ~54 m d'altitude | **menace** (coupe la route dans la tranche du volume) |
| – mât de grue | x = 715 m, y = 18 m, 48 m de haut | quasi-collision (18 m du trajet) |
| – bâtiment | 20 × 12 × 15 m, x = 690 m, y = −25 m | sous la trajectoire : à identifier, pas d'alerte |
| – pelleteuse, camion (2 m/s) | près de x = 700 m | sous la trajectoire |
| Grand arbre (ajout [RK] 16/12) | x = 560 m, y = −6 m, 46 m de haut, rayon 3 m | **menace** : seul arbre qui dépasse la canopée sur la route (identification « arbre » exigée) |

Menaces (entrée dans le volume R 10 m × H 15 m) : 3 conducteurs (~20,6 s), grand arbre (32,3 s), flèche de grue (43,6 s). Résultats : `docs/choix_architecture_40m.md` § 8 bis, `docs/identification.md` § 6 bis.

Pas de panache de fumée (`world.smoke_zones` vide). Code : `init/init_world.m` (environnement `foret_chantier`), `scenarios/scenario_config.m` (cas `SU`), `scenarios/run_SU.m`, test `testScenarioUniqueWorld`.

## Hypothèses et limites

- Dimensions du chantier : ordres de grandeur d'un petit chantier (hyp.).
- **Pas de classe « bâtiment »** dans le catalogue (6 classes : arbre, pylône / mât, ligne, drone, oiseau, véhicule). Bâtiment et engins sont en classe `vehicule` (objet conséquent), la grue en `pylone_mat`. Ajouter une classe demande de modifier le classeur et les catalogues (portée par classe) : à décider avec [RK].
- Trajectoire toujours rectiligne en palier : pas d'approche ni de descente sur le chantier.
- Simulink : la scène « Chantier BTP » (`lidar_study/scene_btp.m`) reste distincte ; pas encore de scène Simulink « forêt + chantier ».
