# functions\perception

Les algorithmes consomment les mesures de `functions\sensors`. Ils ne lisent jamais l'état vrai, qui sert seulement à l'évaluation.

- `estimate_platform_pose` : localisation du plateau (position, vitesse, cap) par un filtre de Kalman étendu (`insfilterMARG`) qui fusionne IMU, magnétomètre et GNSS. Le réglage du filtre est dans `estimate_payload_state`.
- `cluster_detections` : regroupement des détections proches d'un même pas de temps.
- `run_tracker` : suivi multi-obstacles. Association GNN ou JPDA, filtre à vitesse constante ou IMM, fusion centralisée ou décentralisée (un pisteur par capteur, puis `trackFuser`).
- `collision_envelope` et `assess_collision_risk` : volume à protéger autour du plateau, temps avant collision et point de plus courte approche, niveaux information / alerte / danger.
