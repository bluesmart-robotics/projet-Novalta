# functions\sensors

Capteurs montés sur le plateau (la charge). La trajectoire du plateau est imposée (`platform_state`).

- `platform_nav_data` : capteurs de position (IMU, magnétomètre, GNSS) avec `imuSensor` et `gpsSensor` (Sensor Fusion and Tracking Toolbox), alimentés par la trajectoire vraie du plateau.
- `platform_sensor_detections` : détections des capteurs de perception de l'architecture choisie, chacun à sa cadence. Pour chaque capteur, il appelle son **modèle** (champ `model` du catalogue, par défaut `models\sensor_model_objet`), puis projette les détections dans le monde avec la **pose estimée** du plateau. La covariance tient compte du bruit capteur et de l'erreur de localisation.
- `models\sensor_model_objet` : modèle par défaut au niveau objet (portée par classe de cible, probabilité de détection, bruits, fumée, nuit, fausses alarmes). Il sert aussi de gabarit pour brancher un modèle réaliste de LiDAR ou de caméra (voir `docs\brancher_modele_capteur.md`).

Les paramètres des capteurs sont dans `init\sensor_catalog.m`, et leur montage dans `init\sensor_architecture.m`.
