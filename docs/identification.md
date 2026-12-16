# Identification et fusion des objets : modèle, explication, résultats

Statut (16/12/2026) : modèle MATLAB sur `main` (09/12) puis revu sur `rk/scenario-unique` (16/12, § 4 bis et § 6 bis). Simulink non modifié (voir § 7). Hypothèses : `docs/hypotheses.md`, H87 à H95.

## 1. Exigence Novalta

Identifier **et** caractériser chaque obstacle (bâtiments, arbres, objets conséquents), avant d'entrer dans le volume protégé. Les câbles sont déduits des pylônes. Une identification à moins de 40 m de la charge (30 m du bord du volume, Q25) ne suffit pas.

Le simulateur mesurait jusqu'ici une **détection** (un point, une piste, une distance). Ce document ajoute l'**identification** (classe de l'objet) et la **caractérisation** (taille estimée).

## 2. Chaîne

```
détections caméra (mono, stéréo)                identifier_detections
  taille, distance, IFOV  ->  pixels n  ->  qualité σ(n)  ->  étiquette observée + log-vraisemblance par classe
groupes (cluster_detections)                    run_tracker
  somme des log-vraisemblances des détections du groupe ; taille moyenne du groupe
piste (trackerGNN)                              run_tracker + identifier_pistes
  depuis 16/12 : classe DANS le pisteur (fusion de classe Bayes de la toolbox), étiquette caméra
  portée par l'objet mesuré par le LiDAR sur son rayon de visée (§ 4 bis)
  version 09/12 (option) : rattachement au groupe le plus proche (< 5 m), somme sur les pas
menace                                          identification_metrics
  identifiée = p_max >= 0,9 ET bonne classe ; distance = plateau -> piste à cet instant
```

Les LiDAR, radars, caméras événementielles, thermiques et télémètres ne classent pas (H90). Ils restent dans la détection.

## 3. Modèle caméra (`identifier_detections.m`)

Pour un objet de classe `c`, de taille caractéristique `S_c` (catalogue, `c.taille`) à la distance `r`, la caméra voit `n` pixels sur sa plus petite dimension :

    n = S_c / (r · IFOV)

Qualité de classification d'une détection :

    σ(n) = 1 − exp(−ln10 · (n / N)²)        N = 20 px (H87) : σ = 0,9 à N px

Probabilité que l'étiquette observée soit la bonne classe, avec K = 6 classes :

    q(n) = 1/K + (1 − 1/K) σ(n)

Étiquette observée : la vraie classe avec probabilité q, sinon une autre classe tirée au hasard (H91). Pour le modèle d'inférence, la log-vraisemblance d'une étiquette `ℓ` est :

    ℓ(c) = log q        si c = ℓ
    ℓ(c) = log((1 − q)/(K − 1))   sinon

Lecture (scénario arbre 0,5 m, caméra GS 6 mm, IFOV 0,544 mrad) : σ = 0,9 à 46 m ; à 70 m, n = 13 px, σ ≈ 0,6, q ≈ 0,68. Un pylône (0,6 m) est classé à 56 m à σ = 0,9. Une ligne (câble, 22 mm) ne l'est pas au-delà de 1 px : le câble est donc déduit du pylône, comme l'exige Novalta.

Le même calcul donne la taille estimée `taille = n · r · IFOV` (caractérisation).

Le tirage utilise son propre flux (`seed + 4242`). Les positions, covariances et tirages des capteurs ne changent donc pas : les résultats existants sont inchangés.

## 4. Fusion, version du 09/12 (option `'a_posteriori'`)

**Dans un groupe** (`cluster_detections` regroupe déjà les détections d'un même objet) : somme des `ℓ` de ses détections (naïve Bayes). C'est la fusion d'identité multi-capteurs.

**Dans une piste** : à chaque pas, la piste confirmée est rattachée au groupe le plus proche si la distance est inférieure à `P.gate = 5 m` (H89). Son score cumulé est augmenté de `ℓ` du groupe :

    L_piste(c) = Σ_pas ℓ_groupe(c)
    p(c) = exp(L(c)) / Σ_c' exp(L(c'))        prior uniforme

Une piste est **identifiée** quand `max p ≥ 0,9` (H88) et que la classe retenue est la bonne.

Hypothèse naïve Bayes (H91) : les observations sont indépendantes d'un pas à l'autre. C'est **optimiste**. Les erreurs de classe d'un même objet sont corrélées, donc l'identité converge trop vite. Test de sensibilité (§ 6) : pondérer `ℓ` par γ = 0,3 réduit un peu les erreurs, sans les supprimer.

**Ce que la fusion ne fait pas** : elle n'intervient pas dans l'association du pisteur. L'identité ne corrige pas une piste qui change d'objet, et elle est calculée a posteriori à partir de la piste.

## 4 bis. Fusion depuis le 16/12 (défaut) : classe dans le pisteur, caméra guidée par le LiDAR

Deux changements, qui suivent l'architecture embarquée proposée (le LiDAR trouve les objets, la caméra les classe) :

1. **L'étiquette d'une caméra va à un objet mesuré en distance** (`run_tracker`, `cam_mode = 'guidee'`). Une caméra mono ne mesure pas la distance : le simulateur la tire à ±15 % (hyp. du catalogue). En forêt, une détection caméra à ±15 % se regroupait avec n'importe quel arbre voisin, et sa classe partait sur le mauvais objet. Désormais, l'étiquette est portée par un groupe qui contient une mesure de distance (LiDAR, radar, stéréo, télémètre) et que croise le rayon de visée de la caméra : à moins de 2 m + 0,02 × distance + étendue du groupe du rayon, et à une distance compatible avec l'estimation de la caméra (± 45 % + 2 m) ; le plus compatible est retenu (H92). Un groupe sans mesure de distance ne porte pas de classe. Les détections caméra restent dans le suivi (sinon les conducteurs ne sont suivis qu'à 26–30 m, préavis < 2,2 s : essai du 16/12).
2. **La classe entre dans l'association** (`class_fusion = 'toolbox'`) : chaque groupe porte l'étiquette de sa meilleure détection caméra rattachée (le plus de pixels) et sa matrice de confusion (q sur la diagonale, H93) ; `trackerGNN` fusionne les classes par Bayes (`ClassFusionMethod 'Bayes'`) et ajoute la classe au coût d'association (poids 0,7, défaut toolbox). Une piste ne reprend plus un objet d'une autre classe sans payer ce coût.

**Ligne HT** : identifiée quand un de ses deux pylônes l'est (Novalta : câbles déduits des pylônes, H94) ; la distance est comptée jusqu'au conducteur.

**Vérité d'une piste pour l'évaluation** : objet le plus proche de la piste à moins de 5 m (association géométrique). L'attribut du pisteur (détection d'origine) faussait le bilan : une piste qui avait changé d'objet gardait sa vérité de départ.

## 5. Métriques (`identification_metrics.m`)

Par menace (objet réel qui entre dans l'enveloppe, comme `perception_metrics`) :

- `t_id` : premier instant où une piste de l'objet a `p_max >= 0,9` et la bonne classe ;
- `d_id` : distance horizontale du centre du plateau à cette piste ;
- `ok_id` : `d_id >= 40 m` (exigence Novalta) ;
- `t_faux` : premier instant où une piste de l'objet est confirmée avec une **mauvaise** classe.

## 6. Résultats du 09/12 (scénario d'essai, méthode a posteriori)

Scénario : monde `foret`, plateau à 12 m (les obstacles ajoutés font 25–30 m ; à 60 m d'altitude, aucune menace n'entre dans l'enveloppe), architecture LIDAR_AIRY + 3 × GS 6 mm, 20 s, objets ajoutés : un arbre (70 m, 25 m de haut), un pylône (110 m, 30 m). Le monde `foret` apporte 9 autres arbres. 11 menaces au total.

| Mesure | Valeur |
|---|---|
| Exactitude de l'étiquette par détection caméra | 86 % (2 683 détections classées) |
| Exactitude du MAP par groupe | 86 % (2 313 / 2 680) |
| Menaces identifiées (p ≥ 0,9, bonne classe) | 11 / 11 |
| Identifiées à ≥ 40 m de la charge | **8 / 11** (γ = 1) |
| Mauvaise classe confirmée | **4 / 11** (γ = 1) ; 3 avec γ = 0,3 |

Sensibilité au rayon de rattachement (γ = 1) : 5 m → 8 OK / 4 faux ; 3 m → 7 / 4 ; 2 m → 6 / 4 ; 1 m → 5 / 5. Le rayon ne règle donc pas le problème. Sensibilité à γ (rayon 5 m) : γ = 1 → 8 / 4 ; γ = 0,3 → 6 / 3.

**Cause des mauvaises identités** : le classifieur est correct à 86 % par groupe. Les erreurs viennent de l'association piste–groupe en forêt dense. Diagnostic sur la piste de pylône (truth = pylône) : à 0,5–1,25 s, la piste est attachée à des groupes d'arbres voisins (certains à moins de 5 m, donc acceptés), tandis que le groupe pylône est plus loin. Les pas accumulés donnent alors une identité « arbre » sur une piste de pylône. Ce défaut vient du suivi (la piste change d'objet), pas de la classe. D'où le levier 1 du § 7.

## 6 bis. Résultats du 16/12 : scénario unique Novalta (`identification_benchmark`)

Scénario `SU` (`docs/scenario_unique.md` : forêt + ligne HT, puis chantier ; + grand arbre de 46 m sur la route). 5 menaces : 3 conducteurs, flèche de la grue, grand arbre. Mêmes détections pour les trois méthodes d'une architecture. Résultats : `evaluation/identification/identification_SU.csv`.

| Architecture | Méthode | Identifiées | À ≥ 40 m | Mauvaise classe confirmée | Distance d'identification (conducteurs ; flèche ; arbre) | Fausses alertes |
|---|---|---|---|---|---|---|
| **V8** (Airy + 3 × GS 6 mm) | **guidée, dans le pisteur** | 5/5 | **5/5** | 2 (conducteurs) | 44–52 m ; 51 m ; 50 m | 5 |
| V8 | groupe 3D, dans le pisteur | 5/5 | 5/5 | 3 | 74–82 m ; 104 m ; 87 m | 6 |
| V8 | groupe 3D, a posteriori (09/12) | 5/5 | 5/5 | 2 | 74–82 m ; 104 m ; 87 m | 4 |
| V8_AXE (V8 + GS 16 mm dans l'axe) | guidée, dans le pisteur | 5/5 | 5/5 | 2 | 44–52 m ; 52 m ; 53 m | 16 |
| V1 (Airy + GS 16 mm) | guidée, dans le pisteur | 2/5 | 2/5 | 0 | non (pylône à 25 m de la route, hors du champ de la télé) ; 51 m ; 52 m | 4 |

Lecture :
- **Les distances de la méthode guidée sont les seules cohérentes avec la physique** : le calcul du 09/12 (20 px) donne 46 m pour un arbre et 56 m pour un pylône avec une GS 6 mm. Les anciennes méthodes annonçaient 74 à 104 m (jusqu'à 200 m sur la première version du scénario) : des étiquettes caméra mal placées (distance à ±15 %) et cumulées par Bayes, pas une vraie identification. C'est aussi l'explication du « 8/11 à 40 m » du 09/12, non retrouvé par [ML] sur S2.
- **V8 tient l'exigence de 40 m pour les 5 menaces**, avec 4 à 12 m de marge.
- **La télé dans l'axe (V8_AXE) n'allonge pas l'identification** : elle ne peut classer qu'un objet mesuré en distance, donc à la portée du LiDAR (~50 m). Elle ajoute des fausses alertes (16 contre 5). Pour identifier au-delà, il faudrait un capteur de distance qui porte plus loin (radar, stéréo à grande base) ; ce n'est pas exigé.
- **V1 ne voit pas les côtés** : le pylône de la ligne est à 25 m de la route, hors des ±9° de la télé ; la ligne n'est pas identifiée.
- **Mauvaises classes restantes** : des conducteurs reçoivent l'étiquette du pylône ou d'un arbre derrière eux (le fil, trop fin, est sur le même rayon). Pour la sécurité, le fil reste un obstacle suivi ; à traiter par une classe « ligne » déduite de la géométrie (objet fin et long entre deux pylônes).

## 7. Ce qui reste à faire

1. **Conducteurs** : classe « ligne » par la géométrie du nuage LiDAR (objet long et fin entre deux pylônes) plutôt que par la caméra.
2. **Simulink** : le modèle d'identification n'existe qu'en MATLAB. Le bloc Simulink (`simulink/perception_charge_lib.slx`) ne peut être modifié qu'après confirmation que l'autre membre de l'équipe a été prévenu (CLAUDE.md, § 2).
3. **Matrice de confusion mesurée** sur un vrai classifieur (images AirSim, [ML]) à la place de l'hyp. 20 px.
4. **Plusieurs pistes par objet haut** (le grand arbre en donne 3, à différentes hauteurs) : regrouper par colonne verticale.
5. **Bâtiment** : pas de classe au catalogue (bâtiment et engins en « véhicule ») ; à décider avec [ML] (classeur, catalogues).
6. **Caractérisation** : la taille est estimée par détection et moyennée par groupe. Pas encore d'erreur d'estimation ni de test à la forme (hauteur, ligne ou pylône).
7. **LiDAR et radar** : non classants. Une classe par forme de nuage de points est une piste ouverte.
8. **Questions client** : Q29 (résolution minimale pour identifier un arbre ou un pylône à 40 m) et Q30 (classification sur 120° ou détection seule) ajoutées à `suivi/03`.

## 8. Fichiers

- `init/identification_params.m` : paramètres (hypothèses marquées).
- `functions/perception/identifier_detections.m` : modèle caméra, étiquette, log-vraisemblance, taille.
- `functions/perception/identifier_pistes.m` : identité par piste ('pisteur' par défaut, 'a_posteriori' en option).
- `functions/perception/identification_metrics.m` : identification de chaque menace (vérité géométrique, lignes par leurs pylônes).
- `functions/perception/run_tracker.m` : fusion de classe toolbox (`class_fusion`), rattachement guidé (`cam_mode`, `cam_gate`, `mono_suivi`), sorties `cl_pos`, `cl_ll`, `cl_taille`.
- `evaluation/identification_benchmark.m` : comparaison des architectures et des méthodes.
- `scenarios/run_perception_scenario.m` : appelle les trois modules, sorties `TI` et `I`.
- `tests/test_identification.m` : 5 tests, tous passés (qualité à N px, somme des probabilités, absence de classe, fusion par piste, scénario complet).
