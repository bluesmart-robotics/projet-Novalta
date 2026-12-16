# Identification et fusion des objets : modèle, explication, résultats

Statut (09/12/2026) : modèle MATLAB écrit sur `rk/identification`, non committé. Simulink non modifié (voir § 7). Hypothèses : `docs/hypotheses.md`, H80 à H84.

## 1. Exigence Novalta

Identifier **et** caractériser chaque obstacle (bâtiments, arbres, objets conséquents), avant d'entrer dans le volume protégé. Les câbles sont déduits des pylônes. Une identification à moins de 40 m de la charge (30 m du bord du volume, Q25) ne suffit pas.

Le simulateur mesurait jusqu'ici une **détection** (un point, une piste, une distance). Ce document ajoute l'**identification** (classe de l'objet) et la **caractérisation** (taille estimée).

## 2. Chaîne

```
détections caméra (mono, stéréo)                identifier_detections
  taille, distance, IFOV  ->  pixels n  ->  qualité σ(n)  ->  étiquette observée + log-vraisemblance par classe
groupes (cluster_detections)                    run_tracker
  somme des log-vraisemblances des détections du groupe ; taille moyenne du groupe
piste (trackerGNN, inchangé)                    identifier_pistes
  rattachement au groupe le plus proche (< 5 m) ; somme sur les pas ; probabilité a posteriori
menace                                          identification_metrics
  identifiée = p_max >= 0,9 ET bonne classe ; distance = plateau -> piste à cet instant
```

Les LiDAR, radars, caméras événementielles, thermiques et télémètres ne classent pas (H83). Ils restent dans la détection.

## 3. Modèle caméra (`identifier_detections.m`)

Pour un objet de classe `c`, de taille caractéristique `S_c` (catalogue, `c.taille`) à la distance `r`, la caméra voit `n` pixels sur sa plus petite dimension :

    n = S_c / (r · IFOV)

Qualité de classification d'une détection :

    σ(n) = 1 − exp(−ln10 · (n / N)²)        N = 20 px (H80) : σ = 0,9 à N px

Probabilité que l'étiquette observée soit la bonne classe, avec K = 6 classes :

    q(n) = 1/K + (1 − 1/K) σ(n)

Étiquette observée : la vraie classe avec probabilité q, sinon une autre classe tirée au hasard (H84). Pour le modèle d'inférence, la log-vraisemblance d'une étiquette `ℓ` est :

    ℓ(c) = log q        si c = ℓ
    ℓ(c) = log((1 − q)/(K − 1))   sinon

Lecture (scénario arbre 0,5 m, caméra GS 6 mm, IFOV 0,544 mrad) : σ = 0,9 à 46 m ; à 70 m, n = 13 px, σ ≈ 0,6, q ≈ 0,68. Un pylône (0,6 m) est classé à 56 m à σ = 0,9. Une ligne (câble, 22 mm) ne l'est pas au-delà de 1 px : le câble est donc déduit du pylône, comme l'exige Novalta.

Le même calcul donne la taille estimée `taille = n · r · IFOV` (caractérisation).

Le tirage utilise son propre flux (`seed + 4242`). Les positions, covariances et tirages des capteurs ne changent donc pas : les résultats existants sont inchangés.

## 4. Fusion (`run_tracker`, `identifier_pistes`)

**Dans un groupe** (`cluster_detections` regroupe déjà les détections d'un même objet) : somme des `ℓ` de ses détections (naïve Bayes). C'est la fusion d'identité multi-capteurs.

**Dans une piste** : à chaque pas, la piste confirmée est rattachée au groupe le plus proche si la distance est inférieure à `P.gate = 5 m` (H82). Son score cumulé est augmenté de `ℓ` du groupe :

    L_piste(c) = Σ_pas ℓ_groupe(c)
    p(c) = exp(L(c)) / Σ_c' exp(L(c'))        prior uniforme

Une piste est **identifiée** quand `max p ≥ 0,9` (H81) et que la classe retenue est la bonne.

Hypothèse naïve Bayes (H84) : les observations sont indépendantes d'un pas à l'autre. C'est **optimiste**. Les erreurs de classe d'un même objet sont corrélées, donc l'identité converge trop vite. Test de sensibilité (§ 6) : pondérer `ℓ` par γ = 0,3 réduit un peu les erreurs, sans les supprimer.

**Ce que la fusion ne fait pas** : elle n'intervient pas dans l'association du pisteur. L'identité ne corrige pas une piste qui change d'objet, et elle est calculée a posteriori à partir de la piste.

## 5. Métriques (`identification_metrics.m`)

Par menace (objet réel qui entre dans l'enveloppe, comme `perception_metrics`) :

- `t_id` : premier instant où une piste de l'objet a `p_max >= 0,9` et la bonne classe ;
- `d_id` : distance horizontale du centre du plateau à cette piste ;
- `ok_id` : `d_id >= 40 m` (exigence Novalta) ;
- `t_faux` : premier instant où une piste de l'objet est confirmée avec une **mauvaise** classe.

## 6. Résultats (scénario d'essai, non validé)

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

## 7. Ce qui reste à faire

1. **Corriger l'association** (branche suivante) : porte de Mahalanobis avec la covariance de la piste et du groupe (au lieu de la distance euclidienne), et identité seulement pour les pistes âgées d'au moins 3 pas. C'est le levier principal, avant tout réglage de γ.
2. **Simulink** : le modèle d'identification n'existe qu'en MATLAB. Le bloc Simulink (`simulink/perception_charge_lib.slx`) ne peut être modifié qu'après confirmation que l'autre membre de l'équipe a été prévenu (CLAUDE.md, § 2).
3. **Régression** : `tests/test_perception.m` n'a pas été terminé (délai de 140 s dépassé côté MATLAB). Le changement de `run_tracker` est neutre quand les détections n'ont pas de champ `ll`, mais à relancer.
4. **Caractérisation** : la taille est estimée par détection et moyennée par groupe. Pas encore d'erreur d'estimation ni de test à la forme (hauteur, ligne ou pylône).
5. **LiDAR et radar** : non classants. Une classe par forme de nuage de points est une piste ouverte.
6. **Questions client** : Q29 (résolution minimale pour identifier un arbre ou un pylône à 40 m) et Q30 (classification sur 120° ou détection seule) ajoutées à `suivi/03`.

## 8. Fichiers

- `init/identification_params.m` : paramètres (hypothèses marquées).
- `functions/perception/identifier_detections.m` : modèle caméra, étiquette, log-vraisemblance, taille.
- `functions/perception/identifier_pistes.m` : fusion d'identité par piste.
- `functions/perception/identification_metrics.m` : identification de chaque menace.
- `functions/perception/run_tracker.m` : nouvelles sorties `cl_pos`, `cl_ll`, `cl_taille` (sans effet sans `D.ll`).
- `scenarios/run_perception_scenario.m` : appelle les trois modules, sorties `TI` et `I`.
- `tests/test_identification.m` : 5 tests, tous passés (qualité à N px, somme des probabilités, absence de classe, fusion par piste, scénario complet).
