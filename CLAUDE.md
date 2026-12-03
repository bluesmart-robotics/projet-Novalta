# Instructions pour Claude (et pour chaque membre de l'équipe)

Projet ESTACA × Safran (Novalta) : simulateur MATLAB/Simulink de perception pour une charge suspendue sous un essaim de drones. Deux personnes travaillent sur ce repo (Maxime et son binôme), chacune avec son Claude. Ces règles servent à ce que les deux suivis restent cohérents.

## 1. Avant toute tâche
1. Lire `suivi/01_CONTEXTE_FIGE.md`, `suivi/02_ETAT_ACTUEL.md`, `suivi/03_QUESTIONS_CLIENT.md`. Ce sont les sources prioritaires ; ne pas relire tout l'historique.
2. Partir de la dernière version de `main` (`git pull`), puis créer une branche : `<initiales>/<sujet-court>` (ex. `ml/scenario-incendie`).
3. Respecter `01` (périmètre, exclusions) et les « DÉCISIONS PRISES » de `02`.

## 2. Pendant
- Zone d'ombre ou règle métier manquante : **ne pas l'inventer**. La signaler en fin de réponse avec `[QUESTION CLIENT À LOGGER]` et l'ajouter à `03`.
- Toute valeur non sourcée = hypothèse plausible, marquée « hyp. », centralisée dans `init/` ou le classeur `docs/specs_capteurs_lidar_camera.xlsx` (puis `make_*_catalog` pour régénérer).
- Ne rien supprimer d'une option non retenue : la rendre paramétrable.
- Conventions de code : voir `README.md` (SI, ENU / FLU, quaternion `[w x y z]`, fichiers en anglais, commentaires en français ; `lidar_study/` garde ses noms français).
- Jamais AirSim (ni binaires, ni maps) dans le repo.
- MATLAB R2026b, pas de compilateur C.

## 3. Avant la pull request
1. Lancer `run_all_tests` (et `tester_blocs(false)` si `simulink/` a changé). Dire dans la PR si ça n'a pas pu être lancé.
2. Mettre à jour `suivi/02_ETAT_ACTUEL.md` dans la même PR : format strict FAIT / EN COURS / À FAIRE / DÉCISIONS PRISES, télégraphique, date + initiales ([ML] Maxime, [RK] Ro-Khepri).
3. Mettre à jour la doc concernée (`docs/*.md`, `simulink/README.md`) et le README si une commande change.
4. PR vers `main`, relue par l'autre membre avant fusion. Une PR = un sujet.

## 4. Commandes
- `/state` : à partir des échanges de la session en cours, écrire le contenu complet à jour de `suivi/02_ETAT_ACTUEL.md` (format strict, télégraphique).
- `/doc` : à partir de `02` et des éléments fournis, rédiger au choix a) mise à jour de la doc technique, b) rapport d'avancement exécutif, c) plan de présentation (titre par slide + 3 bullets + message principal).
- `/client` : un doute soumis → l'ajouter à `03` en question claire, orientée décision, sans jargon, options A / B. Réponses du client fournies → décisions dans `02` (DÉCISIONS PRISES), questions résolues supprimées de `03`.

## 5. Conflits entre les deux suivis
- `main` fait foi. En cas de conflit sur `02` ou `03`, garder les deux contenus et fusionner à la main ; ne jamais écraser une ligne de l'autre sans le dire dans la PR.
- `01` ne change que sur décision d'équipe ou du client (le dire dans la PR).

## 6. Style
Français, télégraphique, économe. Ne pas résumer l'historique global sauf demande explicite.
