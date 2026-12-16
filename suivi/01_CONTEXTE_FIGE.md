# 01 – CONTEXTE FIGÉ
Ne change que sur décision d'équipe ou du client. Mis à jour le 16/12/2026 (exigences client Novalta 08/12, scénario unique 16/12).

Projet 5A D&C ESTACA × Safran (Novalta) 2026-27. Groupe : Frésy, Boulos, Lebrat, Houidi, Payet, Masson.
Simulateur : Lebrat + binôme Ro-Khepri (GitHub `Ro-Khepri`), depuis le 03/12/2026.

## Sujet
Architecture de perception d'environnement pour essaim de drones transportant une charge suspendue : détection, compréhension, anticipation d'obstacles statiques + dynamiques ; représentation partagée.
Livrables : étude comparative (avant-projet) archis, choix capteurs, choix algos, évaluation sur simulateur interne.

## Périmètre
- Simulateur interne MATLAB (+ blocs Simulink) modulaire (aucun simu interne Safran existant).
- Phase 1 (depuis 26/11) : capteurs sur la charge (plateau fixe, trajectoire imposée) ; drones non simulés (seulement dans le volume à protéger).
- Capteurs simulés + chaîne de perception + métriques (portée, préavis, vitesse max sûre, kg, W, €).

## Exclus
Fabrication, assemblage matériel, essais réels, planification poussée, contrôle bas niveau, régulation, charge utile.

## Ordres de grandeur (avant-projet, non figés)
- Essaim : 3 ou 4 drones voilure fixe, ~50 kg chacun, orbite rayon ~10 m.
- Charge : 200–300 kg. Câbles : aucune info.
- Vitesse essaim : 50 km/h (13,9 m/s), base des exigences client (08/12).
- Missions : lutte incendie, transport chantiers. Depuis 16/12 : scénario unique (voir Exigences client). Env. : forêt, montagne, mer (pas d'urbain).
- Perception : portée courte ~30 m, longue ~100 m, au-delà inutile ; 20–50 Hz ; secteurs directionnels OK (pas de 360° obligatoire). Remplacé par « Exigences client » ci-dessous.
- Obstacles dynamiques : uniquement plus lents que l'essaim.
- Coût, masse, consommation = critères explicites ; fonction de levage réduit le budget perception.

## Exigences client (Novalta, mail retours 02/12 + réponses 08/12)
Détail et points ouverts : `02` (DÉCISIONS PRISES), `03` (Q25–Q28).
- Identifier les obstacles (bâtiments, arbres, objets conséquents ; câbles HT déduits des pylônes) et les localiser par rapport à la charge. Obstacles mobiles et fumée : option.
- Identification ≥ 30 m du volume protégé (arrêt en 4 s depuis 50 km/h) ; volume = cylindre R 10 m, H 15 m, charge au centre.
- Champ H ±60° autour de l'avant, V +10° / −30° ; fonction complète ≥ 5 Hz, 10 Hz cible.
- Jour seulement ; 2 types de capteurs max ; système complet < 5 kg.
- 16/12 : simulation simplifiée, scénario unique = traversée d'une forêt avec ligne HT, puis arrivée sur le chantier. Hors étude : oiseaux, incendie / fumée, nuit.

## Outils et organisation
- MATLAB R2026b : Simulink, Control System, Sensor Fusion and Tracking. Pas de compilateur C.
- AirSim 1.8.1 (map LandscapeMountains) = complément visuel. Jamais dans le repo ni dans OneDrive.
- **Référence du simulateur = repo GitHub `bluesmart-robotics/projet-novalta`, branche `main`.** Toujours partir de la dernière version (`git pull`) ; publication mixte (voir `CLAUDE.md`). L'ancien dossier OneDrive n'est plus la référence.
- **Suivi = ce dossier `suivi/` du repo** (01, 02, 03), mis à jour dans les PR. Voir `CLAUDE.md` à la racine.
- Fichiers hors repo (installations, essais) : chacun en local (Maxime : `B:\Vibe coding\drone novalta`).
