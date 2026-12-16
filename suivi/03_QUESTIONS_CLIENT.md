# 03 – QUESTIONS CLIENT (Safran) – mise à jour 03/12/2026
Questions claires, orientées décision, sans jargon, options A/B. Quand le client répond : décision → 02_ETAT_ACTUEL.md, question supprimée ici.

1. Sur quels critères comparer les architectures de perception ?
   Constat 02/12 : Safran insiste sur coût, masse et consommation.
   A : coût, masse, consommation d'abord, performance ensuite. B : performance d'abord, coût/masse/conso comme plafonds à respecter.
3. Comment la charge est-elle suspendue ?
   A : un câble par drone, ~10–30 m. B : autre montage (à préciser).
4. Quel budget masse/énergie pour l'équipement du plateau (capteurs + calculateur) ?
   Constat : selon l'équipement choisi, de 0,7 kg / 25 W (version légère) à 1,2 kg / 50 W (version radar) ; la fonction de levage réduit ce qui reste disponible.
   A : nous proposons un budget à partir de capteurs du marché bas coût. B : Safran fixe un plafond (kg, W) une fois la puissance de levage connue.
5. Où se fait le calcul de la perception ?
   A : centralisé sur une carte embarquée unique (plateau). B : réparti sur chaque drone.
6. Que sait-on de la liaison radio entre drones ?
   A : nous prenons une hypothèse standard (quelques Mb/s, < 50 ms). B : Safran fournit ses valeurs.
7. Le cas incendie implique la fumée : faut-il aussi couvrir la nuit ?
   A : jour + fumée d'abord. B : jour, nuit et fumée dès le départ (caméra thermique conservée, coût en plus).
8. Quelle phase de mission est prioritaire ?
   A : croisière/transport. B : approche et dépose.
9. Le rayon d'orbite de 10 m est-il imposé ?
   Constat : à 10 m, chaque drone encaisse ~14 g en permanence et 5–7 kN à l'attache ; à 20–30 m, 7–11 g et 3–5 kN.
   A : 10 m imposé. B : 20–30 m acceptable.
10. Quelle puissance de propulsion par drone est envisagée (levage compris) ?
   Constat : ~20 kW par drone à 50 km/h avec 10 m de rayon, ~15 kW avec 20–30 m.
   A : ~15–20 kW par drone est réaliste. B : puissance plus faible → réduire charge, vitesse ou passer à 4 drones.
11. Les 20 Hz minimum s'entendent-ils pour chaque obstacle suivi ?
   Constat : chaque obstacle n'est mis à jour que 3 à 16 fois par seconde.
   A : oui, par obstacle → radar plus rapide ou capteur en plus. B : non, fréquence du capteur suffit.
12. Que doit-on protéger des collisions ?
   Constat : drones et câbles volent jusqu'à ~13 m du centre ; nous protégeons un cylindre de 18 m de rayon.
   A : tout l'ensemble (drones, câbles, charge). B : la charge seule (moins de fausses alarmes, drones non couverts).
13. Faut-il voir sur les côtés et à l'arrière ?
   Constat : 3 capteurs vers l'avant = 28 % de l'horizon.
   A : l'avant suffit. B : couverture latérale (4e capteur ou LiDAR 360° type Airy, +masse, +W, +coût).
14. Quelle précision de cap pour la charge ?
   Constat : 3–4° avec GPS + boussole simples → obstacle décalé de 5–7 m à 100 m.
   A : accepter (léger, bon marché). B : cap précis (GPS bi-antenne ou meilleure centrale, coût et masse en plus).
15. À quoi s'applique l'ordre de grandeur « 1 k€ » cité en réunion ?
   A : coût cible de l'équipement de perception (capteurs + calculateur). B : coût cible d'un drone complet (la perception n'en est qu'une fraction).
16. La vitesse de 50 km/h est-elle imposée ?
   Constat 02/12 : « les capteurs et les algos déterminent la vitesse ».
   A : 50 km/h imposé → on dimensionne les capteurs pour tenir. B : vitesse = résultat → on donne la vitesse max sûre pour chaque architecture.
17. Quelle base retenir pour l'équipement de perception ?
   Constat 03/12 : version légère (LiDAR Airy + caméra) 0,7 kg, 25 W, 1,3 k€, voit les lignes à ~130 m de jour mais ~50 m dans la fumée et pas la nuit ; version radar 1,2 kg, 50 W, plus chère, voit les lignes à ~115 m même dans la fumée. Lié à Q7, Q13, Q15.
   A : version légère (bas coût, jour). B : version radar (fumée, incendie).
18. À quelle vitesse l'essaim chargé peut-il freiner ?
   Constat 03/12 : c'est l'un des paramètres qui pèsent le plus sur la vitesse max sûre (entre 1 et 2 m/s², la version légère passe de 44 à 60 km/h).
   A : Safran donne un ordre de grandeur. B : nous gardons 1,5 m/s² et présentons plusieurs valeurs.
19. Dans quelle fumée l'essaim doit-il voler ?
   Constat 03/12 : en fumée dense, la version légère voit deux fois moins loin (61 → 31 km/h), la version radar presque pas affectée.
   A : près du panache, avec une visibilité donnée par Safran. B : panache contourné, fumée légère seulement.
20. Le calculateur le plus puissant (AGX Orin) est-il aussi écarté ?
   Constat 03/12 : l'Orin NX est écarté ; certaines architectures demandent plus de calcul qu'un Orin Nano.
   A : oui, tout doit tenir sur une carte de type Orin Nano ou Qualcomm. B : non, si le budget le permet.
21. Les modèles de capteurs doivent-ils venir de la toolbox MathWorks ?
   Constat 03/12 : nos modèles de radar, caméra et LiDAR sont écrits par nous à partir des fiches (rapides, hypothèses visibles) ; la toolbox n'est utilisée que pour le suivi, les filtres et la localisation.
   A : garder nos modèles (comparaison rapide de dizaines de capteurs). B : refaire au moins un cas avec les modèles MathWorks pour les valider (plus long).
22. Combien de fausses alertes par heure de vol sont acceptables ?
   Constat 03/12 : ce chiffre fixe les seuils de confirmation des pistes ; aujourd'hui réglés à la main (en forêt, jusqu'à 6 fausses pistes par passage).
   A : Safran donne un plafond. B : nous proposons plusieurs réglages avec leur compromis alertes manquées / fausses alertes.
23. Quel niveau de certification vise la perception ?
   Constat 03/12 : notre choix d'algorithme de suivi (simple et à temps de calcul garanti) est guidé par la certifiabilité ; un algorithme plus performant mais plus coûteux est gardé en option.
   A : niveau élevé → algorithmes simples dans la boucle de sécurité. B : démonstrateur sans certification → algorithme le plus performant.
24. Faut-il évaluer la localisation par caméras ou LiDAR (VIO, LIO) en plus de la détection d'obstacles ?
   Constat 14/12 : le sujet cite SLAM / VIO ; le simulateur localise la charge par IMU + GNSS + magnétomètre ; VIO, LIO et carte d'occupation pas encore simulés (prévus : odométrie avec dérive dans MATLAB, OpenVINS / FAST-LIO2 sur données AirSim).
   A : oui → étude VIO / LIO (balancement, fumée, perte GNSS), au détriment du temps sur la détection. B : non → GNSS supposé disponible, effort sur la détection d'obstacles.
