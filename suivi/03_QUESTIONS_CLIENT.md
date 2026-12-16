# 03 – QUESTIONS CLIENT (Safran) – mise à jour 16/12/2026
Questions claires, orientées décision, sans jargon, options A/B. Quand le client répond : décision → 02_ETAT_ACTUEL.md, question supprimée ici.
08/12 : réponses Novalta → Q7, Q11, Q12, Q13, Q16, Q18, Q19 résolues (voir 02, DÉCISIONS PRISES) ; Q17 rendue à l'équipe (comparer caméra + radar, voir 02, À FAIRE) ; Q4 réduite à l'énergie ; Q25 à Q30 ajoutées.

1. Sur quels critères comparer les architectures de perception ?
   Constat 02/12 : Safran insiste sur coût, masse et consommation.
   A : coût, masse, consommation d'abord, performance ensuite. B : performance d'abord, coût/masse/conso comme plafonds à respecter.
3. Comment la charge est-elle suspendue ?
   A : un câble par drone, ~10–30 m. B : autre montage (à préciser).
4. La fonction perception a-t-elle sa propre batterie, et pour quelle durée de vol ?
   Constat 08/12 : plafond de 5 kg pour tout le système (capteurs, IMU, batteries, calculateurs). Sans batterie, nos versions légère et radar font 0,7 à 1,2 kg pour 25 à 50 W ; la masse de batterie dépend de la durée de vol.
   A : batterie dédiée, durée de vol donnée par Safran. B : alimentation par l'essaim (pas de batterie dans les 5 kg).
5. Où se fait le calcul de la perception ?
   A : centralisé sur une carte embarquée unique (plateau). B : réparti sur chaque drone.
6. Que sait-on de la liaison radio entre drones ?
   A : nous prenons une hypothèse standard (quelques Mb/s, < 50 ms). B : Safran fournit ses valeurs.
8. Quelle phase de mission est prioritaire ?
   A : croisière/transport. B : approche et dépose.
9. Le rayon d'orbite de 10 m est-il imposé ?
   Constat : à 10 m, chaque drone encaisse ~14 g en permanence et 5–7 kN à l'attache ; à 20–30 m, 7–11 g et 3–5 kN. Lié à Q27.
   A : 10 m imposé. B : 20–30 m acceptable.
10. Quelle puissance de propulsion par drone est envisagée (levage compris) ?
   Constat : ~20 kW par drone à 50 km/h avec 10 m de rayon, ~15 kW avec 20–30 m.
   A : ~15–20 kW par drone est réaliste. B : puissance plus faible → réduire charge, vitesse ou passer à 4 drones.
14. Quelle précision de cap pour la charge ?
   Constat : 3–4° avec GPS + boussole simples → obstacle décalé de 5–7 m à 100 m.
   A : accepter (léger, bon marché). B : cap précis (GPS bi-antenne ou meilleure centrale, coût et masse en plus).
15. À quoi s'applique l'ordre de grandeur « 1 k€ » cité en réunion ?
   A : coût cible de l'équipement de perception (capteurs + calculateur). B : coût cible d'un drone complet (la perception n'en est qu'une fraction).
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
25. À quelle distance de la charge faut-il identifier un obstacle ?
   Constat 08/12 : Novalta fixe 30 m minimum puis, charge au centre du cylindre de 10 m de rayon, écrit 35 m. 30 m comptés depuis le bord du cylindre donnent 40 m depuis la charge.
   A : 40 m de la charge (30 m depuis le bord du volume). B : 35 m de la charge (préciser d'où viennent les 5 m).
26. Dans quel sens lire le champ vertical [+10° ; −30°] ?
   Constat 08/12 : Novalta précise « z orienté vers le bas », ce qui peut inverser le sens.
   A : 10° vers le haut, 30° vers le bas (sol, pylônes sous l'essaim). B : 10° vers le bas, 30° vers le haut.
27. Le cylindre de 10 m de rayon contient-il l'envergure des drones ?
   Constat 08/12 : avec une orbite de 10 m et ~3 m de demi-envergure, les bouts d'aile passent à ~13 m du centre. Lié à Q9.
   A : oui → orbite réduite à ~7 m. B : non → volume réel ~13 m de rayon.
28. Le délai entre l'identification et le début du freinage (décision, guidage) est-il compris dans les 4 s ?
   Constat 08/12 : s'arrêter en 4 s depuis 50 km/h demande ~3,5 m/s² et ~28 m (les 27,5 m de Novalta). Les 30 m laissent ~2 m, soit ~0,15 s, entre identification et freinage.
   A : oui → le guidage doit réagir en moins de 0,15 s. B : non → ajouter vitesse × délai (1 s → ~14 m de plus).
29. Quelle résolution minimale faut-il pour identifier un arbre ou un pylône à 40 m ?
   Constat 09/12 : notre hypothèse est 20 pixels sur l'objet (arbre 0,5 m, pylône 0,6 m), soit 3 caméras à 45° pour couvrir ±60° ; à 18 px, l'identification passe sous les 40 m requis.
   A : Novalta donne un ordre de grandeur (pixels ou centimètres par pixel). B : nous gardons 20 px et présentons la sensibilité.
30. L'identification doit-elle couvrir tout le champ de 120°, ou la détection suffit-elle sur les côtés ?
   Constat 09/12 : identifier sur 120° impose 3 caméras ; une caméra dans l'axe suffit si les côtés n'ont besoin que de la détection (LiDAR).
   A : identification sur 120°. B : identification dans l'axe, détection seule sur les côtés.
31. Peut-on utiliser un radar de bande automobile (76–81 GHz) sur l'essaim ?
   Constat 16/12 : cette bande est prévue pour les véhicules routiers ; son usage sur un aéronef n'est pas couvert par ces textes (à vérifier). Ne compte que si la solution caméra + radar est retenue (`docs/archi_camera_radar.md`).
   A : oui, Novalta vérifie l'autorisation. B : non, rester sur LiDAR + caméra.
32. Quelle est la carte de calcul « SED » citée en réunion ?
   Constat 16/12 : nous ne l'avons pas identifiée ; l'Orin Nano semble suffire si la détection d'objets est guidée par le LiDAR (`docs/charge_calcul.md`).
   A : Novalta donne la référence exacte. B : nous restons sur Orin Nano, Qualcomm en option.
