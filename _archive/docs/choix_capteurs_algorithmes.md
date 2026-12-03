# Choix des capteurs et des algorithmes : sommaire

Ce premier jet a été remplacé par deux documents argumentés et chiffrés (campagnes Monte-Carlo) :

- [choix_capteurs.md](choix_capteurs.md) : configuration retenue (architecture C, R 10 m), variantes testées (champ large, 4e capteur, R 20 m, charge instrumentée), limites, hypothèses à confirmer avec Safran ;
- [choix_algorithmes.md](choix_algorithmes.md) : fusion centralisée, GNN (JPDA en option), IMM / CV, CPA / TTC, localisation INS + GNSS (VIO / LIO en option), limites, hypothèses.

En bref :

| Brique | Choix | Chiffre clé (simulateur) |
|---|---|---|
| Capteurs par drone | radar 77 GHz + caméra télé + thermique (C), 1,36 kg / 52 W | ligne HT vue à 105 m (100 m dans la fumée), alerte ≥ 2,2 s pour 100 % des menaces S2 / S3 |
| Option fréquence | + radar grand angle vers l'extérieur (C4_EXT), +0,42 kg / +10 W | 10 → 15 Hz par objet sur la ligne HT |
| Fusion | centralisée au niveau des détections | RMS −30 à −60 %, calcul ÷ 3,5 par rapport au décentralisé |
| Association | GNN (JPDA en option) | temps d'alerte identique à ±0,2 s ; JPDA : −45 % de ruptures, −90 % de fausses pistes en forêt |
| Filtre | IMM pour les mobiles, CV pour les statiques | IMM : RMS −10 à −30 % sur les mobiles, sans gain sur les statiques pour un calcul × 4,5 |
| Risque | CPA / TTC par rapport à l'enveloppe | 3 niveaux : 7,2 s / 4 s / 2,2 s |
| Localisation | EKF INS + GNSS, VIO en secours, LIO à la dépose | carte d'élévation 0,3 m (pose vraie) / 1,4 m (pose estimée) |