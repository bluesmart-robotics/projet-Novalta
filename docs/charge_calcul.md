# Charge de calcul de la chaîne (P4) : tient-elle sur un Orin Nano ?

Rédigé le 16/12/2026 [ML]. Estimation sur papier, pas de mesure : à confirmer sur carte (§ 5). Architecture visée : base proposée du 09/12, **Airy + 3 caméras RPi GS 6 mm** (`docs/choix_architecture_40m.md`). Exigence Novalta 08/12 : fonction complète ≥ 5 Hz, 10 Hz visés.

## 1. Pourquoi la question

`sl_bilan` choisit le calculateur par une **règle hyp.** (`simulink/sl_bilan.m`) : Orin Nano jusqu'à 1,5 Mpts/s LiDAR **et une caméra**, sinon Orin NX. L'Airy fait 0,86 Mpts/s, mais 3 caméras ⇒ la règle impose un Orin NX (0,76 kg / 31 W / 1,95 k€ au lieu de 0,69 kg / 23 W / 1,42 k€ avec le Nano). Novalta a écarté l'Orin NX le 02/12 : il faut donc savoir si le Nano suffit.

## 2. Budget par étage (10 Hz, hyp.)

| Étage | Données / s | Où | Estimation | Commentaire |
|---|---|---|---|---|
| Acquisition caméras | 3 × 10 images de 1456 × 1088 | ISP / CPU | faible | Capteurs à 30 Hz, on traite 10 Hz |
| **Détection d'objets (identification)** | 30 images / s | GPU | **dominant**, voir § 3 | Type YOLO, TensorRT |
| Nuage LiDAR : sol, regroupement | 0,86 Mpts/s (86 000 pts / trame) | CPU | quelques ms par trame (hyp.) | Grille + regroupement euclidien ; ordre de grandeur courant sur ARM |
| Association caméra ↔ LiDAR | quelques dizaines d'objets | CPU | < 1 ms | Projection des points dans l'image |
| Suivi GNN + EKF, risque CPA / TTC | quelques dizaines de pistes | CPU | < 1 ms | Coût borné (choix GNN) ; IMM ×4, toujours négligeable |
| Localisation INS / GNSS | IMU 250 Hz | CPU | négligeable | EKF 22 états |

Conclusion : seul le **réseau de détection** peut saturer la carte. Tout le reste tient largement sur le CPU d'un Orin Nano.

## 3. Détection d'objets sur image : chiffres publiés

Débit de YOLOv8 avec TensorRT, entrée 640 px, mesuré par Seeed Studio sur ses cartes reComputer (repris par [Jetson AI Lab](https://www.jetson-ai-lab.com/tutorial_ultralytics)). Le tableau publié ne nomme pas la carte de chaque série. **Hyp.** : 1re série = Orin Nano 8 Go, 2e = Orin NX 16 Go (ordre habituel de Seeed, **à vérifier**).

| Modèle | Orin Nano FP16 | Orin Nano INT8 | Orin NX FP16 | Orin NX INT8 |
|---|---|---|---|---|
| YOLOv8n | 120 img/s | 167 img/s | 204 img/s | 256 img/s |
| YOLOv8s | 69 img/s | 112 img/s | 128 img/s | 196 img/s |
| YOLOv8m | 33 img/s | 56 img/s | 63 img/s | 93 img/s |

**Piège de la résolution.** L'hypothèse d'identification (20 px sur l'objet, H80) suppose l'image **pleine résolution** (1456 px). Réduite à 640 px, un pylône vu sur 20 px n'en fait plus que ~9 : la distance d'identification chute d'un facteur ~2. Une image pleine fait ~1,58 Mpx, soit ~3,9 fois une entrée 640 × 640.

| Option (30 images pleines / s) | Débit nécessaire en « équivalent 640 » | Orin Nano | Orin NX |
|---|---|---|---|
| YOLOv8n, image entière découpée en tuiles | ~117 img/s | FP16 limite (120), INT8 OK (167) | OK |
| YOLOv8s, image entière | ~117 img/s | INT8 juste (112), insuffisant | FP16 OK (128) |
| **YOLOv8s, fenêtres guidées par le LiDAR** | quelques fenêtres 640 px par image | **OK** | OK |
| Image réduite à 640 px | 30 img/s | OK | OK |

## 4. Recommandation (à valider par mesure)

1. **Orin Nano possible** avec un petit modèle (YOLOv8n INT8 sur l'image entière) ou, mieux, avec des **fenêtres guidées par le LiDAR** : on ne classe que les zones où le LiDAR voit un objet. C'est déjà prévu côté identification [RK] (« classification guidée par le LiDAR avec budget par trame »).
2. Ne pas réduire l'image à 640 px sans recalculer la distance d'identification.
3. Remplacer la règle de `sl_bilan` par un budget en « images 640 équivalentes par seconde » comparé au débit de la carte : à faire dans le code (branche + PR, propriétaire du bilan à convenir avec [RK], qui a « corriger le choix auto du calculateur »).
4. **Qualcomm** (piste citée par Safran) : modules type QCS6490 / RB5, puissance IA annoncée ~12–15 TOPS contre ~67 TOPS pour l'Orin Nano Super (**à vérifier** sur les fiches). Pas de mesure YOLO comparable trouvée : à garder en option si Novalta y tient.
5. **« SED »** (carte citée en réunion) : non identifiée. À demander à Novalta (référence exacte).

## 5. Pour mesurer (quand une carte est disponible)

- Exporter YOLOv8n / s en TensorRT FP16 et INT8, entrée 640 et tuiles 1456 × 1088 ; mesurer avec `trtexec` (débit, latence p99).
- Mesurer en parallèle le traitement LiDAR (86 000 pts / trame) sur le CPU.
- Critère : latence totale 1re mesure → piste identifiée ≤ 0,2 s (5 Hz), 0,1 s visé.
