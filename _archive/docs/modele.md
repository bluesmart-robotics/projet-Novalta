# Modèle physique du simulateur

## Drones (point matériel, `fixedwing_pointmass_deriv`)

État `[x y z V γ χ]` (vitesse **air**, pente, cap), commande `[T n φ]`. Repère vitesse air :
`e_V = [cosγ cosχ, cosγ sinχ, sinγ]`, `e_γ = [-sinγ cosχ, -sinγ sinχ, cosγ]`, `e_χ = [-sinχ, cosχ, 0]`.

```
m dV/dt         = T - D - m g sinγ + F·e_V
m V dγ/dt       = L cosφ - m g cosγ + F·e_γ
m V cosγ dχ/dt  = L sinφ + F·e_χ
dp/dt           = V e_V + w
L = n m g,  CL = L / (½ ρ V² S),  D = ½ ρ V² S (CD0 + k CL²)
```

F est la force du câble (monde), projetée sur les trois axes. Le vent w est uniforme dans l'espace ;
sa dérivée temporelle est négligée dans l'équation de V (simplification courante pour les rafales).

## Câbles (`cable_force`)

Ressort-amortisseur unilatéral sans masse : `T = max(0, k (ℓ - L) + c dℓ/dt)` si ℓ > L, sinon 0.
La force sur le drone vaut -T u (u : direction attache → drone) ; la charge reçoit +T u au point d'attache.

## Charge (`payload_6dof_deriv`)

Boîte rigide de 1 × 1 × 0,8 m et 250 kg (200 à 300 kg selon le préréglage). Les câbles sont attachés sur la face supérieure, sur un cercle de rayon 0,45 m.
La moitié du poids de chaque câble est reportée sur la charge et l'autre moitié sur le drone.

- `m dv/dt = ΣF_câbles - ½ ρ CdA |v - w| (v - w) + m g`
- `J dω/dt = ΣM - ω × Jω`
- `dq/dt = ½ q ⊗ [0; ω]`

## Équilibre de l'orbite et faisabilité « rotor » (`orbit_equilibrium`, `run_feasibility`)

À l'équilibre, la charge est au centre de l'orbite et tourne sur elle-même à Ω = V/R.

**Bilan des forces**
- Chaque câble porte (m_p g + N m_c g/2)/N verticalement.
- Longueur tendue : ℓ = L + T/k, avec ℓ² = dh² + dz² et dh = R − r_attache.
- Sur chaque drone :
  - L_h + T dh/ℓ = m V²/R
  - L_v = m g + m_c g/2 + T dz/ℓ

**Translation à Vt (50 km/h)**
- La vitesse air varie de V − Vt à V + Vt autour du cercle. L'aile est donc dimensionnée à V − Vt, avec CL ≤ CL_lim = 1,0.
- La part de la force centripète que le câble ne fournit pas (L_h) doit être fournie par la poussée le long de la trajectoire, avec une amplitude F_t = |L_h| Vt / √(V² + Vt²).
- Si le câble est presque horizontal (L juste au-dessus de R − r_attache), il fournit toute la force centripète et F_t ≈ 0 : c'est le **régime « rotor »**. C'est le seul qui passe en croisière.

**Limites vérifiées**
- CL au point le plus lent ;
- poussée (traînée + F_t) ≤ 80 % de min(T_max, η P_max / V_air) aux trois points caractéristiques ;
- n ≤ n_max, |φ| ≤ φ_max, V + Vt ≤ V_max ;
- tension du câble ≤ T_max.

**Point de fonctionnement**
`choose_operating_point` choisit L et V, à aile donnée, en maximisant la plus petite marge. Il privilégie les points faisables en croisière.

| Préréglage | R | P_max | Envergure | L | V | Tension | n | Croisière |
|---|---|---|---|---|---|---|---|---|
| N4_250kg (défaut, R10_20kW) | 10 m | 20 kW | 6,0 m | 9,555 m | 38 m/s | 7,1 kN | 2,27 | oui |
| N3_250kg | 10 m | 20 kW | 6,0 m | 9,575 m | 39,5 m/s | 7,5 kN | 2,77 | oui |
| N4_250kg + R20_15kW | 20 m | 15 kW | 4,6 m | 19,67 m | 44 m/s | 4,8 kN | 2,27 | oui |
| N3_300kg | 10 m | 20 kW | 6,0 m | — | — | — | > 3 | **infaisable** |

Les fenêtres de croisière sont très étroites : ±1 m/s sur V et quelques centimètres sur L. L'accélération centripète des drones vaut 10 à 15 g à R = 10 m.
## Guidage (`orbit_guidance`) — volontairement simple

- **Suivi du cercle** : champ de vecteurs sur le cap sol, plus l'accélération centripète.
- **Altitude** : boucle altitude → pente, puis boucle de pente → facteur de charge.
- **Espacement** : chaque drone suit θ_i(t) = θ0 + λ(2π(i−1)/N + Ω t) en ajustant sa vitesse air dans
  [V_min, V_max]. En vent, la vitesse sol de référence vaut max(V, |w| + V_min) pour ne jamais
  passer sous V_min vent arrière.
- **Anticipation** : le guidage compense la force de câble d'équilibre. La force horizontale à produire (m a_désirée − câble) est projetée sur l'axe air (→ poussée) et sur sa normale (→ portance). C'est indispensable en translation, où la vitesse air n'est pas alignée avec la route relative.
- **Gains** : à R = 10 m (Ω ≈ 3,8 rad/s), les boucles doivent être rapides (k_χ 6, k_V 10, k_phase 1, k_orbit 4). Avec les gains d'origine (2, 2, 0,5, 2), l'orbite diverge dès 4 m/s de translation.

Sans le maintien d'espacement, le vent de 8 m/s fait se regrouper les drones et l'essaim perd la charge.

## Limites connues

- Câbles sans masse ni traînée, sans contact entre eux.
- Vent uniforme dans l'espace ; rafales Dryden approchées au 1er ordre (même filtre sur les trois axes).
- Le régime « rotor » est très sensible à la turbulence. Avec un vent de 8 m/s et des rafales σ = 1 m/s, l'orbite décroche en 8 s et la tension varie de 2,8 à 13,7 kN. Avec σ = 0,5 m/s (préréglage 'wind'), la tension reste entre 6,4 et 7,8 kN.
- La charge tourne à Ω ≈ 3,8 rad/s. L'estimation de son attitude par IMU, magnétomètre et GNSS reste vers 8° RMS (S1).
- Le guidage connaît le vent moyen et la force de câble d'équilibre ; il ne mesure rien.
