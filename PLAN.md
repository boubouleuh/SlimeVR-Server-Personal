# Plan et état du fork

Règles à respecter : [`ARCHITECTURE.md`](ARCHITECTURE.md). Branche de travail :
`fix/autobone-upstream`.

## Fait (24/12/2026)

- Merge de `SlimeVR/SlimeVR-Server@server-rewrite` (26 commits).
- AutoBone : sol inconnu du fit, refus des enregistrements inexploitables, une pose
  distincte = un échantillon, application cohérente, `userHeight` non réécrit.
- Valeurs par défaut cuisse/tibia de l'upstream rétablies.
- Stay Aligned, ZUPT et « pied d'appui collant » remis au comportement upstream.
- Traces désactivées par défaut.

## Résultats sur les 16 enregistrements des 21–24/12

Refusés : 7 pour le tracker `RIGHT_UPPER_LEG` perdu, 1 sans squat ni assise. Sur les 8
autres, avec la correction du dos qui s'arrondit (la tête descend en plus, en
proportion de la flexion de hanche) :

| | Torse | Cuisse | Tibia (genou → sol) |
|---|---|---|---|
| Moyenne (m) | 0,718 | 0,430 | 0,518 |
| Écart-type (cm) | 0,8 | 2,0 | 1,4 |

Sans la correction, l'écart-type était de 1,0 / 3,4 / 2,6 cm et l'erreur des pieds plus
haute sur les 8 enregistrements.

**Limites.** Le partage cuisse/tibia dépend encore du modèle : le calibrage du 24/12
15:08 donne 39/54, les autres environ 44/51. Une mesure au mètre permettrait de
vérifier. La répartition interne du torse, la largeur de hanches, le cou et les bras
(sans tracker d'avant-bras) sont peu ou pas observables. Sur des données sans dos
arrondi, l'inconnue supplémentaire coûte environ 1,5 cm de précision (deux tolérances
de test élargies).

## Reste à faire

- [ ] Essai réel : refaire la calibration de taille, puis trois AutoBone de suite.
- [ ] Donner ses mesures (sol → genou, genou → hanche) pour valider le partage.
- [ ] Piste pour réduire la dépendance aux valeurs de départ : contacts 3D (pied
      immobile en X/Z). Non essayée dans le code Kotlin.
- [ ] Afficher la raison d'un refus dans la GUI (demande un champ dans le protocole ;
      pour l'instant elle n'est que dans les logs).

## Divergences avec l'upstream

| Divergence | Raison | Test |
|---|---|---|
| `autobone/`, `solarxr/rpc/autobone.kt` | L'upstream n'a pas d'AutoBone fonctionnel | `AutoBone*Test` |
| `diagnostics/` (traces) | Rejouer un problème hors ligne | `TrackingTraceTest` |
| `head-root.kt`, `neck.kt` | Tourner la tête ne déplace pas le corps | `HeadRootTest` |
| Bornes dans `filtering.kt` | Des paquets en rafale faisaient partir la prédiction | `FilteringTest` |
| Signe des quaternions (`spine.kt`, `arms.kt`) | `q` et `-q` s'annulaient | `SkeletonStabilityTest`, `ArmsImputationTest` |
| `velocity.kt` | Vitesse angulaire fausse au changement de signe | `SkeletonStabilityTest` |
| `localizer.kt` : plafond de `deltaTime`, garde NaN | Téléportation après une pause, os de longueur nulle | `LocalizerTest` |
| `ik.kt`, `behaviours.kt`, `bodypart-ik-chains.kt` | Moins d'allocations par tick | `ConstraintTest`, `SkeletonStabilityTest` |
| `provisioning/module.kt` | Journalise l'erreur de provisioning | aucun (log seul) |
| Textes AutoBone en/fr | Demander les poses qui mesurent les jambes | aucun (texte) |
