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

## Résultats sur les 14 enregistrements des 21–22/12

8 refusés (7 pour le tracker `RIGHT_UPPER_LEG` perdu, 1 sans squat ni assise).
Sur les 6 autres :

| | Torse | Cuisse | Tibia (genou → sol) |
|---|---|---|---|
| Moyenne (m) | 0,716 | 0,472 | 0,485 |
| Écart-type (cm) | 1,0 | 3,4 | 2,6 |

L'objectif de 3 cm est tenu pour le torse et le tibia, pas pour la cuisse.

**Ce que les données ne déterminent pas bien.** En décalant de 4 cm le partage
cuisse/tibia des valeurs de départ, le résultat suit de 1,0 à 3,6 cm. Les calibrages
avec une assise longue (21/12 20:27, 22/12 15:19) sont les plus indépendants des
valeurs de départ et donnent cuisse ≈ 0,52, tibia ≈ 0,45. Les autres restent proches
de l'anthropométrie. Sans mesure au mètre, on ne peut pas trancher.

La répartition interne du torse, la largeur de hanches et le cou sont aussi peu
observables. Les longueurs des bras restent à leur valeur de départ sans tracker
d'avant-bras.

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
