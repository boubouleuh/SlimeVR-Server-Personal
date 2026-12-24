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

## Résultats sur les 17 enregistrements des 21–24/12

Refusés : 7 pour le tracker `RIGHT_UPPER_LEG` perdu, 1 sans squat ni assise. Sur les 9
autres (moyenne ± écart-type, en cm) :

| | Torse | Cuisse | Tibia (genou → sol) | Dernier essai (24/12 15:21), cuisse/tibia |
|---|---|---|---|---|
| Avant | 72,1 ± 0,9 | 42,4 ± 2,4 | 52,1 ± 1,6 | 38,3 / 54,7 |
| Après | 72,4 ± 0,9 | 44,8 ± 0,8 | 49,4 ± 1,1 | 43,6 / 50,3 |

Ce qui a changé :

- La différence de hauteur entre les deux pieds était crue à 1,4 cm près, alors que
  quelques degrés d'écart entre les trackers des deux cuisses la faussent de plusieurs
  centimètres. Sa tolérance est de 2 cm et chaque tracker a une inclinaison inconnue (± 4°).
- Un pied planté ne doit pas glisser non plus à l'horizontale (`Stance`) : en s'asseyant, le
  bassin recule d'environ une cuisse. Les longueurs du torse n'en sont pas déduites.
- Validation croisée (longueurs d'un enregistrement, erreur des poses fléchies des autres) :
  2,27 cm avec les valeurs de départ, 2,23 avant, 2,05 après.

**Limites.** Le résultat suit encore les valeurs de départ : les décaler de 4 cm déplace la
cuisse de 1,4 à 3,5 cm selon l'enregistrement (2,4 en moyenne, contre 2,9 avant). Une
partie de la régularité vient donc d'elles. Un ajustement commun aux 9 enregistrements
donne environ 46,5 / 50,4. Une mesure au mètre permettrait de vérifier. La répartition
interne du torse, la largeur de hanches, le cou et les bras (sans tracker d'avant-bras)
sont peu ou pas observables.

## Reste à faire

- [ ] Essai réel : refaire la calibration de taille, puis trois AutoBone de suite.
- [ ] Donner ses mesures (sol → genou, genou → hanche) pour valider le partage.
- [ ] Piste : ajuster ensemble les derniers enregistrements plutôt qu'un seul (hors ligne, la
      cuisse ne varie alors que de ± 0,3 cm et ne dépend presque plus des valeurs de départ).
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
| `tracker/reducer.kt` : reset en attente conservé | Un paquet d'accélération seul effaçait le reset avant son application | `TrackerUpdateTest` |
| `rotation-refresh.kt` : position brute | Chaque recalibrage ajoutait une deuxième fois le décalage d'os à la position | `TrackerUpdateTest` |
| `neck.kt` : signe du quaternion | Tête et torse de signes opposés pliaient le cou du mauvais côté | `NeckPolarityTest` |
| `velocity.kt` | Vitesse angulaire fausse au changement de signe | `SkeletonStabilityTest` |
| `localizer.kt` : plafond de `deltaTime`, garde NaN | Téléportation après une pause, os de longueur nulle | `LocalizerTest` |
| `ik.kt`, `behaviours.kt`, `bodypart-ik-chains.kt` | Moins d'allocations par tick | `ConstraintTest`, `SkeletonStabilityTest` |
| `provisioning/module.kt` | Journalise l'erreur de provisioning | aucun (log seul) |
| Textes AutoBone en/fr | Demander les poses qui mesurent les jambes | aucun (texte) |
