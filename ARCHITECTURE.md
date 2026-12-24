# Architecture du fork

Ce document complète [`server/README.md`](server/README.md) (contextes, reducers,
behaviours, modules), qui reste la référence pour la structure générale. Il fixe les
règles propres à ce fork. Toute modification doit les respecter.

## 1. Couches

| Couche | Rôle | Interdit |
|---|---|---|
| `autobone/` (fit) | Calcul pur : enregistrement → résultat | RPC, config, fichiers, logs |
| `AutoBoneRecorder` | Capture les entrées du squelette | Calcul du fit |
| `AutoBoneRecordingFile` | Sérialise un enregistrement | Toute autre logique |
| `solarxr/rpc/autobone.kt` | Orchestre : enregistrer, lancer, appliquer, journaliser | Maths du fit |

## 2. Pipeline du squelette

Ordre des processeurs d'entrée, défini dans `skeleton/module.kt` :

`Filtering → HeadRoot → HeadPositionFallback → Fallback → Spine → DirectLink → Arms → Neck → …`

(La liste exacte est dans le code ; l'ordre n'est pas interchangeable.)

- Seuls deux processeurs corrigent la position racine : `HeadRoot` annule l'arc que le
  casque décrit autour du cou, `Neck` annule le déplacement dû à la flexion estimée du
  cou. Toute nouvelle correction de la racine doit être documentée ici.
- AutoBone enregistre la racine **avant** toute correction qui dépend des proportions.

## 3. Mesuré contre imputé

Une rotation avec `isRotationActive = false` est une estimation (fallback, spine,
identité). Elle peut animer l'avatar, mais n'est jamais une mesure pour AutoBone.

## 4. Repères et grandeurs

- Axes : +X droite, +Y haut, +Z arrière. Longueurs en mètres.
- `userHeight` : hauteur des yeux (HMD) debout, donnée par la calibration de taille.
- Hauteur du squelette : somme cou + torse + bassin + cuisse + tibia
  (`Map<SkeletonBone, Float>.height()`).
- Tibia (`LOWER_LEG`) : du genou **au sol**, cheville comprise. Il est donc à peu près
  égal à la somme tibia anatomique + cheville, plus long que la cuisse en proportion.
- Sol du squelette : hauteur tête moins hauteur du squelette au moment du reset. Ce
  n'est **pas** une mesure indépendante des proportions.

## 5. AutoBone

1. Le sol est une inconnue du fit, pas une donnée.
2. Le total des os du corps est ancré à `userHeight`.
3. Un résultat est cohérent : il est appliqué en entier, ou refusé avec une raison.
   Aucun mélange entre anciennes et nouvelles longueurs.
4. AutoBone ne réécrit pas `userHeight`.
5. Tout résultat est accompagné de diagnostics (os contraints, incertitude, poses).
6. Une jambe dont les trackers sont perdus ne contribue pas.

## 6. Écart avec l'upstream

Dépôt de référence : `SlimeVR/SlimeVR-Server`, branche `server-rewrite`.
Chaque divergence a une raison et un test. Sans les deux, on prend le code upstream.
La liste est tenue dans [`PLAN.md`](PLAN.md).

## 7. Tests

- Tout correctif a un test qui échouait avant lui.
- Les tests AutoBone utilisent des squelettes synthétiques à vérité connue.
- Les enregistrements personnels ne sont jamais commités. Le banc de replay les lit
  depuis un dossier externe.

## 8. Diagnostics

Traces désactivées par défaut (`--tracking-trace` pour les activer). Désactivées, elles
ne coûtent rien dans la boucle du squelette.
