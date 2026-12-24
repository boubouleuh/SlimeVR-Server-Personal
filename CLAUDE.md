# SlimeVR Server — fork personnel

Lire avant de modifier : [`ARCHITECTURE.md`](ARCHITECTURE.md) (règles du fork),
[`server/README.md`](server/README.md) (structure du serveur), [`PLAN.md`](PLAN.md)
(travail en cours et divergences avec l'upstream).

## Commandes

- Tests du serveur : `./gradlew :server:core:jvmTest`
- Format : `./gradlew spotlessApply`
- Lancer le serveur : configuration IDEA « SlimeVR Desktop » (traces activées)
- Rejouer des enregistrements AutoBone :
  `./gradlew :server:core:jvmTest --tests '*AutoBoneReplayTest' -Pautobone.replayDir=<dossier>`

## Données locales

Configuration, logs et traces : `%APPDATA%/dev.slimevr.SlimeVR` (installation) et
`server/desktop/config` (IDE).
