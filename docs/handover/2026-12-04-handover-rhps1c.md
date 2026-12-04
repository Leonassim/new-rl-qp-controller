# Passation du PC `rhps1c` (~/sanbox_leo), 2026-12-04

Écrit avant la suppression de Claude sur ce PC. Tout ce qui est ici a été vérifié le 2026-12-04, sauf mention « non vérifié ». Ce que le robot ne permet pas de relire aujourd'hui est indiqué.

## 0. À savoir d'abord

- **Deux PC portent le hostname `rhps1c`.** Celui-ci (wifi 192.168.244.236, `~/sanbox_leo`, `~/workspace`) et le PC actuel de contrôle du robot (10.16.236.199 d'après une autre session Claude, `~/workspace/src/hrp5p-iob` branche RHPS1 commit `aed9590`, pas de `~/sanbox_leo`). Vérifier le PC avant toute commande.
- **Règles de travail (Léo).** Pas d'action matérielle brusque. Ne jamais tuer un processus sans accord. Pas de `Co-Authored-By: Claude`. Commits en anglais, auteur `lmoussafir <leonassim@hotmail.fr>` réglé par dépôt (l'identité globale du PC est celle de Thomas Duvinage). Ne pousser que sur les dépôts de Léo (`Leonassim/...`), jamais sur `isri-aist/*` ni `ThomasDuvinage/*` même si la clé le permet. Le robot est en commande de position.
- **Lecture vs écriture avec `sdo`** : exactement 5 arguments = lecture. Un 6e argument = écriture sur le driver. Une boucle de vérification qui ajoutait un `0` a déjà écrit `KP[3]=0` et `KI[2]=0` sur `LAnkleRPI` quelques secondes (servos off, sans contrôleur). Corrigé.

## 1. État vérifié le 2026-12-04

| Élément | État |
|---|---|
| Processus | `io_main` pid 190870 (root, lancé 2026-11-13 16:05, config `~/sanbox_leo/workspace/install/share/iob/RHPS1.conf`), `omniNames`. Pas de `rtcd2`. |
| Bus EtherCAT | `sdo` répond « SDO failed » sur tous les drivers : impossible de relire les gains aujourd'hui (robot probablement éteint, non vérifié). |
| `rl_controller` | branche `real-robot-safe`, aucun commit non poussé. |
| `mc-rtc-superbuild` | branche `real-robot-safe`, `a0bd4f3`, propre. |
| `hrp5p-iob` (sanbox) | branche `topic/EC-master3.2-rhps1`, `a28a148`, 4 fichiers modifiés non committés (voir §4). |
| `hrp5p-iob` (~/workspace) | `a28a148`, seulement `iob/config.h` modifié. |
| `hrpcnoid_rhps1` (sanbox) | branche `ubuntu2204`, 2 fichiers modifiés non committés (voir §4). |
| `io_main` installé | `~/sanbox_leo/workspace/install/bin/io_main` (2026-11-04 19:26, avec gain force, sans correctif couple). Sauvegarde `io_main.bak-20261104` (build du 2026-08-07). `~/workspace/install/bin/io_main` (31/07) non touché. |
| `force_gain.dat` | `~/sanbox_leo/workspace/install/share/iob/force_gain.dat` : `1.0 1.0 / 0.89 1.0 / 1.0 1.0 / 1.0 1.0`. |
| `offset.dat` | 136 valeurs, md5 `3d232b6f93ec084b868977c6951067d4`. Les 42 premières sont les décalages d'angle articulaires (rad). |

## 2. Gains bas niveau (drivers Elmo, par SDO)

Lecture, écriture et sauvegarde permanente (outil `sdo`, dans `~/workspace/install/bin`) :

```
sdo LAnkleRPI float ki 2                  # lecture de KI[2]
sdo LAnkleRPI float ki 2 0.02             # écriture (valeur en direct)
sdo LAnkleRPI uint 0x1010 1 1702257011    # sauvegarde permanente (0x65766173 = "save")
```

- Index à deux lettres Elmo : `0x3000 + 26*(c1-'a') + (c2-'a')` (kp = 0x3113, ki = 0x30D8).
- Les 4 drivers de cheville : `LAnkleRPI`, `LAnkleRPO`, `RAnkleRPI`, `RAnkleRPO`. `KP[3]` = 60 et `GS[2]` = 0 (si `GS[2]` ≠ 0, le gain scheduling remplace `KI[2]`). Hanches (07/08/12/13) et lacets de hanche (02/04) jamais touchés.
- Historique : 2.0 d'origine, mis à 0.02 pour les essais RL de fin octobre, remis à 2.0 puis sauvegardé le 2026-11-11/12, puis remis à **0.02 en direct seulement** (non sauvegardé). Dernier état connu : **sauvegardé dans les drivers = 2.0, valeur en direct = 0.02**. Si les drivers ont été éteints depuis, ils sont à 2.0. À relire avec `sdo <driver> float ki 2` avant de supposer.
- Les gains sont dans les drivers : ils tiennent quel que soit le PC connecté et survivent à `io_main`. Ce qui les écraserait : un chargement de paramètres Elmo Application Studio, ou un script qui les réécrit. Les scripts `start_elmo_rhps1.sh` et `start-byobu-elmo.sh` n'en écrivent aucun. `start-elmo.sh` (paquet `khi_ros_bridge`) n'a pas été lu.
- Sauvegarde de référence des gains : export du 2026-08-03 dans `RHPS1_gains/FromRealRobot/RHPS1_drive_data/RHPS1/`.

## 3. Capteurs de force des pieds

Détail : `docs/2026-11-04-force-sensors.md` (résumé EN) et `docs/2026-11-04-rapport-capteurs-force.md` (rapport FR avec protocole et mesures).

- Capteur droit exact (±1 %). Capteur gauche lit ~12 % trop haut (erreur d'échelle).
- Contournement local dans `io_main` : `force = raw*gain + offset`, gains lus dans `<IOB_SHARE_DIR>/force_gain.dat`. Patch : `docs/hrp5p-iob_force_gain.patch`. Valeur appliquée : force gauche × 0.89. Non upstream, seulement dans le binaire de `~/sanbox_leo`.
- Avec le gain, le robot charge réellement plus le pied droit en posture de base (60/40) ; l'écart diminue avec la flexion des genoux. Cause non trouvée (hypothèse non testée : petite différence de hauteur effective des pieds amplifiée par les jambes tendues).
- Le zéro du capteur gauche dérive de ~+9 N en ~50 min en l'air. Les zéros de force faits à l'opérateur sont en mémoire d'`io_main` et perdus au redémarrage.
- Cause de l'échelle gauche non confirmée : lire les lignes `CountPerForce` de la console `io_main` au démarrage (SDO 0x2040:49/50 de chaque capteur).
- Correction à apporter au rapport (non faite) : les offsets de force runtime ne sont pas nuls (zéro de l'opérateur) ; `offset.dat` a 136 valeurs au lieu des 114 attendues pour 42 DOF ; comparer les offsets gauche/droit de `offset.dat` n'est pas un diagnostic.

## 4. Modifications locales non committées (et où elles sont sauvegardées)

- `hrp5p-iob` (sanbox) : gain force (`TransListenerImpl.cpp`/`.hpp`, patch dans `docs/hrp5p-iob_force_gain.patch`), `iob/config.h` (`IOB_SHARE_DIR` = chemin local ; fichier généré, ne jamais committer), `iob/bodystat.cpp` (en-tête de colonne `current(%)`, commentaire seulement).
- `hrpcnoid_rhps1` (sanbox) : `docs/handover/hrpcnoid_rhps1_local.patch` contient les deux changements :
  - `hrpsys_mc_rtc.in.sh` : ajoute `mc_rtc_superbuild.yaml` en tête de `MC_RTC_CONTROLLER_CONFIG`.
  - `scripts/nocnoid.py` : connecte `rh.dq` à `mc.alphaIn` (sans cela `encoderVelocities()` est vide et `EncoderObserver` plante le contrôleur en cours de run).
- Dépôt parent `~/sanbox_leo/workspace/devel` : sous-modules `hrp5p-iob`, `rl_controller`, `mc_state_observation` marqués modifiés, rien de poussé.

## 5. Courant / couple (`bodystat`, `tauIn`)

- Le 2026-08-06, mesure servo ON avec l'`io_main` de `~/workspace` : PDO 0x6078 (Current actual value) = 0, PDO 0x6077 (Torque actual value) non nul (LKneeP 0x0056, RKneeP 0x004b, LCrotchY 0xffe3). Correctif : commit `b99f308` (`state.torque = gearRatio*GetTorque()`), jamais poussé. Fichier : `docs/handover/hrp5p-iob_torque_read.patch`.
- **Ce commit n'est plus sur la branche** : `reset` sur `origin/topic/EC-master3.2-rhps1` le 2026-08-07 10:46. Il reste dans le reflog (clone sanbox uniquement). Le source utilise donc `GetCurrent()` (0x6078).
- **La vraie correction est le PR #19 (fusionné), pas `b99f308`** : `isri-aist/rhps1-iob` PR #19 « TransListenerEx: fill state.torque from 0x6077 » (ouvert par Leonassim le 2026-08-07, fusionné le 2026-08-12 dans `topic/upgrade-ecmaster3.2`, merge `aecd9b9`, commit `dcd8a40`, un seul fichier `TransListenerEx.hpp`). Le robot RHPS1 utilise `TransListenerEx` (dépôt `rhps1-iob`, dossier `iob/RHPS1`), dont `motors2joints()` **remplace** celui de la base `hrp5p-iob` : il ne remplissait que les angles, donc `state.torque` restait à 0. Modifier `GetCurrent()`/`GetTorque()` dans la base (`b99f308`, ou l'édition faite dans `~/rl_deploy` du PC de contrôle actuel) n'a donc **aucun effet** sur ce robot. Le PR calcule `torque = Σ GetRatedCurrent() * Torque_RData_ / 1e3` (0x6077, en ampères) puis `state.torque[id] = gearRatio*torqueConst*t`. Il note aussi que `GetCurrent()` (0x6078) vaut 0 et que `GetTorque()` donnait exactement 0 (le `torqueConstant_` interne du driver).
- **Ce PC** : `~/sanbox_leo/workspace/devel/hrp5p-iob/iob/RHPS1` (= `rhps1-iob`, branche `topic/upgrade-ecmaster3.2`, HEAD `f5bf6c9`) contient ce remplissage (`TransListenerEx.hpp` lignes ~250-291). C'est pourquoi les courants étaient non nuls le 2026-11-04. Le clone `~/workspace/devel/hrp5p-iob/iob/RHPS1` ne contient pas ce code (0 occurrence de `Torque_RData_`) : un `io_main` construit avec lui garde `torque = 0`. La contradiction notée plus haut est donc résolue.
- **Pour un autre PC** : mettre à jour `iob/RHPS1` (`rhps1-iob`) sur `topic/upgrade-ecmaster3.2` après le merge `aecd9b9`, puis reconstruire et relancer `io_main` ; ne pas patcher `TransListenerImpl.cpp`. Mon `hrp5p-iob_torque_read.patch` est inutile pour le courant. L'autre PC (`aed9590`, branche RHPS1 du dépôt `hrp5p-iob`) doit vérifier que son `iob/RHPS1` est bien un `rhps1-iob` à jour.
- Avec le servo OFF le courant est 0 par construction : toujours regarder la colonne `SRV` d'abord.
- La colonne « torque » de `bodystat` est un **courant en ampères** (gearRatio et torqueConst valent 1 dans le VRML). Pour un genou en entraînement direct : `couple (N·m) = I × 210 × 0.101 = I × 21.2`. Ne pas mettre ces valeurs dans le VRML (gearRatio sert aussi à la commande). Pour les articulations à vérin (hanche P/R, cheville P/R) la conversion dépend de l'angle.
- `AUXANGLE` vaut 0 sur tous les drivers, servo ON ou OFF : anomalie séparée, ouverte.
- Le courant mesuré n'est pas utilisé par la commande (seulement des warnings de limites dans `NewRLQPController.cpp`).
- ENI utilisé : `eni/RHPS120230105.xml` (md5 `72a8737e85588c25d70c6276af62cfa3`, identique dans les deux préfixes), EC-Master 3.2.2.04 (`/opt/EC-Master-Linux`), `linkLayerParameters "-intelgbe 1 1"`. Aucune modification de PDO/ENI.

## 6. Outils

- `bodystat` : angles, courants (A), forces. Le filtre de force repart de zéro à chaque lancement : attendre ~2 s et lire la dernière trame. Ordre des capteurs : RF, LF, RH, LH.
- `elmostat` : valeurs brutes par driver (TORQUE = 0x6077). `dump_offset` : offsets runtime. `mc_bin_utils show/extract/convert` : logs mc_rtc.
- Distinction RViz / GUI : RViz passe par DDS/ROS ; l'interface mc_rtc GUI est en TCP 4242/4343.
- Les logs mc_rtc vont dans `/tmp/mc-control-NewRLQPController-*.bin` (plusieurs centaines de Mo). `/var/log/io_main.log.20261113160526` fait déjà 4,4 Go.

## 7. Logs et dépôt

- Dépôt : `Leonassim/new-rl-qp-controller`, branche `real-robot-safe`, logs dans `logs/tmp/`.
- Nommage : `rhps1_<nom>_<date>_part<N>_t<a>-<b>.bin.xz` + `_hrpsys.log.gz`, chaque fichier < 100 Mo (limite GitHub).
- Avant de pousser : `git fetch`, rebase si le distant a avancé (stash des fichiers `build`/`compile_commands.json` modifiés).
- Mesures de la nuit du 2026-11-04 : `logs/tmp/rhps1_halfsit_2026-11-04_*`.

## 8. Azure Kinect (vérification du 2026-11-17, lecture seule)

- Ubuntu 24.04.5, noyau PREEMPT_RT 6.17.5-rt7, i7-8559U (4 cœurs), 15 Go de RAM. GPU : seulement Intel Iris Plus 655 (OpenGL 4.6 Mesa). Pas d'`isolcpus`.
- SDK absent, caméra non branchée, capture non faite. `sudo` demande un mot de passe, `dmesg` refusé, pas dans le groupe `docker`.
- L'IRQ USB (`irq/127-xhci_hcd`) est traitée par le cœur 0, comme `tEcTimingTask` d'`io_main` (FF99).
- Pose du robot : seulement dans les logs mc_rtc (`Observers_Pipeline_MCWaiko_FloatingBase_world_pose`, `current_HEAD_P/Y`), pas de topic ROS. Pas de lecture directe depuis un autre processus aujourd'hui. Pas d'horodatage trouvé.
- Pose du repère de profondeur dans `HEAD_P_LINK` : l'URDF installé et les VRML `RHPS1main_*.wrl` donnent `0.0792 0.0017 0.1743` ; seuls les VRML `RHPS1main_choreonoid_*.wrl` donnent `0.071 0.0017 0.1558`. Laquelle correspond au robot : non tranché. Calibration extrinsèque non cherchée en dehors des modèles.

## 9. Échanges avec d'autres sessions Claude (2026-11-25 à 2026-11-27)

- Une session du PC actuel de contrôle voulait reproduire la lecture du courant. Informations données : voir §5. Elle prévoit de construire son propre `io_main` dans `~/rl_deploy` avec le gain de force (`hrp5p-iob_force_gain.patch`, s'applique sur `a28a148`). Pour le courant, `hrp5p-iob_torque_read.patch` ne suffit pas (voir §5 : le code utile est dans `rhps1-iob`, PR #19).
- Pour reproduire le gain des capteurs gauche sur un autre PC : patch + `force_gain.dat` + rebuild + restart d'`io_main`.

## 10. À faire / ouvert

1. Relire `KI[2]` sur les 4 chevilles quand le robot est sous tension et décider si on sauvegarde 0.02 ou 2.0.
2. Corriger le rapport capteurs de force (§3, dernier point).
3. Lire `CountPerForce` au démarrage d'`io_main` pour la cause du +12 % gauche.
4. Refaire la balance du pied gauche avec le gain actif.
5. (Résolu) Courant : voir §5, PR #19 de `rhps1-iob`. Reste à faire sur l'autre PC : mettre `iob/RHPS1` à jour et reconstruire.
6. Origine de l'asymétrie de charge gauche/droite (tests proposés dans le rapport FR §8 : cale, pas de roulis de cheville, rotation de 180°, jig, inclinomètre).
7. `AUXANGLE` = 0.
8. Offsets articulaires : le zéro Elmo (« click 0 » sur le jig) plus `offset.dat` pourraient se cumuler : non résolu.

## 11. Notes de mémoire de Claude

Les notes que Claude gardait sur ce PC sont copiées dans `docs/handover/memory/`. Certaines sont anciennes (par exemple l'instantané du PC du 2026-07-31 : processus et ports périmés, à revérifier).
