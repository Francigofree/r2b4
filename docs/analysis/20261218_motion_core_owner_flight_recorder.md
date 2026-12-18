# Motion Core, önálló mérési adatút és 5 Hz-es döntés-replay

2026-12-18. Fejlesztési iteráció, nem teljes decentralizációs lezárás vagy
élő mozgásminőségi elfogadás. Aktív állapot: [decentralizáció](../DECENTRALIZACIO.md).

## Production változás

A full-Nav2 [kompozíció](../../v3/composition/native_control.py) a
[`r2b4_motion.core.MotionCore`](../../r2b4_motion/core.py) osztályt építi.
Nincs L4-hívás, üres világmodell vagy legacy rollout a production tickben.
A canonical gateway, az eredeti Nav2/target lejárat, a fizikai rampa,
a final safety és a Pico saját lease/kerékszervó authorityja megmarad.
A régi importhelyeken azonos típusokra/modulokra mutató átvezetés maradt;
ezeket nem tekintjük eltávolított legacy kódnak.

A [native producer](../../r2b4_hardware/peripheral_owner.py) saját folyamatban
folyamatosan táplálja a kerék/IMU → külső EKF → eredeti lokális odometria →
deskew/SLAM adatútját. A LiDAR-owner saját meglévő SLAM szolgáltatásigényt
tart, ezért a mérési/személyészlelési klienshez nem kell előbb Core-t indítani.
A Core csak kompakt, eredeti időt tartó snapshotot kap; pontfelhő nem kerül
vissza a kritikus interpreterbe. Az eredeti producer-epochot Core restart
nem változtatja meg. Control-időrés megszünteti a mozgási folytonosságot.

A [kliens](../../r2b4_hardware/peripheral_client.py) STOP revokációját és
nem blokkoló final-küldését közös rövid commit-rendezés védi. A JSON-encoding
kívül marad. A versenyhelyzet regressziója valódi Unix socketen bizonyítja,
hogy STOP visszatérése után régi pending pozitív üzenet nem küldhető ki.
A tényleges resident kompozíció a három távoli szenzort és a final portot
ugyanahhoz az egyetlen motion-klienshez köti.

FACE, keresés, tanítás és kötött FP a megosztott külső tracker saját
vision/odometria-epochját használja. A motion STOP nem zárja be más fogyasztó
személykövetési igényét. A FACE policy csak forgást javasolhat; az eredeti
target/worker változás és az eredeti céladat lejárata visszavonja a mozgást.

## Automatizált bizonyíték

- Normál kapu: 24 PASS. Közös release a frozen source-on: 34 PASS;
  a későbbi natív SLAM-demand/source-binding változás után ismét 34 PASS
  (`tmp/motion_core_20261218/release_after_live.log`).
- Core/Nav2 célzott suite: 58 PASS; cold V3-importtiltás, kezdeti
  checkpoint/restore, FACE target/worker/expiry/translation-fence és fizikai
  odometria-epoch regresszió: 6 PASS.
- Megosztott személy-owner/public executive/teaching/atomic odometry:
  61 PASS, külön managed demand regresszió. Aktív FACE-konfigurációval
  együtt 11 PASS a person-owner suite.
- Producer életciklus, STOP-race, startup-failure cleanup és tényleges
  resident composition: 10 PASS
  (`tmp/motion_core_20261218/native_resident_composition.log`).
- Új sampled replay és capture regression: 28 PASS, további 9 és 5 célzott
  ellenőrzés. A tényleges capture-process IPC-n átment 5 eredeti döntésminta
  MCAP-je: `tmp/flight_recorder_20261218/sample_replay_a/`, integrity PASS,
  replay MATCH, verification PASS.

A tesztcsoportok részben fedik egymást; a számok nem összeadandók.

## Natív ROS/Pico-szimuláció, 5 Hz-es capture

Mindegyik futás izolált ROS domainen, virtuális fizikai szenzorokkal és a
firmware közös C-magjával futott; nincs fizikai motor-output.
A valódi Nav2/Following/SLAM/EKF algoritmusok maradtak a production ownerekben.

| Eset | Becsült út | Legkisebb személytáv / clearance | Leghosszabb állás | Replay |
| --- | ---: | ---: | ---: | --- |
| FP, 12 s | 1,476 m | személy 1,300 m | 0,86 s | 82 minta MATCH |
| FP, 1 s takarás | 1,406 m | személy 1,312 m | 1,46 s | 80 minta MATCH |
| FP, 350 ms SLAM/TF pause | 1,468 m | személy 1,311 m | 0,72 s | 80 minta MATCH |
| Mentett RC skill, 12 s kérés | 4,014 m | clearance 0,656 m | 4,88 s | 108 minta MATCH |
| FACE, mozgó ember | 0,00047 m plant-drift | nulla kért transzláció | nem RC/FP metrika | 58 minta MATCH |

A TF-pause pontosan egy sensor-holdot és egy friss evidence utáni resume-ot
eredményezett, a véges budget nem merült ki. A normál/takarásos/TF-es FP
megőrzött ACTIVE javaslatai egyetlen eredeti target ID-t és worker-epochot
hordoztak; az action-dispatch szám rendre 1/2/2. FACE végső szöghibája
0,0904 rad, a kért transzláció maximuma pontosan 0 m/s.
RC véglegesített `SUCCEEDED`, canonical STOP és megállt virtuális test.

Eredeti futáskönyvtárak:

- `tmp/core_fp_5hz_20261218_b/run/`
- `tmp/core_fp_5hz_occluded_20261218_c/run/`
- `tmp/core_fp_5hz_tf_20261218_d/run/`
- `tmp/core_rc_5hz_20261218_e/run/`
- `tmp/core_face_5hz_20261218_f/run/`

Az első négy azonos source hash-sel futott:
`e85997cf3a652eae7a83ad752e74dad8efdfff19e41457400d67a6169c31c984`.
Az eredeti MCAP és saját `source.json` az authority; összegzés:
`tmp/motion_core_20261218/joint_sim_summary.json`.
Ezek a minták saját közvetlen előállapotukból reprodukált Core-döntések.
Nem jelentenek teljes köztes 50 Hz-es replayt vagy ROS újrafuttatást.

## Álló fizikai mérés, Core nélkül

`tmp/motion_core_20261218/native_person_probe_result.json`:
20 s, 100 sor, 5 Hz, kizárólag read-only személy/perifériaigény.
Nem indult mozgási kliens vagy mozgásparancs. Mind a négy forrás 100/100
mintában OK, különböző eredeti sequence-szel. A MCU egy boot/session alatt
folyamatosan növekvő mérési időt adott, végig state=0, fault=0.

| Eredeti mérés kora a kliensnél | Medián | Maximum |
| --- | ---: | ---: |
| Kerék | 24,8 ms | 50,5 ms |
| IMU | 23,8 ms | 44,4 ms |
| LiDAR health/scan | 122,8 ms | 144,9 ms |
| Lokális odometria, legöregebb eredeti forrásidejével | 55,3 ms | 83,5 ms |

A person state 55 sorban tartalmazott tracket, forráshiba nélkül. Ez nem
55%-os recall: nincs hozzá hiteles jelenlét/pozíció ground truth. A kompakt
person-state protokoll nem ad camera-completion időt, ezért ebből a próbából
új kamera-latenciát nem állítunk. Az utolsó igény elengedése után a native
producer és a becslő leállt, a kamera OFF, consumers=0 lett. A vision service
idle folyamata megmaradhat.

## Még nem bizonyított

A végleges minimális Core nincs kész: a régi state-acceptance/history és
opcionális offline PWM ág még része a csomagnak; a resolver és host/CLI
burkolat V3-függőségei is megmaradtak. A régi L4/rollout és átvezető aliasok
teljes törlése további, forrással és replayjel együtt végzett átállás.

A 249 elemű estimator-history-val mért checkpoint 71,5 kB JSON;
checkpoint-készítés medián 32 µs, shallow projection 51,5 µs, feeder pickle
~2 ms, sidecar JSON ~11 ms. Ez szintetikus mérés, nem nulla megfigyelési
hatás bizonyítéka. A recorder bounded overflow esetén adatot veszít;
nem avatkozhat a recoverybe vagy a robot működésébe.

Ütemezett 5 Hz-es minták közötti kényszerített faultrekordhoz hiányozhat
az előállapot; ilyenkor `sample_replay_complete=false`, és teljes sampled
replay-teljességet sem állítunk. Az új architektúra 60 s-os RC élő elfogadása,
FP fizikai mozgásminősége és a capture/control együttes élő terhelése még kapu.
