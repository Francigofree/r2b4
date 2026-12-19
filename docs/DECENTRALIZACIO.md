# Decentralizálás: aktív állapot és kilépés

2026-12-19. Authority: [robotalkotmány](../ROBOT_ALKOTMANY.md).
A forrásállapot és a validáció külön bizonyíték. A korábbi, elfogadott
120 s-os RPP golden mozgásreferencia megmarad; nem fogadja el automatikusan
az új architektúrát.

## Aktív adatút

Az aktív konfiguráció Pico hajtást, `robot_localization` lokális becslőt,
SLAM Toolbox globális posteriort és natív Nav2/Following controllert használ.
A [resident kompozíció](../v3/composition/native_control.py) full-Nav2 ága a
[Motion Core-t](../r2b4_motion/core.py) építi. Ezen az ágon nincs L4-hívás,
`ShadowWorldModel`, helyi trajectory rollout vagy második FP-controller.
A régi V3 konfigurációs/futtató burkolat még megmaradt.

| Felelősség | Aktív owner és határ |
| --- | --- |
| Motorengedély | Canonical CommandGateway → Motion Core → egyetlen FinalSafetyGate → Pico final port |
| Kerékszervó | Pico helyi FF/PI/PWM, eredeti abszolút lease, epoch/config/integrity ellenőrzés |
| Kerék/IMU/LiDAR és lokális becslő | Önálló [native producer](../r2b4_hardware/peripheral_owner.py); a Core csak bounded, immutable snapshotot olvas |
| Becslő → deskew/SLAM | Eredeti becslési idő és producer-generáció, közvetlenül a producerből, control-tick feedback nélkül |
| Nav2 / Room Cruise | Meglévő külön ROS stack; Smac2D/RPP/frontier/coverage/recovery |
| FP / FACE / személyfúzió | Külön Following owner, kamera + LiDAR + atomikus eredeti odometria; FACE csak forgást kérhet |
| Kamera / képek / detektor | [r2b4_perception](../r2b4_perception/vision_owner.py), saját igényalapú életciklus, V3-import nélkül |
| Személyazonosság | Megosztott tracker-session, eredeti mérési idő, vision/odom epoch; STOP a mozgást vonja vissza, más fogyasztó igényét nem |
| SDK / skill | Önálló async SDK/worker; a host adapterben még vannak V3-kompatibilitási függőségek |
| Capture | Passzív 5 Hz-es [flight recorder](FLIGHT_RECORDER_P0.md), eredeti lezárt Core input + előállapot + összehasonlítandó döntés |

A native producerhez a mozgási kliens és egy álló személyészlelési kliens
külön igényt tarthat. A mozgási kliens eltűnése visszavonja a pending
motorengedélyt. Más fogyasztó mellett nem zárja be a mérést vagy a becslőt.
Az egyes fizikai driverek recoveryje továbbra is a meglévő adaptereké;
a közös producer nem négy új, külön felügyelőszolgáltatás.

A Core megőrzi a command/session és az eredeti Nav2/target lejárati korlátokat,
a lokalizációs admissiont, a fizikai limiteket és az egyetlen végső safety write-ot.
A részletes határ és a még szükséges szűkítés: [Motion Core](MOTION_CORE.md).

## Bizonyíték és korlát

A kamera korábbi, tényleges natív hardveres próbája tiltott minden V3-importot:
20 eredeti detektor-eredmény, 90,5 ms medián és 117,8 ms maximális eredménykor;
SDK JPEG és fogyasztóelengedés után kamera OFF. Ez nem személyfelismerési
recall-mérés. Részletek: [perception](PERCEPTION_AND_VOICE.md).

Az új Core cold-import/kezdeti checkpoint/restore V3-import nélkül tesztelt.
A célzott Core/Nav2 suite ellenőrzi a világmodell hiányát, az eredeti target-
és command-lifetime korlátokat, a safety STOP-ot és a determinisztikus replayt.
A mintavett MCAP-replay minden megőrzött döntést a saját eredeti előállapotából
számol újra; nem rekonstruálja a köztes 50 Hz-es futást vagy a külső ROS-t.
A producer életciklus- és adatfolyamtesztjei hardvermentesek. Az új topológia
motormentes élő indulása továbbra is külön ellenőrzés; az aktuális ROS/Pico és
SDK-scenario eredmények alább szerepelnek.

Az előző élő FP-futásokon a robot követett, de sokszor megállt. A 20 s-os
próba tizenegy holdja target-measurement lejárat volt, nem sensor-hold.
A detektor előfeldolgozása, a képvárakozási sor, a fúzió és a natív TF-hiba
utáni bounded recovery javult; az új kombináció mozgásminősége még nincs
fizikailag elfogadva. Az eredeti MCAP-ek és részletek a
[Following jelentésben](analysis/20261216_following_server.md) maradnak.

## R0–R5 lezárási sorrend

Az elfogadott munka sorrendje a [2026-12-19-i értékelés](analysis/20261219_decentralizacio_szakmai_ertekeles.md)
R0–R5 javaslata. A korábbi mozgásminőség-/60 s-os golden-kapu és a már teljesült
resolver-leválasztás nem új előfeltétel. A szükséges felelősség, függőség,
megszakíthatóság és funkcionális előrehaladás az elfogadási scope.

| Slice | Mostani eredmény / nyitott feltétel |
| --- | --- |
| Dokumentumkivezetés | A réteg-, async- és DEVELOPMENT-dokumentum törölve; tartós garanciáik a robotalkotmányban, hivatkozások átvezetve. |
| R0 | Mentett `system_validation` + hét önálló részskill; közös invokáció, kicsi strukturált eredmény, explicit hiány. A még nem végrehajtott kötelező eset INCONCLUSIVE. |
| R1 | Passzív journal-writer; terminal/poll/report nem vár tartósításra. Resident resource-release külön a capture finalizálásától, ellenőrzött supervisor-demand release után. Blokkolt writer mellett cleanup és következő skill tesztelt. |
| R2 | Önálló `robot.measurements()` szenzor/lokális-pose SDK, saját demanddel és eredeti lineage-dzsel. Navigation/following fixture és izoláció rendezve. Simulator a szükséges SDK/validációs belépőket támogatja; nem támogatott hardveres eset nem kap live fallbacket. |
| R3 | Aktív dokumentum- és source-manifest hivatkozások rendezve. DIAG lokalizációhoz L1–L3 kötelező, legacy L4 opcionális; világmodell-adatot nem szintetizálunk. Történeti replayhez használt alias/legacy kód megmarad; nem azonosítottunk szükséges általános kódtörlést. |
| R4 | Hat kiválasztott ROS/Pico/SDK-scenario funkcionális PASS, 449 független Core-minta replay MATCH ugyanazon forráslenyomaton. Native producer lifecycle külön SDK/socket integrációval tesztelt. Teljes hibamátrix és összetett transition még nincs elfogadva. |
| R5 | Motormentes élő readiness/consumer-release és a külön engedélyezett rövid mozgáspróbák még nem elfogadottak. Fizikai mozgásengedély ebben a feladatban nincs. |

A System Validation jelenlegi első változata **nem teljes rendszerelfogadás**.
A drive/STOP/cancel/ownerhalál/lease, stale/identity, capture OFF/overflow/crash és
perception consumer-isolation célzott tesztjei külön szoftveres evidence-ek;
nem pótolják az önálló részskillek még hiányzó integrációját vagy a live eseteket.
A safety-, funkció-, artifact- és replay-verdict külön marad.

A mintavételen kívüli production FAULT eredeti előállapota továbbra is hiányozhat
az 5 Hz-es capture-ből. Ilyen futás teljes replayjét nem követeljük és nem állítjuk
MATCH-nek; szükség esetén külön célzott capture-scope kell. Támogatott történeti
olvasót vagy hibarögzítést emiatt nem távolítunk el.

## Friss ellenőrzés, 2026-12-19

- `./r test`: **24 PASS**; `./r test release`: **34 PASS**.
- SDK/producer, időzített behavior, blokkolt writer/state-storage és
  resource-release célzott ellenőrzés: **90 PASS**. A motormentes skill-/recorded
  observer integráció külön **28 PASS**; a natív Pico/plant kilenc célzott
  lease/időzítés/dropout esete **9 PASS** (natív/natív offline becslőfixture,
  nem a ROS-stack helyettesítője).
- Az aktuális forráson RC, navigáció, FP, FACE, takarásos FP és TF-megszakítás:
  az adott funkcionális scope **PASS**, final STOP és virtuális body settling
  teljesült. A hat MCAP kért capture-scope-jának integritása ellenőrzött;
  **449 sampled Core-döntés MATCH**, köztes tick vagy külső ROS-újrafuttatás nélkül.
- Mind a hat scenario azonos aktuális source-lenyomathoz kötött. Az eredeti
  MCAP-ek, configok, invocationök, replay-scope-ok és tesztlogok a
  [tömör iterációs eredményből](../tmp/decentralizacio_20261219_f7n4k0ae/summary.json)
  érhetők el. Ez a kiválasztott funkcionális scope elfogadása; a koordinátor
  teljes rendszerszintű verdictje továbbra is **INCONCLUSIVE**.

Fizikai robotmozgás és motormentes hardver-readiness próba ebben az iterációban
nem indult. A következő fejlesztési szelet a drive/perception/lifecycle részskillek
hiányzó integrációja, az összetett transition és a kötelező hibaeset-mátrix
lezárása; utána következhet R5 motormentes, majd külön engedélyezett mozgásos elfogadása.
