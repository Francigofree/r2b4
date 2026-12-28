# Decentralizálás: megőrzött állapot, felfüggesztett fejlesztés

**A korábbi program felfüggesztve; prioritás frissítve 2026-12-28.** A következő
terv a [HOME / `home_life`](HOME_KEPESSEGEK.md); a [GOLDEN lezárt alap](AGENTIKUS_KEPESSEGEK.md),
az RC/FP elfogadott funkcionális alapállapot. Az alábbi 2026-12-19/20-i állapot, eredmény
és hiány megmarad korabeli scope-jában. Az R0–R5 lista nem következő feladat és
nem automatikus HOME-kapu. Érintett része csak konkrét HOME-funkció vagy bizonyított működési/
biztonsági probléma miatt nyitható újra. Ez nem írja át a régi futások verdictjét.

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

## Korábbi R0–R5 lezárási sorrend — felfüggesztve

A korábbi munka sorrendje a [2026-12-19-i értékelés](analysis/20261219_decentralizacio_szakmai_ertekeles.md)
R0–R5 javaslatát követte. A korábbi mozgásminőség-/60 s-os golden-kapu és a már teljesült
resolver-leválasztás nem új előfeltétel. A szükséges felelősség, függőség,
megszakíthatóság és funkcionális előrehaladás az elfogadási scope.

| Slice | Mostani eredmény / nyitott feltétel |
| --- | --- |
| Dokumentumkivezetés | A réteg-, async- és DEVELOPMENT-dokumentum törölve; tartós garanciáik a robotalkotmányban, hivatkozások átvezetve. |
| R0 | Mentett `system_validation` + hét önálló részskill; közös invokáció, kicsi strukturált eredmény, explicit hiány. A perception és lifecycle már tényleges observer-/measurement-izolációt vizsgál. A még nem végrehajtott kötelező eset INCONCLUSIVE. |
| R1 | Passzív journal-writer; terminal/poll/report nem vár tartósításra. Resident resource-release külön a capture finalizálásától, ellenőrzött supervisor-demand release után. Blokkolt writer mellett cleanup és következő skill tesztelt. |
| R2 | Önálló `robot.measurements()` szenzor/lokális-pose SDK, saját demanddel és eredeti lineage-dzsel. Navigation/following fixture és izoláció rendezve. Simulator a szükséges SDK/validációs belépőket támogatja; nem támogatott hardveres eset nem kap live fallbacket. |
| R3 | Aktív dokumentum- és source-manifest hivatkozások rendezve. DIAG lokalizációhoz L1–L3 kötelező, legacy L4 opcionális; világmodell-adatot nem szintetizálunk. Történeti replayhez használt alias/legacy kód megmarad; nem azonosítottunk szükséges általános kódtörlést. |
| R4 | Hat korábbi ROS/Pico/SDK-scenario mellett az egy invokációs FACE → FP → RC váltás külön aktuális forráson tesztelt, megmaradó observerrel és fázisonként canonical STOP-pal. Native producer lifecycle külön SDK/socket integrációval tesztelt. A teljes hibamátrix még nyitott. |
| R5 | A beküldött két 60 s-os élő RC végrehajtása igazolt; az FP megszakadt, motorengedély nem látható. Önálló motormentes readiness/consumer-release és a teljes live elfogadás még nincs igazolva. Új fizikai mozgásengedély nincs. |

A System Validation jelenlegi első változata **nem teljes rendszerelfogadás**.
A drive/STOP/cancel/ownerhalál/lease, stale/identity, capture OFF/overflow/crash és
perception consumer-isolation célzott tesztjei külön szoftveres evidence-ek;
nem pótolják a drive/safety részskill még hiányzó integrációját, a teljes
hibamátrixot vagy a hiányzó live eseteket.
A safety-, funkció-, artifact- és replay-verdict külön marad.

A mintavételen kívüli production FAULT eredeti előállapota továbbra is hiányozhat
az 5 Hz-es capture-ből. Ilyen futás teljes replayjét nem követeljük és nem állítjuk
MATCH-nek; szükség esetén külön célzott capture-scope kell. Támogatott történeti
olvasót vagy hibarögzítést emiatt nem távolítunk el.

## Friss ellenőrzés, 2026-12-19

Az alábbi eredmények korabeli állítások. A hivatkozott `tmp/` összesítők a
2026-12-26-i checkoutban nem érhetők el; a megőrzött útvonal provenance,
nem újraellenőrzött evidence vagy GOLDEN PASS.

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
  `tmp/decentralizacio_20261219_f7n4k0ae/summary.json` összesítőben szerepeltek.
  Ez a kiválasztott funkcionális scope korabeli elfogadása; a koordinátor
  teljes rendszerszintű verdictje továbbra is **INCONCLUSIVE**.

Az előző fejlesztési iteráció nem indított fizikai robotmozgást vagy motormentes
hardver-readiness próbát. A folytatás az alábbi beküldött élő artifactokat
elemzi; új fizikai mozgást ez sem indít.

## Folytatás: perception, lifecycle és összetett skill

Az observer SDK-státusza az eredeti detektor- és frame-sequence-et, a mérési
és completion-időt, az owner-generációt és a geometria állapotát közli.
Az adat FRESH/STALE/NO_DATA/FAILED minősítése külön áll az observer READY
életciklusától. A `validate_perception` üres, friss detektorméréssel is
ellenőrzi a forrás előrehaladását és a másik observer fennmaradását saját
close után. A `validate_lifecycle` két mérési fogyasztóval ellenőrzi a saját
release-t és az újracsatlakozás producer-/odom-generációs folytonosságát.
Valódi SDK/socket/worker tesztben blokkolt journal és overflow mellett is
lefut a cleanup és a következő skill; a rögzítési hiány explicit marad.

A `composed` ROS/Pico-szimuláció egy invokációból FACE, FP és RC fázist futtat.
Minden fázis után a STOP visszatérésénél későbbi, STOP missionű és nulla
kimenetű Core-minta kell. A független observer ugyanabban a generációban
folytatja az eredeti frame-ek fogadását. A szimulátor virtuális vision-socketje
nem indíthat fizikai ownert, ha a virtuális szolgáltatás hiányzik.
A végleges forráson ez a funkcionális scope **PASS**, final STOP és virtuális
megállás teljesült; a kért capture-scope teljes, **127 Core-minta MATCH**.
Forrás/config/invokáció és eredeti MCAP korabeli összesítője:
`tmp/decentralizacio_live_h43yg8h1/cmp4/run/result.json`.
Ellenőrzés: `./r test` **24 PASS**, `./r test release` **34 PASS**, a kapcsolódó
célzott ellenőrzések **75 PASS**. A forráslenyomat és a logok az
`tmp/decentralizacio_live_h43yg8h1/summary.json` iterációs összesítésben szerepeltek.

A három beküldött élő MCAP kért 5 Hz-es capture-scope-ja teljes; **921 független
Core-minta MATCH** a jelenlegi Core implementációval. A `212329` és `230252`
RC skill elérte a kért 60 s-ot, a megőrzött utolsó safety-kimenetük nulla.
A `212901` FP operátori megszakítással zárult, és a mintákban nem volt ALLOW;
ez nem sikeres követési elfogadás. Localization holdok, stale guidance
és elvesztett kötött target megfigyelhető; ezekből nem választunk önkényesen
egyetlen gyökérokot. A teljes eredeti source-lenyomat hiányzik; a mentett
RC-skill hash-e egyezik az aktuális fájléval. Az 5 Hz-es minták nem bizonyítanak
folytonos kimenetet, fizikai stop-latenciát vagy capture utáni resource-release-t.
Az eredeti MCAP-ekhez kötött korabeli élő összesítés:
`tmp/decentralizacio_live_h43yg8h1/live_summary.json`.

Nyitott: drive/safety részskill, kalibrált pixellekérés, célzott target-/epoch-
és observer-hibamátrix teljes részskill-integrációja; az R5 motormentes
consumer-release és a hiányzó, külön engedélyezendő live esetek. A teljes
System Validation ezért továbbra is **INCONCLUSIVE**.

## Megosztott objektum-perception és folytonos Following — 2026-12-20

A vision owner egy inference-ből általános, osztálycímkézett detekciókat ad.
Az önálló `ObjectPerception` demand/epoch/receive-ownere és `ObjectLocalizer`
külön kezeli a képi identitást és az eredeti idejű LiDAR-range-et.
A Following erre épülő mozgáskötés; a rövid range-hiány revokálja a guidance-ot,
miközben a natív FollowObject action megmaradhat. A natív controller végzi
a követési szabályozást és a célsimítást. Predikció és ismételt publikáció
nem fiatalít mérést. Hosszú ID-vesztés explicit FAILED, másik személyre nincs
automatikus átkötés. Az SDK observer más modellosztályokat is fogyaszthat.

A közös Nav2 transport végpontonként kezeli a producer-generáció sorrendjét;
FP → STOP → RC váltásban a Following későbbi generációja nem nyomhatja el
a navigation-owner friss javaslatait. A végleges FACE → FP → RC SDK/worker
ROS/Pico-szimuláció mindhárom phase-t, a független observer fennmaradását,
a canonical phase STOP-okat és a final megállást igazolta; 146 mintavett
Core-döntés MATCH. Rövid/hosszú target-vesztés és önálló RC külön modellezett
esetben ellenőrizve. Gate 24 PASS, release 34 PASS. Fizikai mozgás nem indult;
a teljes System Validation és az élő természetes követés elfogadása továbbra
is nyitott. Források, kutatás, eredeti fizikai capture és pontos scope:
[Follow Person elemzés](analysis/20261220_follow_person_capture.md).
