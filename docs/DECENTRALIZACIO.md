# Decentralizálás: aktív állapot és kilépés

2026-12-18. Authority: [robotalkotmány](../ROBOT_ALKOTMANY.md).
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
A producer életciklus- és adatfolyamtesztjei hardvermentesek; az új topológia
élő indulása és a teljes közös ROS-szimuláció külön ellenőrzés.

Az előző élő FP-futásokon a robot követett, de sokszor megállt. A 20 s-os
próba tizenegy holdja target-measurement lejárat volt, nem sensor-hold.
A detektor előfeldolgozása, a képvárakozási sor, a fúzió és a natív TF-hiba
utáni bounded recovery javult; az új kombináció mozgásminősége még nincs
fizikailag elfogadva. Az eredeti MCAP-ek és részletek a
[Following jelentésben](analysis/20261216_following_server.md) maradnak.

## Következő teljes iterációk

1. Az új owner/Core/replay együttes ROS/Pico-szimulációja: RC mentett skillel,
   FP, takarás, TF-interruption és eredeti identity megőrzése.
2. A Core további szűkítése: a régi state-acceptance/history és opcionális
   offline PWM ág kivitele a kritikus döntési interpreterből. A jelenlegi
   bounded checkpoint még tartalmazza ezek állapotát; nem tekintjük végleges
   minimális Core-nak.
3. A resolver, host/SDK adapterek és a maradék szolgáltatások V3-függőségeinek
   megszüntetése. A forrásból ténylegesen kiváltott legacy kompozíciók,
   L4/rollout és átvezető importok eltávolítása, a replay út átvezetésével együtt.
4. Új élő, 5 Hz-en rögzített 60 s-os RC futás és felhasználói elfogadás;
   FP stabilizáció és mozgásminőségi ellenőrzés, szükség szerinti rövidebb próbákkal.

Kilépés: V3-független SDK, skillek és alrendszerek; minimális Motion Core;
reprodukálható 5 Hz-es döntés-replay; elfogadott 60 s-os RC; megfelelő RC/FP
navigáció és mozgásminőség; kiváltott legacy törlése és naprakész dokumentáció.
Az új 60 s-os RC elfogadása még hiányzik. A történeti golden és a motormentes
szimuláció ezt nem helyettesíti. Capture-integrity hiba soha nem production
STOP-input; túlterheléskor a rögzítés veszít adatot.
