# ROS lokalizáció és padlós próbák — 2026-12-08

Az [aktív terv](../DECENTRALIZACIO.md) eredménylapja. A felhasználó a padlón,
biztonságban lévő roboton rövid élő mozgást és ismétlést engedélyezett.
Commit/push és firmware-safety lazítás nem része a változtatásnak.

## Production változás

Az aktív `layers.estimation.local_provider=robot_localization`. A resident
[hardver-runtime](../../v3_hardware_runtime.py) külön
[localization ownert](../../v3/adapters/robot_localization.py) indít. A
[multirate acquisition](../../v3_runtime.py) közvetlenül küld kompakt
kerék/IMU méréseket a [ROS bridge-nek](../../v3/robot_localization_bridge.py).
Az izolált Nav2-prefixben pinnelt `robot_localization` **3.8.3** fut;
[env](../../deploy/nav2-planner-environment.yml),
[aarch64 lock](../../deploy/nav2-planner-linux-aarch64.lock).

A [konfiguráció](../../conf/robot_localization.yaml) 2D, 50 Hz, kerék-vx és
vy=0, gyro-wz; nincs motor/control bemenet vagy EKF TF-publikáció. A Pico
alacsony sebességen nem kvalifikált velocity scalarja helyett a bridge az
ép kumulatív signed kerékutak MCU-időközéből képez átlag-vx-et, az intervallum
közepére időzítve, countkvantálási varianciával. Ez nem külön pose-integrátor.
Generációváltás terminális; nagyobb időrés után új count-anchor szükséges.

[L3](../../v3/layers/l3_state_estimation.py) külső módban nem predikál vagy
korrigál a natív lokális EKF-fel. Frame/generáció/eredeti idő/kovariancia
validációt, checkpointot, map–odom illesztést és minőségi kaput tart meg.
A ROS Odometry nem közöl pose–twist keresztkovarianciát vagy teljes
alignment/local joint kovarianciát; a map adapter konzervatív összegkorlátot
használ. A halmozódó XY-bizonytalanság megmarad globális/map
bizonytalanságnak; nem ronthatja önmagában az aktuális relatív mozgásminőséget.

A pose-history az eredeti becslési időt kapja, ismételt cache-idő nem új
referencia. A kimenet frissességét a korábbi kerék/IMU-idő korlátozza.
Processzhalál/stale mérés nem választ natív fallbacket vagy automatikus
újraindítást. A bridge a kiadott ROS bemenetekből és kimeneti stampből
származtat lineage-et; ez nem szenzoronkénti EKF-feldolgozási ACK.

## Shadow és szoftveres regresszió

Eredeti forrás:
[`v3_20261207_195725_12179_capture.mcap`](../../runtime/captures/v3_20261207_195725_12179_capture.mcap),
SHA256 `3afd033d7848b396273970ab5550100ba5a955d0c75d9e9917fb111f767c58fb`.
Az offline időeltolás csak memóriában történt, az eredeti mérési intervallumok
megőrzésével; az MCAP nem változott.

| Mérőszám | Shadow eredmény |
| --- | ---: |
| Eredeti tick / ROS snapshot | 792 / 730 |
| Eldobott bemeneti datagram | 0 |
| Natívhoz képest max XY- / yaw-eltérés | 0,002618 m / 0,000225 rad |
| Eredeti forráskor p99 / maximum | 72,184 / 76,853 ms |
| Bridge + EKF max RSS | 119 422 976 byte |
| Önálló shadow CPU | egy CPU-mag 17,06%-a |
| Egy bemenet elvétele után kiadható minta megszűnése | kb. 225 ms |

Ez kompatibilitás, nem fizikai ground truth vagy teljes runtime A–B.
Processz-terminate után nincs kiadható minta.
[Összesítés és szkript](../../tmp/localization_20261208/shadow_summary.json).

A végső recovery-változás előtti normál gate **24 PASS**, release **34 PASS**;
lokalizáció/Pico-mailbox/runtime/shutdown célzott ellenőrzés **68 PASS**;
teljes Nav2-integráció **30 PASS**. Naplók:
[`gate_recovery.log`](../../tmp/localization_20261208/gate_recovery.log),
[`release_recovery.log`](../../tmp/localization_20261208/release_recovery.log),
[`recovery_contracts_final.log`](../../tmp/localization_20261208/recovery_contracts_final.log),
[`nav2_boundary_final.log`](../../tmp/localization_20261208/nav2_boundary_final.log).
Korábbi párhuzamos spawn-regresszióban egyszer CONFIG timing fault 4 történt;
az önálló ismétlés sikeres volt. Ennek timing-flake oka nincs bizonyítva.

## Élő futások és talált hibák

Az alábbiak full 50 Hz eredeti capture-ök, canonical CLI/gateway/L12/Pico
úton. A parancs időablakába az indulás és ACK is beleszámít, ezért a kért
másodperc nem ugyanennyi fizikai mozgás.

| Eredeti MCAP | Eredmény |
| --- | --- |
| `v3_20261208_180159_4860_capture.mcap` | Motormentes readiness, friss kritikus szenzorok, lokális/heading/globális GOOD, nulla output; akkori forrással replay MATCH és verify PASS |
| `v3_20261208_180332_5435_capture.mcap` | Előremeneti kérés ACK előtt leállt; 264 tick mind STOP, nem nulla MCU-output 0; eredeti producerindulási ok nem bizonyított |
| `v3_20261208_180630_6122_capture.mcap` | `Pico final handoff busy`; MCU nem nulla output 0. A single-lock mailbox ütközését két bounded slot váltotta, paused-reader regresszióval |
| `v3_20261208_180958_6817_capture.mcap` | 0,08 m/s előre/hátra és balra fordulás ALLOW/STOP; később a halmozódó XY-variancia hibás lokális minőségkapuja miatt leálló deskew/SLAM adatút derült ki, ez javult |
| `v3_20261208_181328_7399_capture.mcap` | Terhelt 0,15 m/s előre/hátra; tolatás végén acquisition fault 3; fail-closed |
| `v3_20261208_182549_9490_capture.mcap` | Új felhasználói reset után sikeres tolatás, balfordulás közben ismét fault 3; cleanup STOP acknowledged=True |

A producerindulás robusztussági javítása megtartja a saját `Popen` handle-t:
átmenetileg hiányzó `/proc` azonosság esetén csak a még élő saját gyermekre vár,
az eredeti abszolút ACK-határidőn belül. Státuszt csak egyező identityvel fogad
el. 70 offline hidegindítás nem reprodukálta az eredeti hibát.

A hibás runtime shutdownját korábban blokkolta a pre-stop egészséges IDLE-ra
várása. Lifecycle stop/shutdown most nem vár erre, így a failed session és
capture szabályosan lezárható. A Pico-owner a tényleges acquisition latch
okával terminál, nem tart fenn korlátlan generikus feedbackhiányt.

### Első terhelt session

Forrás: `runtime/captures/v3_20261208_181328_7399_capture.mcap`, 9744 tick,
SHA256 `f8f5febcae3098f32e5d55bfe39e259730fcdd9751e78c7bda688454aee5c4b9`.
[Összesítés](../../tmp/localization_20261208/loaded_motion_summary.json).

| Mérőszám | Előre | Hátra |
| --- | ---: | ---: |
| Nem nulla MCU-output első–utolsó mintájának távolsága | 3,860 s | 3,379 s |
| Command-szakasz count Δ bal / jobb | 3472 / 3454 | −3089 / −3096 |
| Lokális x Δ a nem nulla mintatartományban | +0,5564 m | −0,4951 m |
| Középső intervallum countból mért keréksebessége | 0,1513 / 0,1471 m/s | −0,1556 / −0,1577 m/s |
| Ugyanott átlagos kerékcél | 0,1529 / 0,1471 m/s | −0,1469 / −0,1504 m/s |
| LiDAR-stale tiltó tick / köztes nulla MCU-minta | 2 / 6 | 2 / 6 |

A keréksebesség nem független chassis-sebesség. Ez nem hibamentes
sebességtartás-bizonyíték. A fault előtti utolsó ép feedback ACTIVE/fault0;
a pontos acquisition részok ebből a capture-ből nem állapítható meg.
Control p99/max 4,6/13,25 ms, tickperiódus p99/max 22,5/55,08 ms;
21 periódus >25 ms, 5 >40 ms. Teljes session forráskor p99 116,97 ms;
a maximum 255,83 ms a kiesési határt is tartalmazza.

A **1000–4250. tick** (39 tick checkpoint-warmuppal) natív replayje **MATCH**,
ismételt trace és checksum **PASS**:
[eredmény](../../tmp/localization_20261208/loaded_replay.json),
[verify](../../tmp/localization_20261208/loaded_replay_verify.json).
Ez az előre/hátra döntési és hibaátmenetet igazolja; nem teljes 9744 tickes
folyamatos replay vagy ROS/MCU/fizikai újrafuttatás.

### Felhasználói resetek és hiteles emberi mérés

Az első csatlakozásellenőrzés/reset utáni motormentes startup fault3-at adott.
A read-only HELLO/TIME_SYNC/STOP ellenőrzés új bootot és friss, nulla
kimenetű STOP-ACK-ot igazolt: boot `8634509774319956847`, utolsó érvényes
capture `9753031 µs`, count `25/0`, flags8/HEALTHY nélkül. A friss
output-commit ideje `220871052 µs`; a measurement már nem haladt.
TX: HELLO1, TIME_SYNC2, STOP1; CONFIG/CLEAR/ARM/GOAL nélkül.
[Eredeti válasz](../../tmp/localization_20261208/post_reset_readonly/application.json).
Ez nem bizonyít csatlakozási hibát vagy a kézi mozgatás okozati szerepét.

Újabb, csak Picót érintő felhasználói reset után a motormentes readiness és
a tolatás sikerült. Forrás:
`runtime/captures/v3_20261208_182549_9490_capture.mcap`, SHA256
`d85d10a664fd5cf56266025c82468a8f922595382ea127af666b4e059d8663a0`.
[Metrikák](../../tmp/localization_20261208/post_reset_v2_motion_summary.json).

A felhasználó **kb. 0,41 m tolatást és 10–15° balfordulást** közölt; ez
hiteles, közelítő emberi ground truth. A tolatásban nem volt köztes nulla
MCU-output. A nem nulla mintatartomány végén az odometria 0,4453 m, teljes
megállás után 0,4665 m (2551→2798. tick); a megállási utófutás nem hagyható ki
az összehasonlításból. A kb. 5,65 cm / 13,8% eltérés megőrzendő hangolási
adat, egyetlen közelítő mérésből nem írunk át countskálát. A fordulás utolsó
ép odometriai szakasza 0,2463 rad ≈14,1°, az emberi tartománnyal egyezik.
A fordulást fault3 szakította meg, ezért a kért szög/tartam teljesítése nem
igazolt.

[Emberi mérés](../../tmp/localization_20261208/human_measurement.json),
[eredeti végpontok](../../tmp/localization_20261208/human_comparison_endpoints.json).
A rövid/lassú egyenesből a tracking bolygókerék miatt iránytartási minősítést
nem adunk. A kézi kerékmozgatás működési követelmény: szabályos A/B count és
irányváltás DISARMED/STOP alatt is mérés marad, nem motorengedély és nem fault.

## Kézi mozgatás és a részok igazolása

A diagnosztikai firmware az első acquisition hibaciklus passzív részokát
őrzi meg (counter/Gray IRQ, FIFO-timeout vagy encoder-update elutasítás,
oldalanként). Normál feedback továbbra is 156 byte, részletezett fault3-nál
160 byte; a host csak ismert maszkot és STOP/fault3 állapotot fogad el.
A normál műveletek és safety-kapuk változatlanok. Natív CTest **4/4 PASS**,
kézi kétirányú mozgással és count-wrap/reversal esettel DISARMED/STOP alatt:
[napló](../../tmp/fault_detail_20261208_XQNomB/native_ctest.log).
A host/config/provider/updater kör **111 PASS + 1 timing-failure** eredményt
adott párhuzamos build/release terhelés mellett; az érintett spawn-publication
eset önállóan **PASS**. Nem növeltünk timeouthatárt.
A végső gate **24 PASS**, release **34 PASS**:
[gate](../../tmp/localization_20261208/gate_diagnostic.log),
[release](../../tmp/localization_20261208/release_diagnostic.log).

Guarded update/load-verify/új boot/CONFIG/egészséges mérés/STOP **PASS**,
ARM/GOAL/CLEAR nélkül. Telepített UF2 SHA256:
`8dd698f709dbff8e89a2076efc789b637dd34fe5b770fb364e70afc9918d63f1`.
[Eredmény és eredeti wire](../../tmp/localization_20261208/diagnostic_update/report.json).

A felhasználó a motormentes, egészséges full runtime alatt kézzel
megmozgatta a robotot/kerekeket. Utána encoder/IMU/LiDAR/local_odometry OK,
lokális/heading/globális GOOD, runtime RUNNING és ready, motorkimenetek nulla.
A count 0/0-ról −135/−151-re változott; a kézi mozgatás nem váltott faultot
vagy motorengedélyt. [Előtte](../../tmp/localization_20261208/manual_before_status.json),
[utána](../../tmp/localization_20261208/manual_after_status.json),
[MCAP-összesítés](../../tmp/localization_20261208/manual_motion_summary.json).
A 1192–2932. tick 1741 mintájában nulla nem-STOP parancs és nulla nem nulla
MCU-output volt. A count pozitív összege 407/399, negatív összege −542/−550:
mindkét kézi irány ténylegesen mérve. Lokális és heading végig GOOD;
a globális pozíció 192 ticken DEGRADED, a runtime nem állt le.

Az ezután indított balfordulás ismét fault3-at váltott ki. A cleanup
STOP-ACK sikeres; a külön read-only HELLO/TIME_SYNC/STOP ellenőrzésben
**acquisition_fault_detail=5**, azaz **bal counter IRQ + bal Gray IRQ**.
Nem FIFO-timeout vagy encoder-update elutasítás volt az első részok.
Mindkét monitor tiltott kétbites bal A/B átmenetet észlelt. A konkrét fizikai
ok (jelvezeték, táp/GND, zavar, jelmeghajtás) ebből még nem azonosítható.
Nincs automatikus IRQ-törlés, countpótlás vagy érvénytelen jel elfogadása.
[Eredeti válasz](../../tmp/localization_20261208/diagnostic_fault_read/application.json).

Eredeti capture:
`runtime/captures/v3_20261208_183403_13547_capture.mcap`, 3432 tick,
SHA256 `32e8e85b50043f4a1a2ee056c3f7141b6f1f68feedb1cb22e0902c1c210c9eab`.
A motoros rész csupán két nem nulla MCU-output mintát tartalmaz; ez nem
elfogadott forduláspróba. A runtime lezárva, a motorok nulla kimenettel.

A gyártói [FIT0277 leírás](https://wiki.dfrobot.com/fit0277) és az
[RP2350 dokumentáció](https://www.raspberrypi.com/documentation/microcontrollers/rp2350.html)
alapján nem következik bizonyított szoftveres javítás a konkrét tiltott
átmenetre. Az aktív `input_pull_up=false`; mérés nélkül ezt nem minősítjük
oknak, és nem cseréljük le a Gray-integritás védelmét. A következő döntő adat
GP0/GP1, encoder 3,3 V és közös GND motorindítás alatti vizsgálata.

## Nyitott fizikai kapuk

A bal A/B tiltott átmenet fizikai oka, jobbfordulás, véges Nav2 cél→STOP,
akadály-STOP/kifutás, hosszabb pálya és terheléses hangolás még nyitott.
Az encoder-integritás, lease és L12 freshness kapui nem lazultak.
