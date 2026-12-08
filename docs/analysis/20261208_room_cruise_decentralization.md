# Room Cruise és decentralizálás — 2026-12-08, esti folytatás

Állapot: a konkrét szoftveres indulási és runtime-edge hibák javítva.
A teljes padlós elfogadás nyitott: a felhasználó **encoder-tápellátási hibát**
azonosított. Az utolsó motoros próba acquisition fault 3 / részmaszk 5
állapotban megszakadt. Újabb motoros próbát, faulttörlést vagy resetet nem
végeztünk. A runtime áll; külön STOP-ACK és friss nulla MCU-kimenet igazolt.

## Source-bound változás

- [Host behavior](../../r2b4_orchestration/behavior_system.py): az ismert
  nemterminális L6-holdhoz tartozó `ACTUATION_REVOKED` nem szünteti meg a
  mission heartbeatjét. ACTIVE javaslat más downstream elutasítása, ismeretlen
  hold, más safety-STOP és runtime fault továbbra is hibával zár.
- A véges behavior külön őrzi a kért időt. A CLI már meglévő
  `seconds+30` watchdogjából 30 s jut indulásra; az execution-határidő az első
  megfelelő ACTIVE minta után indul. A végén fellépő ismert hold kivárható
  ugyanazon abszolút watchdogig, a határidők megújítása nélkül. Sikerhez friss
  ACTIVE kell; a watchdog lejárata mindig hiba. Nem állítunk folyamatos mozgást.
- [LiDAR process edge](../../v3/adapters/process_lidar_port.py): egy eredeti
  scan megmarad bounded pendingként, amíg az odometriai bracket elkészül vagy
  az eredeti korhatár lejár. Az új safety-snapshot minden deskew előtt kimegy;
  a régebbi completion nem írhatja felül az újabb control-scan identityját.
  A SLAM sender meglévő monoton időellenőrzése megmarad. Nincs új queue vagy
  frissességi engedmény.
- [Nav2 acceptance](../../v3/layers/_l6_nav2.py) →
  [navigator](../../v3/layers/l6_navigation.py) →
  [production composition](../../v3/composition/native_control.py): az L11
  meglévő minimum lease-e alapján a túl rövid javaslat már L6-ban
  `NAV2_STALE`. Nincs külön tuningparaméter vagy megújított engedély.
- [Szimulátor](../../tools/navigation_simulator/runtime.py): a meglévő
  `RobotLocalizationSource` a virtuális kerék/IMU adatokat kapja izolált ROS
  domainben. Eredeti idejű külső odometria jut L3-ba és SLAM-be; a plant truth
  nem lesz becslés. Az EKF/YAML/bridge a source-lenyomat része.

Pico firmware, encoder-integritás, motor PI/FF, stabil szenzordriverek és
production sebességkonfiguráció nem változott. A padlós kísérletek külön
0,18 m/s és 0,7 rad/s mission-korláttal futottak, canonical publikus behavior
és CommandGateway úton, 50 Hz full capture-rel.

## Mérés és elfogadási határ

Az eredeti MCAP-ok a `runtime/captures/` alatt maradnak. A kompakt kivonatok,
futásnaplók és replayek [itt](../../tmp/roomcruise_20261208_2300/) találhatók.

| Eredeti capture | Megfigyelés |
| --- | --- |
| `v3_20261208_224123_4019_capture.mcap` | Felhasználói kábelcsere és kézi kalibráció: 1,46 m, egyenletes futás. 1296 tick; 958 TELEOP tickben nincs safety-STOP, 953 nem nulla MCU-output. Ezen minták közti countút bal/jobb 1,4548 / 1,4505 m; nem teljes-file első/utolsó pózkalibráció. |
| `v3_20261208_230054_5307_capture.mcap` | Indulási hiba reprodukálva: 5 EXPLORE tick, mind `NAV2_PENDING` → `ACTUATION_REVOKED`, nulla MCU-output; a host terminálisra váltott. |
| `v3_20261208_230434_5960_capture.mcap` | Host hold-javítás után 214 EXPLORE tick; a scan-adatút megállása miatt STALE/localization hold. 115 nyers scanből csak 11 jutott a SLAM-hez. A rögzített odometriai időkből 114 scanpár közül 61-nél csak az újabb scan érkezése után lett meg az előző bracket. |
| `v3_20261208_231347_7452_capture.mcap` | A robot rövid nem nulla MCU-kimenet után terminált. Az első aktív L11-revokáció a 876. ticken: eredeti érvényességből 19,54 ms maradt; a minimum lease miatt helyes STOP. A felhasználó ezen a korai próbán nem látott mozgást. |
| `v3_20261208_231815_8101_capture.mcap` | 1206 tick, integritás PASS; 260 NAV2_ACTIVE és 248 nem nulla MCU-tick, count-középút 0,5328 m. Legnagyobb köztes nulla sorozat 6 tick, kb. 120 ms. Az időablak végére eső heading-hold miatt a behavior akkor még FAILED; a későbbi bounded lezárásjavítás erre készült. |
| `v3_20261208_232038_8844_capture.mcap` | 1006 tick, teljes/integritásos FAULT-capture. 64 nem nulla MCU-tick, count-középút 0,03568 m. A felhasználó mozgást látott, külső érintés nélkül. A 1005. ticken L12 writer-failure rögzült; a processz konkrét oka acquisition fault 3, bal counter IRQ + bal Gray IRQ (5). |

A két utolsó capture SHA256-ja rendre
`b8a2d5ddec3f2b32b43c5018df26589e1579a8108c3b8db7a11927b03c023c8e` és
`d89b2e84f4edf4c809b5fcd82ea9e10f369b050a8b368e976c064bbb0d4e451b`.
Az első kézi kalibrációs forrásé
`994e7514219ec652e4f3ac51ef6f2a58ea1cb54f714cf3844ac5d1d6a0d62361`.

Az utolsó fault után a meglévő, hardware-guard alatti maintenance olvasás
csak HELLO×1, TIME_SYNC×2, STOP×1 üzenetet küldött. `configure=False`;
CONFIG/CLEAR/ARM/GOAL nélkül. Eredmény: state 3, fault 3, részmaszk 5,
bal/jobb output 0/0, STOP-ACK result 0. Az eredeti
[application.json és wire](../../tmp/roomcruise_20261208_2300/fault_readonly/)
megmaradt. A firmware tiltott bal A/B átmenetet jelez; az encoder tápellátási
hiba a felhasználó diagnózisa, külön elektromos műszeres mérés itt nem történt.

## Szoftveres validáció

- `./r test`: **24 PASS**;
  `./r test release`: **34 PASS** a végső forráson.
- Behavior: **46 PASS**; teljes Nav2 integráció: **31 PASS**;
  SE2/rotation deskew: **41 PASS**. A szimulátor meglévő fájlja **26 PASS**,
  majd az eredeti állapotidőt is lefedő kibővített odometria-teszt **12 PASS**.
  Ezek részben átfedő futások, nem összeadott független tesztszámok.
- Padlós canonical replay: **1206/1206 MATCH**, valamint a FAULT-felvétel
  **1006/1006 MATCH**; mindkét eredményfájl `verify-result` **PASS**.
  A FAULT capture MATCH-je a rögzített writer-failure reprodukciója,
  nem sikeres robotfeladat.
- [Véges Nav2-cél, Pico + valódi ROS EKF](../../tmp/rc_sim_1208a/run/result.json):
  **PASS**, 505 tick MATCH, 0,9754 m út, 4,27 cm truth-célhiba,
  nulla ütközés, végső STOP és virtuális testnyugalom.
- [Room Cruise, Pico + valódi ROS EKF](../../tmp/rc_sim_1208b/run/result.json):
  **PASS**, 12 s aktív ablak, 855 tick MATCH, 0,9759 m truth-út,
  nulla ütközés, végső STOP/testnyugalom; replay-verifier PASS.
  Az indulási NAV2_PENDING szakasz 4,52 s. Nem fizikai pálya- vagy
  teljesítményelfogadás; a virtuális plant és az idealizált LiDAR megmaradt.

## Nyitott kapu és következő lépés

Az encoder tápellátás javítása és friss, motormentes mérési/STOP-ellenőrzés
után ismét a rövid padlós próbától kell folytatni. 10–20–hosszabb másodperces
elfogadott mozgási sorozat, kétirányú fordulás, akadály-STOP/kifutás, hosszú
drift és azonos feltételű CPU/RSS A–B még nincs. A rövid holdok és a
LiDAR/odometria-latencia további fizikai hangolása is nyitott.
Ezek előtt újabb általános L5–L11 átrendezés nem indokolt.
