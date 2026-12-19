# R2B4 robotalkotmány

**Authority:** `R2B4_ROBOT_CONSTITUTION_V1`, 2026-12-07.

A cél minimális infrastruktúrával működő, moduláris, erőforrás-hatékony embodied
AI robot. Az intelligencia önálló képességekből építhet viselkedést. A V3
végrehajtó a robot egyik jelenlegi alrendszere, nem az egész robot kötelező
futtatási modellje.

## Felelősség és együttműködés

- Egy állapottartó felelősségnek egy ownere van. Az owner saját feladatának
  megfelelő esemény-, aszinkron vagy periodikus végrehajtást használhat.
- Szenzor, hajtás, lokalizáció, navigáció, vision, hang és skill önálló
  képesség. Saját életciklusuk nem következik a V3 lifecycle-jából.
- Közvetlen producer → fogyasztó kapcsolat az alapértelmezés, ha az adatra
  szükség van. Nem kötelező központi busz, teljes robottick vagy új broker.
- A Robot SDK szemantikus műveletet, eredményt, megfigyelést, megszakítást és
  képességállapotot ad. Kliens ne függjön PWM-től, MCU-tól, ROS-message-től
  vagy rétegszámtól. Adapter fordít a határon.
- Aktiválás konkrét fogyasztói igényből történik. Az utolsó igény elengedése
  után az erőforrás felszabadítható. A megállításhoz és biztonsághoz szükséges
  owner nem kapcsolható ki aktív mozgás alatt.
- Karbantartott külső algoritmust először újrahasználunk vagy adaptálunk.
  Saját implementációt konkrét hardver-, safety- vagy mért hatékonysági igény
  indokolhat. Ugyanarra a felelősségre nem építünk párhuzamos algoritmust.

## Megkerülhetetlen mozgásbiztonság

- Robotmozgás kérése a canonical `CommandGateway` úton jut be. Skill, AI,
  ROS-controller vagy CLI nem kap közvetlen motor/GPIO capabilityt.
- A Motion Core egyetlen végső pozitív mozgásengedélyező pontja a
  `FinalSafetyGate` (a V3-kompatibilitási trace-ben L12).
  Pico a saját helyi feltételei alapján ezt tovább korlátozza: friss
  L12-engedély szükséges, de önmagában nem elegendő a fizikai kimenethez.
- Pico saját hardveridejében végzi a kerék FF/PI/PWM szabályozását,
  lease/watchdog ellenőrzését és leállítását. Host-, SDK- vagy navigációs
  hiba nem hosszabbíthatja meg a már kiadott engedély abszolút lejáratát.
- STOP visszavonja a korábbi pending pozitív munkát és generációt. Csak friss,
  megfelelő identity/epoch/config bizonyíték mellett lehet újraengedélyezni.
  Ismeretlen, stale vagy integritáshibás adatot nem értelmezünk egészséges
  mérésként. A motorengedély revokációja és a mérés integritása külön
  felelősség; a revokáció önmagában nem törli a friss, ép count-mérést.
- A folyamatos encoder/count mérés külön felelősség a motorengedélytől.
  STOP, CLEAR, ARM vagy ACK nem hoz létre mérési időpontot és önmagában nem
  törölhet érvényes count-adatot. Mérési evidence önmagában nem motorjog.
- Fizikai mozgáshoz az aktuális feladatban adott felhasználói engedély kell.
  

## Adatok, idő és erőforrás

- Az adat eredeti mérési időt, forrásazonosságot, sorrendet/generációt,
  érvényességet és szükséges bizonytalanságot hordoz. Receipt, ACK, heartbeat
  és cache-olvasás nem fiatalíthatja meg a mérést vagy engedélyt.
- Az új, egyszer feldolgozható mérési esemény és a még friss legutóbbi állapot
  eltérő nézet. Duplicate nem új integráció, de nem önálló szenzorhiba.
- A határok konkrét typed, immutable értékek; a technológia wire-formája az
  adapterben marad. Nincs kötelező univerzális envelope vagy schema-registry.
- I/O, nagy/változó Python compute és nagy raw payload nem kerül a safety/motor
  döntés kritikus interpreterébe. Transport/backlog bounded; állapothoz latest
  snapshot, kéréshez azonosított request/result, evidence-hez passzív stream kell.
- **A robot működése fontosabb, mint a robot működésének rögzítése.**
  Capture, telemetry és diagnosztika kizárólag passzív fogyasztó.
  Nem akadályozhatják a robot működését, az alrendszerek önállóságát,
  életciklusát, automatikus recoveryjét vagy a feladatvégrehajtást.
  Konfliktus esetén a rögzítést kell korlátozni vagy lekapcsolni.
  A jelölt diagnosztikai adatvesztés elfogadható.
  Capture-integrity hiba nem production hiba.
- Megfigyeléshez elsődlegesen a meglévő production interfészeket
  és lezárt adatokat használjuk. A production owner működése
  nem függhet megfigyelési fogyasztótól.
- Hatékonyságot azonos feltételű CPU/RSS, folyamat/szál, tick/IO késés,
  adatméret és aktív képesség mérése igazol. Konfigurált szám nem mérési eredmény.

## V3 kompatibilitási tartomány

Az [L0–L12 contract](STRUKTURALIS_RETEGEK_V3.md) és az
[async contract](ASZINKRON_RUNTIME_CONTRACT_V3.md) a jelenlegi V3 végrehajtó
kötelező részletspecifikációi, ennek az alkotmánynak alárendelve. Az egyetlen
TickEngine, input closure és rétegsorrend a V3 tartományán belüli garancia.
Nem tiltja a többi alrendszer saját állapotát, közvetlen adatcseréjét vagy V3
nélküli működését. A V3 komponensei és architekturális határai indokolt esetben átalakíthatók vagy kiválthatók. Az átállást az érintett működés célzott ellenőrzésével kell igazolni. Replay akkor szükséges, ha a változtatás az ellenőrzött döntési vagy replay-határt érinti.

Kiváltáskor egy lépésben át kell vezetni a produkciós bekötést, CLI/SDK
fogyasztókat és bizonyítási utat. Átállás nélküli átnevezés nem decentralizáció.
A replay a lezárt komponenshatárokra vonatkozik; külső algoritmus újrafuttatása
és fizikai elfogadás külön bizonyíték. A [fázisterv](docs/DECENTRALIZACIO.md)
nem változtat önmagában production authorityt.
