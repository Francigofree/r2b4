# Encoder 5 V és Room Cruise — 2026-12-09

**Eredmény: encoder-acquisition végig OK; a 20 s Room Cruise nem teljesült.**
A felhasználó csak az encoder tápját változtatta 5 V-ra, és ismét kifejezett
engedélyt adott a felügyelt élő tesztekre. A 60/120 s és a további alrendszer-
decentralizáció sikeres rövid fizikai validációhoz kötött; ezek nem indultak el.

## Production út és eredeti forrás

Változatlan aktív `pico2w` motor/encoder, 20 ms hosttick, 1 ms MCU-szervó,
100 ms maximális lease, külön ROS `robot_localization`, SLAM Toolbox és Nav2.
Indítás: `./r runtime start c full c 50`; utána `./r rc 20 c full c 50 --json`.
STOP: canonical `./r x`, majd három másodperc passzív statusmegfigyelés és
`./r sd`. A lezárt capture integritása és runtime shutdown státusza PASS.

Eredeti, 50 Hz-es MCAP:
`runtime/captures/v3_20261209_095242_2764_capture.mcap` (**4568 tick**).
Kompakt diagnosztikai artifactok: `tmp/encoder_5v_20261209/`:
`readiness_diag.json`, `cruise20.log`, `cruise20_summary.json`,
`first_hold.json`, `physical_consistency.json`, `stop20_tail.json`,
`shutdown20.log`, `final_runtime_status.json`, `runtime.log`. Az eredeti runtime-log:
`/tmp/r2b4-runtime.ey61zz9j.log`; nincs MCAP-másolat vagy nyers JSON-export.

MCU boot: `2170758014990649547`, session: `11093698307841511134`,
CONFIG revision 3 / CRC32 69896105. Nem történt firmware-, production source-,
kalibráció- vagy safetyküszöb-módosítás a próba előtt vagy után.

## Encoder és tényleges mozgás

- 4257 külön MCU-acquisition; az EXPLORE mind a 2266 tickjében encoder OK.
  A korábbi acquisition fault 3 / maszk 5 nem jelent meg.
- Mindössze **28 tickben** nemnulla MCU-output, első–utolsó span **0,680 s**.
  Ez nem 20 s fizikai navigáció. Az EXPLORE mission 45,339 s-os spanja a
  navigáció előtti várakozást és a végső HOLD-ot is tartalmazza.
- A felhasználó féloldalas hajtást és jobb kanyart látott. Az egyeztetett
  `762871630364…764545815128 ns` intervallumban a bal kerék **0,44625 m**,
  a jobb **0,04035 m** signed elmozdulást ad. A konfigurált 0,3557 m nyomtávval
  ez **−1,141 rad**; a független gyro trapezoid-integrálja **−1,249 rad**.
  Az eltérés **0,108 rad**. A két mérés és a megfigyelés ugyanazt az erős
  jobb fordulást támasztja alá; ez nem pontos nyomtáv-/encoderkalibráció.

Néhány időben együtt rögzített pont:

| Tick | Kért bal/jobb m/s | MCU count bal/jobb | Visszaigazolt output bal/jobb ppm |
| --- | --- | --- | --- |
| 2250 | 0,02495 / 0,01758 | 148 / 1 | 2987 / 103520 |
| 2254 | 0,06254 / 0,04171 | 373 / 19 | 0 / 101013 |
| 2262 | 0,15611 / 0,05563 | 983 / 95 | 19200 / 103520 |
| 2270 | 0,08546 / 0,01271 | 1689 / 171 | 0 / 87520 |

A bal cél is nagyobb a jobbnál, ezért a jobb kanyar önmagában nem hibás
parancs. A bal mért sebesség viszont a cél többszöröse, miközben a helyi
szabályozó visszaveszi a bal kimenetet. A rögzített pontokban nincs ennek
megfelelő nagy bal kimenet. Az 50 Hz-es capture nem rögzíti minden 1 ms-os
MCU-ciklus PI-kimenetét. A visszaigazolt output a motoradapter
alkalmazott compare/override tervének evidence-e, nem a driver bemenetén
függetlenül mért PWM. A mérésből driver-, kábel- vagy konkrét PWM-hibát
nem lehet biztosan megnevezni; kód-/kalibrációmódosítás ezt nem helyettesíti.

## HOLD és lezárás

Az első tartós `NAV2_LOCALIZATION_HOLD`: **2280. tick**. Local translation
és heading GOOD, slip false, friss global fix 328 ms, relative interval
225 ms; a globális sigma **0,51097 m**, így varianciája már nagyobb a
konfigurált 0,25 m²-es GOOD-határnál. A
`v3/layers/_l6_nav2.py:accept_nav2_guidance` ezért visszavonja a mozgást.
Az L3 külső ROS-ágának konzervatív alignment/local kovarianciakorlátja
friss SLAM-fix mellett is tartalmazza az összegzett lokális bizonytalanságot.
Ez külön lokalizációs kérdés; küszöblazítás vagy önkényes kovarianciatörlés
nem javítaná a megfigyelt hajtásaszimmetriát, ezért nem történt.

A futás végül `FAILED: CRITICAL_DEVICE_DEGRADED`. A log egy helyreállított
IMU I²C `errno 121` hibát rögzít; EXPLORE alatt 14 `IMU_RESTARTING` és
egy `LIDAR_STALE` tick látható. Nincs layer-FAULT. Az MCU STOP_REQUESTED
(fault 1) és egy lease-expiry (fault 2) nem encoder-acquisition fault.

Az eredeti capture tényleges végéhez kötött utolsó két másodpercben:
**92 külön**, 1,979 s-ot átfogó MCU-mérés, legfeljebb **41,80 ms**
source-age, mindkét output nulla, bal count **3120…3120**, jobb **282…282**.
Ez a keréknyugalmat igazolja működő encoder mellett; független chassis-
ground-truth és csúszásmérés nincs. A runtime leállt, új mozgás nem indult.

A megállási tranziens külön kérdés: az utolsó nemnulla outputot követő
első nulla MCU-mintától még **8,31 cm bal** és **0,34 cm jobb** signed
elmozdulás mérhető. Az utolsó countváltozás bal oldalon **404 ms**, jobb
oldalon **120 ms** múlva látható (`stop_transient.json`). A határ 50 Hz-es
telemetria, nem a driverbemeneten mért villamos STOP-idő; ez nem minősített
féktávolság vagy akadály-STOP elfogadás.

## Szoftveres validáció

`./r test`: **24 PASS**, `tmp/encoder_5v_20261209/gate.log`.
Az eredeti capture mind a **4568 tickje MATCH**, öt független canonical
checkpoint-ablakban, ismételt trace-egyezéssel. A `verify-result` **PASS**;
`cruise20_replay.json`, `cruise20_replay_verify.json` és az öt hivatkozott
gyermekeredmény tartozik hozzá. Ez nem ablakhatárokon át folyamatos
állapotátviteli bizonyítás (`continuous_state_comparison=false`), nem
ROS/Nav2/MCU algoritmus-újrafuttatás és nem sikeres fizikai Room Cruise.

A PWM statikus útja `drive_motor.c → pico_motor.c →` a buildben használt,
pinnelt Pico SDK `hardware/pwm.h` fájlja. Mindkét csatorna normál polaritású,
free-running; `wrap=period−1`, brake módban a compare-pár
`period / (period−duty)`, invertnél felcserélve. A GP4/5 és GP6/7 párokon
ugyanaz a levezetés; nulla cél paired LOW override. E forrásvizsgálat nem
talált csatornánként eltérő PWM-skálázást, de nem helyettesíti a fizikai
hullámforma mérését és az 1 ms-os köztes MCU-kimenetek rögzítését.

## Fennmaradó munka

Elsőként a visszaigazolt bal output és a tényleges hajtás megfelelését kell
tisztázni. A production `firmware/pico_drive/src/pico_motor.c` bal párja
GP4/GP5; ez egyezik a `conf/hardver.json` bal IN1/IN2 kiosztásával.
A felhasználó elektromos ellenőrzést jelzett szükségesnek, majd kifejezetten
kérte a fejlesztés felfüggesztését és a lezárást. A runtime **STOPPED**,
`SHUTDOWN_SAFE_LOW`, végső safety STOP; nincs további élő próba vagy refaktor
a munka kifejezett folytatásáig. A repository pinlistája nem fizikai bekötési
bizonyíték. A globális kovariancia-HOLD és az IMU I²C-hiba külön nyitott.
Bizonyított szoftvergyökérok hiányában production kódot, kalibrációt vagy
safetykaput nem módosítottunk. Folytatáskor az elektromos megfelelés
ellenőrzése, majd friss readiness és új sikeres 20 s próba szükséges a
60/120 s futások és az eredeti capability/demand refaktorslice előtt.
