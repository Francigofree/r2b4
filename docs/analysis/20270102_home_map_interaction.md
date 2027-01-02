# HOME térképi tárgycél és célzott élő kontroll — 2027-01-02

[Aktív HOME-roadmap](../HOME_KEPESSEGEK.md#térképalapú-interakciók--a-h1-mh2h3h4h5-folytatása).
A 13:59-es humán elfogadású HOME GOLDEN alap változatlan.

## Szoftveres szelet

A SpatialService a már minősített, azonos RUN_MAP álló landmarkot friss
lokalizáció mellett kameratrack nélkül is felajánlja. A mentett térképes út
megmarad; a helytanítást minősítő `qualified` flag nem tágult. A látogatás
landmarkazonosító szerint választ, a friss track kiegészítő bizonyíték. Az
újrahasznált trackazonosító nem nyomja el a mentett célt; az újraészlelési siker
az ObjectMemory friss canonical társítását, új képet és range-et igényel.
Lépéshatáron a hiányos kontextus legfeljebb 3 s-os várakozás; konkrét scope- és
helyváltozás külön érvénytelenítés. A futó navigáció minősítése az eddigi
ownerben marad, új parancs vagy motorengedély nem származik a várakozásból.

A hint nélküli globális relokalizáló projektgyökere már explicit supervisor-
argumentum, nem a `/dev/shm/.../slam_status.json` szülőkönyvtárából képződik.
Ez a belépési hiba javítása, nem fizikai relokalizációs elfogadás.

## A 19:55-ös eredeti késés szűk bontása

Forrás: [eredeti MCAP](../../runtime/captures/v3_20270101_195538_37837_capture.mcap),
SHA-256 `868d36a36f944bda9230312b90b6337b5dc6054803d9f7590bcfb67644536c0f`.
A meglévő activity/DIAG nézetet az eredeti interface-eseményekkel és natív
`CommandIngressTiming` adatokkal ellenőriztem. Az alábbiak host-monotonic
határok ugyanabban a rögzített clock epochban; nem fizikai reakcióidők.

| Intervallum | Első H2 próbálkozás | Második H2 próbálkozás |
| --- | ---: | ---: |
| Kiválasztás → `motion.prepare` kérés | 313,511 ms | 203,025 ms |
| `motion.prepare` kérés → eredmény | 144,311 ms | 78,482 ms |
| Előkészítés eredménye → behavior kezdés | 781,876 ms | 39,796 ms |
| `v3.command.navigate` kérés → interface-eredmény | 3045,901 ms | 10354,233 ms |
| Navigate-kérés → FAILED behavior mérési idő | 3027,208 ms | 10297,130 ms |

Eredeti interface-hivatkozások: `msg-000000003168`, `003180`, `003321`,
`003492`, illetve `007382`, `007388`, `007399`, `007894` (mind a
`msg-000000` előtaggal). A roadmap 10,216 s értéke ezekkel a konkrét
határokkal nem reprodukálható; külön időszakasz-definíció nélkül nem keverhető
az itt mért 10,297/10,354 s értékekkel.

A második próbánál a `msg-000000007746` NAVIGATE-mintában a 471-es mailbox
revízió kiadása és natív olvasása között 9,805 ms volt. Az előző, 470-es
publikáció előkészítése 10,197 s-mal a host navigate-kérés után kezdődött;
az előkészítés→kiadás 1,289 ms, kiadás→publikáció-visszatérés 0,370 ms.
Az előző publikáció payloadja/commandazonossága külön nincs megőrizve, ezért
ezt nem nevezem bizonyított első pozitív parancsnak. Az első próbálkozásban
nem maradt NAVIGATE tickminta. Az 5 Hz mintákból a hiányzó köztes tickek és
az első ACK pontos ideje nem rekonstruálható.

A processz indítási időpontja és a teljes host belső út nincs rögzítve;
a régi `/tmp/r2b4-command.*.log` fájlok már nem hozzáférhetők. A spawn,
import/config és várakozás részköltsége ezért **NOT PROVEN**. A PID47465
cleanup-eltérés konkrét folyamata és a korábbi heartbeat/STOP-confirmation
FAIL gyökéroka is nyitott. TTL/watchdog nem változott; Nav2 tervezési hibát
nem következtetek a célvesztésből. A kivonatok:
[interface](../../tmp/home_map_interaction_20270102/latency_events.json),
[natív határok](../../tmp/home_map_interaction_20270102/latency_native.json).

## Élő kontroll és bizonyítási korlát

A felhasználó ebben a feladatban engedélyezte a mozgást. Indulás előtt friss,
fault nélküli canonical STOP, tiltott hajtás és nulla kimenetek igazolódtak.
Az első 10°-os `turn_by` a `NAV2_SUCCESS_UNCONFIRMED / ACTUATION_REVOKED`
átmenetet SAFETY_STOP hibának vette. A véges host-wait és a behavior most ugyanazt
az explicit natív HOLD-értelmezést használja. Az eredeti mission, a határidő,
a progress-watchdog és a valódi biztonsági STOP megmarad; HOLD nem siker.

Az első [capture](../../runtime/captures/v3_20270102_003519_6163_capture.mcap)
SHA-256 értéke `185e0060d9389303abc640151ec22db80d0bb736f0c856b1047333d86c601860`.
A javítás utáni [capture](../../runtime/captures/v3_20270102_003913_7468_capture.mcap)
a külső 25 s-os felügyeleti határidővel megszakított kontrollt és a következő,
45 s-os külső kerettel végzett próbát is tartalmazza. A mozgás saját 15 s-os
határideje változatlan maradt. A második capture SHA-256 értéke
`a6ebbebfcf48707f1d306a2d8d024c48025b82fb5c87ee618eaa3cbc695d4750`.
Mindkét eredeti MCAP Scanner-integritása COMPLETE, jelzett szerkezeti hiba
nélkül; ez nem eseményteljességi vagy fizikai elfogadás.

Az utóbbi `c346ae29ae93425eb7f4c2089edb94ab` futás **FAIL / TIMEOUT**:
a becsült elfordulás 7,37° a kért 10° helyett, a maradó 2,63° meghaladja az
1°-os elfogadási határt; a natív állapot NAV2_SUCCESS_UNCONFIRMED maradt.
A host helyesen nem állított sikert, és az eredeti határidő után STOP-ot kért.
A friss STOP-visszaigazolás és fault nélküli nulla kimenet megmaradt.
[Terminális eredmények](../../tmp/home_map_interaction_20270102/live_turns_after_fix.json).
Újabb mozgást és HOME tárgypróbát nem indítottam: a natív terminális
iránykonvergencia pontos oka még nyitott. A TMP0 két sikeres indulás/megállás
elfogadása **FAIL**, a TMP2 kamera nélküli tárgylátogatás fizikai elfogadása
**NOT PROVEN**. A TMP1 teljes kikapcsolásos visszakeresés, TMP3 bounded
keresés és a H2 fizikai siker sem kapott új PASS-t.

## Célzott ellenőrzés

- A finite-navigation és HOME admission regresszió **65 PASS**:
  [log](../../tmp/home_map_interaction_20270102/hold_fix.log). Natív HOLD-ból
  ugyanaz a parancs folytatódhat; tartós HOLD lejár, valódi safety STOP
  megszakít. Kamerakiesés és tracker-csere után sikerhez friss, ugyanahhoz a
  landmarkhoz kötött újraészlelés kell; hiányzó tárgy nem ad hamis sikert.
- A tárgymemória, RUN_MAP/saved-map határok és SLAM supervisor célzott
  ellenőrzése **37 PASS**: [log](../../tmp/home_map_interaction_20270102/memory_map_final.log).
  A megőrzött SDK/worker journal saját helyi választási replayje is MATCH;
  ez nem natív navigációs vagy fizikai replay.
- `./r test`: **24 PASS**, [log](../../tmp/home_map_interaction_20270102/gate_final.log).
- `./r test release`: **35 PASS**, [log](../../tmp/home_map_interaction_20270102/release_final.log).

A szoftveres eredmények saját határukon érvényesek; a 13:59-es GOLDEN-t és
a korábbi mérési verdictöket nem írják át. Az agent nem végzett commitot vagy
push-t; a session közben kívülről érkezett két HEAD-frissítést megőrizte.

## Folytatás: natív terminális kapu és TMP3

Ugyanannak a `c346ae29ae93425eb7f4c2089edb94ab` futásnak az eredeti
MCAP-jában a `msg-000000004750` natív minta 23,676° térképi yaw-t mutatott
a kért 23,352° mellett, miközben az odometriai szögsebesség −0,434 rad/s
volt. A `msg-000000004756` már natív action `SUCCEEDED` eredményt közölt,
19,621° natív pózzal. Ez konkrét, forgás közbeni idő előtti lezárás;
a host helyesen nem fogadta el véges érkezésnek. A szűk kivonat az
[eredeti határokat](../../tmp/home_terminal_yaw_20270102/original_boundary.json)
őrzi; a host/global és local póz külön mérési mező.

A konfiguráció a karbantartott natív `StoppedGoalChecker` plugint használja,
0,01 m/s transzlációs és 0,02 rad/s forgási megállási küszöbbel. Ez a
[Jazzy implementációban](https://api.nav2.org/nav2-jazzy/html/stopped__goal__checker_8cpp_source.html)
a pózkapu mellé mért sebességkaput ad. A bridge továbbra is a mission saját
szűkített XY/yaw-toleranciáit állítja be; a határidő és progress-watchdog
változatlan. Az installált ROS pluginon, motormentesen végzett C++ kontroll
a forgás közbeni áthaladást és a transzlációt elutasította, álló helyes pózt
elfogadott, álló hibás yaw-t elutasított. A célzott navigációs regresszió
94 PASS, a natív plugin kontroll 1 PASS:
[navigáció](../../tmp/home_terminal_yaw_20270102/native_arrival_tests.log),
[natív kapu](../../tmp/home_terminal_yaw_20270102/native_checker_final.log).
Ez a natív terminális döntés szoftveres javítása; fizikai konvergencia még
NOT PROVEN.

Az engedélyezett új élő kontroll indítása még mozgás előtt meghiúsult:
`PicoDriveProcess` inicializálás → `ProtocolFault:request response timeout;
shutdown STOP acknowledged=False`. A natív peripheral owner kilépett,
a runtime nem lett kész. Új mozgáskérés nem történt, a `./r x` és az utána
végzett `./r s` hostoldalon STOPPED állapotot adott. Ez nem igazolja a hiányzó
Pico STOP-ACK-t. Az [indítási log](../../tmp/home_terminal_yaw_20270102/live_start.log)
és a [startup capture](../../runtime/captures/v3_20270102_005638_10870_capture.mcap)
megmaradt. Automatikus újracsatlakoztatás/rearm nem történt; az új élő próba
a hardver állapotának tisztázását és ellenőrzött új sessiont igényel.

A motormentesen folytatott TMP3 a meglévő `visit_object.Task` v5 inspect
node-jában az új LVL1 `inspect_object` eljárást hívja. Egyetlen 30 s-os
keretben 1,2 s első megfigyelés, legfeljebb 3 s célfenntartás, majd maximum
két kis fordulás (+15°, −30°, egyenként legfeljebb 8 s, 0,25 rad/s cap)
és új megfigyelés történhet. Nincs új LVL2 invokáció vagy cursor.
Az eljárás a Spatial/ObjectMemory canonical landmark-asszociációját kérdezi;
a keresési jelölt még nem látogatási siker.

Az opcionális, generikus repository `Task.receipt` a tényleges host
capability-kezdést és visszatérést ugyanahhoz az aktív run/activityhez köti.
Fordulás közben nincs inspection-elfogadás; csak igazolt `COMPLETED` után
nyílik új host-monotonic képi/range-határ. A Task a független
`inspection_evidence` és `ObjectMemory.visit_target` alapján dönt a
megnevezés előtt. A nézőpontok eredeti határai a meglévő eredményevidence-ben
maradnak. Nem-találat `UNCONFIRMED`; szenzorhiba, bizonyítatlan megfigyelés és
be nem fejezett fordulás külön ok. A sikertelen keresés nem ír új
„utolsó látás” időt vagy bizonyított üres területet a landmarkra.

A végső HOME/keresési/memória-csomag **52 PASS**:
[log](../../tmp/home_terminal_yaw_20270102/tmp3_final.log). Ebben az új keresési
SDK-kontrollok 8 esete az első és második alternatív nézőpontból canonical
új trackhez visszatérést, bounded nem-találatot, fordulás és megfigyelés
közbeni STOP-ot, régi kép/range elutasítását és aktív véges fordulás alatti
abszolút határidő STOP-ját ellenőrizte. A késői natív visszatérés nem indított
új részskillt és nem mentett látogatást. A megőrzött SDK journalok lezárt helyi
választási replayje MATCH; ez nem natív mozgásreplay vagy fizikai minősítés.
A közös SDK/alapskill határ **31 PASS**:
[log](../../tmp/home_terminal_yaw_20270102/tmp3_sdk.log).
Az új host-/receipt-határ és a katalógus kötelező végső ellenőrzése:
`./r test` **24 PASS**, `./r test release` **35 PASS**:
[gate](../../tmp/home_terminal_yaw_20270102/gate_final.log),
[release](../../tmp/home_terminal_yaw_20270102/release_final.log).
TMP0 korábbi fizikai FAIL és TMP2/TMP3 fizikai NOT PROVEN marad;
a humán elfogadású GOLDEN alapot ez nem minősíti át.
