# HOME mozgásstabilizáció és tárgyfotók — 2027-01-01

[Roadmap](../HOME_KEPESSEGEK.md) ·
[03:14-es eredeti MCAP](../../runtime/captures/v3_20270101_031441_42991_capture.mcap)

A felhasználó a visszatérést kifejezetten jónak értékelte: kb. 3,4 cm és
5–20° eltérést látott. A fejlesztési prioritás a természetes, folyamatos
mozgás és a tárgyakkal végzett tevékenység minősége lett. Élő mozgatást
kifejezetten engedélyezett.

## Eredeti futás és megszakítások

Run `94037f87cfd340019d750afd2c38a84e`, 421634344 byte, SHA-256
`874d338bd97a254e7dc8f89730622cc13fd692549f31487af7f0e8df55e338e5`.
A munkaablak 180,387 s után lezárult. A forrásban CLOSED fázis és sikeres
return van: friss SLAM-térképi végpóz **4,83 cm / 4,76°**, saját
`arrival_verified=true`. Ez becsült póz, a humán tapasztalat külön bizonyíték.
Teljesített tárgylátogatás nem volt; a tévé újraészlelése UNCONFIRMED,
egy hűtőcél tudása megváltozott, a helyi beszámoló hangja UNCONFIRMED.
Ebből nem következik teljes H1- vagy hangos HOME-elfogadás.

Az [egyszeri MCAP-kivonat](../../tmp/home_stabilization_20270101_0314/motion/summary.json)
1246 mintavett tick mellett **2802 eredeti natív navigációs döntési eseményt**
tartalmaz. Ezek a kért mozgás/nulla/safety váltásait is megőrzik. Az alábbi
idők az egymást követő eredeti események határai, nem 5 Hz-es mintákból
becsült gyors kerékdinamika vagy független fizikai állásidő.

| Nem STOP mission alatti állapot | Epizód | Rögzített intervallumok összege |
| --- | ---: | ---: |
| `NAV2_ACTIVE` + `LIDAR_CLEARANCE_LOW` | 8 | 14,047 s |
| `NAV2_STALE` | 11 | 0,370 s |
| `NAV2_PENDING` | 20 | 23,073 s |
| `NAV2_ACTIVE` + visszavont kimenet, többnyire natív nullajavaslat | 38 | 8,689 s |
| Kritikus eszközhiány / safety-LiDAR lejárat | 3 / 1 | 0,075 / 0,023 s |

A native döntési eseményekben nincs lokalizációs HOLD. Az eredeti public
producer 1672 kumulatív elveszett eseményt jelzett; a strukturális MCAP
COMPLETE, dekódolási hiba nélkül, de folytonos és veszteségmentes teljes
eseményláncot nem állítunk. A hiányokat a mozzanatsor jelzi.

## Konkrét akadálykezelési eltérés

A `msg-000000009985` natív eseménynél a Nav2 előremenetet kért, L12 viszont
megállította. A `msg-000000010007` lezárt tick-inputjában a fizikai test
front-/jobb oldalának clearance-e csak **3,13 cm**, friss safety-LiDARral.
A későbbi álló szakaszban a Nav2 továbbra is 0,45 m/s javaslatot adott.
A [70 érintett mintában](../../tmp/home_stabilization_20270101_0314/motion/clearance_stops.json)
3–6 cm-es akadálytávolságok szerepelnek. A végső 7 cm-es védelem helyesen
megtagadta a kimenetet; általános küszöblazítás nem indokolt.

Az ugyanott rögzített helyi costmapen a meglévő teljes poligon-/söprésvizsgálat
még 12 cm paddinggel is szabad teret talált, miközben a natív scanből számolt
`wall_clearance` 4 cm körüli találatot jelzett.
[Eredeti rácsok szűk újraszámítása](../../tmp/home_stabilization_20270101_0314/replay/grid_probe.json).
Egy másik, visszatérés alatti forgási szakaszban 6,2 cm-es test-clearance
látszik; a 7 cm-es rácspoligon szabadnak látszott, a 10 cm-es már blokkoltnak.

A natív [ObstacleLayer](https://github.com/ros-navigation/navigation2/blob/jazzy/nav2_costmap_2d/plugins/obstacle_layer.cpp#L523)
alapértelmezett körvonaltörlése a kapott, nálunk paddingelt robotpoligon
belsejét szabadnak jelöli. A telepített `liblayers.so` motormentes
[C++-kísérlete](../../tmp/home_stabilization_20270101_0314/native_layer/probe.cpp)
ezt közvetlenül igazolta: a test előtt 4 cm-rel megjelölt lethal pont
`footprint_clearing_enabled=true` mellett **254 → 0** lett a layerben és a
masterben is; `false` mellett **254 maradt**.
[Eredmény](../../tmp/home_stabilization_20270101_0314/native_layer/result.json).
Ez az akadálytörlő mechanizmus bizonyítása, nem a teljes fizikai futás replayje.

Az [RPP collision checker](https://github.com/ros-navigation/navigation2/blob/jazzy/nav2_costmap_2d/src/footprint_collision_checker.cpp#L58)
a poligon éleit vizsgálja; egy már belülre jutott pont önmagában nem feltétlen
állítja meg. A javítás ezért megelőző: mindkét natív ObstacleLayerben
`footprint_clearing_enabled=false`, a Nav2 tervezőmargin **12 cm**.
Az 5 cm-es rács és 10 Hz-es costmap mellett ez 5 cm tervezési többlet a végső
L12 7 cm-es küszöbe előtt. A keskeny átjárók tervezhetősége csökkenhet;
a fizikai test, a végső safety, a lease-ek és a frissességi határok változatlanok.
Már túl közeli akadály esetén nem adunk új mozgásjogot a megállás megkerülésére.

## Tárgyfotók és kamera

A közös HOME/`visit_object` worker a megközelítés kezdetén és az érkezés utáni
vizsgálatnál a meglévő `take_photo` / `camera.photo` ownerúton kér main-stream
képet. A fájlnév UTC-időt, detektorcímkét, `approach`/`inspect` fázist és
célazonosságot tartalmaz; cél:
`/Pic/home/YYYY-MM-DD/<run>/<UTC>_<label>_<phase>_<target>_<random>.jpg`.
A JSON-sidecar a cél kontextusát és az eredeti kameramérés metadataját őrzi.
A cél címkéje nem bizonyítja automatikusan, hogy a tárgy az új képen is látható.

Egy kép lehet folyamatban, háttérsor nincs; legfeljebb 32 kísérlet/futás.
Kimaradás, hiba, cancel és függő sidecar külön jelzett. A fotó nem sikerkapu,
és STOP/release nem vár fájl-I/O-ra. A fotó consumer háttérszála és a
sidecar-író daemon: blokkolt I/O nem tarthatja az asyncio worker kilépését
az executor-joinban. A host mozgási lockja nem vesz részt a mentésben.
A LIFE betöltött forrásazonossága az új fotóhelperre is kiterjed.

Az aktív kamera-mount korábbi 19 cm / +15° értékét a felhasználó által megadott
**21 cm / +10° felfelé** értékre cseréltük. Ez névleges extrinsic adat humán
becslésből, nem új geometriai kalibráció. A meglévő vetítési/fúziós owner
fogyasztja; új párhuzamos algoritmus nincs.

## Motormentes ellenőrzés

- 13 PASS: kamera production-config, vetítés és a mount előjele.
- 8 PASS: fotóút, eredeti metadata, teljes tárgylátogatási recept, blokkolt
  kamera/sidecar, külső STOP és worker-kilépés, következő invokáció.
- 12 PASS: végső fotóworker/source-binding és megőrzött HYPERACTIVE-út.
- 24 PASS: aktív body-clearance, teljes irányfedettség, 7 cm STOP/ALLOW,
  fordulási arcok, érvénytelen bázis és generált Nav2-poligon.
- A régi body-clearance fixture-ből hiányzó typed sugáridő-/coverage-evidence
  átvezetve; production safety-lazítás nincs. A helyi rollout escape-lineage
  tesztje explicit saját 5 cm-es jelenetpaddinget használ: az új élő Nav2-margin
  mellett ugyanaz a régi jelenet már kezdetben blokkolt, helyesen nem menekülőút.
- `./r test`: 24 PASS. `./r test release`: 34 PASS.

Az élő mozgásminőség eredményét az alábbi folytatás rögzíti; a motormentes
ellenőrzés önmagában nem fizikai elfogadás.

## 13:21-es élő hangolási próba és a lezárási eltérés

Run `eb77ab9a43344c51a829d23e12f7635e`,
[eredeti MCAP](../../runtime/captures/v3_20270101_132115_5799_capture.mcap),
[natív összegzés](../../tmp/home_stabilization_20270101_0314/live_120_started/native_summary.json),
[mozzanatsor](../../tmp/home_stabilization_20270101_0314/live_120_started/activity/activity.html).
A 120 s-ra kért, hang nélküli HOME a munkaablak után visszatért, de a teljes
skill **FAIL / BEHAVIOR_FAILED:DURATION_LIMIT** lett; saját runtime-ja leállt.

A felhasználó a mozgás folyamatosságáról azt jelezte: **„Érezhetően simább.”**
A natív döntési események között nincs `LIDAR_CLEARANCE_LOW` és nincs
lokalizációs HOLD; a döntési eseménysorszámok folytonosak. A rögzített
`NAV2_STALE` intervallumok összege 0,939 s (11 epizód), a PENDING 25,421 s
(18 epizód), a natív nullajavaslat/visszavont kimenet 6,239 s (18 epizód).
Ezek a teljes mission-intervallumok, eltérő jelenetű és időtartamú próbák;
a humán javulás és a hiányzó clearance-STOP nem kontrollált fizikai A/B-mérés,
és a minden helyzetben folyamatos mozgást nem bizonyítja.
A helyi választási replay **MATCH, 8 döntés**, kizárólag saját döntési határán.
Tárgytevékenység nem választódott, ezért ebben a körben automatikus tárgyfotó
nem keletkezett. A passzív
[CPU2-mérés](../../tmp/home_stabilization_20270101_0314/cpu_live_120/cpu2_20270101_132021_491365_summary.json)
a saját 210 s-os ablakát fedi, a teljes visszatérést nem.

A natív return-action `status=4/code=0` sikerrel zárt. Utána L6 még 58,658 s-ig
`NAV2_SUCCESS_UNCONFIRMED` állapotot adott. A friss térképi póz kb. 6 cm és
7–8° eltérést mutatott: a HOME **20 cm / 15°** szerződésén belül, de az alsó
mission **8 cm / 0,1 rad** szögfeltételén kívül. A vezérlő addigra megállt;
a szigorúbb általános kapu miatt nem volt újabb navigáció, csak a 90 s-os
keret járt le. A teljes eredeti futás ettől még FAIL marad.

A célzott javítás a pontos natív céltoleranciákat megtartja. Kizárólag az
eredeti aktív mission `IDLE/NAV2_SUCCESS_UNCONFIRMED` eredményénél futtatja
a H4 saját végpóz-ellenőrzését. Ugyanazon runtime-/map-/SLAM-/odom-scope,
friss natív státusz és a mission kezdete utáni, **500 ms-nál frissebb elfogadott
globális fix** szükséges. A GOOD minősítés önmagában nem elég. Ha a 20 cm / 15°
teljesül, a meglévő behavior-owner canonical STOP-pal zár; új cél vagy pozitív
motorjog nem keletkezik. Hiányzó, régi vagy túl távoli póz/fix, egyéb HOLD,
FAULT, STOP/cancel és missionváltás nem lehet siker.

Az [eredeti póz/idő adatok újraértékelése](../../tmp/home_stabilization_20270101_0314/replay/home_arrival_result.json)
első elfogadható pontja `msg-000000012727`: 6,34 cm / 8,12°, a natív siker
után kb. 0,49 s-mal. Ez a production érkezési predikátum szűk újraértékelése,
eredeti L3-/fix-időkkel és origóazonossággal, kontrollált friss Spatial-porttal;
nem teljes host-/navigációs vagy fizikai replay. Az SDK/socket/worker 12
érkezési regressziója PASS, köztük a friss eltérés elfogadása, az egy másodperces
régi fix, a nagy eltérés és a PENDING elutasítása, valamint a korábbi scope-,
FAULT-, térkép- és SLAM-váltás. A normál céltoleranciák nem változnak.

Külön, motormentes MAIN képkérésből ténylegesen készült
[kameraellenőrző JPEG](/Pic/home/diagnostic/camera-mount-check_21cm-upward10deg_main_20270101T122627.594463Z.jpg)
és eredeti JSON-metaadat. 1280×720, 133927 byte, source-sequence 1232,
producer-generáció `3f3ff29abcba4837978f3fa08af99343`,
SHA-256 `48c34f3143dd02bbaeacf448e4b15a2d157e5cbf60750a8a98a02311465d9af4`.
Az első kérés VISION_FRAME_STALE lett, a következő önálló friss kérés sikerült;
frissességi küszöblazítás nem történt. Ez kamera-smoke, nem cél-visszakeresés
vagy a mount-szög független mérése.

## 13:31-es végső ellenpróba és humán elfogadás

Run `6e4c3b2db29c46f98e08218833d610fe`,
[eredeti MCAP](../../runtime/captures/v3_20270101_133153_10131_capture.mcap),
149638713 byte, SHA-256
`cff1fcc02e4c4c3a6eb51745c42d596bc0361196729ed51f1354f4c21b82b28e`.
[Eredmény és natív határok](../../tmp/home_stabilization_20270101_0314/live_arrival_60/native_summary.json) ·
[Mozzanatsor](../../tmp/home_stabilization_20270101_0314/live_arrival_60/activity/activity.html).

A hang nélküli munkaablak 60,496 s, egy tartós széklátogatás és egy
`TARGET_KNOWLEDGE_CHANGED` okkal kihagyott második cél. Három JPEG és három
eredeti metaadat-sidecar **SAVED**, kihagyott mentés nincs:
[futás fotói](/Pic/home/2027-01-01/6e4c3b2db29c46f98e08218833d610fe).
A megközelítés és az inspect külön képe elkészült; a vizsgálati JPEG vizuálisan
is ellenőrzött. Ez nem a különböző székinstanciák fizikai azonosításának mérése.

A return natív actionje `status=4/code=0`, cancel nélkül. A friss térképi
végpóz **2,64 cm / 3,13°**, `arrival_verified=true`; a skill
**SUCCEEDED / CLOSED**, a saját runtime leállt. A felhasználó külön jelezte:
**„Tökéletes hazaérés kb. 1 cm pontatlanság: élőben ELFOGADVA!”**
**A H4 aktuális fizikai elfogadása PASS.** A humán kb. 1 cm és a szoftver
becsült 2,64 cm külön mérési mód; egyiket sem írjuk át a másikkal.

807 natív döntési esemény, sorszámrés nélkül. Nincs `LIDAR_CLEARANCE_LOW`,
nincs lokalizációs HOLD; a STALE két epizódja összesen 0,060 s, a PENDING
12 epizódja 10,381 s. A visszavont natív nullajavaslatok összege 2,636 s.
A natív siker utáni `NAV2_SUCCESS_UNCONFIRMED` 0,180 s, utána a rögzített
L6-eredmény SUCCEEDED; ebből az új kiegészítő elfogadási ág kizárólagos fizikai
szerepe nem következik. A teljes végső út és a fizikai hazaérés viszont igazolt.

A strukturális MCAP COMPLETE, dekódolási hiba nélkül; 89 kumulatív public
eseményvesztés jelzett. A teljes választási replay ehhez a körhöz **NOT PROVEN**:
hiányzik a megfelelő predecision input/forráskötés. Ez nem írja át sem a
natív eseményeket, sem az eredeti saját terminális eredményt, és nem MATCH-állítás.
A végső érkezési kódon `./r test` 24 PASS, `./r test release` 34 PASS.

Következő minőségi cél a hosszabb munkafázis és az availability-várakozások
csökkentése, valamint a megváltozott tárgyhely miatti kihagyások pontosítása.
A beszéd OFF volt; hangos beszámoló, H2 és teljes kikapcsolás utáni H1-M
elfogadása nem része ennek a futásnak. A GOLDEN korábbi elfogadása változatlan.
