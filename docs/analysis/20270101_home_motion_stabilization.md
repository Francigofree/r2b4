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
- `./r test`: 24 PASS. Az élő próba előtt a közös release-ellenőrzés is szükséges.

Az élő mozgásminőség eredményét az alábbi folytatás rögzíti; a motormentes
ellenőrzés önmagában nem fizikai elfogadás.
