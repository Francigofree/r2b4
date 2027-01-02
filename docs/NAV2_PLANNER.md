# Nav2 navigáció és Room Cruise

[Dokumentációs térkép](README.md) · [ROS-komponensek](ROS2_COMPONENTS.md)

A fájlnév korábbi planner-only integrációból maradt. A jelenlegi
[aktív config](../conf/vezerles.json) teljes `runtime.nav2_navigation` módot
választ; `runtime.nav2_planner=null`. A konkrét planner/controller a
[Nav2 YAML](../conf/nav2_planner.yaml) és a launcher generált override-ja szerint
működik, nem a dokumentációban rögzített hosszú távú választás.

## Parancstól a motorig

```text
canonical CommandGateway → L5 mission → Nav2NavigationRequest
  → Nav2NavigationClient datagram → ROS navigation bridge
  → NavigateToPose / Smac / Regulated Pure Pursuit vagy recovery action
  → stamped guidance → TickInputs → L6 acceptance → L7…L12 → MotorWriter
```

A [client](../v3/adapters/nav2_navigation.py) bounded, nem blokkoló, ROS nélküli
transport. A [typed guidance](../v3/contracts/navigation.py) mission/goal,
worker-generation, sequence, odom-generation, transform-revision, eredeti
scan/odom-idő és lejárat adatokat hordoz. [L6 acceptance](../v3/layers/_l6_nav2.py)
zárja ki az idegen, régi vagy már érvénytelen eredményt. Receipt nem hosszabbít
TTL-t; hiányból nem keletkezik pozitív mozgási engedély.
Pico-szervó mellett az L6 az L11 meglévő minimum lease-horizontját is
figyelembe veszi: a következő döntésig már nem végrehajtható javaslat
`NAV2_STALE` hold. Az eredeti lejárat nem hosszabbodik meg. A feldolgozott
ROS scan/odom/TF navigációs toleranciája és az L6 freshness-kapu 600 ms.
A korábbi 400 ms-os keret a mért 374 ms-os p95 / 441 ms-os maximum scan-kor
mellett gyakran túl kevés végrehajtható lease-t hagyott. Az eredeti időbélyeg
és a command TTL megmarad; a közvetlen LiDAR-safety és MCU feedback/watchdog
saját időkorlátja nem ebből a navigációs keretből származik. Ez üzemi
tolerancia, nem fizikai időhiba-garancia.
Boot előtti monotonic időre konvertált scan/odom explicit
`NAV2_SENSOR_CLOCK_DOMAIN_INVALID` bridge-hiba; a minta nem kap új időbélyeget.
A passzív observation a Nav2 és SLAM ROS-offsetjét, az eredeti ROS-mérést
és a callback falióráját is megőrzi az időillesztés vizsgálatához.

A teljes Nav2 mód nem indít párhuzamos natív L4 mapet/L6 rolloutot.
L8 nem zár második Nav2 path trackinget; L9 továbbra is korlátozza a fizikai
sebességet/gyorsulást, L12 közvetlen LiDAR safetyt és health-et ellenőriz.
A `cmd_vel` fogyasztó a [ROS bridge](../v3/nav2_navigation_bridge.py); a Pico
L12-permitet kap. Az odometria a [ROS EKF](ROS2_COMPONENTS.md) L3-ban elfogadott
eredménye; odom/TF publikálója a SLAM bridge, az eredeti becslési idővel.

A navigációs cél lejárata mozgás-visszavonás, nem encoder- vagy USB-sessionhiba.
L11 megtartja a kerékcélt; a Pico-owner a saját állapotából választja a
zéró CLEAR/CONFIRM/ARM lépéseket. Lejárt pending ARM/GOAL és a korábbi lease
lejárata miatt elutasított parancs STOP-ra fut ki. Késői ACK nem éleszti
vissza a célt. Új GOAL-hoz friss, aktuális MCU-epochra lezárt L12-engedély
kell. Acquisition/timing/missing-edge revokáció alatt nulla output és friss méréshez kötött lokális recovery van; protokoll/identity/config sérülés továbbra is fail closed, nem általános automatikus faulttörlés.
STOP/CLEAR nem törli a folyamatos count-mérés eredeti időpontját vagy
érvényességét; a következő ARM-hoz külön új baseline szükséges.

## Geometria és controller

A [launcher `_write_geometry`](../tools/nav2_planner.py) a feloldott robotconfigból
adja a testkörvonalat, paddinget, transzlációs plafont, forgási rámpát és
goal toleranciákat a ROS-nak. A nyers YAML számai ezért nem feltétlenül az effektív
runtime értékek. A paddinget egyszer kell számolni; a soft inflation más szerep.
A végső L12 minimum test-clearance 7 cm. A Nav2 tervezőmargin 12 cm:
az 5 cm-es costmap és a 10 Hz-es frissítés mellett így a tervezés korábban
kerüli a közeli akadályt. A global/local ObstacleLayer
`footprint_clearing_enabled=false` beállítása megőrzi a padding belsejébe jutó
valós LiDAR-találatot is. A natív réteg korábbi automatikus körvonaltörlése
eltüntethette ezt a navigáció elől, miközben L12 STOP-ot adott.
Ez megelőző tervezési beállítás; a teljes test/söprés és a 7 cm-es végső
ellenőrzés megmarad. A natív kísérlet és az élő próba korlátai a
[HOME stabilizációs mérésben](analysis/20270101_home_motion_stabilization.md) vannak.
A C1 irányfedettségi rés küszöbe 20°; a korábbi 15° a mért, legalább 143
érvényes pontú félkörök 18,17°-os réseinél tartós HOLD-ot okozott. A count,
quality, eredeti sugáridő és clearance továbbra is szükséges.

Az aktív controller a natív Nav2
[Regulated Pure Pursuit](https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/controller_plugins/configuring_regulated_pp/).
A Smac pályáját követi, natív curvature/cost/approach sebességszabályozással,
heading-igazítással és local-costmap ütközésellenőrzéssel. A bridge a natív
`desired_linear_vel` és `rotate_to_heading_angular_vel` paramétert külön
illeszti a missionhöz. A görbekövetés `omega=v*curvature` javaslatát a ROS-edge
szükség esetén arányosan csökkenti a lineáris/szögsebesség-plafonig: a görbület,
az eredeti parancsidő, szenzoridők és lejárat megmaradnak. Ez nem új path tracker.
L9 és a Pico végrehajtási felelőssége változatlan.

A váltást a jó szenzorállapot mellett kiadott apró MPPI-kerékcélok,
ismételt fordulások és progress-hibák indokolták. A 60 s-os élő ellenpróbában
5,23 → 16,75 m lokalizált út, 12,92 → 2,40 s állóidő és 19 → 0 megfigyelt
MCU missing-edge epizód volt. Eltérő kezdőpózú futások, nem kontrollált fizikai A/B.
A következő, felhasználó által golden futásként elfogadott 120 s-os próba
25,26 m-t és 4,50 m² natív becsült body rastert adott. Ebben 12 automatikusan
helyreálló missing-edge epoch volt; a 60 s-os nulla-hibás eredmény nem általános
hibamentességi garancia. A teljes mérés és korlát:
[navigációs minőség](analysis/20261209_navigation_quality.md).

## Room Cruise

A frontier-gyermek leállítása saját lifecycle-feladat: SIGTERM után 2 s
elteltével csak az adott child kap SIGKILL-t, majd legfeljebb további 2 s
keretben ki kell lépnie. Addig nincs új frontier-generáció vagy régi javaslat.
A ROS-teardownban elakadt explorer önmagában nem indítja újra az egész Nav2
providert; a sikertelen kill/reap továbbra is explicit hiba. A canonical
STOP, guidance-lejárat és végső motorengedély nem változik.

A [mentett skill](../robot_skills/room_cruise.py) az SDK-n keresztül kéri a
session és Nav2 előkészítését, majd a host behavior acceptance-ét és véges
befejezését figyeli. `./r rc` a skillworker útvonalát használja.
A runtime boot önmagában nem indít Nav2-t: navigációs igény aktiválja,
a resident input-owner tartja meg a guidance-port lezárásáig. A külön kézi
start/stop saját megtartási igény; aktív fogyasztó mellett nem bont ownert.
[Lifecycle és SDK részletek](ROBOT_SDK_AND_SKILLS.md).


EXPLORE sessionben a [frontier relay](../v3/adapters/ros2_frontier.py) indítja
az `explore_lite`-ot. Az upstream cél nem mehet közvetlenül Nav2/motor felé:
a bridge mission- és frame/időellenőrzés után kezeli. A
[RoomCruiseGoals](../v3/adapters/room_cruise.py) a global costmapből ellenőrzi a
testgeometriát, és frontier után ismert szabad térben bounded coverage-célokat
javasol. Ez célválasztás; path feasibility és követés Nav2-feladat.
A coverage-cél a natív action eredményéig megmarad. A korábbi, akár egy méterrel
érkezés előtti célpreemptálás megszűnt; a következő szektor a tényleges siker
vagy sikertelen action után választható. `FAILED_TO_MAKE_PROGRESS`, `PATIENCE_EXCEEDED` és
`NO_VALID_PATH` esetén a tetszőleges coverage-célt ideiglenesen kizárjuk és
másikat választunk. Előtte a natív behavior tree legfeljebb egyszer törli a
hibakód szerint helyreállítható planner/controller costmapjét, majd újrapróbál.
A szenzorownerek és az L12 közvetlen LiDAR-védelme ettől független. Frontier és
a többi controllerhiba esetén a meglévő bounded recovery megmarad.
Az előre használható szektor erősebb soft preferenciát kap; a többi irány
megmarad, ha az előre mutató célok geometriája nem használható.

A [recovery-választó](../v3/adapters/room_cruise_recovery.py) friss local costmapből
választhat hátramenetet, forgást vagy tervezett kerülőt. Az előző action lezárása,
a sikertelen manőver kizárása és az eredeti célhoz visszatérő progress megfigyelése
a bridge-ben történik. Egy recovery action sikere nem automatikusan kiszabadulás,
a lefedettségi célok száma pedig nem a teljes szoba fizikai bejárásának bizonyítéka.

A recovery a mission és platform sebességkorlátjával ellenőrzi a jelölteket;
a BackUp natív speedje ezt kapja. A Jazzy Spin configure-time sebességét a
bridge csak csökkentheti a kiválasztott tiszta forgás irányában, az eredeti
parancsidő/lejárat megtartásával. A natív `PoseProgressChecker` 8 s alatt
legalább 10 cm elmozdulást vár. Kizárólag explicit célirányszögű NAVIGATE
missionnél a bridge ugyanazon dispatch előtti atomikus paraméterkérésben
0,05 rad elfordulást is enged haladásnak számítani. EXPLORE és irányszög
nélküli NAVIGATE esetén a szögküszöb 2π: a natív legrövidebb szögtávolság
ezt nem érheti el, így a forgás önmagában nem újítja meg az időablakot.
Az időkeret nem nőtt; állás továbbra is progress-hibát eredményez.
A többi `FollowPath`-hiba a meglévő RC-recoveryhez jut. Sikeres manőver után a
haladásigazolás legfeljebb 12 s, friss pozitív path-feedbacktől legfeljebb 10 s;
ez a .55 rad/s-os félfordulatot és az utána szükséges .25 m transzlációt is
megengedi. A bridge külön progress-watchdogot nem futtat.
Ez elmozdulás-ellenőrzés, nem bizonyít
nettó célközeledést vagy teljes szobai lefedettséget.
[Mérés és korlátok](analysis/20261209_navigation_quality.md).

## Follow Person

A mentett [skill](../robot_skills/follow_person.py) követési szándékot küld.
Az aktív full-Nav2 ágban a Following bridge saját PERSON sessiont tart fenn:
a közvetlen kameraészleléseket és minden elkészült ROS scant a
[V3-független tracker](../r2b4_perception/person_tracker.py) fuzionálja.
Az eredeti kép- és scanidőhöz completed odometriapózt illeszt; nincs
extrapoláció vagy aktuális pózzal helyettesítés. A bridge egyetlen személyt
köt a missionhöz, és az upstream `FollowObject` actiont használja. A
[Following Server](https://github.com/ros-navigation/navigation2/tree/1.3.13/nav2_following/opennav_following)
és a saját SmoothControlLaw szabályozója birtokolja a stand-off és kanyarodás
mozgásdöntéseit. Az előző GoalUpdater/Smac/RPP FP-tree megszűnt.

A tracker fogyasztói élettartama külön él a mozgási kötéstől. A nyilvános
`person.state`, a keresés és a névtanítás ugyanazon Following endpoint
`PERSON_ACQUIRE`/`PERSON_RELEASE` igényét használja; a meglévő ROS service-demand
és egy csak mérési jogú perifériakliens tartja életben a forrásokat. A FACE →
STOP → névtanítás → kötött FP átadás ezért ugyanazokat a trackazonosítókat
használja. A STOP csak a mozgási kötést vonja vissza; az utolsó személyfogyasztó
elengedése zárja a kamerás sessiont. A fogyasztói heartbeat nem fiatalít mérést.

A `FACE_PERSON` is ezen a külső határon fut. A meglévő heading-szabályozás,
align/release hiszterézis és kalibrált minimális fordulási sebesség tisztán
szögsebesség-javaslatot ad; transzlációja mindig nulla. Az eredeti személymérés
és a forrásepochok lejárati korlátai ugyanúgy megmaradnak, mint FP esetén.
Nincs közvetlen ROS → motor út. A névtanítás és a személyek térbeli lekérdezése
tracker-, vision- és atomikus odometria-epochhoz köt, nem V3 PID-hez vagy
capture-beállításhoz. Forrásváltás új trackgenerációt és új explicit kötést kíván.

A target a `R2B4_ODOM_LOCAL` frame-ben, az eredeti mérési idővel érkezik a
`/r2b4/nav2/follow_target` topicra. Heartbeat és track-predikció nem hoz létre
új mérést. Globális map-póz nem követési előfeltétel; friss lokális póz,
heading, scan, TF és az eredeti target-lejárat továbbra is szükséges.
A személyfúzió a `/r2b4/person/odometry` atomikus, bounded pose/provenance
üzenetét fogyasztja. A SLAM bridge ugyanabból az eredeti odometria-packetből
adja a pose-t, a source session/PID-t, az odom-generációt és saját bridge-epochját.
Az FP request az eredeti inputowner source session/PID-jához köt; a tracker
nem címkézi át a standard ROS Odometryt a request generációjával.
Forrás- vagy bridge-epoch váltás a már kötött missziót lezárja. A standard
`/r2b4/odom` megmarad a natív szabályozók számára; mérési élettartam nem hosszabbodik.
A `/r2b4/nav2/follow_proposal` egyetlen bounded üzenetben hordozza a natív
parancsot, annak idejét és a ténylegesen használt detekció eredeti idejét.
A bridge az ehhez a detekcióhoz tartozó, változatlan publikált targetet és
a parancs előállításakor már létező mission-heartbeatet használja.
A guidance továbbviszi a személyazonosságot és az eredeti kép/scan lejáratának
minimumát. Az L6 a mission első elfogadott személyét és workerét megtartja;
egy későbbi target nem hosszabbíthat korábbi parancsot. A standard
`follow_cmd_vel` ROS-kimenet nem mozgási input.
Minden javaslat ugyanazon L6 acceptance → L7…L12 → Pico útra kerül.

Az aktuális action azonos üzenetében érkező friss, explicit stand-off nulla
parancs normál lassítás: typed `controlled_stop` jelöléssel az L9 meglévő rámpáját
használja. A jelölés nem hosszabbít target- vagy command-élettartamot.
Más nulla parancs, STOP, célvesztés és hibás guidance azonnal visszavon.

A túl közeli, elveszett vagy nem használható target és a detektor hibája
visszavonja a korábbi actiont. Újrakezdés előtt annak lezárása és új action
kell; a PERSON session és a személyazonosság célvesztés alatt megmarad.
Másik látható személy nem válthatja fel a kötött célt. Vision-generációváltás
lezárja a követést; worker-újraindulás nem kötheti át a futó missiont. Automatikus
forgó keresés és native retry nincs. A pinnelt Following Server nem ad
akadálykerülő úttervezést vagy collision checket; a közvetlen LiDAR/L12 védelem
megmarad. Az akadály mögötti cél követési minősége külön validációs kérdés.

## Lifecycle és folyamat-recovery

A [supervisor](../tools/nav2_planner.py) a processzeket, PID/start identityt,
socketet, csoportos shutdown-t és bounded csoport-újraindítást kezeli. A jelenlegi
kód legfeljebb három recovery-kísérletet enged; tartós stabilitás után a keret
visszaállhat. Ez technikai process-recovery, nem felhasználói engedély új élő próbára.

A `nav2_lifecycle_manager` az egyetlen configure/activate owner. A
[Nav2LifecycleMonitor](../v3/adapters/nav2_lifecycle.py) az `is_active` állapotot
olvassa; a bridge nem második lifecycle vezérlő. A manager saját respawn-
reconnectionje kikapcsolt. A supervisor teljes Nav2-csoportot cserélhet, miközben
a SLAM map/session megmarad; a friss provider-generation elfogadása és zero-motion
hold a V3 transport/acceptance feladata.

A hideg Python/ROS-bootstrap és a lifecycle-konvergencia külön időszak.
A monitor saját 25 s-os indulási kerete az első tényleges `poll` hívásnál
kezdődik; a korábbi import és ROS-inicializálás ezt nem fogyasztja el.
A host és a supervisor ugyanazt a véges 60 s-os teljes keretet használja:
30 s hideg bootstrap + 25 s lifecycle + 5 s indítási margó. A READY továbbra is
friss, pozitív manager-válaszhoz kötött; ez nem hosszabbít meg sem lifecycle-
frissességet, sem szenzor- vagy motorengedélyt. A hiányzó READY a keret végén
indulási hibát és a saját gyermekfolyamatok leállítását eredményezi.

A startup/readiness a meglévő Unix datagram service socketen kér közvetlen,
csak olvasó választ az élő bridge-től. A
[readiness protokoll](../r2b4_navigation/service_readiness.py) kérésazonosítót,
aktuális processz-PID-t, kernelből kapott küldő-PID-t és friss lifecycle-választ
ellenőriz. Nem nyit fogyasztói igényt és nem módosít missiont. A passzív
`nav2_status.json` / `following_status.json` fájl hiánya vagy késése nem akadályozza az indulást;
a publikus státusz külön mutatja a `readiness_probe` és a diagnosztikai snapshot
frissességét. Sikertelen indulásnál a supervisor megőrzi a rövid
`readiness_failure` okot és az utolsó probe-ot a gyermekfolyamatok leállítása előtt.

A Nav2, Following és SLAM élő státuszfájljai a [meglévő privát tmpfs-könyvtárban](../v3/live_io_paths.py)
vannak (`nav2_status.json`, `following_status.json`, `slam_status.json`). A bridge-ek,
hostok, capture és térképnézet ugyanazt az útvonalat használják. Az eredeti mérési idő,
processz-/session-kötés és frissességi küszöb megmarad; a korábbi
`runtime/*/bridge_status.json` fájlokból nincs live fallback. A mentett térképek,
World-memória és az eredeti MCAP továbbra is lemezen maradnak.

A Following külön `following` service: saját processzcsoport, demand,
`lifecycle_manager_following`, bridge és `following_server.sock` tartozik hozzá.
Az RC-csoport nem indít Following Servert; az FP-csoport nem indít
planner/controller/BT szervert. A mentett skillek csak a saját service-üket
készítik elő. Módváltáskor a kliens a korábbi endpointnak küld cancelt,
és a másik ownertől később érkező válasz nem módosíthatja az új guidance-t.
A publikus lifecycle `subsystem.following.*`; a meglévő CLI-n
`./r nav2 status --service following`. A capture külön passzív
`v3.following_observation` topicot olvas.

## Használat és evidence

```bash
./r nav2 status
./r slam status
./r help rc
./r help runtime
```

A `./r rt start c full c 5` a konfigurált stacket készíti elő mozgáskérés nélkül.
A `./r rc 60 c full` **fizikai mozgást kér**: canonical Room Cruise behavior,
a hidegindítás után induló aktív időablakkal. STOP: `./r x`; runtime shutdown:
`./r sd`. A runtime a saját maga által indított Nav2/SLAM szolgáltatást állítja
le; korábban külön indított szolgáltatásnak külön ownere marad.
Véges Room Cruise-nál a CLI meglévő 30 s indulási kerete különül a kért
végrehajtási időtől. A továbbra is élő, azonos mission safety-STOP-ja megtartja
a feladatot és a határidőt; a tényleges FAULT hibával zár.
Az időablak végére eső hold után csak friss, megfelelő identityjú ACTIVE
állapot igazolhat befejezést, az eredeti abszolút session-watchdogon belül.
Ez eltelt navigációs időablak, nem megszakítás nélküli fizikai mozgásbizonyíték.

Célzott forrásteszt: [Nav2 control integration](../tests/packs/feature/test_nav2_control_integration.py),
[process recovery](../tests/packs/feature/test_nav2_process_recovery.py),
[lifecycle](../tests/packs/feature/test_nav2_lifecycle.py),
[frontier](../tests/packs/feature/test_ros2_frontier.py),
[coverage](../tests/packs/feature/test_room_cruise_coverage.py).
Ezek nem aktuális fizikai elfogadások. Dátumozott eredmények:
[analysis mutató](analysis/README.md), [november 15-i mérés](history/20261115_room_cruise.md).
Az 5 Hz-es ROS-observation nem teljes ROS bag és nem exact replay input;
[replay/evidence](MCAP_EVIDENCE.md).

A régi planner-only út [adaptere](../v3/adapters/nav2_planner.py) és
[bridge-e](../v3/nav2_planner_bridge.py) megmaradt külön konfigurálható módként.
Nem automatikus fallback; a régi futások saját source/config állapotukhoz tartoznak.
