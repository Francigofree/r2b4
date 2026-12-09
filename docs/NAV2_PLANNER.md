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
  → NavigateToPose / Smac / MPPI vagy recovery action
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
adja a testkörvonalat, paddinget, kerékminimumot/maximumot, sebességkorlátokat és
goal toleranciákat a ROS-nak. A nyers YAML számai ezért nem feltétlenül az effektív
runtime értékek. A paddinget egyszer kell számolni; a soft inflation más szerep.
A közös minimum clearance jelenleg 7 cm: a rögzített 5 cm-es costmapen a
korábbi 10 cm a fizikailag szabad indulópózból a hátrameneti recoveryt is
blokkolta. A teljes test/söprés és L12 ellenőrzése megmarad; a mérési indok és
a lassú élő próbák scope-ja a stabilizációs jelentésben szerepel.
A C1 irányfedettségi rés küszöbe 20°; a korábbi 15° a mért, legalább 143
érvényes pontú félkörök 18,17°-os réseinél tartós HOLD-ot okozott. A count,
quality, eredeti sugáridő és clearance továbbra is szükséges.

A [WheelAwareMPPIController](../deploy/nav2_wheel_adapter/controller.cpp) és
[wheel critic](../deploy/nav2_wheel_adapter/wheel_critic.cpp) a differenciális
keréktartományt figyelembe vevő javaslatot képez. A projekcióval módosult parancsot
a controller a local costmapben ismét ellenőrzi. A ROS javaslatképzés gyorsulási
modellje és L9 végrehajtott fizikai rámpája külön fogalom; részletek:
[sebességút](SPEED_PATH_AND_RP1_PWM.md), [hangolás](MOTION_TUNING.md).

## Room Cruise

EXPLORE sessionben a [frontier relay](../v3/adapters/ros2_frontier.py) indítja
az `explore_lite`-ot. Az upstream cél nem mehet közvetlenül Nav2/motor felé:
a bridge mission- és frame/időellenőrzés után kezeli. A
[RoomCruiseGoals](../v3/adapters/room_cruise.py) a global costmapből ellenőrzi a
testgeometriát, és frontier után ismert szabad térben bounded coverage-célokat
javasol. Ez célválasztás; path feasibility és követés Nav2-feladat.
A coverage-cél a natív action eredményéig megmarad. A korábbi, akár egy méterrel
érkezés előtti célpreemptálás megszűnt; a következő szektor a tényleges siker
vagy sikertelen action után választható. `FAILED_TO_MAKE_PROGRESS` és
`NO_VALID_PATH` esetén a tetszőleges coverage-célt ideiglenesen kizárjuk és
másikat választunk, forgási/kerülő recovery helyett. Frontier és valódi
controller-/collision-hiba esetén a meglévő bounded recovery megmarad.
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
parancsidő/lejárat megtartásával. A natív `SimpleProgressChecker` 8 s alatt
legalább 10 cm elmozdulást vár; forgás önmagában nem újítja meg az időablakot.
A többi `FollowPath`-hiba a meglévő RC-recoveryhez jut. Sikeres manőver után a
haladásigazolás legfeljebb 12 s, friss pozitív path-feedbacktől legfeljebb 10 s;
ez a .55 rad/s-os félfordulatot és az utána szükséges .25 m transzlációt is
megengedi. A bridge külön, forgást
haladásnak tekintő watchdogja megszűnt. Ez elmozdulás-ellenőrzés, nem bizonyít
nettó célközeledést vagy teljes szobai lefedettséget. Az MPPI szögholtjátéka
0,20 rad, forgási mintaszórása 0,35 rad/s a lassú cruise vizsgálata alapján.
[Mérés és korlátok](analysis/20261209_capture_recovery_stabilization.md).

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
Nem automatikus fallback, és a korábbi RPP-eredmények nem a mai MPPI mérési eredményei.
