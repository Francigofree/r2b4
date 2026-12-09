# NXP-szűrős Pico: három élő Room Cruise és recovery-javítás

2026-12-09. **Részleges eredmény:** a 12 s-os cruise teljesült, a két 20 s-ra
kért próba nem. A második és harmadik futást a globális lokalizációs HOLD,
majd az abszolút session-watchdog zárta `FAILED / DURATION_LIMIT` eredménnyel.
A végén canonical STOP és runtime shutdown történt; a runtime STOPPED.
A 60/120 s-os próbák nem indultak el.

## Firmware, bekötés és mérési út

A felhasználó az NXP-megoldás bevezetése után kifejezetten élő mozgásos
folytatást kért. Az induló working tree tiszta volt. A meglévő
[firmware](../../firmware/pico_drive/src/encoder_probe.c) és
[PIO-program](../../firmware/pico_drive/src/encoder_input_filter.pio)
GP0–3 bemenetről PIO2-vel GP8–11-re ad hárommintás szűrést; a változatlan X4
számláló és Gray-monitor ezt a közös szűrt jelet olvassa. Ebben a munkában
nem történt firmware-írás, encoder-kalibráció vagy Pico-hurok módosítás.

A korábbi `tmp/pico_nxp_filter_n65zgqrh/update/report.json` feltöltése PASS;
UF2 SHA-256: `d209cb9bbd1e5316daf2d496b016aff9d332345e021692a33daa6a11d1f39f2e`.
A live HELLO az encoder-konfigurációt és ABI-t azonosítja, firmware-hasht
nem ad vissza: ez nem új, futás közbeni kriptográfiai firmware-azonosítás.

A production út változatlan: RobotInterface → host `behavior.room_cruise` →
canonical CommandGateway → V3/Nav2 → L12 → Pico. Az aktív ROS EKF és valódi
Nav2 futott. Minden próba FULL 50 Hz MCAP-ot készített, a nagy offline
feldolgozások a fizikai runtime leállítása után történtek. Az első próba
előtti motormentes readiness friss encoder/IMU/LiDAR/odometria OK-t,
GOOD lokalizációt és nulla MCU-outputot mutatott.

Mindhárom kérés explicit **0,18 m/s / 0,55 rad/s** mission-korláttal futott.
A production alapkonfiguráció nem változott. A requested execution idő a
navigáció első ACTIVE állapotától számít; a session-watchdog ehhez 30 s
admission/teljesítési tartalékot enged, abszolút határral. A táblázat útja és
outputideje kizárólag az EXPLORE mission tickjeire vonatkozik.

## Eredmények és eredeti források

| Futás | Kérés / behavior | Tick | Nem nulla MCU-output, bal/jobb | Lokális becsült út | Lokalizáció |
| --- | --- | ---: | --- | ---: | --- |
| R1 | 12 s, COMPLETED | 5347 | 11,194 / 11,194 s | 0,631 m | mindhárom minőség végig GOOD |
| R2 | 20 s, FAILED / DURATION_LIMIT | 3028 | 11,684 / 11,684 s | 0,683 m | 1284 tick globális HOLD |
| R3, recovery-javítással | 20 s, FAILED / DURATION_LIMIT | 3042 | 5,480 / 5,460 s | 0,225 m | 1643 tick globális HOLD |

- R1: [eredeti MCAP](../../runtime/captures/v3_20261209_113440_13716_capture.mcap),
  SHA-256 `a3ac1f197ec223d4011ca1d3d610eb118b1fad1f3b0dc4c2ea767413e3d3cfce`.
- R2: [eredeti MCAP](../../runtime/captures/v3_20261209_114014_14630_capture.mcap),
  SHA-256 `de15ad82ff0d79d00a07ce8009f06b991dd2bccd8a39cf6436331d1d837834e4`.
- R3: [eredeti MCAP](../../runtime/captures/v3_20261209_114706_15614_capture.mcap),
  SHA-256 `1bde9b40a74655481053220ff3ce1ac28977c56f8f18c2e5ac0554aec304ca4b`.

A kis összesítők, behavior-eredmények és replayek a
`tmp/nxp_roomcruise_20261209_1135/` alatt vannak (`run1..3.json`,
`analysis1..3.json`, `replay1..3.json`). Az eredeti MCAP marad a mérési forrás.

Encoder és IMU minden EXPLORE tickben OK; acquisition fault nem jelentkezett.
R2 egy tickben `LIDAR_STALE / CRITICAL_DEVICE_DEGRADED` restrictive STOP-ot
rögzít, utána a LiDAR ismét OK. R1 és R3 alatt mind a négy kritikus
forrás, köztük a külső odometria is végig OK volt.

R1-ben 24 tick `NAV2_STALE`, R2-ben 176 tick `NAV2_STALE` volt.
R1 DIAG `motion_performance` tíz sampled stop/startot jelez. Konkrét R1
lejárás: tick 4711, scan-idő `3257527707158`, döntési idő `3257905522248`,
javaslatlejárat `3257927707158`; a fennmaradó 22,18 ms már nem elég az L11
minimum végrehajtási horizontjához. Az eredeti fizikai evidence-idő és TTL
nem lett meghosszabbítva. R3-ban nincs `NAV2_STALE`, de a rövidebb tényleges
mozgás és az eltérő induló helyzet miatt ebből javulási A–B eredmény nem állítható.

A felhasználó R1 után megerősítette: mindkét oldal mozgott, az erős jobbra
húzás nem jelentkezett. Ez a korábbi hiba adott próbán való hiányát támasztja
alá, nem abszolút chassis- vagy sebességkalibráció.

R2/R3 STOP utáni utolsó két másodpercében 95–95 különböző, friss MCU-minta,
végig nulla output és állandó kétoldali count szerepel (1,979 / 1,980 s).
A végső MCU `state=3, fault=1` a STOP/lease állapot; nem acquisition fault.
R1 shutdownja ennél rövidebb STOP utáni ablakot hagyott, ezért ott nem állítunk
két másodperces megnyugvási bizonyítékot.

## A mért recovery-hibák szűk javítása

[Recovery](../../v3/adapters/room_cruise_recovery.py),
[közvetlen bridge-hívó](../../v3/nav2_navigation_bridge.py),
[célzott regresszió](../../tests/packs/feature/test_nav2_room_recovery.py).

R2-ben a cél felé történő kezdeti fordulást a 4,5 s-os, kizárólag
transzlációt figyelő saját timer elakadásnak tekintette. A recovery ekkor
1,1 rad/s Spin jelöltet választott a 0,55 rad/s missionhöz; a bridge helyesen
elutasította a túl nagy ROS-parancsokat. A javítás:

- 0,10 m transzláció **vagy** 0,10 rad, ±π-n át is helyesen mért lokális
  elfordulás megújítja a progress baseline pózát és idejét;
- a recovery-sebesség a mission és platform korlátjából származik; a
  0,25 m / 0,70 rad geometriai cél megmarad, időtartama az új sebességhez igazodik;
- az öt másodperces native budgetbe ideális esetben sem férő jelölt kimarad;
  a BackUp natív `speed` mezője a kiválasztott korlátot kapja;
- a native Spin sebessége csak a kiválasztott és aktuális mission/platform
  korlát alá csökkenthető, tiszta forgásban, az ellenőrzött irányban. Nulla
  parancsból nem lesz mozgás, vegyes/ellenkező irányú parancs elutasítandó.

Az upstream [Jazzy Spin forrás](https://api.nav2.org/nav2-jazzy/html/spin_8cpp_source.html)
a sebességet `onConfigure` alatt olvassa; a célhoz nincs külön speed mező.
Ezért szűk ROS-edge adapter készült, új Spin-controller vagy dependency nélkül.
A lassabb tiszta forgás a native statikus geometriai ív részhalmaza; dinamikus
akadályelfogadást ez önmagában nem bizonyít. A native collision-check, L9/L12,
action-timeout, eredeti timestamp/TTL és canonical motor-authority megmaradt.

R3 evidence-ben már 0,18 m/s BackUp és ±0,55 rad/s Spin jelöltek szerepelnek.
Ezek sikeres fizikai végrehajtása nem bizonyított: a globális HOLD alatt a
robot állt, a native actionök időkerete fogyott. A javítás nem oldotta meg
a teljes cruise-t. A két mérés nem azonos kezdeti helyzetű A–B kísérlet.

## Konkrét fennmaradó blokkoló

R2 első globális HOLD-ja **tick 1564**: `global_sigma_m=0,501475`, miközben
local/heading GOOD és a legutóbbi elfogadott fix 342,8 ms-os. **Tick 1568**
már ugyanott új `ACCEPTED` fixet tartalmaz 219,9 ms-os mérési korral,
mégis `global_sigma_m=0,505030`, `global_position=DEGRADED`; a lokális szigma
0,02395 m. Ez nem pusztán hiányzó/frissítetlen SLAM-fix.

A source-ok a [ROS output adapter](../../v3/robot_localization_bridge.py)
és az [L3 `_map_pose_covariance`](../../v3/layers/l3_state_estimation.py).
ROS Odometry nem hordoz teljes pose/twist joint kovarianciát vagy a szükséges
állapotátmenetet. Az external ág emiatt konzervatív
`Cov(A+B) <= 2 Cov(A) + 2 Cov(B)` korlátot használ; a kumulatív odom-
bizonytalanságot újra hozzáadja az alignmenthez. Friss globális fix után sem
áll helyre a tight globális bizonytalanság. Ezen a becslőhatáron kell rendezni
a globális póz bizonytalanságának ownershipjét/korrelációját.

Nem történt kovariancianullázás, indokolatlan zajcsökkentés, freshness/TTL-
vagy minőségi küszöbemelés. A jelenlegi határból hiányzó korrelációt nem
pótolja az odom-kovarianciák egyszerű különbsége. Következő munka először
offline ezen a konkrét határon; utána új rövid live elfogadás. A friss
globális minőség visszaállítását és a valódi stale/uncertain HOLD megmaradását
együtt kell igazolni. Hosszabb cruise, drift, akadály-STOP/kifutás és CPU/RSS
A–B továbbra is nyitott.

## Validáció és scope

`./r test`: **24 PASS**; `./r test release`: **34 PASS**;
célzott Nav2/recovery: **49 PASS**. Új teszt csak az opcionális packba került.

R1 mind az **5347 tickje MATCH**, hat független canonical checkpoint-ablakban;
`continuous_state_comparison=false`. R2 mind a **3028 tickje MATCH** folyamatos
natív replayben. R3 mind a **3042 tickje MATCH** folyamatos natív replayben.
Mindhárom `verify-result` PASS; összesen **11 417 döntési tick** ellenőrzött.

A replay a lezárt V3 döntéseket igazolja. Nem futtatja újra a ROS EKF/Nav2/PIO
algoritmusait, és nem bizonyít független fizikai pózt, encoder-hullámformát,
maximális terhelésű jelintegritást vagy sikeres 20 s-os navigációt.
