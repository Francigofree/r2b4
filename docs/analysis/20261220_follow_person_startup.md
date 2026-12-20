# Follow Person — a 14:29-es és 14:32-es indulási hibák

Források:
[14:29:53 MCAP](../../runtime/captures/v3_20261220_142953_2588_capture.mcap),
[14:32:26 MCAP](../../runtime/captures/v3_20261220_143226_2588_capture.mcap),
[CPU2 minták](../../runtime/cpu/cpu2_20261220_143233_869164.ndjson),
[CPU2 összegzés](../../runtime/cpu/cpu2_20261220_143233_869164_summary.json).
Az eredeti artifactok változatlanok. Előzmény:
[00:53-as követési visszamérés](20261220_follow_person_005312.md).
Új fizikai teszt nem indult; az elkülönített ROS-próbák nem nyitottak hardvert.

## A két skill a mozgás előkészítésénél állt meg

Mindkét eredeti MCAP teljes üzenetfolyama feldolgozva, minden CRC érvényes,
lezárás complete, ingress- és capacity-adatvesztés nincs.

| Eredeti capture | Időtartam | Méret | Chunk / üzenet | Megőrzött Core-döntés | FOLLOW_PERSON / motorengedély |
| --- | ---: | ---: | ---: | ---: | ---: |
| 14:29:53 | 41,998 s | 21 516 888 B | 22 / 940 | 180 | 0 / 0 |
| 14:32:26 | 39,129 s | 20 994 745 B | 22 / 1008 | 169 | 0 / 0 |

Az összes megőrzött Core-mód STOP. Az első capture egyetlen unavailable
Following-observationt, a második egyet sem tartalmaz; elérhető perception,
kötött target, FP-dispatch és natív Following guidance nincs.
A személykövetés végrehajtási szakasza ezért egyik próbában sem kezdődött meg.
A 30 s-os kért időből nem következik 30 s követés.

Mindkét `motion.prepare` ACTION_ERROR:
`Nav2 readiness timeout; see .../runtime/following_server`.
A skill terminális hibája mindkét alkalommal `TimeoutError:`.
Az elsőnél a prepare owner-válasza 46,289 s, a másodiknál 42,498 s után
készült el; az SDK már körülbelül 35 s után időtúllépést jelzett.
A szerver részletes hibája így a skillben általános, üres timeoutként jelent meg.
Az első hiba utáni STOP-válasz 9,326 s-ot, a második 7,382 s-ot várt a
folyamatban levő előkészítés mellett. A Core a megőrzött adatokban végig STOP volt.

A konfigurációban már szerepel a 0,20-as tracking-jelöltkészlet és FP-retention,
a target élettartama továbbra is 350 ms. Az új képi társítás és TF-QoS
követési minősége ebből a két felvételből **nem értékelhető**.

## CPU: indulási terhelés, nem aktív követés

A CPU2 25 mintája a rögzített 14:32:34,473–14:32:48,997 közötti szakaszt fedi.
A Following supervisor hét mintában STOPPED, 18-ban STARTING, RUNNING egyszer sem.
A mérés mintegy 17 s-mal a Following leállítása előtt véget ér.

| Mért mennyiség | Eredmény |
| --- | ---: |
| Host CPU átlag / p95 / max | 78,68% / 90,14% / 94,40% |
| STARTING alatti súlyozott host-átlag | 83,78% |
| Vision, egy maghoz viszonyítva | 93,80% |
| Core főtask futás / runqueue-várakozás | 1,525 / 1,955 s |
| SLAM bridge főtask futás / runqueue-várakozás | 1,428 / 4,164 s |
| Pico task futás / runqueue-várakozás | 2,230 / 4,312 s |
| Maximális hőmérséklet / CPU-frekvencia | 46,3 °C / végig 2400 MHz |
| Throttling | `0x0` |

Ütemezési nyomás bizonyított, hő-/frekvenciakorlát nincs. A CPU2 saját költsége
9,8% egy magból, a mintaköz mediánja 596,8 ms a kért 500 ms helyett.
Az affinity kikapcsolt, a megfigyelt processzmaszkok 0–3. A meglévő layout
bekapcsolása visiont és Followingot közös 1-es magra rögzítené, miközben
vision közel egy magot használ; ez nem indokolt javítás.
A Nav2/SLAM ownerek forrás szerint `nice(10)` értékkel indítják gyermekeiket;
a nice-értéket maga a CPU-felvétel nem méri. A megállás okát ebből nem lehet
tracking-algoritmushoz vagy meghatározott függvényhez rendelni.

## Forrásszinten javított indulási hibák

**Passzív diagnosztika volt az üzemi readiness kapuja.** A
[launcher](../../tools/nav2_planner.py) `_wait_ready` és `_supervise` útja az
aszinkron `bridge_status.json` fájlból várt RUNNING állapotot és friss
lifecycle-választ. A státuszírás késése vagy hiánya így a működés indulását
is blokkolhatta, ellentétben a robotalkotmány passzív diagnosztikai szerződésével.

A readiness most az élő owner meglévő Unix datagram socketén kér csak olvasó,
kisméretű választ. A
[közös protokoll](../../r2b4_navigation/service_readiness.py) ellenőrzi a
kérésazonosítót, service-t, elvárt PID-t, kernelből kapott küldő-PID-t,
a válasz eredeti idejét és a lifecycle-frissességet. Nem nyit fogyasztói igényt,
nem módosít missiont, és nem ad mozgásjogot. A full navigation-, Following-
és legacy planner-bridge is ezt használja. Az indulás és leállítás funkcionális
útja nem olvassa a passzív diagnosztikai fájlt. A publikus státusz külön mutatja
az üzemi `readiness_probe` és a diagnosztikai snapshot frissességét.
Sikertelen indulásnál a supervisor megőrzi a rövid `readiness_failure` okot és
az utolsó probe-ot memóriában, majd a gyermekfolyamatok leállítása után írja ki.
Az opcionális hibadiagnosztika háttértárra írása így nem előzi meg a cleanupot.

**A kliens határideje rövidebb volt a támogatott előkészítési láncnál.** Az
[SDK](../../r2b4_orchestration/robot_sdk.py) most külön, alapból 100 s-os
`motion.prepare` RPC-keretet használ: a meglévő runtime-indulás legfeljebb
35 + 20 s-os szakasza, a ROS-owner 30 s-os indulása és cleanupja sorosan is
belefér. A szerver saját határideje és az eredeti hibája megmarad, a kliens
saját lejárata megnevezi a hibás műveletet. A többi kérés 35 s-os alapkerete,
a STOP 5 s-os kerete, a mozgási időablak és minden mozgási lejárat változatlan.

**A két eredeti elakadás pontos belső helye nem bizonyított.** A releváns
native logokban nincs traceback; a részletes konzolos naplózás kikapcsolt,
és a működő bridge snapshotja sem maradt meg. Az izolált, valódi production
Following supervisor a módosítás előtt normál állapotban kb. 2,6 s,
három számítási terhelőfolyamat mellett 5,0 s alatt READY lett. Ez kizárja
az állandó QoS/API-indulási hibát ebben az ellenőrzött környezetben, de nem
reprodukálja a teljes fizikai runtime/vision/szenzorterhelést. SD-I/O, DDS,
import vagy CPU mint a két történeti timeout bizonyított elsődleges oka nem
állítható. A két javítás konkrét, reprodukálható szerkezeti hibát szüntet meg;
a következő fizikai indulás eredménye továbbra is szükséges.

## Az összetett offline próbában reprodukált DDS-elakadás

Az első összetett ROS-szimuláció a localization owner 10 s-os indulási
határidejénél megállt, Core-minták és mozgás előtt. Ez **FAIL**, nem követési
eredmény. Ugyanazon elkülönített, 86-os ROS-domainben a tényleges
`robot_localization_bridge` önmagában 0,383 s alatt létrehozta a socketjét;
a teljes szimulátoros ROS-stack után viszont 13 s alatt sem.

A Python faulthandler a `rclpy.create_node()` belsejét mutatta. A natív GDB-stack
pontosította: Fast DDS 2.14.7 `SharedMemTransport::CreateInputChannelResource`
→ `SharedMemGlobal::open_port_internal` → Boost interprocess
`priv_open_or_create` → `nanosleep`. Ez a konkrét reprodukció megosztott memóriás
portnyitáson vár, még az EKF-gyermek indítása előtt. Artifactok:
[`localization_stack_probe`](../../tmp/follow_live_1432/localization_stack_probe/),
[`natív stack`](../../tmp/follow_live_1432/localization_native_probe/native_stack.txt).
A SHM-szegmens hibás állapotának keletkezése, illetve a két eredeti fizikai
timeouttal való azonossága nincs bizonyítva.

A `FASTDDS_BUILTIN_TRANSPORTS=UDPv4` változó önmagában nem oldotta meg: az
[RMW 8.4.4 forrása](https://github.com/ros2/rmw_fastrtps/blob/8.4.4/rmw_fastrtps_shared_cpp/src/participant.cpp)
LOCALHOST módban kikapcsolja a builtin transportokat, és külön hozzáad SHM-et
és UDP-t. A második natív stack ugyanott várt.

A közös [ROS-környezet](../../tools/slam_toolbox.py) ezért explicit XML-profilt
ad minden ROS-ownernek: UDPv4, kizárólag `127.0.0.1` interfésszel és helyi
discoveryval, builtin transport nélkül. Az RMW `SYSTEM_DEFAULT` discovery-módja
megtartja ezt a profilt. A Nav2 profil ugyanezt a transportot és az eredeti,
csak Nav2-re vonatkozó service-várakozási korlátot tartalmazza. A natív
[interface whitelist](https://fast-dds.docs.eprosima.com/en/2.14.x/fastdds/transport/whitelist.html)
és [initial peers](https://fast-dds.docs.eprosima.com/en/2.14.x/fastdds/discovery/simple.html)
beállítás megtartja a helyi kommunikációt; nincs globális SHM-törlés, új
middleware-függőség vagy saját transport. A helyi adatmásolás többletköltségét
a teljes fizikai terhelésben még vissza kell mérni.

## Ellenőrzési artifactok

A reprodukáló szkriptek, készlet/provenance, CPU-projekció és teszteredmények:
[`tmp/follow_live_1432`](../../tmp/follow_live_1432/).
A két eredeti capture **180 + 169 lezárt Core-döntése MATCH**; ez az eredeti
STOP-döntések újraszámítása, nem Following-végrehajtás replaye.

A javított, valódi production Following supervisor elkülönített domainben,
blokkolt státuszíróval is **READY 2,009 s alatt**: a `bridge_status.tmp` FIFO-n
várt az író, a JSON-fájl hiányzott, négy snapshotban mégis friss, hitelesített
readiness-válasz érkezett. Minden owned gyermekfolyamat leállt. Ez a diagnosztika
és readiness szétválasztásának funkcionális bizonyítéka, hardver nélkül.

A végső célzott SDK-, időzített skill-, readiness-, lifecycle-, recovery-,
státuszíró- és szimulátor-tesztek: **102 PASS**. A tényleges Unix socketes
SDK-regresszió ellenőrzi, hogy az előkészítés túlélheti a normál RPC-keretet,
a szerver eredeti hibája megérkezik, és a külön előkészítési keret is véges.
`./r test`: **24 PASS**; `./r test release`: **34 PASS**.
