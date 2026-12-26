# Hyperactive Life S1–S3 / K12 — 2026-12-26

Az [aktív roadmap](../AGENTIKUS_KEPESSEGEK.md) részének mérési jegyzete.
Fizikai mozgásra volt kifejezett engedély. A 80% alatti teljes host CPU új
fejlesztési cél; a K12 eredeti 300 s / ≤85% feltétele változatlan.
GOLDEN: **NOT PROVEN**. A rövid futások és izolált benchmarkok nem K12 PASS-ok.

## Eredeti bizonyíték és oksági határ

Az eredeti `cpu2_20261226_201650_733618.ndjson` 180 s-os, idle-t is tartalmazó
27,24%-os átlaga nem az aktív párhuzamos működés terhelése. A Motion Core
élettartamával határolt 5,19–56,97 s közötti 90 minta súlyozott átlaga
**82,25%**, a csúcs **100%**. A csúcs idején a voice processz 189,85%-ot
használt egy magra vetítve; a Pico/LiDAR/SLAM szálaknál nagy scheduler-várakozás
jelentkezett. Ez együttjárás; önmagában nem bizonyít minden kiesésre közös okot.
Források: [eredeti MCAP](../../runtime/captures/v3_20261226_201651_2558_capture.mcap),
[CPU-minták](../../runtime/cpu/cpu2_20261226_201650_733618.ndjson),
[hat eredeti futás kivonata](../../tmp/k12_20261226_resume/fault_timeline.json).

Az új, helyre visszatérő `a4912b2b9ab9444893badf4dd335498d` futás
`PLACE_NAVIGATION_FAILED:NAV2_FAILED` hibával ért véget, 300 s helyett rövid
autonóm szakasszal. A Nav2 négy sensor HOLD-epizód után kimerítette a meglévő
recovery-keretet; a lifecycle aktív volt, query-timeout nélkül. A TF/robotpose/
plan hibák és a terhelés külön vizsgálandók. A 17,45 s aktív behavior-ablak
CPU-átlaga 91,49% volt. A felhasználó beszédet, tényleges haladást és ismételt
megtorpanást igazolt. [Eredeti mérés](../../runtime/captures/v3_20261226_223215_3787_capture.mcap),
[invokáció és source/config hash](../../tmp/k12_20261226_resume/live1/result.json),
[független értékelés](../../tmp/k12_20261226_resume/live1/assessment.json):
**S1/S3-scope FAIL**, helyi policy replay 3 MATCH. A hiba nem lett sikerré átírva.

## Megtartott javítások és célzott bizonyíték

- Piper: ugyanaz a modell/voice és konfiguráció, ONNX intra/inter-op 1 szál,
  spinning nélkül. Három azonos szöveg CPU-ideje rendre 1,329/1,787/3,235 s-ról
  0,586/0,791/1,419 s-ra csökkent; az audiohossz azonos. A leghosszabb szintézis
  1,419 s volt. [Benchmark](../../tmp/k12_20261226_resume/tts_benchmark.json).
  A natív thread/spinning szabályozás az [ONNX Runtime saját API-ja](https://onnxruntime.ai/docs/performance/tune-performance/threading.html).
- Az ObjectClient csak a perifériák élettartamát igényli, mérési adatot nem
  olvas onnan. Új `stream=False` demand őrzi ezt az igényt a nem használt
  50 Hz-es adatfolyam és collector nélkül. A motion kliens ezt nem kérheti;
  a teljes mérési streamje megmarad. Valódi socketes teszt védi a másik
  fogyasztó, producer és motorjog elkülönítését.
- A native wire-projekció változatlan JSON-t ad a konténerek másolásával,
  a skalárok ismételt `deepcopy`-ja nélkül. 2500 szintetikus csomag:
  0,938 → 0,458 CPU-s, azonos 2928 bájt. Ez csomagbenchmark, nem host-átlag.
  [Forrás](../../tmp/k12_20261226_resume/wire_benchmark.json).
- A robot_localization ROS node tartós executor-regisztrációt kapott.
  A 50 Hz-es inputhoz képest indokolatlan 500 Hz-es üresjárati várakozás
  helyett legfeljebb 10 ms a socket poll-várakozása. A navigációs/Following
  ROS callbackek továbbra is azonnal ébresztenek. Frissességi küszöb nem változott.
- A Pico hostoldali poll 100 µs-ról 1 ms-ra változott. A firmware 1 ms-os
  szabályozása, a 100 ms-os lease/feedback és a 2 ms-os óraillesztési
  bizonytalansági határ változatlan. Az álló natív próba működött; a host Pico
  részesedése körülbelül 3,85%-ról 1,85%-ra csökkent az összevetett ablakokban.
- Az immutábilis LiDAR odometriai előzmény másolata csak új forrásadatnál
  épül újra. A kulcs a generáció-resetet és ringváltozást is megkülönbözteti;
  eredeti időbélyeg marad, nincs extrapoláció. 1000/256 pózos olvasás:
  0,924 → 0,082 CPU-s. [Benchmark](../../tmp/k12_20261226_resume/history_benchmark.json).
- Az aktív helyre navigálás külön host-hotspotja: a belső `spatial.context`
  és `spatial.query` minden célminősítéskor teljes capability discoveryt hívott,
  skillforrások AST-parse-zával és nem kapcsolódó eszközlekérdezésekkel.
  A [production profil](../../tmp/k12_20261226_resume/host_probe/host.raw)
  2469 mintájából 1292 a resolver/capabilities, 762 az AST-parse útján volt.
  A javítás a belső PublicRobotStateAdapter célzott read-descriptora;
  a tényleges World/Spatial minősítés minden fordulóban megmaradt. Explicit
  discovery továbbra is aktuális. A célzott teszt hibás katalógus/eszközfelderítés
  mellett is olvas, és nem gyárt hiányzó élő lokalizációt.
- Egy lezárási versenyben a resident már kilépett, mire a supervisor elengedte
  a ROS-igényeket. Az ACK ezt tévesen azonosságváltásnak minősítette. Kilépett
  processzhez most nem készül marker; az eredeti exit status megmarad.
  Élő, eltérő processzazonosság továbbra is hiba. Valódi subprocesszteszt védi.

## Kontrollált álló összevetés

Mindegyik ablak 60 s SDK/worker élet, saját object observerrel és FULL 5 Hz
capture-rel, pozitív mozgásmission nélkül. Nem fizikai vagy K12 elfogadás.
A folyamatcsoportok és a CPU2 saját költsége beleszámítanak a teljes hostba.

| Próba | Változás / mérési korlát | Aktív host CPU |
| --- | --- | --- |
| stationary3 | Demand-only/wire után; rövid Python-profilozással | 90,91% |
| stationary4 | Tartós robot_localization executor; rövid profilozással | 90,50% |
| stationary5 | 10 ms ROS idle wait; rövid GDB-s mintavétellel | 84,28% |
| stationary6 | Kísérleti egyszálú oneTBB; elvetve | 89,48% |
| stationary7 | Eredeti TBB visszaállítva; Pico 1 ms + előzmény-cache | 85,98% |

A TBB-kísérlet nem javított CPU-t: a SLAM p95 mérés→elfogadás kor
0,599 s-ról 0,965 s-ra romlott, 174 stale pose lett. A kód és telepített
plugin visszaállt, SHA-256 `7789e951598dc61a272473b697229db89f609b160a5d1bb0b8a7c5f479f6275d`.
Az eredeti scan/grid/solver paraméterek változatlanok. A későbbi stationary7
p95 kora 0,467 s; a magas CPU még nem szűnt meg.
[Eredeti álló artifactok](../../tmp/k12_20261226_resume/),
[stationary7 natív kivonat](../../tmp/k12_20261226_resume/stationary7/native_assessment.json).

## Új élő futások és a hosszú megállás

A `608afcd546344bc29cba735e919ead0e` futás aktív 10,16 s-a **92,88%** host
CPU-t használt. A lifecycle aktív és a query-timeout nulla volt, de a négy
sensor HOLD és három natív TF_ERROR ismét megszakította a helyre navigálást.
Az [eredeti kivonat](../../tmp/k12_20261226_resume/live2/nav2_timeline.json)
a megmaradt rejtett `.partial` MCAP pontos útját/hashét őrzi: strukturálisan
COMPLETE, canonical néven az ACK-verseny miatt nem publikálódott.
A külön megfigyelő azonos tracker-generációval túlélte a főskill release-ét;
ez kizárólag erre a fogyasztói határra bizonyíték.

A belső read-fix utáni `8bca8d7b71ff4928905da73d6cceeb09` futás még az
autonóm ablak előtt globális lokalizációs timeouttal állt meg. Az AMCL-jelölt
illeszkedése 0,367 volt a változatlan 0,45 kapuhoz. Az ezt követő motormentes
startup-izoláció 28 s körül elérte a READY-t. Ez nem bizonyítja, hogy minden
startuphiba CPU-eredetű. [Invokáció](../../tmp/k12_20261226_resume/live3/result.json),
[izoláció](../../tmp/k12_20261226_resume/startup_isolation/).

A `2512611f1f254b2f9928efc6a37b99c3` futás **144,17 s autonóm életet** ért el.
Négy emlékezett helyre visszatérést jelentett a behavior owner, közben egy RC
`REQUESTED_EXECUTION_UNPROVEN` eredménnyel megállt. A hiányos journal miatt a
negyedik visszatérés önálló forrása nincs lezárva. A felhasználó ehhez a futáshoz
**sokkal jobb, hosszabban stabil működést**, de középen több másodperces megállást
jelzett. Ez felülírja a korábbi próbákra vonatkozó rossz minősítést kizárólag az
új futás összehasonlító fizikai megítélésében; nem ötperces elfogadás.

A hosszú megállás közvetlen adatlánca az eredeti LIFE_READY-hoz viszonyítva:

- 63,45–94,6 s között a SLAM elfogadott pózainak száma 136-on maradt.
  Új eredmények érkeztek, de eredeti méréskoruk többnyire 0,55–0,98 s volt,
  így a változatlan **0,5 s** kapu helyesen elutasította őket.
- A scan-publikálás → natív pose-küldés ideje 0,44–0,83 s-ra nőtt;
  a DDS/callback szakasz sokkal kisebb. A késés a natív feldolgozás és
  ütemezés szakaszára szűkül, nem újracímkézett mérési időre.
- 64,8 s-tól hét TF_ERROR gyűlt össze; az RC 72,6 s körül befejezte a bounded
  próbát. A Brain ezután új natív mérést és ismét minősített lokalizációt várt,
  nem indította újra a visszavont mozgást. 99 s körül új helyre navigálás indult.
- A 64–93 s ablakban a SLAM főszála 10,76 s CPU-futás mellett 14,55 s futási
  sorra várást gyűjtött. Ez közvetlen ütemezési torlódás, de az egyes LiDAR/Pico
  hibákra továbbra sem általános oksági bizonyítás.

A teljes 144,17 s súlyozott CPU-átlaga **83,69%**, csúcsa **95,96%**.
Ezt **nem** tekintjük funkciómegőrző javulásnak: a vision/Following észlelés
93 s körül `camera frame completion lag exceeded configured bound` hibával
kiesett. Működő párhuzamos ownerekkel az ablakok **89,76–90,91%**, a kiesés
után 100–140 s között 70,81% volt. A host orchestration részesedése 3,29%;
eltérő terhelésű futásokból nem számolunk kontrollált megtakarítási százalékot.

Az utolsó megszakadás külön **lezárási versenyhiba**: 3574835682947 ns-kor a life
már befejezettnek látta a behavior-t; a következő döntés még 3574780152031 ns
idejű, NAVIGATE/ACTIVE/ACTUATION_REVOKED státuszt olvasott. A canonical STOP
csak 3574954749900 ns-kor tért vissza. A BehaviorSystem most a STOP idejére
visszatartja a látható COMPLETED állapotot és az új startot; explicit revoke
elsőbbségét a késői completion sem írhatja felül. A STOP nem tart lifecycle-lockot,
az olvasó nem blokkolódik. Két determinisztikus konkurens teszt védi a sikert és
a revoke elsőbbségét; a meglévő stophiba-teszt továbbra is kizárja a sikert.

Az eredeti MCAP rejtett `.partial` fájlban megmaradt, strukturálisan COMPLETE;
a sidecar véglegesítési timeout miatt nincs canonical publikáció. A journalban
22 jelzett evidence-drop és forráshiány van. Ez nem teljes capture-bizonyíték.
[Invokáció/source-hash](../../tmp/k12_20261226_resume/live4/result.json),
[CPU-ablak](../../tmp/k12_20261226_resume/live4/cpu_active.json),
[natív eredeti kivonat és hash](../../tmp/k12_20261226_resume/live4/native_timeline.json),
[független minősítés](../../tmp/k12_20261226_resume/live4/assessment.json): **S1/S3 FAIL**.

## Ellenőrzés és nyitott bizonyítás

Célzott life/perception/audio: 43; külön lidar/Pico: 185; Nav2/localization:
142 sikeres teszt. A belső read/release módosítás után 86 érintett regresszió
és az új célzott read-teszt sikeres. A lezárási barrier után life/behavior/
perception/memória/release: **79 passed**; a megerősített subprocessz release-pack
külön **4 passed**; `./r test`: **24**, `./r test release`: **34 passed**.
A fizikai követés/újrakeresés, landmark-változás, kontrollált restart,
fázisátmeneti minőség és a teljes 300 s/CPU-követelmény ettől még nem PASS.

A felhasználó a legutóbbi két rövid futás beszédét rendben találta. Több,
de továbbra is kevés haladást, megtorpanásokat és **rossz mozgásminőséget** jelzett.
Ezt külön fizikai elutasító bizonyítékként őrizzük meg; a program sikerflagje
nem írhatja felül.
