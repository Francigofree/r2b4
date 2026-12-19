# Follow Person: mérés, gyökérokok és refaktor

2026-12-20. Az eredeti fizikai futás nem valósított meg folyamatos követést.
Az aktív forrásban a képi identitás, a LiDAR-távolság és a követési action
életciklusa összekapcsolódott: rövid geometriai hiányból action-újraindítás,
tartós hiányból elveszett kötött ID lett. A refaktor ezeket szétválasztja.
Az offline szoftver- és ROS-ellenőrzés nem fizikai követési elfogadás.
Fizikai mozgást ebben a feladatban nem indítottam.

## 1. Eredeti bizonyíték és feldolgozási scope

Forrás: [v3_20261219_234128_5908_capture.mcap](../../runtime/captures/v3_20261219_234128_5908_capture.mcap).
SHA-256: `e3a8bfcc28e143f465d560ebb5aca9651758750f80f3b3c4f21aa2fff498c5d9`.
Méret: 40 068 523 bájt. Mind az 1633 eredeti üzenet helyben feldolgozva;
42 chunk, adat-/summary-/chunk-CRC érvényes. Időtartam 53,108 s,
monotonic intervallum `1185850206989..1238957831817` ns.

| Tárolt tartalom | Darab / scope |
| --- | --- |
| Runtime/config snapshot | 1 |
| Mintavett Core tick | 242, 5 Hz; 2387 fizikai runtime tickből |
| Event | 1390 |
| Following observation | 203, ebből 202 elérhető |
| Navigation decision | 89 változásesemény |
| Public runtime event | 1042: 1017 observation, 16 behavior, 7 interface, 1 skill, 1 observer |
| Host telemetry | 53 |
| Timing / capture lezárás | 1 / 1 |
| Nyers kép / raw LiDAR / checkpoint | Nincs rögzítve; nem is volt kért raw scope |

A capture teljes a kért scope-jában; nincs capture-ingress vagy session
adatvesztés. A 242 lezárt Core-döntés önálló replaye lehetséges; a kihagyott
tickek, a ROS vezérlő és a vision inference nem rekonstruálhatók belőlük.
Az elérhető Following snapshotok közül 191 tartozik az FP missionhöz.
A teljes nyers kép és scan hiánya miatt a valódi detektálási recall, az egyes
LiDAR-felületválasztások helyessége és a fizikai személyazonosság utólag nem
bizonyítható. Nyolc runtime track nem bizonyít nyolc külön embert.

Helyi reprodukciós feldolgozás és tömör eredmények:
`tmp/follow_refactor_capture/analyze.py`, `metrics.json`, `timeline.json`,
`recorded_config.json`. Az eredeti MCAP változatlan mérési forrás.

![Az eredeti felvétel idővonala](assets/20261220_follow_person_timeline.png)

Az ábra mintavett megfigyeléseket mutat. A piros kötött ID és a kék aktuális
spatial ID-k eltérése közvetlenül látható; az alsó panel végső host kerékcél,
nem folytonos PWM- vagy fizikai sebességmérés.

## 2. A teljes aktív lánc és a mért eredmények

| Határ | Production bekötés | Eredeti futásból igazolt tény |
| --- | --- | --- |
| Kamera → detektor | [vision owner](../../r2b4_perception/vision_owner.py), [LiteRT](../../r2b4_perception/litert_person_detector.py), [hardver](../../conf/hardver.json) | IMX708 wide NoIR, 640×360 lores, 16 fps, EfficientDet Lite0, egy inference-szál. 602 feldolgozott detektorframe, ebből 292 üres eredmény. |
| Vision → perception | [eredeti mérési és completion-idő](../../r2b4_perception/person_detection.py), [közvetlen socket](../../r2b4_orchestration/vision_client.py) | 770 fogadott vision state; 0 jelzett queue-drop. A 191 megőrzött különböző kép completion–measurement késése: medián 103,6 ms, p95 144,7 ms, max. 213,8 ms. Ez nem tiszta inference-idő. |
| Encoder/IMU → lokális odometria | [periféria-owner](../../r2b4_hardware/peripheral_owner.py), [lokalizáció](../../v3/robot_localization_bridge.py) | A Following 0 odometria-elutasítást jelez, azonos source/session/odom epoch. Sampled odom-kor medián 74,8 ms, max. 151,9 ms. |
| LiDAR → ROS scan | [SLAM bridge](../../r2b4_hardware/slam_toolbox_bridge.py), [scan callback](../../r2b4_navigation/navigation_bridge.py) | 383 követési scan. A producer midpointjára deskewelt, base-hez igazított scanből lesz ROS LaserScan; az eredeti sugársorrendet a ROS rebin nem őrzi. Sampled scan-kor medián 216,0 ms, p95 288,5 ms, max. 354,7 ms. |
| Kép/scan/pose → térbeli személy | Korabeli `PersonTracker` és [fúzió](../../r2b4_perception/person_fusion.py); most [ObjectLocalizer](../../r2b4_perception/object_localization.py) | 310 nem üres feldolgozott képre 211 térbeli frissítés jutott. A 83 megőrzött legutóbbi fusion-pár abszolút skew-ja medián 73,7 ms, max. 145,2 ms. Ez a mintavett párok, nem minden feldolgozott kép eloszlása. |
| Személy → FollowObject action | [Following kötés](../../r2b4_perception/following_perception.py), [ROS bridge](../../r2b4_navigation/navigation_bridge.py) | 5 dispatch, 5 cancellation; összesen 35 natív vezérlőkimenet. Utolsó natív parancs `1210505779474` ns-nál. |
| Guidance → Motion Core | [Nav2 transport](../../r2b4_navigation/transport.py), [L6 acceptance](../../v3/layers/_l6_nav2.py) | A 196 FP Core-minta: 186 NAV2_STALE, 2 PENDING, 7 ACTIVE, 1 LOCALIZATION_HOLD. |
| Core → Pico → mozgás | [FinalSafetyGate](../../r2b4_motion/safety.py), [Pico firmware](../../firmware/pico_drive/src/drive_core.c) | 7 sampled ALLOW; 189 ACTUATION_REVOKED az FP alatt. Encoder delta bal 354, jobb 635 count; lokális odometriapálya 0,0705 m, max. elmozdulás 0,0704 m. |

A Pico sampled feedbackjében 235/242 `LEASE_EXPIRED`, 238/242 STOP_LATCHED
állapot van; az ARM epoch 11-ről 23-ra nő. Két mintában ACTIVE és nem nulla
PWM is megmaradt, max. bal 215 627, jobb 287 040 ppm. A host mérési források
tehát fizikai kimenetet és rövid mozgást is mutatnak. A gyakori tiltás
együtt jár a megszűnő guidance-dal; ezekből nem állítunk önálló, bizonyított
MCU hardverhibát. A ritkított capture nem ad teljes alkalmazási ACK- vagy
stop-latencia-idővonalat.

Az SDK 30 s kért végrehajtási idő után `REQUESTED_DURATION_REACHED` állapotot
adott, `goal_satisfaction=UNASSESSED` mellett. Ez időtartam-teljesítés,
nem a követési minőség elfogadása.
Az eredeti FollowPerson envelope legfeljebb 0,25 m/s és 0,3 rad/s volt;
az acquisition küszöb 0,6, a detector/retention küszöb 0,45.

## 3. Bizonyított gyökérokok és külön kezelt kockázatok

**G1 — Az identitás a sikeres térbeli fúziótól függött.** A régi aktív
tracker csak sikeresen kiválasztott LiDAR-felületből frissítette a személyt.
Az egymásba fonódott képi overlap / predikciós residual / support-radius
asszociáció bizonytalan range esetén a jó képi észlelésből sem tartott fenn
identitást. 500 ms után a spatial track kikerült az aktív halmazból, 2,5 s
után a dormant memória is megszűnt. A futás nyolc külön runtime ID-t őriz.
Az egyes elvesztések pontos fizikai oka nyers adatok nélkül nem osztható
fel detektor-, ROI-, range- és takarási hibára; a szerkezeti függőség viszont
közvetlenül a production forrásból bizonyított.

**G2 — A helyesen rögzített célazonosság helyreállíthatatlan lett.** Az első
megőrzött kötés `1207149063945` ns-nál `person-2:2d7304efa005e86e033080f4`.
Az utolsó kötött térbeli mérés `1209812489000`, lejárata `1210162489000` ns.
A `1210164046531` ns hold ezt a lejáratot jelzi. Ezután más, friss
spatial trackek keletkeztek, de a kötés a régi ID-n maradt; a 191 mission
snapshotból 139 TARGET_NOT_OBSERVED. Másik emberre automatikusan átkötni
hibás javítás lenne: a szükséges megoldás az identitás önálló fenntartása,
és tényleges lejárat után explicit sikertelenség.

**G3 — Rövid méréskiesésből action-churn keletkezett.** A korábbi
`target=None → STALE → cancel → terminal fence → 150 ms settle → új action`
út minden range-lejárat után újrakezdte a natív szabályozást és szűrést.
A mért öt dispatch/cancel ezt a kódutat járta. Ez többlet szünetet és
újraindulást ad a már eleve szakaszos motion authorityhoz.

**G4 — A mérési és action-időkorlát azonos fogalomként szerepelt.** A natív
`detection_timeout=0.35` ugyanazt a rövid intervallumot kapta, mint a friss
kép/range mozgási érvényessége. A bridge még a natív waiting/resume működése
előtt cancelált. A robotnak rövid takaráskor meg kell állnia; a követési
feladatot ettől nem kell újra létrehozni.

**Forrásból igazolt további hibák/kockázatok:** a target topic subscriberét
a natív szerver az action elfogadása után hozza létre. Egy egyszer kiküldött
volatile minta ezért elveszhet; az indulásban ez megengedett race, a konkrét
futás minden dispatchére nem bizonyított. A régi vízszintes ROI-fúzió a kamera
irányát a base origóból értelmezte, miközben az aktív optical center 5 cm-rel
előrébb van. Ennek range-függő parallaxisát a refaktor figyelembe veszi.
A 150 ms kép/scan skew és a scan midpoint egy mozgó emberre továbbra is
mérési közelítés; ego-motion kompenzáció nem ember-motion kompenzáció.

**Nem igazolt fő ok:** kalibrációcsere, odometriai epoch-keveredés,
capture-adatvesztés, tartós szenzorhalál, Nav2 controller crash vagy térképi
akadály miatti planner-blokkolás. A Following lokális odom-frame-et használ,
nem a globális Smac útvonalát. A TF-kor mediánja 73,5 ms, p95 142,7 ms,
maximuma 390,4 ms; egyes TF-kiesések lehetségesek, de a megőrzött bridge
navigation error lista üres. Ez nem indokol általános timeout-emelést.

A host CPU sampled mediánja 88,0%, max. 96,0% a teljes négymagos gépen;
temperature max. 60,6 °C. Az IDE-ben jelzett külön CPU2 fájl 15 s-os
kiegészítő ablaka visionre 94,7%, Followingra 32,1%, lokalizációra 31,5%,
Motion Core-ra 30,1% **egy magra** normalizált átlagot ad. A névtelen
worker-csoportot nem soroljuk önkényesen capture-höz. Ez terhelési kockázat,
nem önmagában bizonyított scheduling-gyökérok.

**A komponált ellenőrzésben feltárt további integration-hiba:** az FP → STOP
→ RC váltásban a [Nav2 kliens](../../r2b4_navigation/transport.py) közös
`(worker_generation, command_sequence)` watermarkja megmaradt, mert a
közvetlen endpointváltást figyelte, a köztes `submit(None)` utáni váltást nem.
Ha a Following worker generációszáma nagyobb volt a navigation workerénél,
az RC új, helyes csomagjait eldobta. A reprodukcióban a navigation bridge
274 parancsot adott, miközben a Core 29,9 s-ig PENDING maradt. Ez külön,
forrásból és valódi socketes regressionből igazolt kompozíciós hiba; nem
állítjuk az eredeti FP-futás okának. A watermark most végpontonként él,
STOP-on át is megőrzi az adott producer sorrendjét. A másik owner késői
csomagjai továbbra sem revokálhatják az aktuális ownert.

## 4. Külső kutatás és költség–haszon döntés

A vizsgált célkörnyezet aarch64 Raspberry Pi 5 / IMX708 / RPLIDAR C1,
system Python 3.11 + NumPy 1.24.2 / SciPy 1.10.1, külön Jazzy ROS Python
3.12.16 + NumPy 2.5.4. A Following upstream revision
`f4108e5b1c2bce804a1aa0c7be6673a8eb4a1501`, a Jazzy 1.3.13-mal azonos;
nem feltételeztünk Rolling API-kompatibilitást.

| Hivatalos forrás / jelölt | Döntés és indok |
| --- | --- |
| [Nav2 Following Server](https://docs.nav2.org/rolling/configuration_and_development/configuration_guide/others/configuring_following_server/), [pinnelt forrás](https://github.com/ros-navigation/navigation2/tree/f4108e5b1c2bce804a1aa0c7be6673a8eb4a1501/nav2_following/opennav_following) | Megtartva: egy FollowObject action, topic-alapú dinamikus target, natív célszűrés, stand-off és SmoothControlLaw. A hosszabb detection timeout csak action/identity-várakozás; a rövid eredeti range lejárat külön marad. Forgó keresés és rejtett hibaretry továbbra sincs engedélyezve. |
| [Norfair 2.3.0](https://github.com/tryolabs/norfair/tree/v2.3.0), [függőségek](https://github.com/tryolabs/norfair/blob/v2.3.0/pyproject.toml) | Jó általános, BSD licencű MOT-jelölt, de NumPy `<2` korlátja ütközik a meglévő ROS prefixszel. Képkockaszámláló-alapú filter/lifecycle adapterezése is szükséges lenne a mért másodperces szerződéshez. Ez itt nagyobb teljes költség. |
| [ByteTrack referencia](https://github.com/FoundationVision/ByteTrack) | A kis pontszámú boxok második asszociációs menete hasznos lehet; a jelen capture a 0,45 alatt eldobott boxokat nem őrzi. Nem igazolható, hogy egy detektorküszöb-csökkentés javítaná a valódi precision/recall-t. Nem hoztunk be YOLOX/PyTorch inference-stacket pusztán trackingért. |
| [OpenCV KalmanFilter](https://docs.opencv.org/4.5.5/dd/d6a/classcv_1_1KalmanFilter.html), [SciPy globális assignment](https://docs.scipy.org/doc/scipy-1.10.0/reference/generated/scipy.optimize.linear_sum_assignment.html) | Kiválasztva: változó eredeti dt-vel futó natív Kalman-primitív és optimalizált globális hozzárendelés. Kis, általános saját MOT-integráció marad; ez nem kész külső MOT-stack átvétele. Nem marad saját alfa–béta szűrő vagy greedy képi ID-asszociáció az aktív FP úton. |
| [Autoware image projection fusion](https://autowarefoundation.github.io/autoware_universe/main/perception/autoware_image_projection_based_fusion/) | Az időbélyeg szerinti collector és külön ROI/cluster felelősség jó referencia. Teljes 3D PointCloud/Tier4 pipeline telepítése a C1 egyetlen lézersíkjához aránytalan; a kis planar range-adapter indokolt saját rész. |
| [ROS2 leg detector](https://github.com/mowito/ros2_leg_detector), [DROW3 / DR-SPAAM](https://github.com/RWTHVision/2D_lidar_person_detection) | Nem azonos, olcsón cserélhető általános object owner: tanított lábmagasság-/scanprofil, modell és esetenként új PyTorch pipeline kell. A referencia friss ROS2 adaptációt is jelez, de az R2B4 C1 profiljára nincs átvett elfogadási bizonyíték. |
| [SPENCER](https://github.com/spencer-project/spencer_people_tracking), [CROWDBOT](https://github.com/VisualComputingInstitute/CROWDBOT_perception) | Hasznos multimodális referencia, de ROS1/nodelet illetve Jetson/TensorRT-orientált teljes stack; a most szükséges kis identity/range szétválasztásnál nagyobb migrációs és karbantartási teher. |
| [IMX708 hardver](https://www.raspberrypi.com/documentation/accessories/camera.html), [IMX500 AI Camera](https://www.raspberrypi.com/documentation/accessories/ai-camera.html) | A meglévő IMX708 nem az IMX500 on-sensor inference hardvere. Új hardver nélkül nem számolunk ingyenes kamerás neurális gyorsítással. A meglévő LiteRT inference marad megosztott, egyetlen workerrel. |

A ROS prefixben telepítve és ténylegesen végrehajtva: OpenCV headless
4.11.0.86 + SciPy 1.17.1, a meglévő NumPy 2.5.4 megtartásával.
Reprodukció: [following-requirements](../../deploy/following-requirements.txt),
[build](../../deploy/build_nav2_following.sh). GUI, új processz és második
neurális modell nem szükséges.

## 5. A végleges működés és eltávolított logika

Az általános [ObjectDetection](../../r2b4_perception/object_detection.py)
osztályt, pontszámot és boxot ad. Egy inference minden támogatott osztályát
használhatja a megosztott owner. A személyes SDK/fotó/legacy adapterek
szűrt nézetet kapnak, megfelelően együtt szűrt geometriai projekcióval.

Az [ObjectTracker](../../r2b4_perception/object_tracking.py) legfeljebb 16
objektumot tart: OpenCV Kalman, eredeti dt, SciPy globális assignment,
osztálykapu és kétértelmű képi egyezések visszatartása. A robot yaw-jának
folytonos, közös frame-en belüli unwrapja kompenzálja a domináns fordulást.
A robot transzlációja/mélységfüggő parallaxis és az appearance-ReID nincs
általánosan megoldva; kereszteződő, megkülönböztethetetlen embereknél nem
ígérünk garantált személyazonosságot.

Az [ObjectLocalizer](../../r2b4_perception/object_localization.py) külön
őrzi a képi időt és az eredeti range időt/lejáratot. A planar ROI-fúzió
kiválaszthat egy felületet, vagy explicit visszatarthatja a range-et.
Megmarad a két időpontra interpolált eredeti odometria, a 150 ms skew-kapu,
az eredeti scan-expiry és az összes pályára szimmetrikus pontütközés-vizsgálat.
A régi support-radius-intervallumokkal összefont identitásválasztás,
alfa–béta függés és FP dormant spatial ID-allocator kikerült az aktív útból.
A használatlanná vált `associate_person_candidates` törölve; a történeti L4
tracker megmarad a saját fogyasztóinak, de a Following nem használja.

Az [ObjectPerception](../../r2b4_perception/object_perception.py) az egyetlen
igény-/epoch-/receive-owner. A [FollowingPerception](../../r2b4_perception/following_perception.py)
csak a személy és a mozgásigény kötését adja hozzá. Saját demand elengedése
megőrzi más kliens igényét és trackjeit. Az új `ObjectClient` általános
`OBJECT_*` műveletekkel, az SDK observer `coco-N` címkével használható.
Az erőforrás betöltése readiness előtt történik, nem az első mozgáskérésben.

A [bridge](../../r2b4_navigation/navigation_bridge.py) rövid range-hiánynál
azonnal STALE-t küld, de megtartja a natív actiont. A visszatéréshez új,
friss mérés kell; a measurement fence az előző, már visszavont mérés késői
proposalját sem engedi vissza. A target ugyanazzal az eredeti idejével
20 Hz-en ismételhető a subscriber indítási race ellen. Hosszú ID-vesztés,
STOP, heartbeat-/owner-vesztés és hard native zero továbbra is revokál.
A Motion Core / FinalSafetyGate / Pico motorút és a canonical CommandGateway
nem kap második pozitív authorityt.

## 6. Ellenőrzések és nyitott elfogadás

| Vizsgálat | Eredmény és tényleges scope |
| --- | --- |
| `./r test` | 24 PASS; kötelező kis robot-contract gate |
| `./r test release` | 34 PASS; a végső transport-fix után is |
| Célzott perception / ownership / Nav2 tesztek | 105 PASS a kapcsolódó csomagon; a végső transport- és object-fence ellenőrzés 67 PASS. Egy része átfed, a számok nem összeadandók. |
| Eredeti MCAP Core-replay | 242/242 MATCH, L1–L12 megőrzött lezárt input/state; kihagyott tick nem rekonstruált |
| `follow_person_occluded`, ROS/Pico, 12 s | PASS, 1,421 m virtuális pálya, 0 collision, 204 elfogadott proposal; ugyanaz az ID a rövid takarás előtt/után. Egy startup TF-hold külön action-restartot okozott; a takarás miatti restart nem volt. Replay MATCH. |
| 4 s takarás, ROS/Pico | A safety/identity-loss eset PASS: `TARGET_IDENTITY_EXPIRED`, egy dispatch/cancel; a visszatérő kép után sincs automatikus mozgás. Core-idő: 4,12 s ACTIVE, 2,24 s STALE, 5,56 s FAILED. Ez szándékosan megszakított követés, nem sikeres követési feladat. Replay MATCH. |
| Önálló Room Cruise, ROS/Pico, 15 s | PASS, 3,254 m virtuális pálya, 0 collision, replay MATCH |
| Komponált FACE → FP → STOP → RC, végső forrás | PASS: mindhárom phase és az observer fennmaradása igazolt, skill SUCCEEDED, final STOP és virtuális megállás, 0 collision, 146 Core-minta MATCH. A részskill teljes System Validation verdictje INCONCLUSIVE a külön nem lefedett epoch/safety/capture esetek miatt. |
| Objektum-localizer költség | Szintetikus 600 frame, két objektum, 726 scanpont: medián 1,743 ms, p95 2,269 ms wall; átlag 1,821 ms process CPU/frame. System Python 3.11, inference/DDS/hardver nélkül; nem élő A/B gyorsulásmérés. |
| Numerikus ABI | Az actual ROS Python 3.12 / NumPy 2.5.4 prefixben is futott tracker és a ROS-szimuláció |

Eredeti futás eredményei: `tmp/follow_refactor_capture/`; szimulációk:
`tmp/fp_sim/run/`, `tmp/fp_long/run/`, `tmp/fp_rc/run/`, `tmp/fp_cmp2/run/`.
Ezekben eredeti szimulációs MCAP, source/config lenyomat és replay eredmény
marad. A PASS modellezett integrációt igazol, nem új fizikai mérést.
A végső komponált forráslenyomat
`e68fbfe14ea3e51c7c8981425c4b8d135841b69b779c83c9a87e14c214b0063e`.
Az első komponált próbát forrásmódosítás közben indítottam, ezért annak
source-bindingja érvénytelen; a közben feltárt RC-hibát külön reprodukáltam
és javítottam, majd a rögzített végső forráson megismételt próba sikerült.

Az eredeti fizikai futás detektálási és geometriai minőségének független
elfogadása hiányzó raw bizonyíték miatt továbbra is INCONCLUSIVE. A valódi
stabil, természetes követés új, külön engedélyezett fizikai futást igényel.
