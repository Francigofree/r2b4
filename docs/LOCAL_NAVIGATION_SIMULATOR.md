# Lokális navigációs szimulátor

[Dokumentációs térkép](README.md) · [konfigurációs kísérletek](ROBOT_MOTION_EXPERIMENTS.md)

A [`r sim`](../tools/navigation_simulator/__main__.py) virtuális device edge-et
és motor-sinket kapcsol a production Motion Core-hoz. Valódi izolált
SLAM Toolbox/Nav2 folyamatokat használ, Gazebo nélkül. Nem komponál fizikai
motor/GPIO/szenzoradaptert. A source/config és a telepített ROS-prefix együtt
szükséges; `doctor` ellenőrzi az előfeltételeket processzindítás nélkül.

A szimulátor a [GOLDEN roadmap](AGENTIKUS_KEPESSEGEK.md) meglévő motormentes
eszköze. HYPERACTIVE LIFE/GOLDEN scenario még nincs bekötve; ezt a production
SDK/worker úton kell célzottan támogatni, független truth/validator mellett.
A korábbi általános fizikai refaktor nem külön aktív program. Az opcionális
[`--drive-model pico`](../tools/navigation_simulator/pico_servo.py) sink a firmware
közös C-magját, motor-planjét és a meglévő host session/final-permit útját használja;
a plant és truth ettől független marad. Az alapértelmezett `duty` mód megmarad.
A meglévő map-save/load és eltérő kezdőhelyes próbák megmaradnak.
A `--skill` jelenlegi választéka rögzített; új összetett skillhez a
[CLI](../tools/navigation_simulator/__main__.py) és a
[SkillSession](../tools/navigation_simulator/skill_session.py) célzott átvezetése
kellhet. A `composed` scenario a meglévő `validate_behaviors` fázisváltását
vizsgálja; a feltételes M1-hez a `patrol_greet` scenario és skill tartozik.

## Adatút

```text
virtuális kerék/PWM plant → encoder/IMU/raycast LiDAR → TickInputs → Motion Core (L4 nélkül)
             ↑                                                ↓
             └────────────────── virtuális motor-sink ──────────┘
scan + completed L3 odom → production SLAM bridge/SLAM → map/pose
                                                   → Nav2 → guidance → TickInputs
```

A [runtime](../tools/navigation_simulator/runtime.py) a production launchereket,
geometry override-ot, transportokat és bridge-eket használja. A globális
lokalizáció SLAM-ból tér vissza; a plant truth nem ad ingyenes globális fixet.
EXPLORE a production frontier/coverage/recovery ágra jut.
Az aktív `robot_localization` provider esetén ugyanaz a külön ROS EKF-owner
kapja a virtuális kerék/IMU méréseket, a szimulátor saját domainjében.
L3 a valódi külső eredményt fogadja; truth-póz nem helyettesíti a becslőt.
A továbbadott SLAM-odometria az eredeti becslési időt őrzi. A source binding
a lokális adaptert, bridge-et, EKF-binárist és YAML-t is tartalmazza;
`doctor` az aktív provider telepítési fájljait is ellenőrzi.

A ROS becslő faliórája és a 20 ms-os plant-lépések eltérhetnek. A runtime
legfeljebb 32 eredeti külső eredményt tart vissza a saját becslési idejéig;
nem restampel vagy ad új mérési életet. A relatív LiDAR-intervallum csak a
lezárt lokális pose-history végpontjáig jut be. A SLAM posterior a production
session/generation identityt viszi át. Ezek mérési idő- és lineage-határok,
nem truth-alapú lokalizációs javítások.

## Mentett validációs skillek

A `--skill system_validation`, `validate_navigation` és `validate_behaviors`
a production host/socket/worker/invoke utat használja a virtuális canonical
gatewayhez. A `validation.context` az aktuális source/config kötést és az adott
scenario szemantikus tervét adja. Az adapter a szükséges finite navigate, időzített FACE,
RC/FP, prepare/session és STOP műveleteket támogatja. A régi `room_cruise`
belépő megmarad. Személyt tartalmazó scenarióban az observer ugyanahhoz az
explicit virtuális VisionMediaServerhez kapcsolódik, amely a Followingot
ellátja. Hiányzó virtuális socketnél fizikai owner indítása tiltott;
a nem támogatott observation művelet elutasul.

A `composed` scenario `--skill system_validation` vagy `validate_behaviors`
útján FACE → FP → Room Cruise fázisokat futtat egy invokációból. A fázisok
között saját behavior-STOP és későbbi nulla Core-kimenet szükséges; a külön
observernek ugyanabban a generációban új eredeti frame-et kell kapnia.
Az opcionális `skill_phases` 2–4 véges fázist adhat meg személyes scenarióban.
Ez ideális virtuális detektoradat, nem fizikai kamera- vagy recall-elfogadás.

A `patrol_greet` scenario `--skill patrol_greet` útján a production összetett
skillt futtatja: 15 s RC-végrehajtási idő, 2 s-os emberellenőrzés, legfeljebb
15 s megközelítés, 4 Hz kamera, majd a maradék RC. A sikeres kapu a PATROL → APPROACH/REACHED
→ GREET → RESUME eredményt és pozitív kezdeti/folytatott RC-időt követeli.
A személyállapot is az izolált Following socketről jön, automatikus fizikai
ownerindítás nélkül. Kizárólag a `greet` részskill helyettesített: `SIMULATED`
audioeredményt ad, valódi TTS-t vagy hangszórót nem indít. A source-kötés az
új skillt és a személyvalidáció/kliens forrását is tartalmazza.
A virtuális adapter ellenőrzi a STOP melletti `motion.release` hívást;
a szimulátor közös izolált ROS-stackjeit végig futtatja, így a fizikai
fázisonkénti service-teardown terheléscsökkenését nem bizonyítja.

A simulator `status=PASS` az adott scenario funkcionális elvárásait jelenti.
A `system_validation.verdict` ettől külön szerepel: kihagyott kötelező komponens,
összetett transition vagy hibaeset mellett INCONCLUSIVE. A capture-integrity és
sampled replay külön, véglegesített artifactból értékelhető. A native producer
attach/detach topológiáját a külön SDK/producer integrációs teszt ellenőrzi;
az itt előállított virtuális mérési lánc ezt nem helyettesíti.

## Parancsok

```bash
./r sim doctor
./r sim simulate --scenario room
./r sim simulate --scenario room --drive-model pico
./r sim simulate --scenario explore --drive-model pico --skill room_cruise
./r sim simulate --scenario room --drive-model pico --skill system_validation
./r sim simulate --scenario follow_person --drive-model pico --skill validate_behaviors
./r sim simulate --scenario patrol_greet --drive-model pico --skill patrol_greet
./r sim simulate --scenario face_person --drive-model pico --output tmp/EGYEDI_FACE
./r sim simulate --scenario follow_person --drive-model pico --output tmp/EGYEDI_FP
./r sim simulate --scenario follow_person_occluded --drive-model pico --output tmp/EGYEDI_FP_TAKARAS
./r sim simulate --scenario corridor
./r sim simulate --scenario room --save-map --output tmp/map_build
./r sim simulate --scenario room --restore-map tmp/map_build/run/slam_map --initial-pose 0 0 0 --output tmp/map_restore
./r sim simulate --scenario docs/examples/local_navigation_fault.json
./r sim analyze CAPTURE.mcap
./r sim analyze CAPTURE.mcap --summary-only
./r sim replay CAPTURE.mcap
./r sim scenario CAPTURE.mcap
./r sim autotune --variants 2 --budget-s 600
./r sim regression --baseline REGI/result.json --scenario room
./r sim watch --baseline REGI/result.json --max-runs 20
./r sim stress --scenario explore --repeat 10
```

A `--save-map` virtuális STOP után, az owned ROS stack leállítása előtt menti
a natív gráfot és a hash-ellenőrzött map-id-t. A `--restore-map` külön új ROS/V3
futásban, ugyanazt a production bridge-et használva lokalizál; `--slam-mode mapping`
a továbbépítés. Nincs ingyenes globális fix vagy fizikai motor-output. Eltérő kezdőhelyű
visszatöltésnél a scenario `map_origin: [x, y, yaw]` a virtuális lokális világ
origójának **ground truth** helyét adja a mentett térképen, kizárólag a hibametrikához.
A szoba/falak továbbra is a virtuális lokális világban megadottak; ennek megfelelő
eltolásuk/forgatásuk a scenario készítőjének feladata. A `--initial-pose` külön,
indulási hint, amely eltérhet a valós helyzettől; nem ground truth vagy szenzorfix.

Az M2 `--skill teach_place --place-id room:home` futás visszatöltött,
lokalizált térképen a production helytanítást és tartós mentést végzi, pozitív
mozgás nélkül. A `--skill go_to_place --place-id room:home --memory-from
ELOZO/run/runtime/public_world/state.json` egy új hostba olvassa vissza ezt a
memóriát, és a mentett azonosító feloldásával navigál. Mindkét skillhez kell
`--restore-map` és `--initial-pose`; a támogatott scenario behavior `navigate`.
Az utóbbi futás scenario-célja csak a független plant-elfogadás mércéje,
a navigáció koordinátáit a tanított fact adja. Az izolált SLAM-ownerek tényleges
státusza jut a production SpatialService-be; a teszt nem gyárt GOOD lokalizációt.
A `result.json` `place_memory` mezője az importált és az új tartós fájlra mutat.

Az `--output` új könyvtár; default egyedi `tmp/nav_sim_*`.
A `simulate` véges futás, `fault` annak aliasa. A pontos opciók:
`./r help sim`. A watch/stress/autotune CPU- és tárhelyigényes; itt nem futtattuk őket.
Egy hiba utáni automatikus mozgásos live próbát egyik parancs sem jelent.

A `--skill room_cruise` az `explore`/más `roomcruise` scenario fölött a valódi
mentett Python-source-ot, SDK/socketot és a production host dispatch/worker
életciklusát használja. A virtuális sessionadapter kizárólag az intentet adja
a meglévő canonical gatewaynek; időkorlátja egyszeri, STOP-ja ugyanazon záron
vonja vissza a további publikálást. A natív Nav2/SLAM/EKF és Pico-modell marad.
Sikerhez a worker véglegesített `SUCCEEDED` és saját `COMPLETED` eredménye is
kell. A scenario időtartama az execution-intervallum; a mért active idő
előkészítési/várakozási időt is tartalmazhat. A futás faliórához ütemezett.
Az alap capture 5 Hz. Minden megőrzött Core-döntés eredeti lezárt inputtal,
azonnali előállapottal és összehasonlítandó eredménnyel kerül az MCAP-be.
A replayer minden mintát saját előállapotából számol újra; a köztes tickeket,
a skillt és a ROS-t nem futtatja újra. A `--capture-hz 50` külön, motormentes
sensor-debug lehetőség. A teljes virtuális truth-timeline továbbra is 50 Hz-es,
és külön artifact; nem pótol replay-inputot.

A `face_person` ugyanazon külső személy-ownerből kap javaslatot, mint FP.
A kapu nulla kért transzlációt és az aktuális release-tolerancián belüli végső
szögeltérést követel. Az ideális kamera nem bizonyít fizikai detektor-recallt.

## Modell, hibák és elkülönítés

A [scenario](../tools/navigation_simulator/scenario.py) validálja a véges világot,
seedet, célt, falakat, mozgó akadályokat, plantet, faultokat és expect feltételeket.
Beépített példák: room, corridor, dead_end, moving_obstacle, lidar_dropout, explore,
follow_person, follow_person_occluded.
A geometriát és a kalibrációs görbéket a feloldott robotconfig adja; kerékválasz,
traction és zaj a modell feltételezése. Ütközés lezárja a próbát; nincs
kontaktmechanika vagy bizonyított talajmodell.

A `followperson` behavior explicit `person` leírása `x_m`, `y_m`, `vx_mps`,
`vy_mps`, `radius_m` és rendezett `occlusion_s: [[kezdés, vég], ...]` mezőket kér.
A választható `confidence_s: [[kezdés, vég, confidence], ...]` legfeljebb nyolc,
rendezett és diszjunkt intervallumban módosítja a virtuális detektor score-ját;
egyébként 0,95. A tracking-jelöltek és a normál jelenlét-detekciók az aktív
vision-config külön küszöbei szerint készülnek. Ez a gyenge detekciók
end-to-end illesztését ellenőrzi, a fizikai detektor felismerési arányát nem méri.
A személy egyaránt raycast- és collision-geometria. A 10 Hz-es ideális kamera
csak bearinget ad; a távolságot a production L4 társítja a LiDAR-hoz. Köztes
tick nem fiatalítja meg a detekciót. Takaráskor friss üres detekció érkezik,
a fizikai test megmarad; ez nem kamera-adatkimaradás. Fal is takarhatja a célt.
A timeline megőrzi a személy középpontjának truth-távolságát és az FP evidence-et;
a középponti stand-off RMS nem azonos a LiDAR-felület tracking-hibájával.

Az új scenario végrehajthatósága nem FP-elfogadás. A
[2026-12-09-i audit](analysis/20261209_follow_person_audit.md) az aktív full Nav2
konfigurációban `LOCAL_COSTMAP_MISSING` miatt blokkolt FP-előremenetet mért.
Az álló robot végső STOP-ja nem személyvesztési fékút-bizonyíték.

A Pico-mód natív `cc` fordítót igényel; a kis C-kötés és a közös firmware-források
könyvtára a futás saját outputjába fordul, eszköznyitás nélkül. A modell 1 kHz-en
kapja a plantből kvantált X4 countokat, ugyanott fut az encoder-becslés, FF/PI és
motor-plan. A bounded memóriakapcsolaton a production codec/session/clock-mapping,
`PicoFinalPump` és `PicoEncoderSource` marad; a V3 a valódi typed MCU-feedbacket
és eredeti ablakhatárokat kapja. Inicializáláskor csak DISARMED acquisition/CONFIG
fut; ARM-ot kizárólag friss canonical L12 motion permit indíthat az owner
zéró helyreállítási lépéseként. Nemnulla GOAL-hoz új, aktuális MCU-epochra
lezárt permit kell. A firmware lease-e
host tick nélkül is lejár. Nincs második host PI vagy m/s-ként értelmezett duty.
A sebességzajt (`encoder_noise_mps != 0`) ez a count-alapú modell elutasítja.

A DRC1 görbe első, nulla sebességű pontja a canonical fenntartó PWM-et viszi át;
a pontkapacitás ezt is tartalmazza (legfeljebb 31 pozitív pont nem nulla floorral).
A nulla cél továbbra is LOW/LOW; a görbe nem ad állóhelyzeti PWM-et. Régi,
csak pozitív pontokat tartalmazó blob olvasható marad az új firmware-rel;
az új anchort a régi firmware elutasítja; az összetartozó host/firmware párhoz
új build szükséges.

A raycast LiDAR pillanatnyi scanmodell, minősített virtuális sugáridővel és nulla
időbizonytalansággal. A production irányonkénti safety-redukció dolgozza fel;
a delay/drop nem írja át az eredeti mérési időt. Az ideális IMU mintaideje is
explicit. Ezek virtuális modellfeltevések: nincs gördülő C1-scan, mozgási deskew,
valódi USB-jitter, PIO/DMA, elektromos vagy fizikai watchdog-minősítés. Az
MCU-időablak és az IMU teljes intervallumának közös L3 kapuja itt sem kerülhető meg.

A live 74-es ROS domain tiltott, a default simulator domain 75. Külön socketek,
command-mailbox, státusz, log és domain-lock tartozik a futáshoz. A saját
process groupok, RSS/pacing budget és cleanup a runtime részei.
Azonos domain külső eszközzel történő ütközését a helyi lock nem zárja ki.

Faultok: LiDAR drop/delay, IMU/encoder drop, command/nav2/TF loss, process
pause/exit és CPU load. A measurement time nem frissül meg a késéstől.
A process_pause egész processzt állít meg; a TF-drop odometriát is érint.
Ezért nem minden fault izolál egyetlen callbacket vagy tisztán TF-hibát.
Production FAULT esetén a próba FAIL marad; a zero output külön evidence.

## Eredmény, replay és hangolás

Az [evidence](../tools/navigation_simulator/evidence.py) tartja a source/config/
scenario bindingot. `analyze`: natív integrity/idővonal → közvetlen MCAP-olvasás → meglévő
navigation/root-cause/motion DIAG; `--summary-only` a könnyebb idővonalat készíti.
Feldolgozási PASS nem robotikai feladatsiker.

A szimulátor teljes 50 Hz-es capture-t készíthet, canonical replayjel.
Replaykor ROS nem indul újra; a rögzített typed completionökből fut a V3.
Valódi 5 Hz-es capture nem válik teljes replay inputtá; a hiány BLOCKED marad.
A teljes virtuális capture lezárására a virtuális STOP és a ROS shutdown után
30 s jut; a production capture alapértelmezett 3 s-os korlátja megmarad.

A hosszú felvétel ablakos replaye közös strict batch-preflightot használ.
Az összesítő és minden canonical gyermek külön hash-ellenőrzést kap;
a verifier a teljes forrás ticklefedettségét is vizsgálja. A
`continuous_state_comparison=false` scope a feedbackben is megmarad:
független checkpoint-szeletek, nem folyamatos állapotátviteli bizonyítás.

Az [experiments](../tools/navigation_simulator/experiments.py) páros baseline/
változat és holdout összevetést végez. Az override csak a futás eredménykönyvtárába
kerül; nincs automatikus production config telepítés.
`scenario` saját simulation metadata esetén visszaveheti a mentett világot;
live mapből rekonstruált környezet részleges modell, nem fizikai ground truth.

Tesztek: [simulator](../tests/packs/feature/test_local_navigation_simulator.py).
Korábbi részletes eredmények: [2026-11-15](history/20261115_simulator_validation.md),
[analysis](analysis/20261115_navigation_simulator_stability.md).
Ezek nem új live/jitter/nyolcórás stabilitási bizonyítékok.

Explicit, előkészített ARM/ROS runneren futó integrációs smoke:
[navigation-simulator workflow](../.github/workflows/navigation-simulator.yml).
Csak kézi indítás és bekapcsolt `run_ros_smoke` esetén fut, virtuális device-okkal;
nem indít fizikai motor-/szenzoradaptert. Előfeltételek és korlátok:
a repo `runtime/deps` prefixei és az előkészített `[self-hosted, linux, ARM64,
r2b4-ros-sim]` runner szükséges. A workflow nem állít le aktív resident runtime-ot;
ilyen esetben elutasít. A smoke eredménye modellezett integráció, nem fizikai elfogadás.
