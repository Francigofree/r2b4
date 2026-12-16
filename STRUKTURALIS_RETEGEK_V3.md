# R2B4 V3 robotarchitektúra — egyszerű rétegcontract

**Hatókör 2026-12-07-től:** a [robotalkotmány](ROBOT_ALKOTMANY.md) alárendelt
V3 végrehajtási specifikációja. A dokumentum egészében a production/réteg/
TickEngine-szabályok a V3 végrehajtón belül értendők; nem korlátozzák az önálló
alrendszerek saját állapotát vagy közvetlen, V3-n kívüli adatútját.

**Contract:** `R2B4_ARCH_LAYER_CONTRACT_V3`

**Szerep:** normatív V3 architektúra-SSOT. Nem eseménynapló, roadmap, tuningjegyzet, fájlformátum-leírás vagy formális proof rendszer.

**Cél:** egyszerű, determinisztikus, jól tesztelhető és hosszú távon karbantartható robot-runtime, amelyben a diagnosztikai eszközök nem válnak a control rendszer részévé.

Konkrét algoritmus, tuningérték, queue-méret, fájlformátum, CLI/GUI és pillanatnyi hardver-evidence nem ennek a dokumentumnak a feladata.

Olvasási térkép: [dokumentáció](docs/README.md), [mai V3 megvalósítás](docs/V3_RUNTIME.md),
[aktív konfiguráció](docs/CONFIGURATION.md), [async elhelyezés](ASZINKRON_RUNTIME_CONTRACT_V3.md).
A konkrét implementációs leltár és a történeti eredmények ezekből érhetők el;
nem másolják vagy bővítik e contract authorityját.

## Authority — kérdéstípus szerint

* **Egész-robot ownership és működési alapelvek:** a [robotalkotmány](ROBOT_ALKOTMANY.md); V3-on belüli réteghatár, control/safety authority és engedélyezett adatél: ez a dokumentum.
* **Pillanatnyi algoritmus, típusmező, konfiguráció és tuning:** canonical source + aktív config, e contract korlátain belül.
* **Egy konkrét futás tényei:** a végleges, integritás-ellenőrzött capture és az abból dolgozó canonical Replayer és a közvetlen MCAP-alapú offline diagnosztika.
* **Történeti dokumentáció, nyers log, fejlesztési jegyzet:** háttéranyag.

Source-first hibakeresésnél a tényleges viselkedést a source-ból kell megérteni, de véletlen source-drift nem írhatja felül ezt a contractot. Ha source és e dokumentum architekturális szabályban ellentmond, az eltérés hiba mindaddig, amíg a contractot tudatosan és az érintett source-szal együtt nem módosítják.

## 1. Minimum, nem alkuképes garanciák

* Minden stateful felelősségnek pontosan egy owner-e van.
* Nincs legacy shared state, rejtett singleton vagy kerülő authority.
* A production réteghatárok immutable, konkrét Python típusok; `dict[str, Any]` nem réteghatár-contract.
* Egyetlen szekvenciális TickEngine dolgozik egy már lezárt `TickInputs` snapshotból, rögzített sorrendben, rétegenként legfeljebb egyszer.
* Egy tickből pontosan egy L12 final döntés és legfeljebb egy normál motor-write születik.
* Kritikus hiány, hiba vagy bizonytalanság nem eredményezhet pozitív actuationt. Recoverable esetben typed SAFE HOLD/STOP, nem recoverable safety-, contract- vagy recovery-exhaustion esetben FAULT alkalmazható; minden tiltó final döntés fizikailag inaktív motorállapotot eredményez.
* Azonos lezárt input + konfiguráció + szükséges induló state + kód azonos typed layer-outputot ad.
* Replay eltérésnél a legelső eltérő tick, réteg és mező megnevezhető.
* Egy fizikai szenzor több független szemantikai capabilityt szolgáltathat; egy ág hibája nem érvénytelenítheti automatikusan a többit.
* L2 egyszeri mérési admissionje és friss legutóbbi MCU-state nézete külön
  contract. Encoder-duplicate nem integrálható újra, de változatlan és még
  friss állapotként L11 fogyaszthatja; stale/invalid/hiányzó nem ad engedélyt.
* Nincs alternatív normál motorút, safety-bypass vagy tool-specifikus control authority.
* Passzív observation/capture/telemetry consumer fogyasztói szerepében nem lehet production döntési input vagy control authority. Ugyanaz a GUI, agent vagy külső eszköz külön command kliensként kizárólag a canonical `CommandGateway` úton kérhet robotműveletet. Production lifecycle/health gate fail-safe STOP/SHUTDOWN-t kérhet; observation-hiba nem ilyen gate és pozitív actuation authorityt sem kaphat.

Ezeket a garanciákat adminisztratív egyszerűsítés, diagnosztikai kényelmi funkció vagy tesztátvezetés miatt sem szabad lazítani.

## 2. Determinisztikus végrehajtás és passzív observation sík

A composition root egyetlen `TickEngine`-t futtat. A motor-döntést befolyásoló **authority és owned layer-state** nem költözhet rétegenkénti threadbe/processzbe, és layer-kódban továbbra sincs sleep, falióra, rejtett I/O vagy modulglobális mutable state. Drága, determinisztikus **pure computation** külön worker-processzbe tehető kizárólag a runtime/adapter szélen, composition-root által injektált typed compute-port mögött. A worker csak lezárt immutable snapshotból számolhat; nem birtokolhat command-, mission-, navigation-, lifecycle-, safety-, motor- vagy GPIO-authorityt. Az aszinkron completion **nem közvetlen layer-input**: a runtime/composition root a tick production végrehajtása előtt a pillanatnyilag látható completion eredményt, annak hiányát vagy completion/transport állapotát immutable, typed `TickInputs` részévé zárja. L1–L12 kizárólag ezt a lezárt inputot láthatja; layer nem kérdezheti le közvetlenül a workert, completion queue-t vagy faliórát, és egy completion nem válhat ugyanazon tick közben utólag láthatóvá. Az owning layer a lezárt completiont saját typed contractja és owned state-je szerint elfogadhatja vagy elutasíthatja. Átmeneti `PENDING`/`STALE`/`DEGRADED`/`RESTARTING` vagy capability-specifikus ekvivalens állapot önmagában nem kötelező terminal FAULT: az owning layer fail-closed SAFE HOLD/STOP eredményt adhat és ugyanazt a mission/state identityt megtarthatja, miközben az edge bounded recoveryt végez. Stale, superseded, late vagy régi worker-generationből származó eredmény nem használható pozitív actuationhoz. Lehetetlen/malformed context- vagy contract-invariáns sérülés, nem recoverable safety-critical failure, recovery-exhaustion vagy váratlan upstream exception továbbra is fail-closed FAULT lehet. Stateful replay-slice esetén a checkpointnak a szükséges pending immutable kérést és production state-et kell rögzítenie; a completion adott tickbeli láthatóságát, capability/recovery állapotát vagy hibáját nem checkpoint-időzítési szabályból kell újraszámítani, hanem a lezárt replay-inputból kell visszaadni.

```text
async completion / capability state / completion error
              ↓
runtime input closure
              ↓
immutable typed TickInputs
              ↓
single TickEngine → L1 → … → L12
```

Egy normál tick:

1. `TickContext(tick_id, monotonic_ns)` létrejön.
2. A device-, command-, engedélyezett delayed-feedback- és runtime/adapter completion-input egy immutable typed `TickInputs` snapshotba lezárul.
3. L1–L11 legfeljebb egyszer, rögzített sorrendben fut.
4. Váratlan upstream exception vagy explicit hard-fault megszakítja a normál láncot; L12 egyszer, explicit fault okkal fut. Expected recoverable capability-unavailability nem exceptionnel jelzendő csak azért, hogy FAULT keletkezzen.
5. L12 dönt és birtokolja az egyetlen normál `MotorWriter` capabilityt.
6. A completed typed eredmény kifelé megfigyelhető. Production controlba csak e contractban explicit engedélyezett, typed, késleltetett feedback térhet vissza egy későbbi tick input-closure pontján; same-tick visszaél tilos.

A döntési idő az injektált monoton idő. Randomizált algoritmus csak replayelhető seedből dolgozhat; reprodukálható döntésnél bounded, determinisztikus work-budget kell.

A live, replay és szimuláció közös végrehajtási határa:

```text
input source → production V3 → output sink
```

Az input source lezárt `TickInputs` értéket ad; a sink passzív fogyasztó, motor-, lifecycle- és safety-authority nélkül. Aszinkron driver vagy feldolgozás megengedett, ha eredménye — beleértve a completion elérhetőségét, capability/recovery állapotát vagy hibáját — a production rétegek futása előtt lezárt, immutable, időbélyegzett typed inputként jelenik meg.

A fizikai live runtime-ban a szenzor I/O multi-rate edge ownerben futhat. A control tick L0 `DeviceReader.read()` útja nem végez blokkoló fizikai sensor I/O-t: kizárólag korábban publikált, bounded historyból választ olyan immutable snapshotot, amely a tick `monotonic_ns` idején már látható volt. A safety-kritikus és auxiliary acquisition külön worker lane-ben futhat; auxiliary késés vagy hiba nem blokkolhatja a kritikus acquisition lane-t és önmagában nem adhat egész-robot fault authorityt. A worker lane-ek CPU-affinityja operational runtime policy, nem production authority, és nem sértheti a control CPU izolációját. Replay/szimuláció továbbra is közvetlenül lezárt `RawDeviceBatch`/`TickInputs` értékből dolgozik, worker nélkül.

### 2.0 Control-process sterility

Production ACTIVE futásban a control processz szenzoroldali feladata bounded, már elkészült snapshotok átvétele és tick-zárása. Szenzor GPIO-callback, CPU-intenzív Python feldolgozás, raw kamera-frame payload, teljes raw LiDAR-geometria ismételt felépítése, illetve nagy payload serializálás/deserializálás nem konkurálhat az L1–L12 végrehajtással ugyanabban a Python interpreterben. Ezek runtime/adapter edge worker-process tulajdonai. A final L12 motor writer ettől függetlenül továbbra is az egyetlen engedélyezett normál actuation capability. A processhatár nem változtat measurement-időt, source sequence/revisiont, freshness/trust jelentést vagy layer authorityt; a control oldal kizárólag bounded, immutable, már elkészült szemantikai snapshotot zárhat `TickInputs`-ba.

### 2.1 Passzív observation/fan-out

A productionból kifelé vezethet passzív observation/fan-out capture, telemetry, GUI vagy metrics felé. Ez **nem L13 és nem control layer**.

Kötelező invariánsok:

* csak completed vagy önállóan immutable production/edge értéket figyel meg;
* bounded és production-publikáció szempontjából nem blokkoló;
* a generikus observation fan-out publication útja nem végez serializációt vagy fájl-I/O-t, és nem futtat tetszőleges downstream consumer-munkát szinkron módon; a publication legfeljebb bounded delivery/enqueue és saját minimális bookkeeping lehet;
* a fan-out nem értelmezi és nem módosítja a payloadot;
* consumer-ek izoláltak egymástól;
* latest-only consumer szándékosan supersede-elhet telemetryt;
* required evidence consumer adatvesztése explicit, tartós integrity failure.

Observation publication time csak transport/diagnosztikai idő; nem helyettesíti a fizikai measurement időt vagy a domain saját revision/sequence jelentését. Filtered fan-outnál globális publication sequence kihagyása önmagában nem bizonyít loss-t: az evidence-loss authority annak a konkrét consumer-delivery élnek az integrity állapota, amely az adat kézbesítéséért felel.

### 2.2 Recoverable capability-unavailability és recovery

A SAFE HOLD e contractban **nem új numbered layer, nem új `LifecycleState` és nem új L12 `SafetyDecision`**. Azt jelenti, hogy az owning production layer megtartja a releváns mission/state identityt, de pozitív mozgást nem kér, amíg a szükséges capability újra nem válik frisssé és érvényessé. Safety-critical evidence hiányánál L12 ettől függetlenül STOP-ot kényszeríthet ki.

Recovery szabályok:

* expected, átmeneti capability-unavailability (`PENDING`, `STALE`, `DEGRADED`, `RESTARTING` vagy typed ekvivalens) elsődlegesen adat/state, nem exception;
* stale, late, superseded vagy régi generationből érkező result elutasítható anélkül, hogy önmagában terminal FAULT keletkezne;
* worker/device supervisor csak technikai lifecycle-t, transportot, generation/request identityt és bounded restartot birtokolhat; mission/navigation/motion/safety authorityt nem;
* recovery alatt nincs pozitív actuation stale vagy hiányzó evidence alapján;
* recovery csak friss, újra validált typed evidence után folytathatja ugyanazt a missiont/state-et;
* az egyes recovery-kísérletek ideje és terhelése bounded; a sikertelen helyreállítás explicit unavailable/FAILED állapot, szükség szerint backoff vagy FAULT, nem kötelező whole-runtime leállás;
* hard contract/context corruption, motor-writer failure, nem helyreállítható safety-critical failure vagy váratlan layer exception nem maszkolható recoveryként;
* a recovery döntéshez szükséges capability state, generation/request identity, accepted/rejected completion és recovery-exhaustion állapot replayelhető input/state legyen.

A konkrét retry-szám, timeout, backoff, generation formátum és capability-specifikus readiness/revalidation algoritmus source + config kérdés, amíg a fenti authority- és safety-invariánsok megmaradnak.

### 2.3 Külső SLAM/Nav2 navigációs szolgáltató

A SLAM Toolbox és a Nav2 állapottartó algoritmusai külön runtime-edge
folyamatokban futhatnak: térkép, TF, costmap, globális út, lokális controller,
BT action és a térképből javasolt felfedezési cél kezelése ott marad. Ez
algoritmus- és protokollállapot, nem V3 mission-, motion- vagy safety-authority.
L5 birtokolja a mission azonosságát és életciklusát; L6 fogadja el vagy utasítja
el a missionhöz kötött, rövid lejáratú navigációs javaslatot, és birtokolja az
elfogadott végrehajtás progress/terminal állapotát. Külső action-siker önmagában
nem írhatja át L5 állapotát; csak lezárt inputból, a canonical delayed feedback
útján válhat mission-befejezéssé.

Külső navigációs módban L4 a szükséges kompakt world/track contractot tartja
fenn; saját occupancy/structural térképépítés és L6 saját útkeresés/rollout nem
szükséges. A Nav2 eredménye kis, immutable, időbélyegzett sebességjavaslat,
explicit mission/command-, provider-generation-, sequence- és frame-lineage-dzsel.
Csak input closure után, L6→L7→L8→L9→L10→L11→L12 úton realizálható. E módban
a lokális collision proof ownere a Nav2 costmap/controller; V3 megtartja a
lokalizáció-, fizikai realizálhatóság-, gyorsulás- és közvetlen LiDAR final safety
korlátokat. A V3 nem épít második útkeresőt a szolgáltató mellé.

Lejárt, régi missionhöz/generationhöz tartozó, nem igazolt frame-ű, stale szenzoron
alapuló vagy hiányzó javaslat csak nulla mozgású HOLD/STOP-ot adhat. Heartbeat,
új tick vagy receipt nem újíthatja meg az eredeti sebességparancs vagy fizikai
mérés idejét. A szolgáltató elvesztése vagy késése nem blokkolhatja a control
ciklust, és közvetlen ROS→motor vagy ROS→CommandGateway sebesség-kerülőút nincs.

## 3. Egyszerű contractmodell és időszemantika

Minden production réteghatár explicit typed és a fogyasztó számára immutable érték. A jelenlegi Python implementáció használhat frozen/slotted dataclassot; nagy payload esetén read-only vagy egyértelmű ownershipű immutable buffer/view is használható, ha nincs kifelé szivárgó írható shared state. Közös metadata minimum:

```text
TickContext
  tick_id: int
  monotonic_ns: int
```

Nincs kötelező univerzális schema envelope, schema registry, provenance/causation gráf, config hash, event hash vagy boundarynkénti serializer. A Python típusdefiníció a belső production contract.

Validáció ott kötelező, ahol runtime-, safety- vagy determinisztikai értéke van: fizikai tartományok, idő/sorrend, azonos `TickContext`, freshness/trust, domain-invariánsok, STOP/FAULT null output és kritikus azonosítók.

A fizikai measurement idő, source completion idő, processing/result idő és observation publication idő külön fogalom. Freshness a releváns fizikai measurement idejéből számítandó.

Multi-rate live inputnál a sample-ben acquisitionkor rögzített `age_ns` nem lehet L12 freshness authority: ugyanaz az immutable snapshot egy későbbi control tickben természetesen idősebb. Typed irányonkénti LiDAR-evidence mellett L12 a final `TickContext.monotonic_ns` idejéből és a mozgáshoz szükséges irányok legrégebbi lehetséges sugáridejéből számít kort, az eredeti timestamp-uncertaintyt is figyelembe véve. A scan midpointja, receiptje vagy újrapublikálása ezt nem fiatalíthatja. Ismeretlen időkorlát vagy elégtelen irányfedettség nem engedélyezhet pozitív motiont. A korábbi, ilyen evidence nélküli capture-ek kizárólag saját rögzített konfigurációjuk szerinti sample-`captured_monotonic_ns` szemantikával replayelhetők; új directional policy hiányzó evidence-e nem pótolható történeti vagy receipt-adattal. A sample `age_ns` mezője source-read-time diagnosztikai lineage lehet és típus/tartomány szerint validálandó, de az aktuális L12-age-dzsel való pontos egyenlősége nem követelhető meg.

A normál üzemi LiDAR-adatút konfigurált toleranciával használja a SLAMTEC SDK
`SDK_HOST_ESTIMATE` idejét és az eredeti node-indexből, névleges
sample-durationből számított sugáridőket. A
`lidar_driver.sdk_timestamp_uncertainty_ns` pozitív értéke **üzemi mérnöki
ráhagyás**, nem függetlenül mért fizikai hibahatár. Az acquisition ezt az
eredetet és a `physical_time_qualified=false` minősítést megőrzi a driver/raw
evidence-ben; az eredeti estimate és ráhagyás kerül a directional evidence-be.
A scan receiptje nem lép az eredeti becslés helyére. Ha a névleges utolsó
sugár a receipt utánra esne, a teljes becsült scansorozat legfeljebb a
konfigurált toleranciával korábbra tolható a kauzális felső határhoz;
az eredeti SDK-idő megmarad. Nagyobb eltérés érvénytelen. L12 a becsült
legrégebbi sugáridőből, a ráhagyást levonva számít
kort, és ugyanúgy megköveteli a freshness-t, irányfedettséget és clearance-t.
A hiányzó ráhagyás továbbra sem motion-authority. Ez a felhasználó
által 2026-12-03-án kért, becsült idővel működő normál üzemi policy; nem
változtatja meg a Pico engedélyezési, lease-, watchdog- és STOP-szabályait.

A production LiDAR-clearance a `fizika.json` szerinti fizikai testkörvonaltól
mért legkisebb euklideszi távolság, nem a LiDAR optikai középpontjától mért
sugártávolság. A fizikai scan edge a LiDAR-extrinsic és a tengelyhez rögzített
téglalap alapján számolja, `BODY_OUTLINE` mértékjelöléssel adja tovább; L12
eltérő vagy hiányzó mértékalapot nem fogadhat el. A STOP-clearance konfigurációs
authorityja a `layers.lidar_safety.minimum_clearance_m`; az aktuális érték a
[konfigurációs térképen](docs/CONFIGURATION.md) és az aktív configban található.
A Nav2 ugyanebből a feloldott
geometriából és legalább ekkora test-paddingből dolgozik. Fordulásnál L12
mind a négy testoldalt ellenőrzi a kilendülő sarkok miatt. Korábbi capture
replayje a rögzített korábbi mértékalapot és konfigurációt használja.

A capture edge használhat verziózott külső serializációt, de az nem válik minden runtime contract részévé.

## 4. Rétegek és state-ownership

A numbered L0–L12 réteg **authority-, ownership- és typed contract-határ, nem fájl-, osztály-, függvény-, thread-, processz- vagy algoritmusszám**. Egy réteg lehet több belső modulból álló subsystem, és használhat ugyanahhoz a layerhez tartozó pure/helper/domain modulokat. Ezek egymást importálhatják, amennyiben kifelé egyetlen canonical layer contract, egyértelmű state owner és az engedélyezett production adatél marad. Nagy authority-free compute továbbra is a 2. szakasz szerint edge workerbe szervezhető; ettől a layer authority nem költözik ki.

| Réteg | Egyetlen felelősség és owned state | Typed output |
| --- | --- | --- |
| L0 Input Snapshot | edge-owner által már megszerzett measurementek determinisztikus tick-zárása, bounded published history és device/stream health | `RawDeviceBatch` |
| L1 Acquisition | source sample-ek és I/O health zárása | `AcquisitionFrame` |
| L2 Admission | freshness, sorrend, duplikáció, trust/alignment history | `AdmittedFrame` |
| L3 State Estimation | pose, twist, covariance | `RobotEstimate` |
| L4 World Model | spatial/temporal környezetállapot, lokális operational world/costmap, tracked entity-k és navigationhöz szükséges bounded structural/persistent knowledge; nincs külső I/O- vagy navigation authority | `WorldSnapshot` |
| L5 Command & Mission | command-validáció, aktív mission identity és mission-lifecycle; szükség esetén korábbi completed tickből closure-on át érkező typed execution feedback fogyasztása | `MissionIntent` |
| L6 Navigation | navigation plan, progress és szükséges lokális/global navigation state | `NavigationPlan` |
| L7 Motion Selection | pontosan egy érvényes objective és annak időbeli motion-authority ownershipje | `MotionObjective` |
| L8 Motion Realization | guidance → pillanatnyi kinematikai cél | `MotionIntent` |
| L9 Operational Constraints | motion/platform/gyorsulás/lokalizáció korlátozás | `ConstrainedMotion` |
| L10 Chassis Control | chassis-kinematika | `WheelVelocitySetpoint` |
| L11 Actuator Control | duty módban wheel-loop/FF/kalibráció; servo módban eredeti authority és kerékcél validáció, a helyi MCU-hurok nélkül | `ActuatorRequest` |
| L12 Safety & Final | safety latch, final döntés, egyetlen normál writer | `FinalActuation` |
| Composition/runtime root | tick, production lifecycle state, config snapshot, wiring, input closure és az explicit engedélyezett delayed-feedback zárása | `TickResult` / completed execution record |

Egy réteg nem módosíthat másik réteg state-jét és nem adhat át más komponens által írható shared mutable state-et. Read-only vagy egyértelmű ownershipű bounded buffer/view megengedett. Egy fizikai acquisition több szemantikailag különálló typed eredményt adhat, ha ownershipjük egyértelmű.

A fizikai device handle/busz/driver lifetime az edge/device owner felelőssége; ez nem külön control layer. L0 csak a már megszerzett, publikált input bounded történetét és determinisztikus tick-zárását birtokolhatja.

A kamera/vision capability egyetlen fizikai ownere V3-független. V3 start/stop
nem kamera-lifecycle: V3, Agent, ER2 és CLI csak fogyasztói igényt tartanak vagy
engednek el. Igény nélkül a fizikai kamera zárt, rectification, detector és JPEG
encode nem fut; az utolsó igény után rövid idle grace megengedett. Manuális OFF
csak a manuális igényt engedi el. Maintenance raw hozzáférés ugyanazzal a
kizárólagos fizikai ownership-gate-tel ütközik, és aktív owner mellett elutasítandó.

Production kép kizárólag kalibrált/rectified lehet, a konkrét JPEG-et létrehozó
frame source sequence-ével, measurement/completion idejével, méretével,
calibration identityjével, érvényes rectified K-val és owner generationnel.
Hiányos kalibráció, stale vagy generation-mismatch nem adhat raw fallback képet.
Image bytes közvetlen observation/provider attachmentként távoznak; tool JSON,
szöveges journal és control IPC nem hordozza őket. V3 csak kompakt immutable
camera/person eredményt zárhat TickInputs-ba. Kamera/detector failure önmagában
nem egész-robot fault; vision-függő mission friss capability evidence nélkül
nem kérhet pozitív mozgást. Generation-váltás megőrizheti a tényleges source
sequence-resetet, kizárólag újabb measurement mellett; régi generation nem
válhat újra elfogadott decision inputtá.

A host/operator controller a production L0–L12 és a composition/runtime root fölötti orchestration komponens; nem L13 és nem production robotréteg. Saját state-je kizárólag host/session state lehet, például process supervision, parancsproducer-életciklus, capture-session, tesztfázis vagy felhasználói művelet állapota. Production lifecycle-, navigation-, motion-, actuator- vagy safety-state-et nem birtokolhat.

## 5. Engedélyezett production adat-élek

```text
L0  -> L1
L0  -> L12        (kritikus device health)
L1  -> L2, L12    (közvetlen safety observation)
L2  -> L3, L4, L11
L3  -> L4, L6, L8, L9
L4  -> L6, L8
L5  -> L6
L6  -> L7
L7  -> L8
L8  -> L9
L9  -> L10
L10 -> L11, L12   (L12 felé safetyhez szükséges motion context)
L11 -> L12
L12 -> MotorWriter -> motor-edge/device I/O
CommandGateway -> L5
CompositionRoot -> minden layer konstrukciója, production lifecycle-ja és wiringja
CompletedExecution[tick N] -> runtime input closure -> L5[tick > N]
    (opcionális typed MissionExecutionFeedback; nincs same-tick L6 -> L5 visszaél)
```

Az L5 delayed execution-feedback él kizárólag korábban **completed** production eredményből, a composition/runtime root input-closure pontján át vezethet. L6 vagy bármely downstream layer nem hívhatja vissza közvetlenül L5-öt és nem módosíthatja annak state-jét. A feedback immutable, mission/command identityhoz kötött és replay-input; hiánya nem jogosít fel implicit lifecycle-átmenetre. A konkrét feedback-típus és az, hogy mely mission módok igénylik, canonical source kérdés.

A host/operator nem része a production döntési él-listának. Control irányban kizárólag a canonical command ingressen keresztül kapcsolódhat:

host/operator → canonical command producer/ingress → CommandGateway → L5

A runtime status/observation kifelé olvasható host/operator orchestration számára. Ez használható például readiness-, IDLE- vagy ALLOW-várásra, tesztfázis befejezésének felismerésére és fail-safe megszakításra, de nem vezethető vissza kerülő production adatélként valamely L0–L12 rétegbe. A fent explicit engedélyezett delayed mission feedback nem observation-visszaút, hanem canonical production input-closure él.

Különböző numbered layer implementationök nem importálhatják egymást; wiring közöttük csak composition rootban, typed callable/porttal történhet. **Azonos numbered layerhez tartozó belső helper/domain/subsystem modulok egymást importálhatják**, ha ezzel nem jön létre második state owner, kerülő authority vagy új cross-layer adatél.

A lista a production döntési élekre vonatkozik. Completed typed értékből vagy meglévő edge-owner immutable snapshotjából kifelé vezető passzív observation/capture él megengedett, ha nem tér vissza a döntési láncba és megfelel a 2.1 szakasznak. Kivétel kizárólag az e contractban explicit felsorolt typed delayed-feedback él, amely minden esetben egy későbbi `TickInputs` closure része.

## 6. Final safety és motorírás

L12 a normál motor-write capability egyetlen tulajdonosa. Nincs alternatív pozitív PWM-, service-, GUI-, tool- vagy külső writer.

Kötelező viselkedés:

* váratlan upstream exception, hard contract/invariant violation, kritikus device failure vagy hiányzó actuator request → fail-closed `FAULT`;
* expected recoverable capability-unavailability nem alakítandó exceptionnel terminal FAULT-tá pusztán azért, mert az aktuális tickben nincs használható friss eredmény; az owning layer typed SAFE HOLD/STOP szemantikát használhat a 2.2 szerint;
* ismeretlen/bizonytalan, a mozgáshoz ténylegesen kritikus safety input → `STOP` vagy indokolt `FAULT`;
* érvényes safety observation közvetlenül korlátozhat vagy tilthat actuationt;
* `ALLOW` csak érvényes L11 request + megfelelő lifecycle + szükséges safety feltételek mellett;
* döntésenként legfeljebb egy atomi writer-hívás;
* write exception után nincs automatikus második normál write, fault latch beáll;
* STOP/FAULT logikai final outputja nulla.

STOP/FAULT hardveroldalon fizikailag inaktív, igazolható állapotot jelent. `DeviceHealth` és a szenzor által megfigyelt veszély külön fogalom. Általános `ActuationReceipt` rendszer nem szükséges; valódi hardware feedback egyszerű typed L0/L1 adat.

### 6.1 Typed kerékszervó-határ

A `WheelServoTarget` m/s célpár a normalized-duty változattal kölcsönösen
kizáró `ActuatorRequest`/`FinalActuation` payload. M/s nem kerülhet normalized
vagy output mezőbe; a duty writer a servo-változatot elutasítja. A kiválasztást
a composition lezárt konfigurációja határozza meg. Az eredeti `MotionValidity`
L8→L9→L10→L11→L12 úton megmarad; a cél lease-e ezt és a már engedélyezett
véges átmenet abszolút határát csak szűkítheti. Revocation nem PI-lassítás,
hanem tiltó final döntés. L12 a servo sebességcéljából vizsgálja a LiDAR
irányait és lefedettségét; üres duty mező nem kerüli meg a safetyt.

Servo módban a helyi MCU lehet az encoder-becslés, FF/PI és PWM egyetlen
ownere; ugyanarra a kerékre hostoldali második PI/FF nem futhat. Az MCU
kizárólag az L12 engedélyén belül szabályozhat, helyi védelme csak szűkíthet.
L12 továbbra is tickenként legfeljebb egy final port-hívást birtokol. A bounded
servo-handoff sikere helyi átvétel, nem fizikai alkalmazás vagy STOP-ACK;
alkalmazott sequence/output/fault külön eredeti mérési idejű input evidence.
Az MCU hurok ismételt PWM-frissítése nem új hostoldali mozgási döntés.

A strict Pico-provider együtt választja az encoder- és motorportot, egyetlen
USB owner-processszel; a GPIO/RP1 writerrel nem kombinálható. A lezárt
`McuWheelMeasurement` az eredeti boot/config/count/clock lineage-et hordozza.
ARM-epoch változása nem encoder-reset. A lokális becslő a countot és az
eredeti, minősített mérési időket fogyasztja, hostoldali második kerékszervó
nélkül. A kiválasztott külső lokalizációs provider saját acquisition-edge-en
kapja a méréseket; L3 annak lezárt eredményét fogadja el.

A DISARMED, szabályosan STOP-olt vagy parancslejárat miatt leállt MCU
egészséges mérési readiness-t adhat; ez önmagában nem hajtásengedély.
L11 az eredeti kerékcélt és lejáratot őrzi meg; L12 erre a tényleges mozgásra
ellenőrzi a safetyt. A Pico-owner kezeli a zéró CLEAR→CONFIRM→ARM lépéseket,
kizárólag friss ACTIVE lifecycle és L12 ALLOW engedélyből. A
`McuActuatorPermit` az inputban lezárt boot/session/arm-epoch/config azonosságot
őrzi; az owner azt aktuális receiptből nem cserélheti le. CLEAR→CONFIRM→ARM
csak e permitből, korrelált állapotátmenettel haladhat. ARM elfogyasztja ezt
a célt; nemnulla GOAL-hoz új, az aktuális epochra lezárt L12-engedély kell.
Lejárt cél, késői ACK vagy MCU-lease-lejárat visszavonja a mozgást, de nem
az ép encoder-akvizíciót vagy a sessiont. A régi epoch munkája eldobandó;
csak új, friss engedély indíthat helyreállítást. Valódi MCU-hardver-/időzítési
fault vagy owner-/transporthiba után nincs automatikus retry/reconnect/rearm.

A motorletiltott modell és az explicit PWM-image külön capability. A provider
szoftveres bekötése, natív tesztje és firmware-buildje nem fizikai elfogadás;
az aktív provider a repository feloldott konfigurációjából ellenőrzendő.

## 7. Szenzoradat és capability-függetlenség

Külön kezelendő: (1) fizikai device/stream health, (2) measurement validity/freshness/trust, (3) egyes feldolgozási ágak minősége. Egy ág degradationje csak közös fizikai vagy contract-szintű ok esetén terjedhet másik ágra.

Live multi-rate acquisitionnél a source `TickContext` az acquisition saját monoton időpontja, nem egy későbbi control tick kölcsönvett ideje. A measurement timestamp és a snapshot publication/visibility idő külön fogalom; egy measurement csak olyan control tickben válhat láthatóvá, amelynek döntési ideje nem korábbi a publikációnál.

A multi-rate út event-szemantikájú: ugyanazon `(device_id, kind, sequence)`
ismételt snapshotja ugyanaz a measurement, ezért L2 `DUPLICATE`, nem új
integráció. A natív lokális EKF provider tickenként predikál és csak friss
admitted observationre korrigál. Külső provider mellett ez az ág nem fut:
L3 a lezárt `local_odometry` frame/owner-generation/idő/kovariancia adatait
validálja és checkpointolja. A map–odom illesztés és a lokális/globális
minőség külön adapterfelelősség marad. Cache-olvasás és ROS predikció nem
fiatalítja meg az eredeti kerék/IMU evidence-t. A továbbadott pose-feedback
az állapot eredeti idejét használja; ugyanaz az állapotidő nem új scan-pose
referencia. Replay a rögzített külső snapshotból fut, ROS nélkül. Egy tickben
hiányzó új measurement önmagában nem fault; tartós hiány, stale állapot és
fizikai device health továbbra is L1/L2/L12 szerint fail-closed.

Az aktív ROS2/SLAM Toolbox úton a globális posterior és a map→odom kapcsolat
ownere a SLAM Toolbox. L3 a scan eredeti idejéhez párosított lokális pózzal
veszi át az eredményt; nem végez rajta újabb Kalman-fúziót. A
`SLAM_SCAN_POSTERIOR` quality-basis mellett `global_sigma_m` a legutóbbi
elfogadott scan-posterior bizonytalansága, ideje `global_fix_last_accepted_ns`.
A globális navigáció friss, megfelelő minőségű anchor **és** érvényes jelenlegi
lokális transzláció/heading mellett engedélyezhető. Ez nem a jelen idejű
map-póz kovarianciakorlátja: az utóbbi külön, konzervatív korlátként marad a
`RobotEstimate.covariance_5x5` mezőben. A standard ROS margókovarianciákból
egzakt időbeli keresztkovariancia nem rekonstruálható. Más session/generáció,
ismételt vagy stale forrás nem frissítheti az anchort; a host nem állítja át
vagy indítja újra önállóan a ROS ownereket.

A scan-feldolgozás odometriájának használhatósága a validált ROS-forrásból
származik (`local_odometry_valid`), nem az ugyanazon scan-eredményekkel
helyreállítható L3 motion-qualityból. Friss, folytonos, megfelelő frame-ű és
kovarianciájú ROS-odom feldolgozható akkor is, ha a mozgás HOLD-ban van.
Stale/hibás forrás vagy elégtelen scanablak-lefedés nem adhat geometryt;
a forrás érvényessége önmagában nem mozgásengedély.

A host IMU-olvasási intervallum nem bizonyított fizikai sample-time. Explicit
időminősítés esetén az eredeti konzervatív alsó/felső mintaidő megmarad L2/L3
és replay felé; a freshness az alsó határból számítandó. Közös kerék–gyro
keresztellenőrzés, ZUPT, állóhelyzeti bias/hold csak az eredeti kerékbecslési
ablakokkal időben igazolt párosból kaphat új engedélyt. Explicit ismeretlen vagy
hibás idő ezt nem igazolja és a korábbi joint holdot visszavonja; ugyanaz a
control tick nem időillesztés. Az önálló, acquisition-időn alapuló korábbi
heading/rate út ettől külön minőség, nem fizikai időminősítés. Történeti,
ilyen metadata nélküli lezárt input replayje megőrzi a rögzített szemantikát;
új producer explicit ismeretlen ideje nem léphet ebbe a kompatibilitási ágba.

L4 a track observationt és a track estimate-et külön kezeli: az utolsó fizikai measurement ideje, a bounded prediction lejárata és az observed/predicted/degraded minőség a typed track része. Új observation nélküli tick nem új measurement és önmagában nem target-LOST. Érvényes predikciót L6 felhasználhat; lejárt/degraded becslés megőrizhet identityt és indokolhat HOLD/SEARCH állapotot, de nem adhat követési motion-authorityt. Natív perception/planning konfigurációban a target behavior (acquire/follow/hold/search/lost) L6 owned state, nem az observation-elérhetőség másolata. Full-Nav2 FP-ben a Following edge saját perception/target state-et tart; L4 nem a követés adatforrása.

L4 minden control tickben friss `WorldSnapshot`-ot ad; a production 50 Hz-es control és L4 output-frekvencia nem a térképépítés frekvenciája. Track projection, freshness és pose-continuity minden tickben értékelendő. Temporal occupancy és structural evidence integráció csak új szenzormérésre történhet. A costmap immutable geometriája saját revisionhöz kötött cache; változatlan térképnél a tick csak ezt olvassa, az eredeti measurement időből számolt freshness frissül. Prune/maintenance ritkított vagy condition-driven: lejárat, kapacitás, lokális ablak változása vagy érvénytelenné válás indokolhatja. A frame/continuity- és minőségváltozás nem várhat ritkított ciklusra; a cache nem hosszabbíthatja meg az evidence érvényességét. A szükséges cache/invalidation állapot az L4-owned checkpoint része, azonos inputból replayelhető.

### 7.1 Encoder

A fizikai count/delta és közvetlen elmozdulás RAW measurement; control-output vagy velocity filter nem írhatja át. Velocity estimation lehet stateful/időablakos, de bounded és determinisztikus. Pulse-window, debounce, CPR és tuning source/config, nem architektúra.

### 7.2 LiDAR

```text
LiDAR acquisition
   ↓
L1
   ├── collision/safety ─────────→ L12
   ├── local perception ─→ L2 ──→ L4
   └── localization ─────→ L2 ──→ L3
```

A safety ág nem függhet matcher-, localization- vagy map-sikertől, ha saját measurementje érvényes. World/costmap ownership L4-ben marad. Localization minőségromlás nem jelent automatikusan LiDAR device failure-t.

A scan fizikai időtartama és canonical measurement ideje legyen egyértelmű; completion/capture/publication time külön adat. Pose-reference ugyanarra a measurement időre vonatkozzon. A konkrét measurement-idő képlet, pose-history kapacitás és interpoláció source + config + célzott teszt felelőssége; ezek nem architektúraváltások, amíg az idő- és ownership-invariáns megmarad.

Ha scan-időre pose feedback kell, annak egy bounded, determinisztikus ownere lehet az edge/composition határon; nem válhat második L3 vagy control authorityvá. LiDAR capture a meglévő, lezárt mérési vagy publikált
scan-interfészeket használja. Közvetlen raw driver-diagnosztika
külön, explicit mérési művelet lehet, nem production capture-függőség.

## 8. Motion és command szabadság

Full-Nav2 konfigurációban a külső Nav2 ownerek birtokolják a navigation
planning/controller state-et; FOLLOW esetén a Following Server birtokolja a
stand-off és kanyarodás szabályozását. A Following edge birtokolja a közvetlen
vision/scan fúziót és a személy kötését; az FP-kérés nem igényel L4 tracket.
Az eredeti mérés, a fúzióhoz használt scan lejárata és a tracker/worker
azonossága nem újítható meg heartbeat vagy újraközlés útján. L6 ilyenkor csak a mission/target
azonosságot, eredeti mérési időt, lokális frame/generationt és a lezárt
javaslat lejáratát fogadja el vagy vonja vissza. A lokális FOLLOW nem igényel
globális map-pózt. Az alábbi natív L6 planning-szabályok a natív konfigurációra
vonatkoznak; külső controller nem kap motor- vagy végső safety-authorityt.

A Following Server natív javaslata egyetlen üzenetben hordozza a velocityt,
a command idejét és a ténylegesen használt detekció eredeti idejét. A bridge
nem címkézheti át későbbi detekcióra a korábbi parancsot. Az explicit stand-off
nulla az aktuális actionhöz kötött `controlled_stop` javaslatot adhat. Feedback-üzenet
nem motion input. Ez
közönséges nullára lassítás a meglévő L9 rámpán, eredeti target/command
lejárattal. STOP, hibás/stale guidance, célvesztés és safety-tiltás továbbra
is azonnali visszavonás; más Nav2 nulla parancs nem kap ilyen jelölést.

Az L7→L12→MotorWriter lánc stabil canonical motion core. Új command/mission/behavior ne kerülje meg; ha a meglévő motion contract elég, CommandGateway/L5/L6 oldalon kapcsolódjon be.

Production motion live teszt a teljes CommandGateway→L5→L6→L7→L8→L9→L10→L11→L12→MotorWriter láncon fut. Szűk actuator/hardware teszt nem bizonyítja a teljes production motion utat.

L7–L12 stabil by default; csak konkrét funkció vagy igazolt source/replay/live evidence miatt változzon. Offline evidence-eszköz, teleop, script, follow/AI vagy más command source nem kaphat saját motor- vagy safety-utat.

`FORWARD`, `ARC`, `PIVOT`, `MOVE_1M` vagy hasonló primitive nem kaphat külön control-, motor- vagy safety-útvonalat. Recovery, docking, calibration vagy más behavior használhat ilyen mozgásszemantikát, ha azt a canonical CommandGateway→L5→…→L12→MotorWriter út realizálja. Külső command általános kinematikai vagy magasabb szintű mission/navigation célt adjon. Kötelező gate csak olyan capability lehet, amely az adott funkcióhoz ténylegesen szükséges.

Host/UI convenience adapter elfogadhat emberbarát primitive-et vagy bal/jobb keréksebesség-célt, ha azt még a CommandGateway előtt általános kinematikai commanddá alakítja. Ez nem L10 ownership: külső komponens nem injektálhat közvetlen `WheelVelocitySetpoint`, `ActuatorRequest`, PWM vagy más downstream control értéket. A tényleges chassis-, actuator- és safety-realizáció továbbra is kizárólag a canonical L9→L10→L11→L12 úton történik.

L6 birtokolja a navigation planninget és progress state-et, és egy érvényes `NavigationPlan` értéket állít elő. A terv konkrét reprezentációja és planner algoritmusa layeren belüli implementációs döntés. L7 a tervből pontosan egy `MotionObjective` értéket választ, és birtokolja az utolsó még érvényes objective időbeli folytonosságát. L6 a guidance eredetét, frame/scope-ját és monoton lejáratát adja át; az async planner-pending nem önálló motion-visszavonás. Azonos mission/frame/scope mellett L7 a még érvényes korábbi objective-et megtarthatja, de sem a pending, sem az új tick-context nem hosszabbíthatja meg az eredeti élettartamot. Lejárat, explicit invalidálás, STOP, mission/frame/scope-váltás vagy megszakadt control-folytonosság után korábbi objective nem éleszthető vissza. Ez minden guidance-reprezentációra vonatkozik, nem behavior-specifikus cache.

L7 csak folytonos, azonos mission/frame/scope és még érvényes előző objective mellett engedélyez normál átmenetet. Ütközés vagy kemény invalidálás miatt elutasított korábbi trajectory nem maradhat átmeneti motion-alap. Az új célhoz elégtelen progress önmagában puha váltás: a régi trajectory nem választható új objective-ként, de friss L6 geometriai igazolással bounded fékezési origó lehet. Candidate grid-ID nem fizikai motion-identity. L6 kompakt immutable, frame/scope-, measurement/revision- és lejárati lineage-et hordozó lokális geometriai boundot adhat előrefelé L7→L8→L9 felé; ez nem hosszabbítja meg az eredeti guidance élettartamát. L9 saját előző tényleges allowed velocityjét és a végleges módosított kimenetet ellenőrzi e bounddal, costmap/planner authority és L9→L6 visszacsatolás nélkül. Hiányzó, lejárt vagy elégtelen igazolás nem engedélyezhet ilyen átmenetet vagy az L6 által igazolt pályától eltérő pozitív motiont. L8 az objective-et pillanatnyi kinematikai céllá realizálja és a monoton érvényességet is ellenőrzi. A normál objective-váltás, nulla célra lassítás és irányváltás folytonosságát L9 meglévő sebesség/gyorsulás-korlátja biztosítja, a guidance fajtájától függetlenül. Az aktuális cél pillanatnyi nagyságát meghaladó vagy még az előző irányban fékező L9 kimenet csak az előző folytonos tick engedélyezett sebességéhez kötött typed transition-originnel megengedett: annak nagyságát nem növelheti, és az aktuális cél felé kell haladnia. Origin nélkül a pillanatnyi non-amplification szabály marad érvényben. Explicit HOLD/STOP, érvényességvesztés és safety-tiltás nem simítható át pozitív motionné; a szigorodó explicit mission/platform/safety envelope azonnal érvényes. A puha GOOD↔DEGRADED minőségváltás az L9 simított célját módosítja; önmagában nem kényszerít sebességlépcsőt. Második motion-selection vagy safety authority tilos.

L6 a guidance érvényességével együtt explicit jelzi, hogy a mozgás igényel-e megbízható globális X/Y pozíciót. Alapértelmezésben igen; a friss lokális costmapből rövid célokat választó Room Cruise (`EXPLORE`), FOLLOW és a NAVIGATE már elfogadott odometria-frame szakasza ettől függetlenül haladhat. Globális bizonytalanságból nem keletkezhet új lokális NAVIGATE cél; a már elfogadott szakasz csak friss lokális igazolással folytatható. Odom-generation váltás visszavonja ezt a szakaszt. L7 az eredeti követelményt a megtartott objective-tel együtt őrzi; követelményváltás megszakítja a korábbi motion-folytonosságot. L8 csak érvényes objective-ből adhatja tovább ezt a typed követelményt L9-nek. L9 kizárólag ilyen lokális mozgásnál mellőzi a globális pozícióvariancia miatti megállást; az irányszög-bizonytalanság, context/frame, guidance-lejárat, world/costmap-frissesség, sebesség/gyorsulás és L12 safety szabályai változatlanul kötelezők. A pozíciókorrekció hiánya így önmagában nem állítja meg a lokális haladást, de a szükséges lokális vagy safety evidence elvesztése igen.

L6 egy korábbi tervet csak javaslatként használhat új lokális igazoláshoz. Legfeljebb négy bounded manőver teljes footprintjét a jelenlegi odometriából, friss costmapből egyenként újravizsgálhatja; csak friss geometriai bounddal igazolt jelölteket adhat tovább, a mozgásválasztás L7-é marad. Az új guidance saját source-contextet, geometry revisiont és measurement időt kap; lejárata nem lépheti túl a geometria freshness-budgetjét. Ez nem az eredeti terv időbélyegének meghosszabbítása. Ütközés, STOP vagy lokális/heading evidence-vesztés továbbra is visszavonás; a planner worker optimalizálása nem válik a control tick feladatává.

Globális NAVIGATE célbaérését L6 új, L3 által elfogadott független globális pozíciómérés mellett zárhatja le; puszta odometriai predikció nem igazol globális érkezést. A mérésig tartó HOLD megőrzi a mission identityt, és a korrekció alapján ugyanaz a mission folytatható. A host a lezárt eredményt ellenőrzi, nem vesz át navigation- vagy motor-authorityt.

L6/L8/L9 ugyanabból a keréktartományból és nyomtávból állít elő realizálható tartós célokat. L9 birtokolja a body- és kerékgyorsulási korlátokat; L10 pontos differenciálkinematika, kerékenkénti felfelé clamp nélkül. Az aktív operatív kerékminimum, L9 célminimum-tartalék és L6 planner minimum nulla: pozitív cél nem utasítható el a korábbi 0,15/0,19 m/s-os minimum miatt. A tárolt kalibrációs görbék nem változnak; az első pont alatt a meglévő maintenance-horgonyú extrapoláció használható, új mérési pont állítása nélkül. Nulla cél külön letiltott kimeneti út. Ha a kért pivot vagy ív a mission capen belül nem realizálható, a rendszer nem emelhet sebességet a cap fölé. A történeti pozitív minimumot tartalmazó capture saját lezárt policyját őrzi.

A kalibráció tárolt mérési tartománya, az operatív kerékminimum és L6 transzlációs mintavételezésének minimuma külön fogalom. A tervezett mozgó kerék célminimum-tartalékának konfigurációs ownere L9 operational policy; L6 ezt a közös származtatott keréktartományból fogyasztja. A tartalék nem felfelé clamp: a mission/platform capen belül nem realizálható cél továbbra is elutasítandó. Az encoder velocity-fit bizonytalan és megbízható sávhatárai külön szenzorpolicyból származnak; módosításuk nem következik az operatív minimum megszüntetéséből. A planner-policy nem írhatja felül a fizikai realizálhatóságot vagy a mission capet, és nem korlátozhat térképet nem igénylő közvetlen mozgást.

Az integrált Pico eredeti signed countjai, minősített velocity-window-ja, velocity-valid jelzői és explicit sebességbizonytalansága önálló mérési evidence. A 0,13–0,15 m/s-os örökölt GPIO-fit sáv nem MCU readiness- vagy mozgásengedélyezési minimum. A lokális becslő a friss ép countot alacsony sebességnél is használhatja: külső ROS-provider esetén a kinematikai adapter MCU count-időközből képez vx-mérést, az intervallum közepére és countkvantálási varianciával; pózt nem integrál. A Pico-út L11-e m/s-célt validál, helyi PI-jét az MCU végzi; a host GPIO-PI szabályai az alábbiakban külön örökölt út policyjai.

Az encoder pulse-integritása és a velocity estimate megbízhatósága külön evidence. 0,13–0,15 m/s a bizonytalan sáv; alatta a fit nem control-grade. Az ép signed displacement lokális odometria marad, velocity/yaw scalar korrekció nem adhat hozzá második X/Y elmozdulást. L11 friss, ép és a kért irányú accepted GPIO-élekkel kerékenként bizonyított mozgás mellett tartósan használhat kalibrált feed-forwardot, megbízhatatlan velocity-fitből PI-korrekció nélkül. A liveness-budgetet kizárólag a saját kerék accepted edge-időbélyege újíthatja meg; snapshot/callback publikálás, elutasított pulse és a másik kerék nem. Ha ez a bizonyíték hiányzik, a meglévő uncertainty watchdog és a bizonyított, véges L9 átmenet eredeti lejárata alkalmazandó, nem megújítható. Hiányzó/stale/hibás encoderre a tartós tolerancia nem alkalmazható. Az összegzett transzlációs pozícióeltérés önmagában passzív WARNING evidence, nem csökkenti az aktuális lokális mozgásképességet. Az aktuális intervalhiba, bizonytalanság, observability, slip, freshness/integrity és folytonosság továbbra is a lokális minőség kapuja; LOST-ból recoveryhez új relatív mérés kell. Az irányszög minőségi kapui ettől függetlenek.

Encoder acquisition-idő és friss snapshot nem igazol lezárt fizikai pulse-prefixet. Wheel–gyro slip-authorityhoz fizikailag közös, időben qualified intervallum szükséges; a snapshot-only összevetés UNQUALIFIED. Igazolt consistency-hibát csak annak végét követő friss, observable independent relatív intervallum oldhat fel. Régebbi arrival, duplikált vagy UNQUALIFIED evidence nem törli a failure-lineage-et. L11 az új requested direction kezdetét követő accepted physical edge-dzsel zárhat irányváltási uncertainty epizódot; célváltás, közbenső aktív nulla cél és PI-reset nem újítja a watchdogot. Explicit motion-visszavonás külön metadata az L9→L10→L11 úton, és nulla kimenetet jelent.

## 9. Konfiguráció, command, host/operator és külső I/O

### V3 CLOSED — execution és behavior határ

A L4 `WorldSnapshot` a V3 lokális operational worldje, nem a Public World
Model. A felső szemantikai világmodell, tartós személy-/helymemória és behavior
orchestration külön host felelősség.
Completed observationt fogyasztanak, canonical intentet kérhetnek; V3 nem
importálja őket, nem vár rájuk és safety/control működése nem függ tőlük.

A Spatial Service / persistent Global Spatial Model RobotInterface-en
elérhető külön host subsystem.
Nem kerül V3-ba vagy a Local Task Plannerbe. A meglévő completed L3/L4
eredmény és Public World evidence származtatott, tartós térbeli indexe;
nincs saját szenzor-, SLAM-, lokális world-, navigation- vagy motion-authorityja.
Eredeti measurement/epoch/frame/runtime/generation/revision lineage-et őriz;
régi térbeli memória nem minősíthető friss lokális motion-evidence-nek.

A V3 bemenete canonical command/mission intent, kért constraint és opcionális immutable behavior-preferencia vagy lokális cél. A caller a szándékot és a preferenciát adja; nem injektálhat trajectory-, kerék-, PWM- vagy safety-döntést downstream rétegbe. A profil egy logical command identity része, heartbeat közben nem változhat ugyanazon ID alatt.

A V3 a lezárt inputból és saját owned state-ből bounded, determinisztikus mozgást vagy explicit HOLD/STOP/FAULT eredményt ad. A fizikai realizálhatóságot, lokalizációs és gyorsulási korlátokat, final safetyt és motor-realizációt a canonical L0–L12 lánc érvényesíti; a completed eredmény és lineage passzív evidence-ként megfigyelhető. Nem garantálhat pozitív mozgást vagy a behavior cél teljesülését elégtelen evidence vagy fizikailag lehetetlen kérés esetén.

A robot személyisége, autonóm szándéka, RoomCruise karaktere, social policyja és hosszú távú feladatválasztása a V3 feletti robot/behavior réteg felelőssége. A RoomCruise envelope és EXPLORE célpreferenciák host-oldali profilként jutnak a canonical command útra. L6 továbbra is birtokolja a coverage/progress state-et, a lokális cél lifecycle-ját, a costmap-, footprint-, rollout-, recovery- és feasibility-döntéseket. A több mission által használt trajectory scorer execution-policy; nem válik automatikusan RoomCruise behavior-policyvá.

A BrainCore a felső célgazda. TaskGraph mellett helyi Python-skill-hivatkozást
is felügyelhet. A kognitív kliensek ugyanazon teljes RobotInterface-en
használhatják az owning képességeket és fejlesztői eszközöket; közönséges `.py`
skilleket hozhatnak létre, módosíthatnak, menthetnek és futtathatnak, külön
runtime/developer aktiválási hierarchia nélkül. A megbízható, szabványos Python
külön interpreterben fut; ez meghibásodási/GIL-izoláció, nem sandbox.
A könyvtár discoveryja nem importál skillkódot a hostba vagy a controlba.
Egy futás az induláskor betöltött forrásváltozatot használja, és LLM nélkül
folytatódik; módosítás csak új indításkor töltődik be. Restart nem folytat
automatikusan korábbi aktív célt vagy fizikai műveletet. A program visszatérése
és az emberi cél igazolt teljesülése külön eredmény.

Egyszerre egy fizikai mission lehet. A skill SDK-ja kizárólag canonical
RobotInterface/CommandGateway műveleteket kérhet; nem kap belső V3-, motor-
vagy GPIO-handle-t. STOP vagy workerhiba után a host visszavonja a futás
műveletindítását, megállítja saját canonical intentjét és elengedi saját
observer/media demandjeit. Késői kérés nem éleszthet vissza revokált futást,
és workerhiba nem jelent automatikus mozgás-újrapróbálást.

„V3 CLOSED” feltétele: azonos szemantikai fogalomnak egy konfigurációs tulajdonosa van; a fizikai minimumok származtatottak; ingress acceptance, mission cap, operational limit és safety külön authority marad; a CLI és a tuner a feloldott konfigurációt fogyasztja; a diagnosztika az inaktív vagy nem realizálható tartományokat feltárja. Strukturális lezárásnál azonos input és fizikai konfiguráció mellett azonos execution eredmény szükséges. A későbbi behavior tuning külön változtatás, külön validációval.


A composition root validált, immutable configot injektál; layer nem olvas fájlt, environment variable-t vagy globális config managert. Actuationt érintő config csak biztonságos production lifecycle-határon, fizikailag inaktív motor mellett cserélhető.

GUI, CLI, LLM, tool vagy host/operator control irányban csak a canonical command ingress kliensén keresztül kérhet robotműveletet a `CommandGateway` felé. A host/operator command-request authorityval rendelkezhet, de production actuation-, motion-, safety- vagy motor-authorityval nem.

A host/operator controller birtokolhatja a felhasználói és host-oldali session orchestrationt: runtime process start/stop/shutdown, command-producer process lifecycle, readiness/IDLE/ALLOW várás, capture-session koordináció, diagnosztika és többfázisú fizikai tesztszekvencia. Ezek host-side state-ek; nem válhatnak L0–L12 production state-té.

A production readiness, lifecycle és safety truth a runtime tulajdona. A host/operator olvashat runtime statust és használhatja azt orchestration döntésekhez, például ACTIVE parancs előtti readiness-váráshoz, valódi ALLOW visszaigazolásához, IDLE felismeréséhez, tesztfázis mérési végpontjához vagy fail-safe megszakításhoz. Nem szintetizálhat saját readiness/ALLOW truth-ot, nem írhatja felül a runtime STOP/FAULT döntését, és nem valósíthat meg kerülő navigation-, motion-, actuator- vagy safety controllert.

Egy logikai aktív command liveness mechanizmusának pontosan egy ownere lehet. A heartbeat ütemezés, command revision folytonosság, TTL-frissítés és atomi command-publikálás a canonical command producer/ingress stack felelőssége. A host/operator elindíthatja, megfigyelheti és leállíthatja ezt a command producert, de ugyanazt a heartbeat/revision/TTL/mailbox mechanizmust nem implementálhatja párhuzamosan.

A resident `CommandGateway` önállóan validálja a command trustot, sorrendet, freshness/TTL-t és process limiteket. Command expiry, hiány vagy ingress-hiba fail-closed STOP/FAULT marad; külső orchestration ezt nem kerülheti meg.

Capture host/operator által koordinálható; replay és evidence
compilation kizárólag explicit offline developer művelet.
Mindegyik passzív observation/evidence capability.
Capture-integrity vagy diagnosztikai hiba önmagában nem
indokolhat production STOP, SHUTDOWN vagy FAULT állapotot.
A validáció sikertelennek minősíthető a robot működésétől
függetlenül. A tényleges production safety-hibák és a
felhasználói STOP authority változatlan.

A runtime headless. Külső I/O megfelelő edge/device, canonical command ingress vagy passzív observation/capture adapterben történik. Adapter vagy edge komponens birtokolhat a saját I/O-, timing-, buffering-, trust- vagy protocol-felelősségéhez szükséges bounded technikai state-et. Nem birtokolhat azonban más réteghez tartozó szemantikai production state-et, és nem válhat kerülő command-, motion-, safety- vagy motor-authorityvá.

## 10. V3-only source és dependency szabály

A védett V3 production és canonical validációs source csak V3-at, standard libraryt és explicit jóváhagyott production dependencyket importálhat. Egy új dependency nem válhat control/state authorityvá, nem sértheti a bounded működést, és a replay/determinizmus módjának egyértelműnek kell maradnia.

A host/operator dependency iránya egyirányú: host/operator függhet a canonical command ingress, runtime status/lifecycle edge, capture felületektől, de production layer, TickEngine, composition/runtime root vagy CommandGateway nem függhet vissza launcher- vagy host/operator-implementációtól. Az, hogy egy host/operator modul technikailag a `v3` Python package-ben található, önmagában nem teszi production réteggé.

Különböző numbered layer implementationök nem importálják egymást. Azonos numbered layer belső subsystem/helper/domain moduljai importálhatják egymást, ha a canonical layer boundary, az egyetlen state owner és a cross-layer dependency irány változatlan marad. A generikus observation/fan-out komponens data-blind marad: nem függ layer implementationtől, engine-től, capture-format logikától, hardware-I/O-tól vagy consumer-specifikus serializációtól.

Külső GUI/vizualizáció/agent kliens használhat saját függőségeket a V3 csomagon kívül, de production V3 nem függhet vissza ezektől.

## 11. Capture, Replay és offline evidence

Capture, replay és offline evidence-feldolgozás passzív capability, nem control authority. Hibájuk vagy lassúságuk nem módosíthat robotdöntést vagy motor-outputot. A persistent container formátuma implementációs döntés; a követelmény az ellenőrizhető integrity és a bounded visszakereshetőség.

Az offline MCAP-olvasó kizárólag az inputból közvetlenül bizonyítható adatot
normalizálja, indexeli és ellenőrzi. Nem diagnosztikai orchestrator, nem
futtat replayt vagy pytestet, és nem ad robotikai verdictet. A diagnózis külön
fogyasztó felelőssége.

### 11.1 Capture integrity

Production observation bounded és nem blokkoló; encoding/tartós I/O nem lehet control-kritikus úton.

Required evidence loss esetén az artifact megőrizhető, de az érintett scope-on nem nevezhető teljesnek és nem lehet exact-replay MATCH-re jogosult. Egy delivery edge integrityjének egy authorityja legyen; downstream ne rekonstruáljon más, nem ekvivalens counterből második loss truth-ot.

A production shutdown és recovery nem várhat capture-backlogra
vagy artifact-finalizálásra. A capture saját bounded lezárást végez.
Partial és canonical final artifact legyen egyértelműen
megkülönböztethető.

Capture csak indokolt replay/diagnosztikai evidence-et tartson; nincs „mindent logoljunk” követelmény. A persisted capture szemantikájának egy canonical encoding/értelmezése legyen; container/bridge ne hozzon létre versengő encoder/decoder authorityt.

A normál capture elsődlegesen system-behavior recorder:
a mintavett rendszerállapot, command/mission, navigáció, mozgás,
safety és health bizonyítéka.

A capture elsődleges forrásai a meglévő, lezárt production
snapshotok és publikált interfészek. LiDAR-geometria a meglévő
feldolgozott scan-, perception- vagy navigációs interfészről
rögzíthető. A normál capture nem igényelhet közvetlen raw
LiDAR-owner kapcsolatot.

Az 1/5/10 Hz-es napló kompakt rendszerállapotot rögzít.
Az explicit 50 Hz-es sensor-debug (c 50) scope lezárt inputokat,
state-et és replay-checkpointokat rögzíthet, közvetlen raw
szenzorút nélkül.

A mérési idő, source sequence, generation és koordináta-frame
megmarad. Az offline térbeli diagnosztika csak minősített,
azonos frame/generation pózok közti mérésidejű illesztést
használhat.

Erőforrás-konfliktus esetén a capture mintavétele csökkenthető,
adat eldobható vagy a capture lekapcsolható. Az ebből eredő
integrity-hiány kizárólag a diagnosztikai artifactot érinti.

A navigációs tér/costmap megfigyelése az aktív owner publikált interfészét használja. Teljes Nav2 módban ez a ROS map/costmap-diagnosztika; nem kell hozzá második L4-térkép vagy külön LiDAR-capture csatorna. Natív L4-mapping explicit megfigyelésekor a completed, bounded lokális costmap-snapshot legfeljebb 5 Hz-en rögzíthető. A production oldalon csak a már létező cellák fix, legfeljebb 4096 cellás C-packelt skalárpuffere és kis lineage-header készülhet; a teljes typed objektumgráf, JSON-kódolás és cellák kibontása nem kerülhet a control publisherre. A már létező capture transport viszi ezt közvetlenül az observation consumerhez. A hiányzó L4/térkép explicit unavailable állapot, az elveszett snapshot integrity-hiány. Az offline nézet külön jelöli a planner által ténylegesen használt lokális cellákat és az összegzett szenzorpont-történetet; az egyik nem helyettesítheti a másikat.

A capture metadata külön jelöli a kért scope-ot. A szándékosan nem kért raw evidence nem adatvesztés, de nem nevezhető teljes raw evidence-nek; a mintavett behavior-log nem exact-replay evidence. Integrity alapértelmezésben a kért scope-ra vonatkozik, explicit raw/replay-kéréshez a megfelelő evidence tényleges jelenléte szükséges.

### 11.2 Canonical replay

Replayhez kell a futtatandó lezárt `TickInputs`, tényleges config és minden olyan determinisztikus state/input, amely nélkül a scope nem reprodukálható. Ebbe explicit beletartozik az adott live tick input-closure pontján láthatóvá tett aszinkron completion eredmény, annak hiánya, capability/recovery állapota, valamint completion/transport hibája abban a typed formában, ahogy az a lezárt `TickInputs` részévé vált. A completion **láthatósága, capability/recovery állapota és hibaállapota replay-input**. Ugyanez igaz az explicit engedélyezett delayed `MissionExecutionFeedback` értékre, ha az adott tickben L5 inputja volt.

A Replayer ugyanazt a canonical production composition/TickEngine utat futtatja offline; saját layer-logika tilos. Replay nem futtathat vagy időzíthet újra aszinkron workert azért, hogy utólag kikövetkeztesse, melyik tickben lett volna látható az eredmény vagy mikor állt volna helyre a worker: az adott tick lezárt `TickInputs` értéke authority a completion láthatóságára, capability/recovery állapotára és hibájára. Az első eltérő tick/réteg/mező közvetlenül megnevezendő.

Production FAIL/FAULT futás is lehet teljes, MATCH replay evidence. Stateful slice csak megfelelő prefixből vagy bounded production-state checkpointból kaphat MATCH-et; checkpoint nem live authority és nem pótol hiányzó tick inputot.

Ha validation scope replayt kér, csak tényleges `MATCH` teljesítheti a replay gate-et. `MISMATCH`, replay error vagy el nem végzett kért replay nem PASS. Explicit replay-off esetén replay-egyezésre nem tehető állítás.

Capture/evidence hiány nem software divergence. Software divergence csak elegendő evidence/state mellett, tényleges canonical replay-eltérésből állítható. Bounded, rövid életű conversion/bridge artifact megengedett, de nem válik authorityvá; az eredeti final capture marad authority.

### 11.3 Explicit offline MCAP-olvasás

Nincs
automatikus evidence-feldolgozás vagy evidence-supervisor. 
A hostoldali
RobotInterface/AgentCore explicit software capabilityként delegálhat a közös
offline MCAP/DIAG/replay ownereknek; ez nem production input vagy layer-authority.
A nehéz agent-evidence művelet a meglévő resident-runtime guardon halad át,
nem indíthat és nem állíthat le automatikusan fizikai futást az elemzés kedvéért.
Az agentválasz méretkorlátos projekció: omission/source pointer/hash jelöli a
kihagyást, az eredeti MCAP és a teljes származtatott artifact megmarad.
A developer explicit `r mcap`
vagy `r diag` paranccsal dolgozik az eredeti MCAP-on a `tools/mcap` közös
olvasóján keresztül. Production és canonical replay nem importálhatja ezt a csomagot.

Az offline olvasó snapshot EOF-ig olvas, minden biztonságosan recoverelhető
message-et elszámol, a sérülést és a bizonytalan byte-tartományokat jelenti.
Nem gyengíti a strict production/replay readert. A teljes raw payload az MCAP-ban
marad, eredeti bájtjai elérhetők; a nézet vagy lekérdezési limit nem jelent
source truncationt. Nincs köztes EVI/bundle előfeltétel. Korábbi capture és
evidence automatikusan nem törölhető.

A `COMPLETE`/`PARTIAL` scan-státusz a feldolgozás és a forrás struktúrájának
állapota; nem robotikai verdict vagy exact-replay állítás. A capture marad az
eredeti authority. Az offline index és minden normalizált nézet visszavezethető
source message-re. Részletes CLI/olvasási szerződés: `docs/MCAP_EVIDENCE.md`.

### 11.4 Verdict és root-cause szemantika

Külön fogalom:

1. production run outcome;
2. capture/evidence integrity;
3. replay verdict;
4. diagnosztikai bizonyosság.

Ezek nem olvaszthatók össze. Production FAULT mellett lehet teljes capture + MATCH replay; normál run capture-je lehet hiányos.

Root-cause szabályok:

* capture-integrity hiba elsősorban **evidence blocker**, nem automatikusan robotikai/software ok;
* megfigyelt esemény bizonyítható, de upstream oka csak kauzális evidence mellett nevezhető `PROVEN`-nek;
* heurisztika/korreláció nem emelhető bizonyított okká;
* a legkorábbi kauzálisan upstream eltérés fontosabb, mint egy későbbi súlyosabb következmény; severity önmagában nem root-cause sorrend;
* hiányzó evidence esetén az ok maradjon bizonyítatlan/evidence-blocked.

Temporal diagnosztikánál az állításhoz szükséges source revision és measurement/reference idő őrzendő; processing/publication latency nem helyettesítheti a fizikai measurement időt.

Nem kötelező általánosan: minden payload hash-e, schema registry, provenance graph, build fingerprint a control contractban, layerenkénti receipt/proof, minden belső üzenet round-trip tesztje vagy teljes fizikai szimulátor. Hash/checksum használható artifact-integrityhez, de nem lehet control input.

## 12. Kötelező, célzott tesztkapuk

A konkrét gate/pack/release kiválasztás a [pytest policy](docs/PYTEST_POLICY.md)
és a [canonical runner](v3/test_runner.py) feladata; itt a változás által érintett
invariánsok bizonyítási scope-ja szerepel.

Alapkapuk:

* import guard;
* immutable/domain/safety contractteszt;
* TickEngine sorrend/egyszeri evaluation/egyetlen L12 döntés;
* fail-closed upstream/lifecycle/input/writer-failure teszt;
* determinisztikus replay és első divergence;
* motor-edge változásnál fizikai STOP/FAULT inaktivitás bizonyítása.

Recoverable capability/recovery változásnál célzottan bizonyítandó: expected transient state nem használ stale/invalid eredményt pozitív actuationhoz; HOLD/STOP alatt a fizikai output inaktív; bounded recovery után csak friss, revalidált evidence enged resume-ot; old/superseded generation completion nem fogadható el; recovery-exhaustion determinisztikus, explicit unavailable/FAILED vagy indokolt terminal policyhoz vezet; live és replay ugyanazon recovery-state sorozatból azonos layer-outputot ad.

Mission-lifecycle delayed-feedback változásnál bizonyítandó: nincs same-tick downstream→L5 callback vagy közvetlen state-write; a feedback korábbi completed tickből származik, immutable és mission/command identityhoz kötött; a feedback ugyanazon későbbi tick `TickInputs` része live/replay módban; L5 marad a mission lifecycle egyetlen ownere.

Host/operator boundary változásnál célzottan bizonyítandó: minden pozitív motion request és STOP a canonical command ingressen halad; aktív command livenessnek egyetlen logikai ownere van; a host/operator runtime readiness/ALLOW/FAULT truth-ot fogyaszt és nem gyárt második authorityt; command-producer hiba vagy megszakítás fail-safe útra jut; production V3 nem függ vissza az operator implementációtól; capture orchestration nem tér vissza production control inputként.

Szenzor/algoritmus-változás saját közvetlen invariánsait célzottan bizonyítja.

Observation/capture boundary változásnál bizonyítandó: producer oldalon nincs consumer I/O/serializáció; required loss explicit; latest-only coalescing nem rontja required capture-t; payload szemantikája nem változik; close/drain/finalize bounded; az esetleg elvesztett required evidence explicit integrity-hiány, és nem késleltetheti a production recoveryt vagy erőforrás-felszabadítást.

Capture/Replay közös boundary változásnál legyen valódi, stub nélküli end-to-end teszt typed production record → persisted capture → canonical replay útvonalon, valamint negatív integrity-loss és replay-failure eset. Compiler-változásnál a source/export accounting, a teljes field census, a lineage és az atomi publikálás legyen ellenőrzött.

Nincs általános kötelező schema/hash/provenance/receipt/formális proof-kapu. Formátum-specifikus interoperability, storage- és performance teszt a konkrét implementáció felelőssége.

Célzott teszt az alapértelmezett; széles regresszió csak tényleges közös boundary/kockázat miatt indokolt. Változatlan, már sikeres validációt nem kell mechanikusan újrafuttatni.

## 13. Fejlesztési határ és mikor változik ez a contract

Ez a dokumentum nem workflow és nem implementációs leltár. Stabil architektúra csak bizonyított meglévő rendszerigény/hiba vagy explicit elfogadott új capability-követelmény miatt változzon. Feltételezett, konkrét igény nélküli jövőbeli lehetőség önmagában nem indok általános framework vagy új authority bevezetésére. Új capability a legkisebb teljes natív V3 szelet legyen. Safety/quality gate-et nem szabad csak azért lazítani, hogy teszt átmenjen.

**Ezt a dokumentumot módosítani kell**, ha változik: ownership; production control/data edge; motor/safety/lifecycle/command authority; layer felelősségi határ; fail-closed safety invariáns; determinisztikus execution/replay alapfeltétel; production–observation authority-határ; a capture/replay evidence alapvető completeness/MATCH/root-cause szemantikája; vagy V3 dependency boundary.

**Nem kell módosítani csak azért**, mert változik: layeren belüli algoritmus; ugyanazon numbered layer belső subsystem/modulstruktúrája; tuning/threshold/config; queue-kapacitás; capture konténerformátum/topic/chunkolás; azonos szemantikájú encoder-optimalizálás; CLI/GUI/agent brief mező; ideiglenes replay bridge; fájlnév/modulon belüli refaktor; vagy authorityt nem változtató diagnosztikai tool.

A pillanatnyi implementáció authorityja a canonical source + aktív config; a konkrét futásé a run-bound evidence. Mindkettőnek e dokumentum architekturális korlátain belül kell maradnia.
