# Agentikus fejlesztési infrastruktúra — forrásalapú audit

**Követő állapot:** az F1–F6 megvalósítása és friss validációja a
[refaktorjelentésben](20261129_agent_infrastructure_refactor.md) található.
Az alábbi audit az implementáció előtti, dátumozott megállapításokat őrzi.

**Dátum:** 2026-11-29. **Vizsgált commit:** `01153835d8060d56b79c771c94c10c323e462dbc`.
Kezdéskor tiszta working tree. Az audit kizárólag dokumentációt módosít;
az `AGENTS.md`, a normatív contractok, a forrás, a konfiguráció és a runtime-prompt
változatlan. Ez dátumozott állapotértékelés és javaslat, nem új fejlesztési contract
vagy elfogadott roadmap.

## Válasz az öt kérdésre

| Kérdés | Auditvélemény |
| --- | --- |
| 1. Kihasználja az AGENTS az infrastruktúrát? | **Alapvetően igen.** Jó eszközökre és authoritykra mutat, előírja a source-first ellenőrzést és az evidence takarékos kezelését. A konkrét eszközválasztás és néhány valódi adapterkorlát kevésbé látható a belépőből. |
| 2. Van eszköz- vagy kapcsolati lemaradás? | **Igen.** Normatív szöveg és publikus evidence-bekötés ellentmondása; nem minden agentválasz méretkorlátos; ismételt scan/hash/decode; szűk source-felület; hosszú replay eredményének külön formátuma. |
| 3. MCAP–DIAG–Replay–Simulator? | **Összefüggő, production kódot újrafelhasználó rendszer.** A fő fejlesztési adósság az adatfeldolgozási költség, a fogyasztói illesztés és az automatikusan ismételhető integrációs bizonyíték körül van. |
| 4. Kis ráfordítás / nagy haszon? | **Igen:** valódi mezőprojekció, nyers bájtok igény szerinti előállítása, egy elemzésen belüli ellenőrzések újrahasznosítása, keresési fák levágása és a production fájltípusok olvasása. |
| 5. Elég hatékony az AGENTS? | **Jó és megtartandó alap.** Néhány rövid pontosítás indokolt; a nagyobb javulást az eszközimplementáció adja. Hosszabb AGENTS nem oldja meg a teljes payloadot visszaadó adaptert. |

Nem találtam ebben a vizsgált scope-ban igazolt új motor-/safety-bypass hibát.
Ez nem teljes safety-tanúsítás. A lent megnevezett hibák és hiányok nem szűnnek
meg attól, hogy a meglévő regressziók sikeresek.

## Módszer és bizonyítási határ

A dokumentáció tájékozódási térkép volt. A következtetések útja: owning symbol →
hívó → production composition/facade → feloldott config → célzott offline teszt.
A két authority: [V3 rétegcontract](../../STRUKTURALIS_RETEGEK_V3.md) és
[async contract](../../ASZINKRON_RUNTIME_CONTRACT_V3.md).

Részletesen vizsgáltam a launchert, tesztválasztást, agent source/config/evidence
adaptereket, a beszélgetési bekötést, capture-sidecart, két MCAP-olvasási szerepet,
DIAG-ot, canonical replayt és navigációs szimulátort. A teljes robot összes
algoritmusának, driverének és telepített dependencyjének auditja nem történt meg.
Titkos környezeti értékeket nem emeltem a jelentésbe; providerköltséget vagy
tényleges szolgáltatói kvótafogyást nem mértem.

Az aktív négyfájlos config hardverindítás nélkül feloldható volt:
`snapshot_id=5d7f033d3d59a7e630c38043dc261f76702f7a186dc18d6e50442fcc9c800ae0`,
`tick_period_ns=20000000`, `full_nav2_enabled=True`.
Ez konfigurációs tény, nem friss live readiness vagy mért 50 Hz-garancia.

## A tényleges rendszerkapcsolatok

```mermaid
flowchart TD
    DEV[Fejlesztőagent: AGENTS + shell / r] --> CLI[r launcher / owning CLI]
    USER[Robotnak adott szöveges kérés] --> LOCAL[ConversationService / helyi tervfeloldás]
    LOCAL --> AGENT[AgentCore / közös tool ownerek]
    AGENT --> PROPOSAL[Brain-javaslat és admission]
    PROPOSAL --> CMD[Canonical CommandGateway]
    CMD --> LIVE[V3 input closure / TickInputs / L0–L12]
    LIVE --> MOTOR[Egyetlen final motor authority]
    LIVE --> CAP[Passzív capture sidecar]
    RAW[Producer raw evidence] --> CAP
    CAP --> MCAP[Eredeti MCAP]
    CLI --> READ[tools/mcap Capture: offline scan / query / nézetek]
    MCAP --> READ
    READ --> DIAG[DIAG / Atlasz / feedback]
    MCAP --> STRICT[Strict MCAP reader / bounded replay bridge]
    STRICT --> REPLAY[Production V3 composition / offline motor sink]
    SIM[Virtuális plant + valódi SLAM / Nav2] --> SIMV3[Production V3 composition / virtuális motor sink]
    SIMV3 --> CAP
```

A diagram fő ágakat mutat: a production és simulator külön capture-sessiont
használ. **Az MCAP, DIAG, replay és simulator nem kötelező soros pipeline.**
Egy mezővizsgálathoz query elég; döntési kapcsolat vizsgálatához DIAG;
determinista eltéréshez megfelelő scope-ú replay; új zárt hurkú kísérlethez simulator.

### Fejlesztőagent és a robot saját agentje

Az `AGENTS.md` a repón dolgozó fejlesztő belépője. A roboton futó AgentCore
promptját a [conversation_interface.py:245–253](../../r2b4_voice/conversation_interface.py#L245-L253)
állítja össze a `conf/r2b4_agent_system.md` alapján. Az AGENTS automatikus
beolvasására a vizsgált agent/prompt forrásban nincs bekötés. A fejlesztő shellje
és az onboard toolkatalógus ezért eltérő hozzáférési felület.

A [source/evidence/config/learning registry](../../r2b4_orchestration/agent_tools.py#L274-L283)
közös ownerekből épül; a
[SoftwareInterfaceAdapter](../../r2b4_orchestration/software_interface.py#L17-L33)
ugyanezeket használja. Ez jó újrafelhasználás.
A fizikai `robot.call` Brain-javaslattá alakul
([agent_tools.py:101–122](../../r2b4_orchestration/agent_tools.py#L101-L122)).
A pontos STOP a journal/TTS előtt jut a canonical interface-re
([executor.py:73–87](../../r2b4_orchestration/executor.py#L73-L87)).

A kvótatakarékosság több eleme már létezik: a
[helyi tervfeloldás](../../r2b4_voice/conversation_service.py#L329-L347)
megelőzi a modellhívást; a
[capability-projekció](../../r2b4_orchestration/agent_tools.py#L34-L90)
veszteségmentesen faktorizálja az ismétlődő descriptorokat; a
[failover](../../r2b4_voice/llm_failover.py#L281-L347)
provider-cooldownt kezel, és nem hajt végre újra már lefutott toolt.
Ezek helyett új router vagy külön agent-admin rendszer építése nem indokolt.

### MCAP és runtime

A resident belépő ténylegesen
[ProcessMcapCaptureSessiont komponál](../../v3_process_runtime.py#L772-L808).
A sidecar bounded queue-t és külön raw producer→capture csatornát használ;
normál mintavételezésnél behavior-projekciót, sensor-debugnál teljes rekordot ad át
([process_sidecars.py:492–506, 533–615](../../v3/process_sidecars.py#L492-L615)).
Az async contract szándéka tehát felismerhető a production wiringban.
A teljes debug rekord processzek közti továbbítása ettől még nem ingyenes;
friss CPU/jitter-mérés nélkül nem állítható teljesítményjavulás.

A [capture_rate.py](../../v3/capture_rate.py) alapértéke **5 Hz**;
1/5/10 Hz behavior-mintavétel és explicit 50 Hz sensor-debug külön scope.
A [contract 11.1–11.2](../../STRUKTURALIS_RETEGEK_V3.md#L414-L440)
helyesen nem engedi a mintavett log hiányzó inputjainak replay-adattá feltételezését.
A capture integritása a kért scope teljessége, nem robotikai feladatsiker.

Két olvasási szerep van, indokolt eltérő elfogadási feltételekkel:

| Felület | Feladat és határ |
| --- | --- |
| [tools/mcap/reader.py](../../tools/mcap/reader.py) + scanner | Offline diagnosztika, snapshot EOF, salvage, locatorok, mező- és nézetkészlet. Sérült forrásból is megőrizheti a bizonyítható üzeneteket. |
| [v3/mcap_reader.py](../../v3/mcap_reader.py#L345-L400) | Strict production/replay integritás, final metadata, kért evidence teljessége. Hiányt elutasít. |
| [v3/mcap_writer.py](../../v3/mcap_writer.py#L1-L7) | Stdlib-alapú, tömörítetlen, indexelt MCAP CRC-kkel; nincs production `mcap` pip-függőség. |

A salvage és strict út összevonása nem automatikus egyszerűsítés: eltérő
bizonyítási feladatot végeznek. A közös wire-szemantika független tesztelése viszont
fontos; lásd F6.

### DIAG és a többi fogyasztó

A [DiagContext](../../tools/diag/context.py#L92-L104) a közös `Capture`-t nyitja.
A [registry](../../tools/diag/registry.py#L70-L151) tizenkét analyzert köt be,
required/optional evidence admissionnel. A riportokban source/hash, producer
commit és DIAG+MCAP source-fingerprint van
([provenance.py:31–78](../../tools/diag/provenance.py#L31-L78)).
A [persistence](../../tools/diag/persistence.py#L43-L102)
atomi publikálást és fsync-et használ. Ezek erős, meglévő alapok.

A `navigation_root_cause` rögzített mechanizmust és hipotézist különít el;
az L3-ból számolt út nem független fizikai ground truth. Az
[admission](../../tools/diag/admission.py#L18-L68)
view/topic jelenlétet ellenőriz: az APPLICABLE nem garantál minden mintára
teljes időbeli/geometriai bizonyítékot. Az analyzer coverage/quality mezőit is
olvasni kell.

A `diag full` egy contextet használ, de az analyzerek számos nézetet külön
bejárnak. Ez az F3-ban mért költség forrása. További, alacsonyabb prioritású
robusztussági lehetőség: a `run_all()` jelenleg az első runner-kivételnél megszakad
([registry.py:112–117](../../tools/diag/registry.py#L112-L117)).
Ha a kívánt termék részleges diagnosztikai riport, analyzer-szintű ERROR és explicit
partial státusz őrizhetné meg a többi eredményt. A mai fail-fast viselkedésből nem
következik bizonyított robotikai hiba.

### Replay és simulator

A [Replayer](../../v3/replay.py#L256-L305) a rögzített typed input/state/configból
kétszer futtatja a production compositiont. Nem indítja újra a külső
SLAM/Nav2/vision workereket, nem reprodukálja a live scheduler időzítését.
Az első divergence és a source-binding az eredmény része. MATCH hibás fizikai
becslés determinisztikus reprodukciója mellett is lehetséges.

A [replay bridge](../../v3/mcap_replay_bridge.py#L30-L61) 4096 tick / 128 MiB
materializációs korlátot használ. A rövid életű JSON csak kompatibilitási híd;
nem új mérési authority. A korlát megtartandó, hosszú futásokhoz F5 indokolt.

A [szimulátor runtime](../../tools/navigation_simulator/runtime.py#L406-L441)
**valódi production V3 compositiont, SLAM Toolbox/Nav2 folyamatokat és bridge-eket**
használ virtuális planttel és motorsinkkel. Az aktív feloldott robotconfigból
indul, és a teljes Nav2 ágat megköveteli. A plant truth nem válik ingyenes globális
lokalizációvá. A 74-es live domain tiltott, a default 75; külön socketek,
lokális domain-lock és process groupok vannak
([runtime.py:40–100](../../tools/navigation_simulator/runtime.py#L40-L100)).

Ez több egyszerű algoritmus-mocknál, de nem fizikai hajtás-/talaj-/szenzorvalidáció.
Valós monotonic idővel pace-elt rendszer, nem gyorsított determinisztikus világ.
A szimulátor tick wall-time-jába a virtuális eszközgenerálás és publication is
beleszámít; nem izolált L0–L12/GIL-mérés
([runtime.py:697–725](../../tools/navigation_simulator/runtime.py#L697-L725)).

A simulator `analyze` strict integrity/timeline után a közös MCAP-contextre és
három DIAG analyzerre épül
([evidence.py:142–220](../../tools/navigation_simulator/evidence.py#L142-L220)).
Az analysis PASS feldolgozási eredmény: az egyedi report admission és a fizikai
feladatsiker külön marad. A `scenario` MCAP-ből származtatott világa részleges
modell; nem az eredeti fizikai környezet teljes rekonstrukciója.

A [sim autotune](../../tools/navigation_simulator/experiments.py#L186-L220)
train alapján rögzíti a győztest, holdouton külön vizsgálja, és nem telepít
production configot. A natív `r tune auto` ettől külön kísérleti út.
Új Gazebo-, általános orchestration- vagy evidence-framework szükségességét
a mostani forrásvizsgálat nem igazolja.

## Rangsorolt megállapítások

P1: elsőként rendezendő szerződéses vagy agenthasználati rés.
P2: célzott hatékonysági, reprodukciós vagy integrációs javítás.
A ráfordítás becsült nagyságrend, nem implementációs vállalás.

### F1 — P1: a normatív contract és a publikus evidence-facade ütközik

A [rétegcontract:442–448](../../STRUKTURALIS_RETEGEK_V3.md#L442-L448)
kimondja: „Nincs automatikus evidence-feldolgozás, supervisor vagy RobotInterface
evidence capability.” Ezzel szemben a default
[RobotInterface:181–183](../../v3/robot_interface.py#L181-L183)
publikus adaptert komponál; annak
[capabilities:1264–1267](../../r2b4_orchestration/robot_runtime.py#L1264-L1267)
software/evidence képességeket publikál. A
[host dispatch:622–623](../../r2b4_orchestration/robot_runtime.py#L622-L623)
a közös software ownernek továbbít. Ezt a
[publikus rendszerleírás](../PUBLIC_ROBOT_SYSTEM.md#agent-és-fejlesztői-toolok)
és az [SDK-leírás](../ROBOT_SDK_AND_SKILLS.md#L37-L40) is működésként dokumentálja.

**Igazolt eltérés:** az explicit publikus evidence capability tilalma és a
production bekötés egyszerre nem lehet teljesen igaz. Az automatikus shutdown
utáni elemzés tilalma ettől külön szabály; annak megsértését nem találtam.
Nem bizonyított command/safety-bypass.

**Legkisebb rendezés:** dönteni kell az explicit hostoldali evidence-facade
megengedettségéről. Ha szándékos, a contract ezt a szűk kivételt és az offline
guardot írja le; ha nem szándékos, a publikálást kell szűkíteni. Nem szabad
hallgatólagosan a kódot új normának tekinteni. Ebben a dokumentációs auditban
egyik policyváltozatot sem vezettem be.

### F2 — P1: a query és DIAG agentválasz mérete nincs következetesen korlátozva

A [query:8–35](../../tools/mcap/query.py#L8-L35) `field` argumentuma **szűrés**, nem
kimeneti mezőprojekció. A
[reader:151–187](../../tools/mcap/reader.py#L151-L187)
dekódolt payloadot és `payload_base64`-t is előállít. Az
[agent query:50–72](../../r2b4_orchestration/agent_evidence_tools.py#L50-L72)
1–100 üzenetre korlátoz, de a sorokat teljesen adja vissza. Egyetlen sor is nagy lehet.
Az [agent diag.run:91–108](../../r2b4_orchestration/agent_evidence_tools.py#L91-L108)
teljes `as_dict()` riportot ad vissza, saját kompakt projekció és artifact-mentés nélkül.

**Mért példa:** a meglévő `test_direct_query_preserves_payload_bytes_fields_and_lineage`
1024 pontos szintetikus LiDAR-fixture-jében a `/points/999/2` szűrő, `limit=1`
**43 281 karakteres** JSON-sort eredményezett, ebből **26 244 karakter Base64**.
A kiválasztott scalar értéke 234, de a sor mind az 1024 pontot visszaadta.
Ez nem nagy live mérés, hanem a visszaadási szemantika kis reprodukciója.

A [broker](../../r2b4_orchestration/agent_core.py#L67-L87) teljes eredményt őriz;
az [AgentCore:295–299](../../r2b4_orchestration/agent_core.py#L295-L299)
azt a következő promptba szerializálja. Különösen fontos: a
[prompting.py:19–24](../../r2b4_voice/prompting.py#L19-L24)
alapértelmezett karakterkeretei `None`, és a production AgentCore bekötés sem
ad külön keretet. A kódban létező opcionális promptlimit tehát **nem aktív általános
production védelem**. Providerenként lehet további keret; tényleges kvótahibát
vagy költséget itt nem mértem.

**Kis javítás, nagy haszon:** az agent adapter kapjon külön mezőprojekciót,
teljes szerializált méretkorlátot és explicit omission/source pointer/hash mezőket.
A nyers byte-lekérés maradjon elérhető, kifejezett igényre. A DIAG használja a már
létező feedback/replay kompakt mintáját, szükség esetén teljes artifacttal.
Ne változzon észrevétlenül a canonical `field` szűrő jelentése; ne csonkoljunk
JSON-sztringet vagy a verdictet megalapozó tényt.
Validáció: egyetlen nagy üzenet, sok találat, hiányjelzés és eredeti byte-visszakeresés.

### F3 — P2: a DIAG ismételten hasheli és dekódolja ugyanazt a forrást

A [Capture.open:91–115](../../tools/mcap/reader.py#L91-L115)
teljes scant és mezőkészletet készít. Minden `_sources()` ismét teljes
snapshot-hash ellenőrzéssel kezdődik; minden `iter_view()` újra rendezi a kiválasztott
locatorokat, és teljes payload-dekódolást kér
([reader:151–224](../../tools/mcap/reader.py#L151-L224)).
A rétegenkénti DIAG-iterátorok ezt megsokszorozzák, például
[execution_chain:44–69](../../tools/diag/analyzers/execution_chain.py#L44-L69),
[navigation_root_cause:101–126](../../tools/diag/analyzers/navigation_root_cause.py#L101-L126).
A nézetek a létrehozott Base64-t nem használják fel.

**Mérés:** a meglévő simulator teszt 720 302 bájtos, rövid szintetikus
`source/capture.mcap` fájlján egy contextnyitás és a `navigation`,
`navigation_root_cause`, `motion_performance` futtatása **28** teljes
`snapshot_sha256` hívást okozott, **20 168 456 bájt** összesített hash-bemenettel.
Megoszlás: open 1, analyzerek 8 + 11 + 8. Ez nem az összes I/O/decode költsége,
és nem OS-cache utáni fizikai lemezolvasás. Többórás capture-re nem mértem időt/RSS-t.

**Javaslat:** egy elemzési futáson belül közös verified snapshot/forráséletciklus,
rendezett locatorlista újrafelhasználása, projekciós olvasásnál Base64 elhagyása;
közös tickből több layer olvasása ott, ahol ez egyszerű.
A forráscsere/módosítás/truncation elutasítása és append-snapshot szemantika maradjon
változatlan. Az integritásellenőrzések vak kikapcsolása helyett ezek szemantikailag
azonos újrafelhasználása szükséges. Tartós SQLite/EVI/index-szolgáltatás nem kell.

### F4 — P2: az onboard source-felület nem fedi a teljes production forrásteret

A [source tools:11–17, 44–82](../../r2b4_orchestration/agent_source_tools.py#L11-L82)
csak Python/shell forrást és Markdownot keres/olvas; `config.read` négy JSON-fájlt
ismer. A robotnak közben production C++ overlaye, Nav2/SLAM YAML-ja és BT XML-je van.
**Közvetlen motormentes ellenőrzés:** a `source.read` a
`deploy/nav2_wheel_adapter/controller.cpp` és `conf/nav2_planner.yaml` fájlra is
`ValueError: file type is not exposed by this tool` választ adott.
Ez az onboard agent source-first képességének igazolt korlátja; a fejlesztő shellje
ezeket természetesen olvashatja.

A `root.rglob('*')` a kizárt könyvtárakat is bejárja, majd utólag szűr.
`tmp` és `replayer_data` nincs a deny-listában, a history/docs találatok sem kapnak
külön státuszt vagy prioritást. A
[sorolvasó:85–110](../../r2b4_orchestration/agent_source_tools.py#L85-L110)
240 kimeneti sort enged, de előtte az egész fájlt beolvassa; karakterlimitje nincs.

**Kis javítás:** bejáráskor levágott kizárások, stabil találati sorrend,
opcionális path-scope; célzott `.cpp/.hpp/.h/.yaml/.yml/.xml` támogatás a meglévő
titok-/runtime-kizárások mellett; streamelt sorolvasás karakterkorláttal.
History csak külön kérésre vagy explicit dátum/státusz jelöléssel.
Nem indokolt vector DB/RAG-platform. A könyvtármetszéshez a standard
[Python os.walk](https://docs.python.org/3/library/os.html#os.walk)
már biztosít mechanizmust; új függőség nem szükséges.

### F5 — P2: hosszú replayben van meglévő, de kihasználatlan batch-lehetőség

A simulator [ablakos replaye](../../tools/navigation_simulator/evidence.py#L90-L139)
1000 tick / 32 MiB csoportokat készít, majd minden ablakhoz a normál
`replay_capture`-t hívja. Ez ismét kéri a strict preflightot és authority-hasheket.
A [bridge API:46–61](../../v3/mcap_replay_bridge.py#L46-L61)
már támogatja a batchen belül igazolt authority/final event újrafelhasználását.
Ennek átvezetése várhatóan sok teljesfile-munkát takarít meg; hosszú capture-ön
ennek pontos ideje még mérendő. A 4096 tick / 128 MiB korlát nem hiba, nem kell feloldani.

Második illesztési rés: a simulator `R2B4_NATIVE_REPLAY_WINDOWS_V1` összesítője
független checkpoint-szeleteket jelent, `continuous_state_comparison=False`.
A [verify_replay_result](../../v3/replay.py#L404-L433)
csak a canonical egyedi replay sémát fogadja el; az
[evidence.feedback replay-olvasója](../../r2b4_orchestration/agent_evidence_tools.py#L197-L215)
ezt használja. Az ablakos összesítő tehát nem adható át azonos módon verified
replayként a feedbacknek. Ez igazolt formátumkorlát, nem hamis pozitív elfogadás.

**Javaslat:** előbb meglévő bridge-batch út újrafelhasználása, változatlansági
ellenőrzéssel. Ha kell sim→feedback összesített workflow, külön aggregate-verifikáció
az összes canonical gyermek, source hash és folytonos ticklefedettség ellenőrzésével.
A `continuous_state_comparison=False` jelentése maradjon látható: a checkpointonként
újraindított replay nem teljes, folyamatos állapotátviteli bizonyítás.

### F6 — P2: a független MCAP-interop és a ROS-integráció ismételhetősége hiányos

A [requirements-interop.txt](../../requirements-interop.txt) deklarálja a független
`mcap==1.4.0` tesztfüggőséget, de a tracked Python/shell tesztforrásban nem találtam
az upstream `mcap` reader/writer bekötését. A jelen hoston a csomag nincs telepítve.
A meglévő tesztek a saját writer, strict reader és offline reader viszonyát
alaposan vizsgálják; ez nem független implementációval végzett interop.

**Nagy hasznú kis kiegészítés:** opcionális pack a saját writer→upstream reader
és upstream writer→saját offline reader irányra, ismert CRC/index/topic/time/byte
ellenőrzésekkel. A strict reader csak a dokumentáltan támogatott subsetre vizsgálandó;
nem kell általános upstream-formátumelfogadást elvárni. Production dependency ne legyen.
Az [upstream nyers reader/writer példa](https://mcap.dev/docs/python/raw_reader_writer_example)
meglévő API-t ad, nem kell harmadik MCAP-implementáció.

A tracked fájlok között nem találtam `.github` workflow-t vagy más repóbeli CI-
pipeline-definíciót. Ez nem bizonyítja külső CI hiányát. A
[simulator tesztfájl](../../tests/packs/feature/test_local_navigation_simulator.py#L1-L13)
kifejezetten motormentes edge-teszt; teljes ROS-integráció explicit CLI-futás.
**Javaslat:** meglévő canonical runnerrel olcsó gate a szokásos automatizálásban;
külön, megfelelő ARM/ROS hoston rövid virtual-device smoke, szabályos cleanup és
capture/replay eredmény. Nem minden edithez teljes ROS-stack, nem új teszt-admin framework.

### F7 — P2: a fő Python-környezet reprodukciója gyengébb a ROS-prefixekénél

A [ROS lockok](../../deploy/nav2-planner-linux-aarch64.lock) explicit artifactokat
rögzítenek; a [frontier build](../../deploy/build_frontier_exploration.sh)
konkrét upstream commitot, a SLAM solver build verziót/checksumot ellenőriz.
Ezzel szemben a [requirements.txt](../../requirements.txt) egy része pin nélküli,
és keveri a runtime/tesztfüggőségeket. A hoston Python 3.11.2, pytest 7.2.1,
NumPy 1.24.2, SciPy 1.10.1 volt; ezek megfigyelt verziók, nem önmagukban hibák.

**Kis javítás:** a támogatott host Python/OS és natív csomagforrások rövid,
reprodukálható telepítési/constraints leírása; tesztfüggőségek külön kezelése;
meglévő doctor/report mellé szükséges dependency-verziók.
Nem indokolt pusztán a verziószámok kora alapján NumPy/SciPy/ROS tömeges frissítése.
Egy konkrét csere hardver-/ABI-/regressziós kérdés, külön feladat.

### F8 — P2: a repo generált runtime-adatokat is verzióz

A `git ls-files runtime` leltár **369 tracked fájlt**, összesen
**427 019 348 bájt** aktuális fájltartalmat mutatott, köztük logot, journalokat,
állapotot, lockot, média- és térképartifactot. A legnagyobb csoportok:
posegraph ~219,3 MiB, `.data` ~117,7 MiB, JSON ~42,5 MiB.
Ez working-tree fájlméret, nem mért Git-hálózatforgalom, objektumtár- vagy historyméret.

A [.gitignore](../../.gitignore#L25-L53) sok új artifactot kizár, de ez a már
tracked fájlokra nem hat. A runtime-adat és tartósan szükséges tesztfixture/elfogadott
térkép összekeverése növeli a diff-/keresési zajt és egy új checkout bizonytalanságát.

**Javaslat:** későbbi, külön áttekintett változásban megkülönböztetni a szükséges
fixture/deployment asseteket és a gépfüggő, generált állapotot; utóbbiakat a további
verziózásból kivenni, az eredeti evidence-et megőrizve. Nem javaslok automatikus
törlést, Git-history átírást vagy a teljes runtime könyvtár vak kizárását.

### F9 — P2: az offline erőforrás-policy és a toolhatár nem teljesen egységes

A [host DIAG](../../v3/host_cli.py#L327-L331) és az agent evidence toolok
[hardware_guardot használnak](../../r2b4_orchestration/agent_evidence_tools.py#L567-L638),
ami aktív resident runtime mellett elutasítja a nehéz elemzést. Ezzel szemben a
[launcher MCAP/sim ága](../../v3/launcher_cli.py#L391-L396)
közvetlenül delegál; a teljes scan, sim analyze/replay és ROS-szimuláció nem kapja
ugyanezt a kaput. Az izolált domain nem CPU/memória-izoláció.
Ez bizonyított policyeltérés, nem itt mért control-jitter hiba.

A [broker:74–80](../../r2b4_orchestration/agent_core.py#L74-L80)
a turn deadline-t csak ROBOTICS handlernek adja át; a hosszú READ/evidence művelet
futás közben nem kapja. A `hardware_guard` lockja is blokkoló.
Véges toolround-szám ezért nem azonos a megkezdett offline számítás időkorlátjával.

**Javaslat:** CLI/agent/help szinten közösen leírni a könnyű discovery, nehéz
helyi feldolgozás és offboard használat határát; szükség esetén a meglévő kaput
következetesen alkalmazni a nehéz módokra. Nem kell minden readhez runtime-stop.
Ha az evidence művelet interaktív turn része, kapjon kooperatív cancellationt és
bounded lockvárást a meglévő határon; ne induljon új általános job scheduler.

## Az AGENTS.md konkrét értékelése és javasolt pontosításai

| Jelenlegi utasítás | Érték / fennmaradó rés |
| --- | --- |
| Working tree megőrzése, explicit commit/push | Jó, közvetlenül végrehajtható. |
| Symbol → hívó → production wiring → aktív config → teszt | A legfontosabb szabály; feltárta az F1/F4 eltérést is. |
| Contractok authorityja, minimális adapterváltozás | Jó; az F1 miatt a két forrás ellentmondását jelenteni kell. |
| Meglévő MCAP/DIAG/Replay/Simulator/tuner használata | Jó, nem kényszerít felesleges teljes láncot. A scope kiválasztásához egy rövid emlékeztető hasznos. |
| Kevés mező/metrika, helyi feldolgozás, Base64 kerülése | Helyes cél, de az F2-ben a tool maga ad túl nagy eredményt. |
| Kis gate és indokolt célzott/release ellenőrzés | Hatékony: a kis gate itt 1,62 s volt. A manifestek megakadályozzák a kötelező készlet végtelen növekedését. |
| Kifejezett mozgásengedély, nincs bypass/automatikus retry | Helyes, megtartandó; a diagnosztikai név valóban nem garantál motormentességet. |
| Rövid, bizonyítási határt tartalmazó lezárás | Jó, az analysis/doctor/replay/live státuszok szétválasztásával használható. |

Az AGENTS maradjon rövid. A következő **javasolt**, itt nem alkalmazott
pontosítások legfeljebb néhány sorban férnek el:

- Az adott feladat előtt célzott `./r help PARANCS` / `./r commands --json`;
  `r tools` fájlleltár, nem readiness. `r diag` offline, `r d` / `r rt diag` live állapot.
- Capture vizsgálat elején tisztázd a scope-ot: mintavett behavior vagy teljes
  input/checkpoint. A normál 5 Hz-es capture-ből nem jár automatikusan exact replay.
- A fejlesztő shellje és a robot saját AgentCore tooljai külön felület;
  konkrét onboard korlátokhoz a [publikus rendszerlap](../PUBLIC_ROBOT_SYSTEM.md) tartozik.
- Contract–source eltérést ne oldj fel feltételezéssel: nevezd meg a két állítást,
  a tényleges bekötést és a szükséges döntést.

Az aktuális `field` szűrő korlátját előbb a
[MCAP használati lapján](../MCAP_EVIDENCE.md) érdemes egyértelművé tenni;
nem szükséges minden átmeneti toolhibát az AGENTS állandó szabályává emelni.
Az onboard `READ` kategória sem általános mellékhatásmentességi garancia:
`replay.run` artifactot ír, `skill.create/update` fájlt ment, `config.patch`
runtime-stop/restartot is végezhet. A mai feladat „csak doksi” korlátja ettől
függetlenül betartandó; ilyen műveletet az audit nem hívott.

## Javasolt legkisebb fejlesztési sorrend

| Sorrend | Feladat | Ráfordítás | Várható haszon / ellenőrzés |
| --- | --- | --- | --- |
| 1 | F1: explicit evidence-facade és contract összehangolása | Kicsi döntés és célzott módosítás | Megszűnik az agent számára kétértelmű authority. |
| 2 | F2: agentprojekció és Base64 csak kérésre; DIAG kompakt válasz | Kicsi–közepes | Közvetlenül kisebb prompt és kisebb providerterhelés; nagy együzenetes fixture. |
| 3 | F3: elemzésen belüli hash/rendezés/decode újrafelhasználás | Közepes | Kevesebb helyi CPU/I/O; ugyanaz a riport és változatlan integritás; nagy capture benchmark. |
| 4 | F4: keresési metszés és hiányzó production fájltípusok | Kicsi | Kevesebb irreleváns bejárás, valódi C++/ROS source-first; kizárási regressziók. |
| 5 | F5: meglévő replay batch API, szükség esetén aggregate adapter | Kicsi–közepes | Hosszú capture költsége és feedback-illesztés; hibás/hiányzó ablak elutasítása. |
| 6 | F6–F9: interop, célzott automatizált smoke, reprodukció, repo-higiénia, következetes offline policy | Több külön kis változás | Az egyes hiányokat külön scope-ban, mért indok alapján rendezni. |

A haszonirány forrásból és a kis mérésekből alátámasztott; százalékos
CPU-/token-/kvótamegtakarítást nem állítok. Új LLM, új szolgáltató, általános
cache-framework vagy kötelező többfokozatú evidence-lánc bevezetése nem előfeltétel.

Az upstream [MCAP reader](https://mcap.dev/docs/python/_modules/mcap/reader)
már topic/időablak szerinti indexelt olvasást és index nélküli fallbacket ad;
a [formátum leírása](https://mcap.dev/spec/notes) is támogatja a seek/filter utat.
Ezek referencia és teszt-orákulum szerepre használhatók. A saját salvage és
strict integritás-szemantika miatt a teljes olvasócsere haszna külön mérendő;
nem automatikus korszerűsítési követelmény. Külső források ellenőrzése: 2026-11-29.

## Elvégzett validáció és fennmaradó bizonytalanság

| Ellenőrzés | Eredmény és scope |
| --- | --- |
| `./r test` | **18 passed, 1,62 s.** Meglévő kis robot-contract gate, fizikai robotindítás nélkül. |
| Kilenc célzott meglévő tesztfájl, canonical runner | **77 passed, 16,84 s.** MCAP, flight recorder, CLI, agent feedback, DIAG, simulator edge és prompt/capability-projekció. |
| `./r commands --json` | 55 parancsot tartalmazó, gépileg olvasható katalógus. Nem readiness. |
| Hardvermentes ConfigResolver | Feloldás sikeres; snapshot és 50 Hz/full-Nav2 beállítás fent. |
| `./r sim doctor` | **PASS**, hiányzó dependency nincs, interfészek támogatottak, `physical_output=false`. Nem indult ROS-stack. |
| Source-tool típuspróba | C++ és YAML olvasásának elutasítása reprodukálva. |
| Szintetikus MCAP query / DIAG hash-számlálás | F2/F3 mérései; kizárólag karakter-, byte- és hívásszám került a modellkontextusba. |

A célzott parancs:

```bash
./r test tests/packs/deep/test_mcap_evidence.py \
  tests/packs/deep/test_flight_recorder.py \
  tests/packs/feature/test_mcap_evidence_cli.py \
  tests/packs/feature/test_agent_evidence_feedback.py \
  tests/packs/feature/test_tools_diag_evidence.py \
  tests/packs/feature/test_tools_diag_persistence.py \
  tests/packs/feature/test_local_navigation_simulator.py \
  tests/packs/core/test_agent_prompt_growth.py \
  tests/packs/core/test_agent_capability_prompt.py \
  --basetemp=tmp/infra_audit_20261129_pytest
```

A tesztartifactok egyedi `tmp/infra_audit_20261129_pytest/` alatt maradtak;
nem új mérési authorityk. A query-mérés fixture-je
`test_direct_query_preserves_pa0/input.mcap`, a hash-mérésé
`test_direct_mcap_analysis_repl0/source/capture.mcap` ezen a könyvtáron belül.
A hash-számlálás csak az adott audit-Python-folyamat függvényét burkolta;
forrásfájlt nem módosított.

**Replay/live evidence:** a célzott tesztek szintetikus capture-ön canonical
MATCH-et és sérülés/hiány elutasítását ellenőrzik. Nem futott friss fizikai mérés,
valódi mérési MCAP teljes auditja, teljes SLAM/Nav2 ROS-szimuláció, endurance,
release-suite vagy élő modellhívás. A doctor PASS és a pytest nem bizonyítja ezeket.
Sikeres, azóta változatlan ellenőrzést nem ismételtem meg.

**Konkrét nyitott tételek:** F1 normatív döntés, F2 kimeneti projekció, F3 ismételt
feldolgozás, F4 source-lefedettség, F5 hosszú replay illesztése és az F6–F9
reprodukciós/üzemeltetési javításai. Ezek javaslatokként maradnak; az audit nem
implementálta őket. Az AGENTS jó irányt ad, de az infrastruktúra e hiányait
utasításszöveggel önmagában nem lehet megszüntetni.
