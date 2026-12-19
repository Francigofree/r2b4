# Decentralizáció: szakmai értékelés és lezárási javaslat

2026-12-19. **Önálló source-first értékelés és roadmapjavaslat; nem jóváhagyott roadmap.**
Vizsgált HEAD: `c492cbfe5cacbb8a39af0b3de35385781aa91062`, az aktuális working tree.
A meglévő runtime-/naplóváltozásokat megőriztem. Production kódot, konfigurációt,
normatív előírást nem módosítottam; fizikai robotműveletet nem indítottam.

**Javaslat:** az elfogadási scope és a moduláris System Validation minimuma
kerüljön előre. A legkorábbi konkrét javítás a host lifecycle-ját feltartó
megfigyelési függőség megszüntetése. Ezután a szükséges önálló SDK-megfigyelés,
a meglévő szimulátor szűk validációs adapterbővítése és a közös funkcionális
elfogadás következzen. Általános V3-, Capture-, DIAG-, Replay-, launcher- vagy
tesztrefaktor nem indokolt előfeltételként.

## 1. Mit mutat a jelenlegi production adatút?

Az ellenőrzés a forrásszimbólumokat, hívóikat, a resident és public host
kompozíciót, az aktív konfigurációt és a célzott teszteket követte.
A vizsgált területek: hajtás/safety, perifériák és lokalizáció, Nav2/Following,
perception, SDK/skill/host lifecycle, capture/replay/DIAG, launcher, CPU-mérés,
normatív dokumentáció és a kötelező tesztmanifestek. Ez a decentralizáció
függőségi auditja; nem minden algoritmus helyességének vagy minden opcionális
provider fizikai működésének igazolása.

| Terület | Forrásból igazolt jelenlegi állapot | Következmény |
| --- | --- | --- |
| Aktív végrehajtó | A `NativeControlComposition` full-Nav2 ága a `MotionCore`-nak delegál, majd visszatér a régi világmodell felépítése előtt: [native_control.py:160](../../v3/composition/native_control.py#L160). A Core `world_model=None` határral épül: [core.py:137](../../r2b4_motion/core.py#L137). | A világmodell/planner leválasztását nem kell újrakezdeni. Az aktív tick nem futtat L4-et vagy második helyi rolloutot. |
| Hajtás | A Core egy `FinalSafetyGate`-et hoz létre; a Pico-szervó és a host PWM-konfiguráció kizárják egymást: [core.py:62](../../r2b4_motion/core.py#L62), [core.py:144](../../r2b4_motion/core.py#L144). | A canonical command, végső safety és abszolút lease garanciák megtartandók. A decentralizáció nem több pozitív motor-authority. |
| Szenzor/lokalizáció | Az önálló producer a kerék/IMU adatot a külső lokalizációnak adja, az eredeti odometriát közvetlenül a LiDAR/SLAM felé publikálja: [peripheral_owner.py:98](../../r2b4_hardware/peripheral_owner.py#L98). | A Core már nem a mérési lánc órája vagy kötelező közvetítője. |
| Megosztott lifecycle | Több mérési kliens mellett egyetlen motion kliens lehet. A motion kliens elvesztése revokál, a többi klienst nem bontja le: [peripheral_owner.py:292](../../r2b4_hardware/peripheral_owner.py#L292), [peripheral_owner.py:309](../../r2b4_hardware/peripheral_owner.py#L309). | A közös producer önmagában megfelelő; nem kell minden driverből külön szolgáltatást készíteni. |
| Személy/perception | A személyklienstől külön `motion=False` perifériaigény indul: [person_client.py:47](../../r2b4_orchestration/person_client.py#L47). A kamera saját demand-setet és idle lifecycle-t használ: [vision_owner.py:97](../../r2b4_perception/vision_owner.py#L97). | Ezek működő decentralizált alapok. A személyészlelésnek nem kell motion runtime-ot indítania. |
| ROS ownerek | Mapping, navigation és following külön lifecycle-képességként van bekötve: [interface_adapters.py:18](../../v3/interface_adapters.py#L18). A service-demand elengedi a saját igényt, és megtartja más fogyasztóét: [ros_service_demand.py:91](../../tools/ros_service_demand.py#L91). | A dependency/lifecycle szemantikát kell elfogadni, nem új supervisorrendszert építeni. |
| SDK és skillek | Az async SDK önálló socketkliens. Az `invoke` ugyanabban a workerben, ugyanazzal az SDK-invokációval hív részskillt: [robot_sdk.py:131](../../r2b4_orchestration/robot_sdk.py#L131). | A kompozíció már létezik. Az egy aktív worker és a nested `skill.run` tiltása nem kompozíciós hiány. |
| Konfiguráció | A resolver owning importjai `r2b4_*` csomagokra mutatnak: [config.py:18](../../r2b4_orchestration/config.py#L18). Aktív fájlok: `hardver.json`, `fizika.json`, `speed_map.json`, `vezerles.json`: [config.py:381](../../r2b4_orchestration/config.py#L381). Az aktív választás Pico + `robot_localization` + SLAM Toolbox + full Nav2/Following. | A resolver általános V3-leválasztása már teljesült; ezt a friss célzott teszt is ellenőrzi. |
| Kompatibilitás | Például a [v3/engine.py](../../v3/engine.py) és a [régi L3 importhely](../../v3/layers/l3_state_estimation.py) ugyanarra az owning implementációra vezet. | Egy régi importhely nem bizonyít második állapotownert vagy aktív legacy algoritmust. |

Az „önálló alrendszer” helyes jelentése: saját felelősség és életciklus,
explicit adat-/readiness-függőség, rendezett igénykezelés és hibareakció.
A lokalizáció szenzorfüggősége, a navigáció lokalizációfüggősége és a fizikai
hajtás egyetlen safety-határa természetes. Nem cél a függőségmentesség,
az alrendszerenkénti processz vagy a központi composition root megszüntetése.

## 2. A tényleges akadályok, fontossági sorrendben

### B1. Megfigyelési I/O maradt a host lifecycle előfeltétele

**Bizonyított, elsőként javítandó működéselsőbbségi probléma.**
A kontrolloop capture-hibaizolációja már megfelelő irányú, de a felső host
lezárási útja nem teljesen passzív:

1. A `_skill_terminal` az `_action_lock` alatt terminális eseményt hoz létre,
   majd owned runtime esetén szinkron `_flush_evidence()`-t hív **a runtime
   felszabadítása előtt**: [robot_runtime.py:492](../../r2b4_orchestration/robot_runtime.py#L492).
2. A flush blokkoló writer lockot vesz fel és fájlt ír:
   [robot_runtime.py:717](../../r2b4_orchestration/robot_runtime.py#L717),
   [robot_runtime.py:322](../../r2b4_orchestration/robot_runtime.py#L322).
   Az azonnali I/O-kivétel kezelése nem időkorlát a megálló I/O-ra.
3. A worker `_done` csak a terminális callback visszatérése után áll be:
   [skill_runtime.py:300](../../r2b4_orchestration/skill_runtime.py#L300).
   A helyettesítő skill függő cleanup mellett elutasítható:
   [robot_runtime.py:969](../../r2b4_orchestration/robot_runtime.py#L969).
4. A periodikus host `poll()` is a behavior-lépéssel közös szálon flushol:
   [robot_runtime.py:777](../../r2b4_orchestration/robot_runtime.py#L777).
   A journal késése ezért a host előrehaladását is késleltetheti.

A motormentes auditpróba valódi PublicRobotRuntime–SDK–socket–worker utat
használt a repo meglévő fake canonical ownerével. Késleltetett terminális
journal mellett: `motion_revoked=true`, `finalizing=true`, owned runtime még
megvolt, `runtime_stops=0`, új skill: `SKILL_CLEANUP_PENDING`.
A writer elengedése után egyetlen runtime-stop és befejezett cleanup történt.
[Próba](../../tmp/decentralizacio_audit_20261219_ZCcJr3/journal_stall_probe.py),
[eredmény](../../tmp/decentralizacio_audit_20261219_ZCcJr3/journal_stall_probe.json).
Ez reprodukált lifecycle-csatolás; nem fizikai veszélyes mozgás vagy mért élő
SD-kártyahiba bizonyítéka.

**Legkisebb teljes javítás:** a command/behavior/terminal út csak bounded
eseménypublikációt végezzen. Tartósítás ne tartson production lockot, ne legyen
runtime-release, `_done` vagy következő skill előfeltétele, és ne foglalja el a
behavior pollert. A meglévő bounded queue/ObservationHub és egy szűk passzív
writer-edge elegendő alap; új evidence-framework nem kell. A flush puszta
áthelyezése a callback végére nem oldja meg a `_done` függőségét. Veszteség és
íráshiba legyen explicit evidence-állapot.

Ugyanide tartozik egy másik, **forrásból igazolt, élőben nem kimért** lifecycle-él:
az operator a resident process-exitre vár a transition lock alatt, observer
shutdown budgettel: [operator_controller.py:606](../../v3/operator_controller.py#L606).
A resident csak a status/capture véglegesítése után lép ki:
[v3_process_runtime.py:567](../../v3_process_runtime.py#L567), a supervisor csak
ezután engedi el a ROS-demandeket:
[operator_controller.py:1162](../../v3/operator_controller.py#L1162).
A fizikai STOP korábban megtörténik, de az artifact-drain a következő host
műveletet és a dependency-release-t késleltetheti.

Itt az igazolt motion-owner/hardver-release és az artifact-finalization
készültsége váljon külön. Capture-lassulás ne tartsa fenn a production
transitiont; szükség esetén a recorder veszítsen adatot. **Régi, még hardvert
birtokló runtime mellé új pozitív owner nem indítható.** Ez szűk lifecycle
átkötés, nem teljes launcher- vagy recorder-újraírás.

### B2. A Core nélküli szenzor/lokalizáció használat SDK-megfigyelése hiányos

A producer és a belső nem mozgási kliens már rendelkezésre áll, de a publikus
adapterkészletben a szenzorhealth és pose fő olvasási útja még `v3.health`,
`v3.pose`, a motion runtime státuszából:
[v3_control.py:20](../../v3/adapters/v3_control.py#L20),
[v3_control.py:74](../../v3/adapters/v3_control.py#L74).
A szemantikus `motion.session` szándékosan csak sessionállapot:
[motion_interface.py:41](../../v3/adapters/motion_interface.py#L41).

Ez nem teszi használhatatlanná a meglévő SDK-t. Viszont a kért, SDK-alapú,
Core nélküli szenzor-/lokalizáció-validációhoz nincs megfelelő önálló publikus
megfigyelési határ. A szükséges javítás egy szűk adapter a meglévő
`NativePeripheralClient(motion=False)` lezárt snapshotjaihoz és demandjéhez,
nem új szenzorbusz. Csak az elfogadáshoz szükséges source-idő, sequence,
generation, érvényesség, capability/pose és saját igényelengedés kell.
Raw payload és final/motor capability ne kerüljön az SDK-klienshez.
A publikus resource-neveket az implementációkor kell véglegesíteni.
A lokalizációs adapter itt az önálló producer eredeti lokális odometriáját
teszi hozzáférhetővé. A Core-ban képzett globális admission/quality terméket
egy új API-név nem teszi önálló becslővé; ennek külön költöztetése csak
konkrét fogyasztói követelmény esetén indokolt.

A hostban megmaradt `v3.robot_interface`, observation és action-catalog importok
valós csomagfüggőségek ([robot_runtime.py:259](../../r2b4_orchestration/robot_runtime.py#L259),
[robot_interface.py:173](../../v3/robot_interface.py#L173)), de önmagukban nem
bizonyítanak kötelező Core-indítást. Szemantikus működést akadályozó élt kell
bontani; a package teljes átnevezése nem előfeltétel. A szükséges közös facade
és értéktípusok owning helye rendezhető az érintett adapterek átvezetésekor,
ugyanarra az authorityra mutató átmeneti kompatibilitással.

### B3. Nincs moduláris System Validation; a szimulációs skillhatár részleges

A `robot_skills/`, orchestration és tools keresése nem talált általános
System Validation skillt. A meglévő `navigation_validation` speciális mérési
program: FULL 50 Hz capture-t, operator PID-et és `v3.status`-t kér,
[navigation_validation.py:73](../../robot_skills/navigation_validation.py#L73).
Ez egy indokolt célzott vizsgálat lehet, de nem általános rendszerelfogadás.
Nem kell törölni; a funkcionális ellenőrzőmodulok ne örököljék automatikusan
ezeket az implementációs előfeltételeket.

A natív navigációs szimulátor már valódi ROS/EKF/Nav2/Following és Pico-modell
integrációt használ, de a mentett skill opció csak `room_cruise` lehet:
[runtime.py:718](../../tools/navigation_simulator/runtime.py#L718).
A [SkillSession:22](../../tools/navigation_simulator/skill_session.py#L22)
szűk capability-készletet és [rögzített RC-belépőt](../../tools/navigation_simulator/skill_session.py#L53)
ad. A plant saját mérési/configuration útvonalát építi:
[runtime.py:924](../../tools/navigation_simulator/runtime.py#L924).
Ez algoritmusintegrációs bizonyíték, nem a külön native producer teljes
processz-/attach-/detach-topológiájának próbája.

A meglévő [motormentes skillszimulátor](../../r2b4_orchestration/skill_simulation.py#L357)
jó host/SDK/kompozíciós vizsgálathoz, de a szemantikus trace nem igazolja a
valódi ROS-stack vagy hardver működését. A két eszköz maradjon meg.
Az elfogadáshoz a meglévő navigációs simulator adapterét csak a szükséges
ellenőrző entrypointra és SDK-műveletekre kell kiterjeszteni; új simulator vagy
kötelező feldolgozási pipeline nem kell. A producer-lifecycle külön célzott
integrációs esettel és később motormentes élő próbával is igazolható.

### B4. A lifecycle-tesztfixture elmaradt a production API-tól

A friss célzott futás nyolc hibája a `test_subsystem_demand.py` navigation
eseteiben jelentkezett. A fixture egyparaméteres `_paths`/`status` és más
service-függvényeket helyettesít:
[test_subsystem_demand.py:28](../../tests/packs/feature/test_subsystem_demand.py#L28),
[test_subsystem_demand.py:113](../../tests/packs/feature/test_subsystem_demand.py#L113).
A production API már külön `service`-t visz át:
[nav2_planner.py:328](../../tools/nav2_planner.py#L328).

Ez tesztadapter-drift, nem nyolc bizonyított production lifecycle-hiba.
A fixture-t kell az aktuális API-hoz igazítani, és az elkülönített
navigation/following igényeket ellenőrizni. A megőrzendő állítások — másik
consumer megtartása, incarnation, utolsó demand release, STOP ownership —
szükséges garanciák; a tesztek törlése hibás válasz lenne.

### B5. A replay-lefedettségnek van konkrét, korlátozott hiánya

Az 5 Hz-es sampled replay már az eredeti Core-konfigurációból, mintánként az
eredeti közvetlen előállapotból kétszer számol újra:
[sampled_replay.py:45](../../v3/sampled_replay.py#L45). A megőrzött kimenet
összehasonlítás, nem input. Ez megfelelő komponenshatár-bizonyíték.

A runtime az előállapotot az ütemezett mintákhoz/shutdownhoz veszi fel
([v3_runtime.py:322](../../v3_runtime.py#L322)), viszont két minta közti
FAULT-rekordot külön is rögzíthet ([v3_runtime.py:426](../../v3_runtime.py#L426)).
Ilyenkor hiányozhat a fault eredeti előállapota. A completeness helyesen csak
akkor igaz, ha minden rögzített ticknek van replay-mintája:
[mcap_capture.py:1337](../../v3/mcap_capture.py#L1337).

Ez evidence-korlát, nem production fault-ok és nem indok alapértelmezett
50 Hz-es „mindent rögzítésre”. Ha a System Validation egy ilyen hibafutás
replayjét kötelezőnek jelöli, a megfelelő határt célzottan kell biztosítani
vagy az eredményt nem bizonyítottnak kell minősíteni. Faultot elhagyni,
előállapotot utólag kitalálni vagy hiányos felvételből MATCH-et állítani tilos.
Az összes hibaeset teljes rendszer-replaye nem új lezárási követelmény.

A DIAG-nál is van szűk, konkrét átvezetési pont: a
[localization analyzer](../../tools/diag/analyzers/localization.py#L20)
L4-et is kötelező view-ként kér. A [world_model analyzer](../../tools/diag/analyzers/world_model.py#L17)
ugyanígy a legacy világmodellhatárhoz kötött. A normalizer csak a ténylegesen
rögzített rétegeket hozza létre
([normalize.py:69](../../tools/mcap/normalize.py#L69)), az
[admission](../../tools/diag/admission.py#L25) ezért L4 nélküli Core-capture-nél
hiányzó evidence-et jelezhet. A lokalizációs elemzéshez szükséges L1–L3
adatot nem kell L4 hiánya miatt kizárni; a világmodellvizsgálat maradjon
explicit nem alkalmazható. Ez analyzer-contract/coverage korrekció, nem DIAG
újraírás, és nem kötelező DIAG-lépés minden System Validation esetben.

## 3. A tervezet állításainak korrekciója

| Javaslat | Értékelés és döntés |
| --- | --- |
| Először AGENTS/normatív dokumentáció/legacy tesztek általános felülvizsgálata | A [robotalkotmány](../../ROBOT_ALKOTMANY.md) már engedi az önálló ownereket és V3-on kívüli adatcserét. A [pytest policy](../PYTEST_POLICY.md) már tiltja a tuning/helper implementáció befagyasztását. Külön előzetes reform helyett az érintett slice konkrét ellentmondását kell javítani. |
| Motion Core további minimalizálása | Csak bizonyított felelősségütközés vagy kritikus compute/IO miatt. Az aktív map/planner/kerékszervó már kint van. A freshness, covariance, continuity, frame/identity és guidance-admission helyes Core-feladat lehet. |
| Pose-history/offline PWM kötelező eltávolítása | A history aktívan részt vesz a késleltetett globális mérés elfogadásában: [state_acceptance.py:1787](../../r2b4_motion/state_acceptance.py#L1787), [state_acceptance.py:1855](../../r2b4_motion/state_acceptance.py#L1855). Nem törölhető szemantikai kiváltás nélkül. Külső provider mellett a natív lokális filter nem fut: [state_acceptance.py:618](../../r2b4_motion/state_acceptance.py#L618). Az offline PWM nem aktív Pico-szabályozás. Ezek leválasztása opcionális tisztítás, amíg nincs igazolt működési akadály. |
| Capture önállósítás | A kontrolloop már elnyeli a capture hibáját, és a stop feltétele független: [v3_process_runtime.py:482](../../v3_process_runtime.py#L482), [v3_process_runtime.py:503](../../v3_process_runtime.py#L503). Bounded relay és loss-accounting is van: [process_sidecars.py:565](../../v3/process_sidecars.py#L565). A szükséges további munka a B1 lifecycle-él. |
| Adaptív, skillkontextusos capture | Halasztható. A meglévő alacsony frekvenciás behavior recorder, események, Nav2/Following snapshotok és explicit debug-scope elegendő kiindulás. Új profil-/adaptációs mechanizmus csak konkrét evidence-hiány vagy erőforrásütközés után indokolt. |
| MCAP helyett rosbag2 | Nincs azonosított hiányzó követelmény, amely itt átállást indokolna. Az MCAP és a meglévő canonical encoding/reader megtartandó; általános technológiai felsőbbrendűséget nem állítunk. |
| DIAG/Replay átvezetése | A sampled Core replay már létezik. A DIAG lokalizációs analyzer L4-előfeltétele szűken korrigálandó, ha ezt az elemzést használjuk; a legacy world-model vizsgálat lehet nem alkalmazható. Nem kell teljes újraírás vagy minden külső ROS-algoritmus determinisztikus visszajátszása. |
| CPU/CPU2 közös új alap | A sima `cpu` már önálló `/proc/stat` alapú magterhelésmérő, nincs benne alrendszer-besorolás: [host_cli.py:205](../../v3/host_cli.py#L205). A CPU2 csak `v3/nav2/slam/other` csoportokat ismer, és Core runtime nélkül elutasít: [r2b4_cpu2.py:413](../../tools/r2b4_cpu2.py#L413), [r2b4_cpu2.py:650](../../tools/r2b4_cpu2.py#L650). Az önálló ownerek attribúciója hiányos. Szükség esetén szerepfelismerés és Core nélküli mérés javítandó a jelenlegi eszközben. A két nézet közös feltételekkel összevethető; összevonásuk nem funkcionális előfeltétel és nem CPU-optimalizálási projekt. |
| Launcher általános leválasztása | A `r` bootstrap ténylegesen `v3.launcher_cli`-ra és `v3` mappára épül. Ez csomagolási maradvány; a központi CLI nem központi robot-authority. Először B1-et kell javítani, a működő routingot megtartani. |
| Skill Library almappák | A lapos korlát valós: [skill_library.py:37](../../r2b4_orchestration/skill_library.py#L37), [skill_library.py:140](../../r2b4_orchestration/skill_library.py#L140). Nem decentralizációs előfeltétel. Az `invoke` már lehetővé teszi a moduláris validációt. |

A Core minimalitását felelősségekkel kell meghatározni: nincs benne szenzor-I/O,
raw kép/pontfelhő, térképépítés, detektor, helyi planner vagy második kerékszervó;
van benne a canonical végrehajtáshoz és fail-closed döntéshez szükséges bounded
állapot. Rétegnevek, fájlhossz vagy az összes pose-mező eltűnése nem jó mérce.

## 4. Dokumentáció és tesztek: mit kell megtartani, mit átvezetni?

**Megőrzendő:** egy state owner, canonical CommandGateway, egy végső pozitív
safety-engedély, Pico lease/watchdog, STOP revokáció, eredeti mérési idő és
generation, bounded transport/recovery, stale/invalid fail-closed, determinisztikus
lezárt komponenshatár és explicit capture-integrity/scope. A single skillinvocation
és az idegen session megőrzése szintén szükséges ownership-szabály.

**Konkrétan elavult kötöttség:**
[test_skill_runtime_lifecycle.py:75](../../tests/packs/feature/test_skill_runtime_lifecycle.py#L75)
a runtime-stop előtt már lemezről olvassa és megköveteli a terminális eseményt.
A szükséges garancia az esemény létrejötte, helyes lineage-e és csak a saját
runtime felszabadítása; a disk-completion sorrend B1-et konzerválja.
Az [azonnali journal-hibateszt](../../tests/packs/feature/test_skill_runtime_lifecycle.py#L208)
hasznos, de nem fedi a blokkolt writert. Hasonlóan a
[host shutdown-budget teszt](../../tests/packs/feature/test_temporal_host_boundaries.py#L103)
a capture miatti process-exit várakozást rögzíti; az új lifecycle-szemantikával
együtt kell átvezetni, a hardver-release garancia megtartásával.

A gate-ben szereplő GPIO/RP1 és StopOnly teszteket nem szabad név alapján
törölni. Ugyanakkor ezek nem bizonyítják automatikusan az aktív
Core→remote final→Pico út teljes coverage-ét. A [15 gate](../../tests/gate/manifest.json)
és [9 scenario](../../tests/scenarios/manifest.json)
bejegyzést a támogatott production határokhoz kell hozzárendelni. Ha egy provider
vagy régi kompozíció támogatása ténylegesen megszűnik, ugyanaz a fontos garancia
az aktív úton maradjon, az opcionális történeti implementációteszt mehet packba.
Új kötelező tesztlista vagy korlátlan manifestbővítés nem kell.

A [DECENTRALIZACIO.md:64](../DECENTRALIZACIO.md#L64) még következő feladatként
ír korábban már futtatott szimulációkat, és resolver-leválasztást is sorol,
miközben a mai source és az importtiltásos teszt ezt már teljesíti.
A [MOTION_CORE.md](../MOTION_CORE.md) resolver-megállapítása frissebb.
A rétegcontract L4/L6-specifikus részeit a ténylegesen megtartott legacy
kompozícióra kell egyértelműen szűkíteni, ha az aktív Core határának dokumentálása
ezt igényli; a robotalkotmányhoz igazodó safety-szemantika ne gyengüljön.

A mostani felhasználói scope alapján a mozgásminőség optimalizálását ki kell
venni a javasolt lezárási kapuból. Egy meglévő 60 s-os RC-próba megtartható
kényelmes funkcionális smoke-ként, de a 60 s vagy a goldenhez mért simaság nem
önmagában decentralizációs követelmény. A végtelen HOLD, célt soha el nem érő
navigáció vagy el nem engedett owner továbbra is funkcionális hiba; ez nem
tolható ki „későbbi tuning” címén.

## 5. A moduláris System Validation legkisebb teljes megoldása

Egy mentett `system_validation` koordinátor és külön futtatható részskillek
elegendők, például `validate_sensors`, `validate_drive`, `validate_localization`,
`validate_navigation`, `validate_perception`, `validate_lifecycle`,
`validate_behaviors`. A koordinátor a már meglévő `robot.skill.invoke`-ot
használja. A közös ownership és megszakítás megmarad; párhuzamos nested
`skill.run`, új scheduler, regiszter vagy skillhierarchia nem kell.
A részskill a saját behaviorét `behavior.cancel` útján zárja; a globális
`robot.stop()` az egész invokációt visszavonhatja, ezért ez nem normál
közbenső fázisváltás. A külső STOP-ot külön elfogadási eset vizsgálja.

A javasolt `validation/components/functions/integration/infrastructure/regression`
ötös mappafa előzetesen túl sok kötöttséget teremt. Első iterációban a lapos
könyvtár működik. Ha később külön felfedezhető almappás skillek kellenek,
a névvalidációt, rooton belüli/symlink-ellenőrzést, forrás-/leírás-/tesztútvonalat,
CLI-feloldást és `invoke`-ot együtt kell szűken módosítani; önmagában az
`rglob` nem teljes megoldás.

| Részellenőrzés | Funkcionális elfogadás | Bizonyítás helye |
| --- | --- | --- |
| Szenzorok | Motion Core nélkül friss, eredeti idejű/azonosságú adat; duplicate nem új mérés; kiesés/stale explicit; saját igény elengedhető. | SDK + meglévő producer; motormentes live és szintetikus hibák. |
| Hajtás/safety | Canonical kérésből engedélyezett kerékcél; STOP/cancel/ownerhalál/lease-expiry megszünteti a kimenetet; régi pending munka nem térhet vissza. | Célzott regresszió + Pico-modelles sim; külön engedélyezett fizikai ellenőrzés. |
| Lokalizáció | Eredeti source-idő, folytonosság/generation, használható pose; Core attach/detach nem indít új fizikai odom-epochot. | SDK/producer lifecycle; ROS sim + motormentes live. Nem pontosságoptimalizálás. |
| Navigáció | SDK-n kért elérhető cél befejeződik; akadály/adathiány alatt indokolt HOLD/STOP; visszatérés csak friss guidance-ból; cancel végleges. | Meglévő natív ROS-szimulátor, majd engedélyezett live. |
| Perception | Kép/észlelés SDK-n elérhető; eredeti frame/generation; saját consumer release; más consumer megmarad. | Valódi kamera motormentesen; targetvesztés/epoch-váltás simben. Nem recall-tuning. |
| RC / FP / FACE | Véges RC és FP lefutás; követés targetvesztéskor biztonságos; FACE nem kér transzlációt; indokolatlan újrakezdés nélkül szabályos resume/terminate. | Részskillek + ROS/Pico sim; korlátozott live esetek. |
| Lifecycle és megfigyelés | Capture OFF, overflow/crash és blokkolt journal mellett is működő skillváltás/cleanup; motion STOP nem bontja le más személy-/mérési fogyasztó igényét. | Hibainjektálás + native producer attach/detach; a megfigyelési veszteség külön verdict. |
| Összetett skill | Egy invokációból megfigyelés, FACE/FP, rendezett cancel, RC vagy navigáció, végső stop és saját erőforrás-release. Más megmaradó observer működik. | Ugyanazok a publikus képességek; motormentes hostteszt, szükséges ROS adapterek, végül live. |

A kommunikációs/AI/hang smoke a már vállalt képességscope része lehet; ebből
nem következik új beszéd-, agent- vagy hosszú autonóm viselkedés fejlesztése.

Minden rész eredménye legyen kicsi: ellenőrzésazonosító, környezet
(`offline/sim/live`), `PASS/FAIL/INCONCLUSIVE/SKIPPED`, megfigyelt funkcionális
eredmény, source/config/invocation kötés és artifact-hivatkozás. A részletes
adat maradjon az eredeti MCAP-ban vagy a meglévő tool artifactjában; a worker
eredménykorlátját ne növeljük egy nagy JSON kedvéért.

Külön kell vezetni a funkció, safety-eset, capture-integrity és replay
eredményét. Az előírt részvizsgálat hiánya vagy evidence-hiánya nem PASS.
A skip csak előre deklarált opcionális scope-nál elfogadható. A koordinátor
visszatérhet strukturált hibariporttal; a Python `SUCCEEDED` önmagában nem
rendszerelfogadás. A kért replayhez tényleges MATCH és ellenőrzött scope kell.
A fizikai mozgás feltétele továbbra is az adott feladatban adott felhasználói
engedély; egy skillparaméter nem helyettesíti ezt.

## 6. Optimális fejlesztési sorrend

| Slice | Konkrét eredmény | Kilépési feltétel / függőség |
| --- | --- | --- |
| R0 — Elfogadási minimum | A fenti kötelező képesség-/hibaeset-mátrix szűkítése az aktív robotra; `system_validation` és néhány önálló részskill első változata, a jelenlegi API-kon. | A hiány explicit INCONCLUSIVE. Már mérhető a jelenlegi rendszer; nem vár általános infrastruktúra-refaktorra. |
| R1 — Működéselsőbbségi lifecycle | B1 journal/poller/terminal függőség megszüntetése, majd a resident/operator artifact-várás szűk átvezetése. | Blokkolt observer mellett lezárható skill, felszabaduló saját runtime/ROS-demand, új használható session. Hardver-exkluzivitás és canonical STOP megmarad. R0-val párhuzamosan indulhat. |
| R2 — Szükséges SDK- és validációs határok | B2 önálló szenzor/pose megfigyelés; B4 fixture-javítás; a részskillek és a meglévő simulator SDK-adapterének szükséges bővítése. | Core nélküli mérési próba SDK-ból, ugyanazok a részellenőrzések önállóan és koordinátorból; nincs fizikai adapterre eső simulator-fallback. A teljes System Validation R1-re is támaszkodik. |
| R3 — Az érintett határok rendezése | Csak a ténylegesen kiváltott production út/alias eltávolítása, célzott contract/doc/test átvezetés. A B5 replay-scope döntése a konkrét kötelező esetekhez. | Az aktív import-/call-út és a támogatott offline olvasók ismertek; nincs kettős owner. Támogatott történeti replayhez szükséges kódot nem törlünk automatikusan. R1/R2 saját regressziói közben is futnak. |
| R4 — Forráshoz kötött rendszerszimuláció | System Validation a szükséges RC/FP/FACE/navigáció/transition és hibaesetekkel; native producer lifecycle külön integrációval; releváns MCAP/replay. | Kötelező funkcionális esetek PASS; friss source/config kötés; safety és artifact verdict külön; előírt sampled replay ellenőrzött MATCH. Csak a változott vagy nyitott scope ismétlendő. |
| R5 — Fizikai elfogadás és lezárás | Előbb motormentes readiness/consumer-release, majd kifejezetten engedélyezett rövid, bounded drive/RC/FP/stop/skillváltás próbák a már validált forráson. Végleges állapotleírás. | Kötelező live esetek PASS, saját erőforrások felszabadulnak, maradék korlátok megnevezve. Funkcionális elfogadás; golden/minőség/CPU tuning nélkül. |

Függőség: **R0 → a konkrét hiányok; R1 és R2 részben párhuzamos → R3 → R4 → R5.**
A validáció nem a refaktorok végén kezdődik: minden slice a saját részskilljét
és célzott safety/lifecycle regresszióját teljesíti. A végső széles elfogadás
a kódtörlések után rögzített forráson történjen, hogy utólagos tisztítás miatt
ne kelljen automatikusan új élő próbákat futtatni.
R3 csak a már igazoltan kiváltott, érintett kódra vonatkozik; ha nincs ilyen
szükséges módosítás, kihagyható. Az összes kompatibilitási alias eltüntetése
nem tarthatja fel R4-et. A simulatorban nem támogatott hardveres részellenőrzés
legyen explicit nem futtatott eset; nem kell minden SDK-képességet emulálni.

Nem része ennek a lezárási sornak: rosbag2, adaptív skill-capture, új broker,
minden szenzor külön szolgáltatása, teljes launcher/DIAG/replay újraírás,
CPU-optimalizálás, kötelező almappák, általános SDK-teljességi vagy sandboxprojekt,
valamint mozgásminőség tökéletesítése. Ezek csak új, konkrét követelmény vagy
reprodukált funkcionális akadály esetén kerüljenek vissza.

## 7. Pontosított kilépési feltételek

A decentralizáció akkor zárható, ha a moduláris System Validation rögzített
source/config mellett igazolja, hogy:

1. A vállalt alrendszerek saját felelősséggel és explicit függőségekkel működnek;
   a Core nem a szenzor/perception lifecycle kötelező órája.
2. A vállalt képességek a publikus SDK-ból végrehajthatók, megfigyelhetők és
   megszakíthatók, provider/layer/PWM ismerete nélkül a normál skillekben.
3. Egy összetett mentett skill a meglévő képességeket komponálja, új alaparchitektúra
   vagy versengő pozitív motion-owner nélkül.
4. Az előírt stale/identity/ownerhalál/recovery/STOP esetek teljesülnek;
   az érvénytelen vagy lejárt evidence nem lesz mozgásjog.
5. Capture/journal/diagnosztikai hiba nem tartja fenn a production lifecycle-t;
   a megfigyelési hiány külön, őszinte evidence-eredmény.
6. A kötelező simulator- és live esetek megvannak; a kért komponens-replay MATCH.
   A már valóban kiváltott kód és az érintett dokumentáció rendezett.

A „biztonság garantált” mondat helyett az implementált invariánsokat és a
vizsgált hibahelyzeteket kell megnevezni. Egy véges System Validation futás
nem általános biztonsági bizonyítás. Ettől a safety-követelmények nem gyengülnek.

## 8. Az audit validációja és bizonyítási korlátai

| Friss vizsgálat | Eredmény |
| --- | --- |
| Core/config/importfüggetlenség, native lifecycle, ROS-edge, skillworker, sampled replay, capture-handoff, semantic motion: 9 célzott fájl | **52 PASS, 8 FAIL**. Mind a nyolc a navigation service-fixture fent részletezett API-driftje. [targeted.log](../../tmp/decentralizacio_audit_20261219_ZCcJr3/targeted.log) |
| Skill lifecycle, host budget és azonos invocationben futó subskill célzott tesztjei | **14 PASS**. A jelenlegi disk-before-shutdown kötöttséget is megőrzik; ezért a sikerük nem cáfolja B1-et. [lifecycle.log](../../tmp/decentralizacio_audit_20261219_ZCcJr3/lifecycle.log) |
| Blokkolt terminális journal, valódi host/SDK/worker + fake owner | **B1 reprodukálva**, canonical motion-revokáció megmaradt. [journal_stall_probe.json](../../tmp/decentralizacio_audit_20261219_ZCcJr3/journal_stall_probe.json) |
| Normál `./r test` | **24 PASS**, 1,85 s. [gate.log](../../tmp/decentralizacio_audit_20261219_ZCcJr3/gate.log) |

A [2026-12-18-i jelentés](20261218_motion_core_owner_flight_recorder.md)
eredeti RC/FP/takarás/TF/FACE MCAP-jei, `source.json` és `replay.json` fájljai
elérhetők a hivatkozott `tmp/core_*_20261218_*/run/` könyvtárakban.
A mentett eredmények MATCH-et jelentenek 108/82/80/80/58 független Core-mintára.
Az audit összevetette a manifesztben szereplő fájlok hash-eit a mai fájlokkal:
több production/composition/adapter/simulator forrás eltér. Részük kompatibilitási
átvezetés, de a korábbi source-kötés nem azonos a mai állapottal. Ezek a futások
nem automatikus friss elfogadás. Új ROS-szimulációt, eredeti élő MCAP újrareplayt
vagy fizikai mozgáspróbát ebben az auditban nem végeztem.

A friss sampled-replay tesztek valódi szintetikus MCAP-persist/replay/verification
utat is vizsgálnak, nem friss robotfutást. Az 5 Hz-es független döntésminta-replay
nem rekonstruál köztes 50 Hz tickeket, nem futtatja újra a külső ROS-algoritmust,
és nem bizonyít fizikai mozgást vagy megállást.

**Fennmaradó konkrét ügyek:** B1 bizonyított host-lifecycle csatolás;
az önálló SDK-szenzor/pose megfigyelési határ és a moduláris System Validation
hiánya; a nyolc fixture-hiba; a kiválasztott hibafutások replay-scope-ja;
a végleges topológia friss közös és engedélyezett fizikai funkcionális elfogadása.
