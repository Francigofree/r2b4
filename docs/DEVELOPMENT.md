# Fejlesztés, validáció és bizonyítási határok

[Dokumentációs térkép](README.md) · [rövid agentutasítás](../AGENTS.md)

Ez a lap a meglévő [V3](../STRUKTURALIS_RETEGEK_V3.md),
[async](../ASZINKRON_RUNTIME_CONTRACT_V3.md) és
[pytest policy](PYTEST_POLICY.md) gyakorlati olvasási térképe; nem új kapurendszer.

## A változás scope-ja

Source-first: érintett symbol, közvetlen hívó, production composition, aktív config,
célzott teszt. A source-beli alternatíva nem automatikusan live út.
Az első hibás tick/boundary/konkrét érték vizsgálandó, downstream tünet helyett.
Csak a konkrét nyitott kérdés indokol más modult, historyt, logot vagy capture-t.

A legegyszerűbb, hosszú távon megfelelő megoldás az alap. Indokolt esetben az architektúra, az interfészek és az alrendszerek felelőssége szabadon módosítható. A kiváltott implementációkat és az elavult előírásokat távolítsd el.

## Meglévő validációs utak

| Változás / kérdés | Meglévő ellenőrzés |
| --- | --- |
| Normál agentváltozás | `./r test` kis robot-contract gate |
| Konkrét implementáció | Célzott file/node vagy `./r test pack NAME`, ha hasznos fejlesztői evidence |
| Közös canonical boundary, composition, aktív config, L12/motor-edge vagy release | Indokolt `./r test release` (`full` alias) |
| Decision input / persisted execution | Releváns teljes capture és canonical replay |
| Async/process boundary | Szükség szerint direct/process ekvivalencia, bounded transport, stale/crash/error, source-idő/sequence/revision/lineage és raw payload út |
| Performance/GIL/jitter cél | Azonos feltételű mérés; fizikai I/O, Python CPU/GIL, process transport, scheduler/CPU contention és L0–L12 külön |
| Fizikai változás | Konkrét, aktuális feladatban engedélyezett canonical live próba |

A manifestek és a [test_runner](../v3/test_runner.py) az elfogadási kiválasztás
forrásai. Új packteszt nem lesz automatikusan permanent követelmény.
Sikeres, azóta változatlan validációt nem kell újra futtatni konkrét ok nélkül.

## Mi mit bizonyít?

| Evidence | Amit önmagában nem bizonyít |
| --- | --- |
| Source/config ellenőrzés | Telepített dependency, friss readiness vagy fizikai működés |
| Szintetikus pytest | Szenzorminőség, modellel való élő routing, robotikai pontosság |
| MCAP scan COMPLETE / verified snapshot | A production capture teljes replay scope-ja vagy sikeres robotfeladat |
| Natív replay MATCH | Helyes fizikai becslés vagy a külső SLAM/Nav2 algoritmus újrafuttatása |
| L3 pose/velocity | Független chassis-ground-truth |
| 5 Hz-es behavior capture | Minden 50 Hz tick/input és exact replay |
| Szimuláció/holdout | Mért fizikai robotjavulás vagy minden valós környezet |
| Egy sikeres live session | Korlátlan, felügyelet nélküli megbízhatóság |

Aktuálisan source-ból látható korlát a
[FOLLOW centered-spin envelope](MOTION_TUNING.md#jelenleg-látható-korlát),
a skillworker [sandbox hiánya](ROBOT_SDK_AND_SKILLS.md#worker-és-megszakítás),
és a mentett térképhez szükséges explicit kezdőpozíció-hint, valamint a még nem bizonyított fizikai [újralokalizáció](SLAM_TOOLBOX_INTEGRACIO.md).
Az RP1 watchdog, fizikai hullámforma, encoder-integrity és mechanikai terhelés
eltérő kérdés: [sebesség/PWM](SPEED_PATH_AND_RP1_PWM.md).
A külön, 2026-11-29-i [fizikai refaktorterv](PICO2W_HAJTAS_INTEGRACIOS_TERV.md)
ezekre építve jelöli ki a Pico → LiDAR → AMR sorrendet és az offline/fizikai
elfogadás határát; a történeti evidence önmagában nem teljesíti az új kapukat.

## Live és történeti evidence

A 2026-12-07-i [decentralizálási első fázis](DECENTRALIZACIO.md#validáció-és-fizikai-eredmény)
Pico/encoder/CLI/időkorlát javításait a normál és release kapu, célzott packok,
motormentes readiness, 50 Hz MCAP és natív replay ellenőrizte. Az utolsó
előremeneti bakos próbán nem volt köztes safety-STOP vagy nulla motoroutput;
a felhasználó nem látott megakadást. Ez nem padlós navigációs elfogadás;
a részletes mérés, sebességtartási és fizikai korlátok a fázislapon vannak.

### Automatizált és explicit integrációs ellenőrzés

A [Robot contract workflow](../.github/workflows/robot-contract.yml) hardvermentes
Linux/Python 3.11 környezetben a meglévő `./r test` gate-et és a külön opcionális
`./r test pack interop` csomagot futtatja. Nem telepít GPIO-, ML- vagy ROS-runtime-ot.
A manifestek és budgetjeik változatlanok; a CI nem második release-tesztlista.

A [navigation simulator smoke](../.github/workflows/navigation-simulator.yml)
csak `workflow_dispatch` és explicit `run_ros_smoke=true` mellett indul,
dedikált `[self-hosted, linux, ARM64, r2b4-ros-sim]` runneren. A repohoz tartozó
`runtime/deps` prefixeket előre kell telepíteni; `clean:false` ezeket megőrzi.
Ez ne a fizikai robot aktív working tree-je legyen. Aktív resident runtime esetén
a smoke elutasít, nem állítja le a robotot. A jelenlegi v6 Actions lépésekhez
legalább 2.327.1-es runner szükséges; ennek telepítése nem a workflow feladata.
Upstream előfeltétel: [setup-python v6 release](https://github.com/actions/setup-python/releases/tag/v6.0.0).

A smoke `doctor` után egyetlen változatlan `room` scenario-t futtat a 75-ös
domainben, a meglévő saját process-group/finally cleanup-pal, külső INT-timeouttal.
PASS, final STOP, virtual body settling, MCAP és verified native replay kell;
a sikertelen küldetés nem minősül sikeres smoke-nak. Hiba után nincs automatikus
új próbálkozás. Az artifact hiba esetén is megőrződik, hét nap CI-retencióval;
ez nem a fizikai mérés eredeti MCAP-jának törlési policyja.
A workflow fájl elkészítése nem bizonyítja, hogy a távoli CI vagy egy megfelelő
self-hosted runner már be van kötve.

Technikai runtime approval nem felhasználói mozgásengedély. Ha a kérdés
motor-output nélkül megválaszolható, az az első út. Váratlan hiba után új fizikai próbát az ok vizsgálata előzzön meg. A production owner dokumentált lokális automatikus recoveryje ugyanazon feladat része, friss evidence és változatlan motorengedélyezés mellett; motor/GPIO kerülőút nincs.

A [történeti elemzések](analysis/README.md) konkrét környezethez, forráshoz,
config/capture scope-hoz tartoznak. Az artifact elérhetősége és az eredeti
eredmény újraigazolása külön kérdés. A korabeli „következő lépés” nem aktuális terv.
Jövőbeli munka irányát az aktuális feladat és új evidence alapján kell kiválasztani.

A 2026-11-25-i dokumentációs refaktorban a kis gate, a forrásból képzett
command-katalógus, a hardvermentes configfeloldás és a dokumentációs hivatkozások
ellenőrzése futott; új replay, ROS-futás, hardver- vagy fizikai mérés nem.
