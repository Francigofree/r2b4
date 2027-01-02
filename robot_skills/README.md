# Mentett Python-skillek

[Dokumentációs térkép](../docs/README.md) · [SDK és futtatás](../docs/ROBOT_SDK_AND_SKILLS.md) ·
[mért fejlesztés](../docs/SKILL_DEVELOPMENT.md)

**Hierarchikus készlet:** a [védett katalógus](basic.json) és a
[képességleltár / használat](../docs/LVL0_BASIC_SKILLS.md) 23 LVL0 műveletet, 16 LVL1 eljárást és az LVL2 `visit_object`, `patrol_greet`, `meet_person` feladatot adja;
a LIFE skillek LVL3-ak. A [szintek és felelősségek terve](../docs/HOME_KEPESSEGEK.md#lvl0lvl3-skillhierarchia-és-felelősségi-szerződés) a HOME-roadmap része. Lekérdezés: `robot.skill.list(level=0)`, részlet:
`describe(name)`, minta: `source(name)` / `copy(name, new_name)`. A basic
eredeti runtime-ban nem módosítható és nem törölhető; másolata szerkeszthető.
A meglévő `invoke` és az SDK `sequence` ugyanabban az invokációban kombinálja őket.

**Következő fejlesztés:** [HOME / `home_life`](../docs/HOME_KEPESSEGEK.md).
A [GOLDEN funkcionálisan lezárt, humán elfogadású alap](../docs/AGENTIKUS_KEPESSEGEK.md).
A [home_life](home_life.py) védett LVL3 H0/H1 szelete a közös életciklust használja: érvényes kezdőpóz után friss, stabil tárgypéldány megközelítése, felé fordulás, újraészlelés, magyar név és tartós megjegyzés. Helyi riport és bounded kezdőpózra visszatérés is van; H2, az emberhez vitt beszámoló és fizikai elfogadás még nyitott.
Az [hyperactive_life](hyperactive_life.py) védett LVL3 katalóguselem,
`origin=repository`; az SDK `list(level=0..3)` szűrést ad. A LVL3 program választ,
a LVL2 saját receptet és szemantikus eredményt ad. A LifePolicy delegál, a közös
futtató a Brain ugyanazon goalját/cursorát használja. Az alsó skill ugyanazt
az SDK-t és invokációt használja. Az alapértelmezés folyamatos; `duration_s`
csak külön mérési ablak. Minősített hely-/tárgymemória és friss személyészlelés
is alakítja a választást; ez nem teljes GOLDEN képességlefedettség.
Az S4 első recovery-szeletében a kifutott RC és a név szerint engedett
hely-/tárgynavigációs vagy emberkeresési kudarc saját hibája megmarad.
A Brain friss, ugyanazon mérési generációjú canonical STOP/zero állapotból
`BLOCKED` eredményt fogadhat el; új szenzormegfigyelés után választhat újra.
Legfeljebb három egymást követő ilyen helyreállítás engedett; a szenzorpoll nem
nullázza. Fault, STOP/cancel, régi adat, generációváltás és egyéb hiba lezárja
az életet. Problémaközlés és owner-outcome alapú ablakvégi összegzés van.
Az S4 célgráf a meglévő Brain-goalon komponál több lépést és új megfigyelést;
környezeti változás módosíthatja, friss személy megszakíthatja. Saját cancel,
canonical STOP és gyermek-cleanup után egy terv függeszthető fel. Friss mérés,
újraminősített cél és új activity-id kell a folytatáshoz; régi pozitív/cancel
kérés nem hat az új munkára. Az OutcomeLearner ugyanabban a közös memóriában tanul.
Az S2 bekötés alapértelmezésben saját háttérbeli `objects()` sessionnel figyel
navigáció közben is. Az eredeti észlelések a közös World/Spatial memóriába
kerülnek; a kamera degradációja külön látszik, a saját session lezárása más
megfigyelőt nem állít le. A teljes korábbi GOLDEN mérési minősítés NOT PROVEN;
nyitott kapui nem automatikus HOME-feladatok.
Az M1 [patrol_greet](patrol_greet.md) rövidített fizikai demonstrációja, valamint
az M2 hely-/célpontmemória és az M3 tárgymemória funkcionális elfogadása teljesült.
A jelenlegi RC/FP elfogadott alapállapot.

A skill egy `NAME.py` modul, rendszerint `async def run(robot, **parameters)`
belépéssel. A közös library AST-ből listáz, import nélkül; az opcionális
`NAME.md` leírást a runtime is olvassa. Az opcionális teszt
`tests/test_NAME.py`. A worker a beolvasott source-változatot futtatja külön
processzben, a közös SDK-val; a megszakítás a host feladata.

```bash
./r skill
./r help skill
./r execute skill.source --parameters '{"name":"monitor_region"}' --json
./r execute skill.status --parameters '{"run_id":"ID"}' --json
./r execute skill.stop --parameters '{"run_id":"ID"}' --json
```

A `./r skill NAME --parameters '{...}' --json` végrehajtás, nem source megtekintés.
A mozgásos skillhez az aktuális feladatra adott kifejezett mozgásengedély kell.
A könyvtár nem automatikusan jóváhagyott vagy bizonyított viselkedések listája.

| Skill | Szerep / bizonyítási határ |
| --- | --- |
| [home_life](home_life.py) | H0/H1 első szelet: futáspóz, ownerrel ellenőrzött tárgylátogatás és World-megjegyzés; a munkaablak STOP-pal zárul. World-alapú helyi beszámoló és bounded teljes-pózos visszatérés; H2/emberhez vitt beszámoló még nyitott. |
| [visit_object](visit_object.py) | LVL2: egy explicit tárgypéldány teljes látogatása ugyanazon Brain-recepttel, mint a HOME; más skillből is hívható. |
| [inspect_object](inspect_object.py) | LVL1: bounded landmark-újrakeresés, legfeljebb két kis nézőponttal. A keresési jelöltet a `visit_object.Task` friss host evidence alapján minősíti; fizikai elfogadás még NOT PROVEN. |
| [report_home_run](report_home_run.py) | LVL1: motormentes, tényszerű helyi beszámoló egy lezárt HOME-futásról; World-ledger vagy restart után az eredeti archívum, külön opcionális hangeredménnyel. |
| [return_to_origin](return_to_origin.py) | LVL1: ugyanazon Brain-invokáció rögzített kezdőpózára visszatérés, friss teljes-pózos utófeltétellel. |
| [hyperactive_life](hyperactive_life.py) | Funkcionálisan elfogadott helyi élet: önellenőrzés, Brain-owned célgráf, revízió és prioritásos folytatás, párhuzamos megfigyelés/beszéd és bounded recovery. A HOME fejlesztés alapja, saját mérési korlátaival. |
| [room_cruise](room_cruise.py) | Véges Room Cruise behavior. Az aktív időablak nem teljes szobabejárási bizonyíték. |
| [follow_person](follow_person.py) | Véges követés, friss detektorral és kamera-demanddel; nem név szerinti felismerés. |
| [patrol_greet](patrol_greet.md) | Feltételes RC → kötött FP → hallható üdvözlés → hátralévő RC; egy találkozás, friss közelségi végfeltétel. |
| [greet](greet.py) | Rövid hangos üdvözlés a közös voice-owneren, friss STOP mellett; lejátszási siker nem hallhatósági bizonyíték. |
| [speak](speak.py) | Paraméterezett beszéd a közös TTS providerrel/lejátszóval, mozgás nélkül. |
| [listen](listen.py) | Egy Groq STT-válasz ébresztőszó és automatikus végrehajtás nélkül. |
| [ask](ask.py) | Kérdés kimondása és egy válasz átvétele egyetlen hangkérésben. |
| [teach_place](teach_place.md) | Aktuális hely tartós tanítása a lokalizált mentett SLAM-gráfban; pozitív mozgás nélkül. |
| [go_to_place](go_to_place.md) | Tanított helyazonosító feloldása és célba érés, invokációhoz kötött behaviorrel és STOP-pal. |
| [remember_objects](remember_objects.md) | Stabil kamera–LiDAR tárgyak tartós térképi emléke pozitív mozgás nélkül. |
| [approach_object](approach_object.md) | Tartós, álló tárgy utolsó ismert helyének megközelítése, natív navigációval. |
| [monitor_region](monitor_region.py) | Motormentes person-presence observer/cliprögzítés, normalizált kép-regionnel; gap és cliphiba külön eredmény. |
| [terkepesz_r2b4](terkepesz_r2b4.py) | Véges Room Cruise survey/capture, aktív FULL 50 Hz capture-rel. A tartós geometriát a SLAM Toolbox menti (`r slam save`). |
| [navigation_validation](navigation_validation.md) | Explicit mozgásos, bounded navigációs mérés és source-binding. |
| [slow_test](slow_test.md) | Explicit mozgásos encoder/velocity próba; becslés nem független útmérés. |
| [camera_dark_test](camera_dark_test.py), [camera_motion_30cm](camera_motion_30cm.py) | Kamera/média kísérletek; a második fizikai mozgást is kér. |
| [lce_coop_probe_261011](lce_coop_probe_261011.py), [live_probe_261010](live_probe_261010.py), [sim_probe_20261013_215123](sim_probe_20261013_215123.py) | Konkrét fejlesztési probe-ok; dátumuk és forrásuk szerint értelmezendők. |

A [system_validation](system_validation.py) a `validate_sensors`, `validate_drive`,
`validate_localization`, `validate_navigation`, `validate_perception`,
`validate_lifecycle`, `validate_behaviors` részskilleket ugyanabban az invokációban
hívja. Minden rész külön futtatható. Aktív az önálló mérési megfigyelés,
a perception eredeti detektor-/frame-lineage és két observer izolációja,
a lifecycle mérési consumer-release/reattach folytonossága, valamint a
kiválasztott szimulációs navigáció/behavior és összetett fázisváltás;
a még nem implementált vagy nem futtatott hibaeset explicit INCONCLUSIVE.
Részhalmaz kiválasztása sem teszi a teljes rendszereredményt PASS-szá.
A sim motion-esetekhez a simulator `validation.context` adaptere kell;
a `environment`/`exercise_motion` paraméter nem fizikai mozgásengedély.
Az observer-ellenőrzés üres friss detektorméréssel is lefut; a pixellekérés,
target-/epoch-hibainjektálás és a drive/safety részskill hiányzó esetei külön
INCONCLUSIVE eredmények. A lifecycle részskill nem injektál production hibát.

A `monitor_region` a readiness után méri az intervallumot, coverage-réseket és
cliperedményeket követ. Az output media ownerben/assetként marad; a default
egyedi `/tmp` cél helyett `output_dir` megadható. Nyolcórás működés, éjszakai
felismerés és Pi-throughput nincs általánosan igazolva.

A skillparaméterek és pillanatnyi readiness a konkrét source/descriptor alapján
ellenőrizendők. A közös SDK nem security sandbox és nem második motorút.
A hangskillekhez a közös voice service kell (`./r voice on`); a `hri.state`
mutatja az elérhetőséget. API és példák: [voice](../docs/PERCEPTION_AND_VOICE.md#skillből-elérhető-hang).
