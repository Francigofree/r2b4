# R2B4 — agentikus robotikai képességek

**Aktív fejlesztési irány és roadmap, 2026-12-23.**
[Agent belépő](../AGENTS.md) · [Robotalkotmány](../ROBOT_ALKOTMANY.md) ·
[Dokumentumtérkép](README.md)

## Irányváltás és megőrzött alapállapot — M0

Az R2B4-et bővíthető, agentikus robotplatformként fejlesztjük tovább.
A középpontban a robot képességeinek bővítése áll. A jelenlegi architektúra és
az RC (Room Cruise), FP (Follow Person) működése elfogadott funkcionális alapállapot;
ez felhasználói fejlesztési döntés, nem új mérési eredmény vagy általános
hibamentességi állítás. 

Az architekturális, decentralizációs, mozgásoptimalizálási és infrastruktúra-
fejlesztéseket felfüggesztjük. Eredményeik, forrásuk, tesztjeik és evidence-eik
megmaradnak. A [korábbi lezárási program](DECENTRALIZACIO.md) és a dátumozott
elemzések nyitott tételei nem előfeltételei az M1-nek. Érintett munka átmenetileg
újranyitható, ha konkrét új képességhez szükséges, vagy bizonyított működési/
biztonsági probléma indokolja. Az okot és a szükséges scope-ot az adott feladatban
kell megnevezni; ebből nem következik a teljes korábbi program újraindítása.

A megőrzött rendszer: szemantikus SDK és felügyelt skillworker, önálló érzékelési
és ROS-ownerek, SLAM Toolbox, Nav2/Following, canonical CommandGateway,
Motion Core/FinalSafetyGate és Pico helyi lease/watchdog. A részletes source-
belépők a [rendszerleírásban](PUBLIC_ROBOT_SYSTEM.md) és az [SDK-lapon](ROBOT_SDK_AND_SKILLS.md)
vannak. A korábbi [RC](analysis/20261215_rc_quality.md) és
[FP](analysis/20261220_semantic_follow_fusion.md) mérések a saját dátumukhoz és
scope-jukhoz kötöttek. A teljes System Validation hiánya nem új fejlesztési kapu,
de hiányzó vizsgálatot továbbra sem nevezünk PASS-nak.

**M0 elfogadás:** az irány, a megőrzendő RC/FP működés és a korábbi munkák
felfüggesztése ebben a dokumentumban és a belépőkben rögzített.
Ez az előkészítés nem valósítja meg az M1-et, és nem ad fizikai mozgásengedélyt.

## Stratégiai célok és célarchitektúra

- Agentikus működés: összetett feladatok végrehajtása meglévő képességek kombinálásával.
- Térbeli tudatosság: saját helyzet, környezet, helyiségek és objektumok ismerete.
- Tartós memória: a megszerzett környezeti tudás kikapcsolás után is megmarad.
- Összetett skillek: egyszerű képességekből magasabb szintű viselkedések épülnek.
- Természetes kommunikáció: emberi utasítások értelmezése és végrehajtási visszajelzés.
- Önálló döntés: következő művelet választása a feladat, környezet és képességek alapján.

A hosszú távú cél, hogy ne kelljen minden összetett viselkedést előre leprogramozni.
Ezek célok; a roadmap nem hirdet új, már működő runtime-képességet.

```text
emberi cél → agent / feladattervezés → skillek és szemantikus SDK
                                          ↓
                               önálló robotikai alrendszerek
                                          ↓ mozgáskérés
                         CommandGateway → Motion Core / FinalSafetyGate → Pico
megfigyelések → világmodell / tartós tudás → lekérdezés a feladathoz és skillekhez
SLAM Toolbox → geometriai térkép és lokalizáció → navigáció / térbeli tudás
```

A robotikai infrastruktúra önállóan működik; a futó skill/behavior nem igényel
periodikus LLM-hívást. Az agent feladatokat határoz meg, nem motorparancsokat;
nincs közvetlen motor/GPIO-joga. A világmodell megfigyeléseket és ismereteket
szolgáltat, nem közvetlen mozgásparancsokat. Tartós tudás nem friss mozgási evidence.
A geometriai térkép ownere továbbra is a SLAM Toolbox; a szemantikus réteg ezt
egészíti ki. A funkcionális igény alakíthatja az architektúrát, öncélú refaktor nem.

## Mérföldkövek és függőségek

| Mérföldkő | Eredmény és demonstráció | Elfogadási feltétel |
| --- | --- | --- |
| **M1 — összetett skillek, teljesült 2026-12-21** | `patrol_greet`: bejárás → ember észlelése → kötött megközelítés → hallható üdvözlés → bejárás folytatása. | Egyetlen valódi összetett skill sikeres fizikai végrehajtása; a 30 s / 5 s próba teljesítette. |
| **M2 — tartós térbeli memória, teljesült 2026-12-23** | Mentett SLAM-gráf, automatikus lokalizáció, teljes helypóz tanítása és korábban tanított cél elérése újraindítás után. | Élő visszatérés és felhasználói fizikai elfogadás; [mérési határok](analysis/20261223_m2_m3_lezaras.md). |
| **M3 — szemantikus világmodell, teljesült 2026-12-23** | Stabil tárgyak tartós térképi emléke, lekérdezése, megközelítése és ismételt társítása. | Élő tárgymegközelítés és tartós memória; mozgó tárgy fizikai tesztje részleges, [részletek](analysis/20261223_m2_m3_lezaras.md). |
| **M4 — agentikus feladatvégrehajtás** | Az AI a skillekből, környezetből és utasításból állít össze műveletsort. Példa: „Menj a nappaliba, keresd meg az ott tartózkodó embert, üdvözöld, majd gyere vissza!” | Előre nem programozott műveletsor összeállítása és biztonságos végrehajtása. |
| **M5 — kommunikáció és adaptáció** | Hangutasítás, párbeszéd, feladatmódosítás, hibakezelés, önálló újratervezés. Új utasítás biztonságos kezelése végrehajtás közben. | Interaktív, környezetfüggő és megszakítható agentikus működés. |

Az **M1–M3 teljesült**; a következő mérföldkő **M4**. Az összetett skillek és a világmodell párhuzamosan
fejleszthetők; egyszerű agentikus feladat már részleges világmodellel is működhet.
M2/M3 nem általános előfeltétele M1-nek vagy az első M4-kísérletnek. Tartós
hely-/objektumcélhoz viszont a megfelelő map-scope, friss lokalizáció és
megbízható célpozíció szükséges. A meglévő memória-, helytanító és SLAM API-kból
kell indulni, nem automatikusan új tárolóból vagy második térképből.

## M2 — tartós helytanítás és célpontnavigáció

**Funkcionálisan lezárva, 2026-12-23.** A meglévő natív SLAM-mentés/visszatöltés és
SpatialService helytanítás fölött két mentett skill használható:
[teach_place](../robot_skills/teach_place.md) és [go_to_place](../robot_skills/go_to_place.md).
Az első pozitív mozgás nélkül tartósítja az aktuális, lokalizált `x/y/yaw` pózt;
a második helyazonosítóból, a host `navigate_place` behaviorével navigál.
Nincs új geometriai térkép, tároló vagy motorút. A teljes Nav2 út Python L4-world
nélküli státuszát is fogadja a térbeli kontextus; a geometria ownere továbbra SLAM/Nav2.

A hely azonos mentett map-id/gráfverzióhoz és friss, megfelelő runtime-ból
származó lokalizációhoz kötött. Térképcsere, újratanítás vagy runtime-váltás
lezárja a behaviorét; átmeneti minőségvesztés az eredeti mission és határidő alatt
a natív navigáció HOLD-ját követi. Új cél nem indul, és újraminősítés nélkül
célba érés sem fogadható el. A határidő lejárta hiba, nem siker.

```bash
# Előbb natív mentés és a stack leállítása; a meglévő SLAM workflow szerint:
./r slam load --map szoba_1
./r skill teach_place --parameters '{"entity_id":"room:kitchen","name":"Konyha","request_id":"kitchen-1"}' --json
# Újraindítás és automatikus lokalizáció után, az adott feladat mozgásengedélyével:
./r skill go_to_place --parameters '{"entity_id":"room:kitchen","timeout_s":90}' --json
```

Hint nélkül véges natív AMCL-keresés indul a mentett raszteren, mozgás és
TF-publikálás nélkül. A jelöltet friss SLAM-utómérésnek kell megerősítenie;
a globális póz authorityja a SLAM marad. Kézi áthelyezés után a helyben
követhető változást a lokalizáló kezeli; tartós geometriai inkonzisztenciánál
STOP, feladat-visszavonás és új sessionben globális keresés történik.
Régi mozgási feladat nem folytatódik automatikusan.

A helymentési timeout konkrét oka az odometriai producer és a Motion Core
eltérő PID-jeinek téves azonossági feltétele volt. A térbeli szolgáltatás most
a tényleges odometriai epochot kapcsolja a felügyelt térképhez. A helytanítás
yaw-t is ment; a korábbi XY-rekordhoz nincs kitalált irány. A Nav2 végső
irányba állását az egypontos útvonalat elutasító extrapoláció kikapcsolása tette
használhatóvá a meglévő RPP-követőben.

Élő bizonyíték: újraindítás és kézi áthelyezés után mentett cél elérése;
a 2026-12-23-i visszatérés `SUCCEEDED / MISSION_COMPLETED`, 34,53 s,
és a felhasználó fizikailag elfogadta. A [lezárási mérés](analysis/20261223_m2_m3_lezaras.md)
külön kezeli a térképi hibát, a fizikai megfigyelést és a nem vizsgált eseteket.

## M3 — tartós szemantikus tárgymemória

**Funkcionálisan lezárva, 2026-12-23.** A [remember_objects](../robot_skills/remember_objects.md)
a meglévő kamera–LiDAR tracker stabil, külön scanekből származó tárgyméréseit
`object_landmark` tényként menti a meglévő PublicWorld tárolóba. A térképi
projekcióhoz azonos odometriai epoch és minősített, azonos mentett gráf kell.
Az élő észlelés TTL-je nem változik; a tartós adat utolsó ismert hely.

Az [approach_object](../robot_skills/approach_object.md) entity-idból vagy
egyértelmű címkéből választ, majd a `navigate_place` közös lifecycle-jával,
natív Nav2-n keresztül közelít. Mozgás közben nem tart fenn külön kameraigényt.
Észlelt elmozdulás érvényteleníti az álló céladatot; az új helyhez új stabil
mérés kell. Kétértelmű társítás vagy címke nem válik automatikus célválasztássá.

Élő bizonyíték: szék/kanapé megfigyelése és tartós mentése, mentett szék
megközelítése 20,81 s alatt, kb. egy méteres megállás, kanapé ismételt
társítása azonos memóriaazonosítóhoz 2,12 cm térképi különbséggel.
A mozgatott tárgy fizikai követésének bizonyítéka részleges; a
`MOVING`-érvénytelenítést és újrastabilizálást célzott teszt védi.
Ez a funkcionális lezárás nem általános objektum-újraazonosítási vagy
detektor-pontossági állítás. [Eredmények és források](analysis/20261223_m2_m3_lezaras.md).

## M1 — megvalósítás és fizikai elfogadás

**Implementáció, 2026-12-21:** a [patrol_greet](../robot_skills/patrol_greet.md)
feltételes RC → kötött FP → hangos üdvözlés → hátralévő RC viselkedést valósít
meg a meglévő skillek `invoke` kompozíciójával. A 240 s RC execution-idő, a
megközelítés/beszéd ezen felül értendő; legfeljebb egy találkozás történik.
Az FP közelségi és irányfeltétellel fejeződik be, friss, epochhoz kötött
megfigyelésből, majd STOP utáni új méréssel. A folytatás új RC-mission.
Külön FACE-fázis helyett az FP irányba állása és az irányhiba végfeltétele szolgál.
**Fizikai elfogadás, 2026-12-21:** a harmadik, külön engedélyezett próba sikeres:
5,1 s RC → REACHED (STOP után 1,56 m / −0,028 rad) → hallható üdvözlés →
24,9 s RC → STOP, nulla kimenet és saját igények elengedése. Run:
`113fc419e66a44f2aba411147b901653`. A felhasználó hallotta a beszédet,
sokkal jobbnak látta a mozgást; a szüneteket főleg a fázisváltásoknál észlelte.
A rövidített 30 s / 5 s keretben a teljes feltételes viselkedés megfigyelhető;
a 240 s / 30 s alapérték külön fizikai mérést nem kapott.
A fázisváltások 12,7 s és beszéddel együtt 33,5 s állással jártak; az aktív
mozgásban rövid lokalizációs HOLD-ok is maradtak. Ezek minőségi korlátok,
nem teljes mozgásoptimalizálási program indítása.
Az első két próba hibái, a célzott javítások és az eredeti MCAP-ok a
[mérési jegyzetben](analysis/20261221_m1_patrol_greet.md) vannak.

Motormentes demonstráció: `./r sim simulate --scenario patrol_greet --drive-model pico --skill patrol_greet`.
Ez rövidített 15 s / 2 s konfiguráció, explicit szimulált audióval; nem fizikai próba.
Az SDK-, source- és korábbi validációs belépők alább továbbra is használhatók.

**Az M1 eredeti feladatjavaslata:** 240 s önálló bejárás, 30 s-onként emberellenőrzéssel.
Észleléskor RC megszakítása, megközelítés, üdvözlés, majd az eredeti feladat
folytatása. A számok és a konkrét viselkedés javaslatok: a fejlesztő agent
indokolt esetben önállóan eltérhet. Egy valódi, végig működő összetett skill
a cél; új általános agentframework vagy teljes infrastrukturális lezárás nem kell.

### Forrásból ellenőrzött kiindulópontok

| Felelősség | Aktív belépő és következmény |
| --- | --- |
| Véges RC/FP | [room_cruise.run / _run_timed_behavior](../robot_skills/room_cruise.py), [follow_person.run](../robot_skills/follow_person.py). Előkészítés után behavior-completionre várnak; a teljes RC hívás közben nem lehet egyszerű soros kóddal 30 s-onként ellenőrizni. |
| Kompozíció és megszakítás | [AsyncRobotSDK / SkillClient.invoke](../r2b4_orchestration/robot_sdk.py), [BehaviorSystem](../r2b4_orchestration/behavior_system.py). Egy invokáció és egy fizikai mission; saját behavior cancelje fázist vált, a globális STOP az egész invokációt visszavonja. |
| Production host/worker | [PublicRobotRuntime](../r2b4_orchestration/robot_runtime.py), [SkillRuntime](../r2b4_orchestration/skill_runtime.py), [worker](../r2b4_orchestration/skill_worker.py). A host köti az invokációhoz a behavioröket és az erőforrás-release-t; nested skill.run helyett ugyanazon SDK-n invoke használható. |
| Ember és aktuális cél | [observer SDK](../r2b4_orchestration/robot_sdk.py), [skill observation](../r2b4_orchestration/skill_observation.py), [személy API](../r2b4_orchestration/person_skills.py), [Following launcher](../tools/following_server.py), [perception](../r2b4_perception/following_perception.py). Friss mérés, identity/epoch és céltartás kell; üres friss eredmény és adatkimaradás külön tény. |
| Mozgásbekötés | [motion adapter](../v3/adapters/motion_interface.py), [resident composition](../v3/composition/native_control.py). A skill szemantikus műveletet kér, a canonical authority marad. |
| Aktív config | [vezerles.json](../conf/vezerles.json), [hardver.json](../conf/hardver.json), [Nav2](../conf/nav2_planner.yaml): Pico, robot_localization, SLAM Toolbox és RPP/Following. A pillanatnyi capability/readiness futás előtt újra ellenőrizendő. |
| Meglévő összetett próba | [validate_behaviors._composed](../robot_skills/validate_behaviors.py): szimulációs FACE → FP → RC fázisok, fázisonként megállás és túlélő független observer. Ez validációs példa, nem a feltételes M1 demonstráció. |
| Szimuláció határa | [CLI](../tools/navigation_simulator/__main__.py), [SkillSession](../tools/navigation_simulator/skill_session.py). A --skill választék és betöltött skillek jelenleg rögzítettek; tetszőleges új skill és a 240 s futás nem automatikusan támogatott. Szükség esetén célzottan bővíthető, fizikai fallback nélkül. |
| Üdvözlés | [hri.report](../r2b4_orchestration/robot_runtime.py) passzív journal, nem hallható beszéd. A [voice út](PERCEPTION_AND_VOICE.md) konkrét támogatását ellenőrizni kell; az üdvözlés megfigyelhető módját a skill tervezésekor kell kiválasztani. |

Az FP időzített követés, nem önmagában „odaértem” bizonyíték. A megközelítés
végfeltételét és céleltűnéskor követendő bounded viselkedést a meglévő API-kból
kell levezetni; üdvözlés előtt a megközelítés sikerét friss célmegfigyelés igazolja.
A 240 s falióra vagy összes aktív bejárási idő, az ellenőrzés
ütemezése, az ismételt üdvözlés szabálya és a folytatás jelentése legyen explicit.
Ne ígérj változatlan RC mission-id-t vagy pontos pályafolytatást forrásbeli
támogatás nélkül. Külső STOP, feladatcancel, ownerhalál és nem helyreállítható
safety-hiba után nincs automatikus folytatás. A saját behavior cancelje a normál
fázisváltás eszköze; nem a teljes feladat visszavonása.

### Fejlesztés és elfogadás

Source-first, robot/functionality-first, replay/simulator-first: az agent a
forrás, funkcionális cél, meglévő bizonyíték és kvótaköltség alapján választ
implementációt és validációt. A működési eredmény vezessen. Csak az új képességhez
szükséges API-/ownership-/architektúra-változást vezesd át minden fogyasztón.

Célzott kiinduló ellenőrzések: [időzített skillek](../tests/packs/feature/test_timed_robot_skills.py),
[worker lifecycle](../tests/packs/feature/test_skill_runtime_lifecycle.py),
[observer SDK](../tests/packs/feature/test_skill_sdk_observation.py),
[virtuális skill-session](../tests/packs/feature/test_navigation_skill_session.py).
Ezek meglévő garanciákat védenek; önmagukban nem igazolják az új M1-et.
Hasznos meglévő motormentes út:

```bash
./r sim doctor
./r sim simulate --scenario composed --drive-model pico --skill validate_behaviors
```

Nem kell változatlan alapállapotot újraauditálni. Az új feltételes skillnél a
megfigyelhető bejárás → ember → megközelítés → üdvözlés → folytatás, az ember
hiánya/adatkimaradása, valamint a megszakítás és saját erőforrások elengedése
legyen célzottan ellenőrzött. Az érintett RC/FP működés maradjon meg. Érdemi
kód/config után célzott ellenőrzés és `./r test`; közös command/safety/composition
határ érintésekor `./r test release` is kell. Replay az érintett lezárt döntési
határt vizsgálja; a Core MATCH nem bizonyítja önmagában a teljes skill viselkedését.

Az M1 végső elfogadása egy sikeres **fizikai** összetett végrehajtás, a tényleges
fázisok és folytatás megfigyelhető bizonyítékával. A szoftver, szimuláció,
replay, capture és fizikai eredmény külön állítás. Fizikai próba csak az adott
feladatban kapott kifejezett mozgásengedéllyel indulhat; a jelen előkészítés
ilyet nem tartalmaz. Enélkül az implementáció és motormentes ellenőrzés
elkészíthető, a fizikai elfogadás nyitott marad.

### Következő session: M4

> Olvasd az AGENTS.md-t és ezt a roadmapet. Az M1–M3 funkcionálisan teljesült;
> a következő mérföldkő M4: előre nem programozott műveletsor összeállítása és
> biztonságos végrehajtása a meglévő skillekből, térbeli/tárgymemóriából és SDK-ból.
> A forrásból és a meglévő bizonyítékból indulj; új általános agentframework
> vagy második memória/térkép nem alapkövetelmény.
> Az RC/FP elfogadott alapállapot, a korábbi infrastruktúra-program felfüggesztve.
> Válaszd meg önállóan a legkisebb teljes megoldást és a célzott motormentes
> validációt; fizikai mozgást külön, erre a feladatra szóló engedély nélkül ne indíts.
>
> Az M2/M3 lezárási határai a fenti szakaszokban és a mérési jegyzetben vannak;
> ezeket csak konkrét új képesség vagy bizonyított működési probléma miatt nyisd újra.
> A meglévő HRI-skillek használhatók, de önmagukban nem zárják le az M4/M5-öt.
