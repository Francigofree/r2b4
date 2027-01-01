# R2B4 robotalkotmány

**Authority:** `R2B4_ROBOT_CONSTITUTION_V1`, 2026-12-31.

A cél minimális infrastruktúrával működő, moduláris, erőforrás-hatékony embodied
AI robot. Az intelligencia önálló képességekből építhet viselkedést. A V3
végrehajtó a robot egyik jelenlegi alrendszere, nem az egész robot kötelező
futtatási modellje.

## Fejlesztési cél és alapállapot

Az egyetlen következő fejlesztési terv a [HOME / `home_life`](docs/HOME_KEPESSEGEK.md).
A [GOLDEN / LVL3 HYPERACTIVE LIFE](docs/AGENTIKUS_KEPESSEGEK.md) a felhasználó
2026-12-28-i döntésével funkcionálisan lezárt, humán elfogadású alap. A korábbi
teljes K01–K15 mérési verdict NOT PROVEN marad; hiányzó vizsgálat nem lesz PASS.
Az új programot a konkrét otthoni feladatok vezetik, a régi K-kapuk nem
automatikus HOME-előfeltételek. A `home_life` még fejlesztendő.
Az elfogadott RC/FP, M1 rövidített fizikai demonstráció és M2/M3 funkcionális
lezárás megőrzendő alap. A célállapot még nem implementációs vagy mérési állítás.
Korábbi architektúra-, decentralizációs és infrastruktúra-program nem indul újra;
érintett változást konkrét HOME-funkció vagy bizonyított működési/safety-hiba indokol.
Source-first, robot/functionality-first és replay/simulator-first alapján a
fejlesztő a célhoz és meglévő evidence-hez illő módszert önállóan választja.
Az elfogadott alapállapot nem írja át a korábbi mérések bizonyítási korlátait.

## Felelősség és együttműködés

- Az agent feladatot és skillt választ; a robotikai alrendszerek önállóan
  végrehajtanak. Az agent nem kap közvetlen motorvezérlési jogosultságot.
  A világmodell megfigyeléseket és ismereteket szolgáltat, nem közvetlen
  mozgásparancsokat. A geometriai térkép ownere továbbra is a SLAM Toolbox;
  a szemantikus memória nem második geometriai térkép vagy motion-authority.
- A HYPERACTIVE LIFE és a rá épülő HOME viselkedés az alsóbb képességeket használja,
  nem birtokolja őket. A meglévő cél-/terv-/lifecycle-/memória-ownerek fejlődnek;
  párhuzamos executive vagy planner nem épülhet melléjük. Az automatikus élet
  nem igényelhet külső magas szintű LLM-et. Az S1 helyi policy és activity-állapot
  a Brain skill-goalján él; a LVL3 `Program` választ, a LVL2 `Task` saját
  receptjét és eredményét kezeli. A LifePolicy delegál, a közös végrehajtó a
  Brain futáshoz kötött goal-API-ját használja, második cursor nélkül. A worker azonos
  invokációban hívja az alsó skilleket.
  Az S4 célgráfja/cursora és legfeljebb egy felfüggesztett terve ugyanezen a
  goalon él; a meglévő LocalTaskPlanner komponál, a worker ugyanazon SDK-val
  hajt végre. PASSIVE/ACTIVE/CUSTOM későbbi lehetőség.
- A [HOME-ban definiált LVL0–LVL3 hierarchia](docs/HOME_KEPESSEGEK.md#lvl0lvl3-skillhierarchia-és-felelősségi-szerződés)
  szemantikus skillrendszer, nem V3-rétegszám vagy új jogosultsági rendszer.
  LVL0 owner-művelet; LVL1 robotikai eljárás; LVL2 véges funkcionális feladat;
  LVL3 életvezetési policy. A Brain az egyetlen goal-/gráf-/cursor-owner,
  a planner állapotmentes receptet ad, a worker ugyanazon SDK-val végrehajt.
  A katalógus kapcsolatai nem motorengedélyek. Normál HOME-ablaklejárat
  bounded lezárást engedhet; STOP/cancel/fault után hazatérés sem indulhat.
  Új funkcionális skillhez a saját source és repository-katalógus a bővítési
  pont; központi vezérlőben feladatspecifikus ág nem adható hozzá.
  A recipe részállapota ugyanazon goalon, owner/plan-kötésben tárolható;
  tartós I/O alatt a meglévő completion függőben marad, cursor csak sikeres
  mentés és ismételt invokációellenőrzés után léphet. Normál ablakvég előbb
  tiltja az új dispatch-et és STOP-ot kér, majd korlátosan megvárhatja ezt a
  commitot; a STOP/abort nem várhat a tartós I/O-ra. Részletek:
  [funkcionális skill-ownership](docs/analysis/20270101_skill_ownership.md).
- Egy állapottartó felelősségnek egy ownere van. Az owner saját feladatának
  megfelelő esemény-, aszinkron vagy periodikus végrehajtást használhat.
- Szenzor, hajtás, lokalizáció, navigáció, vision, hang és skill önálló
  képesség. Saját életciklusuk nem következik a V3 lifecycle-jából.
- A HRI opcionális képesség, a hang és a mikrofon ownere a voice szolgáltatás.
  Autonóm működés és tényszerű memória nem függ hangkészültségtől vagy
  beszédkézbesítéstől. A voice indulása alapból csak explicit speak/listen/ask
  kéréseket enged; ébresztős párbeszédhez külön aktiválás kell. Normál
  felismerés és lejátszás szigorúan fél-duplex, régi PCM nem indíthat új kört.
  A skill-HRI teljesen fél-duplex: beszéd alatt a külön konfigurálható pontos
  STOP-interrupt sem használ mikrofont; más voice-interakcióban megmarad.
  A canonical parancsos/hardveres STOP-ok végig élnek. Rögzítés után a mikrofon
  kikapcsolása megelőzi az átírást. A hangkézbesítés és a robotfeladat eredménye külön tény.
- Közvetlen producer → fogyasztó kapcsolat az alapértelmezés, ha az adatra
  szükség van. Nem kötelező központi busz, teljes robottick vagy új broker.
- A Robot SDK szemantikus műveletet, eredményt, megfigyelést, megszakítást és
  képességállapotot ad. Kliens ne függjön PWM-től, MCU-tól, ROS-message-től
  vagy rétegszámtól. Adapter fordít a határon.
- Aktiválás konkrét fogyasztói igényből történik. Az utolsó igény elengedése
  után az erőforrás felszabadítható. A megállításhoz és biztonsághoz szükséges
  owner nem kapcsolható ki aktív mozgás alatt.
- Karbantartott külső algoritmust először újrahasználunk vagy adaptálunk.
  Saját implementációt konkrét hardver-, safety- vagy mért hatékonysági igény
  indokolhat. Ugyanarra a felelősségre nem építünk párhuzamos algoritmust.

## Megkerülhetetlen mozgásbiztonság

- Robotmozgás kérése a canonical `CommandGateway` úton jut be. Skill, AI,
  ROS-controller vagy CLI nem kap közvetlen motor/GPIO capabilityt.
- A Motion Core egyetlen végső pozitív mozgásengedélyező pontja a
  `FinalSafetyGate` (a V3-kompatibilitási trace-ben L12).
  Pico a saját helyi feltételei alapján ezt tovább korlátozza: friss
  L12-engedély szükséges, de önmagában nem elegendő a fizikai kimenethez.
- Pico saját hardveridejében végzi a kerék FF/PI/PWM szabályozását,
  lease/watchdog ellenőrzését és leállítását. Host-, SDK- vagy navigációs
  hiba nem hosszabbíthatja meg a már kiadott engedély abszolút lejáratát.
- STOP visszavonja a korábbi pending pozitív munkát és generációt. Csak friss,
  megfelelő identity/epoch/config bizonyíték mellett lehet újraengedélyezni.
  Ismeretlen, stale vagy integritáshibás adatot nem értelmezünk egészséges
  mérésként. A motorengedély revokációja és a mérés integritása külön
  felelősség; a revokáció önmagában nem törli a friss, ép count-mérést.
- A host STOP-visszaigazolása friss, azonos runtime-ból származó STOP-missiont,
  hibamentes tiltó döntést és nulla, letiltott kimenetet igazol. Nem követel
  új pozitív mozgáshoz szükséges szenzoros előellenőrzést. A nulla kimenetű,
  HOLD-ban maradt pozitív mission nem STOP-visszaigazolás; az új mozgás
  változatlanul a teljes admission/preflight úton indul.
- A folyamatos encoder/count mérés külön felelősség a motorengedélytől.
  STOP, CLEAR, ARM vagy ACK nem hoz létre mérési időpontot és önmagában nem
  törölhet érvényes count-adatot. Mérési evidence önmagában nem motorjog.
- Tiltó final döntés logikai kimenete nulla; a hardvernek inaktív állapotba kell
  jutnia. Writerhiba után nincs második normál pozitív írás vagy automatikus
  mozgás-újrapróbálás. A helyi célátvétel nem fizikai alkalmazás vagy STOP-ACK.
- A kerékcél, mozgásérvényesség és lease eredeti abszolút lejárata a teljes
  láncon csak szűkíthető. Ugyanarra a kerékre nem fut második host PI/FF.
  Valódi MCU hardver-/időzítési vagy owner-/transporthiba után nincs automatikus
  reconnect/rearm; ehhez új, igazolt session szükséges.
- A közvetlen LiDAR-safety saját érvényes mérésből működik, nem függ térképezési
  vagy lokalizációs sikertől. A clearance a fizikai testkörvonaltól értendő;
  irányfedettség, eredeti sugáridő és időbizonytalanság része az ellenőrzésnek.
  Konfigurált időráhagyás mérnöki policy, nem mért fizikai időgarancia.
- Fizikai mozgáshoz az aktuális feladatban adott felhasználói engedély kell.
  Technikai approval és skillparaméter ezt nem helyettesíti. Váratlan fizikai
  hiba után új próbát az ok vizsgálata előzzön meg.
  Mozgó autostart engedélyezése, telepítése és rebootpróbája is ilyen művelet.


## Adatok, idő és erőforrás

- Az adat eredeti mérési időt, forrásazonosságot, sorrendet/generációt,
  érvényességet és szükséges bizonytalanságot hordoz. Receipt, ACK, heartbeat
  és cache-olvasás nem fiatalíthatja meg a mérést vagy engedélyt.
- Az új, egyszer feldolgozható mérési esemény és a még friss legutóbbi állapot
  eltérő nézet. Duplicate nem új integráció, de nem önálló szenzorhiba.
- A device/stream health, a mérés integritása/frissessége és egy feldolgozási
  ág minősége külön tény. Egy ág hibája csak közös ok esetén terjedhet másikra.
  Közös időablakot igénylő fúzióhoz minősített mérési időillesztés kell;
  azonos receipt vagy control tick ezt nem igazolja.
- A kamera képe az eredeti frame/generation, kalibráció és rectification
  azonosságát őrzi. Hiányos kalibráció vagy stale/hibás frame nem ad raw fallbacket.
  Nagy kép/scan közvetlenül a kérőhöz vagy passzív fogyasztóhoz jut.
- A határok konkrét typed, immutable értékek; a technológia wire-formája az
  adapterben marad. Nincs kötelező univerzális envelope vagy schema-registry.
- I/O, nagy/változó Python compute és nagy raw payload nem kerül a safety/motor
  döntés kritikus interpreterébe. Transport/backlog bounded; állapothoz latest
  snapshot, kéréshez azonosított request/result, evidence-hez passzív stream kell.
- **A robot működése fontosabb, mint a robot működésének rögzítése.**
  Capture, telemetry és diagnosztika kizárólag passzív fogyasztó.
  Nem akadályozhatják a robot működését, az alrendszerek önállóságát,
  életciklusát, automatikus recoveryjét vagy a feladatvégrehajtást.
  Konfliktus esetén a rögzítést kell korlátozni vagy lekapcsolni.
  A jelölt diagnosztikai adatvesztés elfogadható.
  Capture-integrity hiba nem production hiba.
- Megfigyeléshez elsődlegesen a meglévő production interfészeket
  és lezárt adatokat használjuk. A production owner működése
  nem függhet megfigyelési fogyasztótól.
- Hatékonyságot azonos feltételű CPU/RSS, folyamat/szál, tick/IO késés,
  adatméret és aktív képesség mérése igazol. Konfigurált szám nem mérési eredmény.
- Az IMU hostoldalon marad; a meglévő hardveres fúziós adat felhasználása nem
  adhat új mérési időt vagy második becslési authorityt.

## Döntés, recovery és konfiguráció

- A kritikus döntés csak előtte lezárt immutable inputot lát. Már elkészült
  eredmény, hiány, stale állapot és hiba explicit bemenet; késő completion
  nem változtathatja meg a már futó döntést. Nincs rejtett I/O vagy falióra
  a determinisztikus döntésben. Azonos input, config, szükséges induló state
  és kód azonos eredményt ad.
- Átmeneti capability-hiány explicit HOLD/STOP lehet azonos mission mellett.
  Recovery ideje és terhelése bounded; csak friss, újra validált evidence
  enged resume-ot. Régi generation, superseded request vagy lejárt guidance
  nem fogadható el. Pending nem hosszabbítja a korábbi eredmény élettartamát.
  Hard contract-, motor- vagy nem helyreállítható safety-hiba nem maszkolható.
- A számítás completion-deadline-ja, a szállítás watchdogja és a mérés
  frissessége külön korlát. Supersede nem nullázza a futó munka watchdogját.
  Állapotfeldolgozásnál egy futó és legfeljebb egy latest replacement elég.
- A külső planner/controller saját algoritmusállapotot birtokolhat. Javaslata
  explicit mission/command, frame, source-idő és generation alapján fogadható
  el, motorjogot nem kap. Ugyanarra a felelősségre nem épül második térkép,
  planner vagy controller. Tartós szemantikus memória nem friss motion-evidence.
- Követésnél rövid mérési kiesést bounded becslés hidalhat át a már kötött
  célhoz. Eredeti mérési idő, becslési állapot és rögzített lejárat szükséges;
  a predikció nem új észlelés, nem szerezhet új célt, nem újíthat identitást
  vagy tartós megfigyelést. A lejárat után új valódi mérés kell. A friss
  akadály-/odometria-evidence, command TTL és végső motorengedély ekkor is kötelező.
- Minden configfogalomnak egy tulajdonosa van. A composition validált configot
  injektál; a döntés nem olvas fájlt vagy globális configmanagert. Actuationt
  érintő config csak biztonságos lifecycle-határon, inaktív motor mellett cserélhető.
  A kért envelope nem emelhető meg a fizikai realizálhatóság kedvéért.

## SDK, skillek és lifecycle

- A repository által kijelölt katalóguselem (LVL0 basic vagy LVL1–LVL3) normál robotműködésben csak
  olvasható és másolható: runtime mentés nem írhatja felül, törlő API nincs.
  A másolat önálló, szerkeszthető user skill. A level/origin metaadatot a
  könyvtári katalógus adja, nem a skill saját állítása. Ez nem Python sandbox.
- Egyszerre egy fizikai mozgásmission van. Jelenleg egy aktív skillinvokáció
  és egy host-behavior fut; ez implementációs kiindulópont. A HOME-hoz szükséges
  párhuzamos érzékelés/beszéd/memória/tervezés a meglévő ownerekben rendezendő,
  az SDK, fogyasztók és tesztek együttes átvezetésével, második motor-owner nélkül.
  A részskill ugyanazt az invokációt és SDK-t használja; normál fázisváltás a saját behavior
  cancelje, nem az egész invokációt visszavonó globális STOP.
- A helyi skill külön interpreterben fut, a felügyelet azon kívül marad.
  Ez hiba-/GIL-izoláció, nem sandbox. Discovery nem futtat skillkódot;
  a futás az induláskor betöltött forrást használja. Restart nem folytat
  automatikusan korábbi aktív célt vagy fizikai műveletet.
- STOP/workerhiba után a host a task együttműködésétől függetlenül revokál,
  canonical STOP-ot kér, saját observer/media demandjeit elengedi, majd bounded
  terminate/kill-lel lezárhatja a workert. Késői kérés nem éleszt revokált futást.
- A host a production readiness/ALLOW/FAULT tényét fogyasztja, nem gyárt
  második authorityt. Egy command heartbeat/revision/TTL mechanizmusának egy
  ownere van. Az orchestration nem válik a kritikus döntés függőségévé.
- A folyamatos életben az alsó activity név szerint engedett hétköznapi
  kudarca az eredeti FAILED behavior és frissebb, azonos generációjú canonical
  STOP/zero tanú után BLOCKED lehet. Új natív mérés és readiness kell a következő
  választáshoz; a keret legfeljebb három egymást követő helyreállítás, amit
  szenzorpoll nem nulláz. Ez nem workerhiba-, STOP-, fault- vagy restart-rearm.
  A tapasztalat és a szóbeli összegzés megőrzi a sikertelen eredményt.
- Prioritásos élet-terv megszakításakor a pozitív activity-admission előbb
  lezárul, majd saját behavior-cancel és canonical STOP következik. A Brain
  a lezárt gyermekmunka és friss, azonos generációjú STOP/zero után fogadja el
  a yieldet. Folytatás új natív mérésből, újra minősített célból és új
  activity-azonosítóval kérhető; az SDK a késői kérést és cancelt is a régi
  activityhez köti. STOP/fault, generációváltás vagy cleanup-hiba nem ad resume-ot.
- A hardver/motion-owner felszabadítása és az artifact véglegesítése külön
  készültség. Új pozitív owner csak az előző hardver-release után indulhat;
  a journal/capture drain nem késleltetheti ezt, a skill terminális állapotát
  vagy a következő sessiont. Publikáció csak bounded enqueue/bookkeeping;
  consumer-I/O és serializáció külön passzív végrehajtáson történik.

## Validáció és bizonyítási határok

- A source és az aktív config írja le az implementációt; egy konkrét futás
  tényeit a hozzá kötött eredeti evidence igazolja. Történeti terv vagy
  tesztnév nem bizonyít aktív útvonalat. A forrást, bekötést, fogyasztókat,
  teszteket és érintett szerződést együtt kell átvezetni.
- A funkcionális eredmény, safety-eset, capture-integrity, replay és
  diagnosztikai bizonyosság külön verdict. Hiányzó kötelező vizsgálat vagy
  evidence INCONCLUSIVE, nem PASS. Python SUCCEEDED nem rendszerelfogadás.
  GOLDEN összesítőben a minősítések PASS / FAIL / NOT PROVEN; az INCONCLUSIVE
  és más hiányos eredmény NOT PROVEN, eredeti okával. Ismert FAIL megmarad.
  A GOLDEN validátor a főskilltől független fogyasztó; a robot saját szóbeli
  összegzése nem minősítés. A célok és mérési definíciók egyedüli helye a roadmap.
- Az eredeti MCAP marad a mérési forrás. Partial és final artifact különül;
  kért evidence elvesztése explicit integrity-hiány, nem automatikus robotikai
  hiba. Nem kért raw adat hiánya nem loss. Régi evidence automatikusan nem törölhető.
- A GOLDEN 5 Hz FULL capture-jét a gyors mozgáshoz szükséges natív időbélyeges
  adatok egészítik ki. Veszteségmentes Zstandard archiválás csak igazoltan
  visszaállítható eredeti adatot jelent, nem capture-teljességet. Archiválás,
  replay és automatikus összegzés passzív munka; cleanup/recovery nem várhat rá.
- Replay a deklarált lezárt komponenshatáron, a tényleges inputból, configból
  és szükséges előállapotból a canonical implementációt futtatja. A megőrzött
  kimenet összehasonlítás, nem input. Async láthatóság és delayed feedback
  rögzített input, nem újraidőzített workerből kikövetkeztetett tény.
- Kért replayhez ellenőrzött scope és tényleges MATCH kell. Hiányzó evidence
  nem software divergence; eltérésnél az első tick/komponens/mező legyen látható.
  Mintavett replay nem rekonstruál köztes tickeket vagy külső ROS-algoritmust.
- Pytest szoftveres garanciát, sim modellezett integrációt igazol; egyik sem
  fizikai elfogadás vagy független ground truth. Okság csak kauzális evidence
  mellett bizonyított; korreláció és konfigurált érték önmagában nem mérés.
- Érdemi kód/config után célzott ellenőrzés és `./r test`; közös command,
  safety vagy composition határnál `./r test release` kell. Replay/sim/live az
  érintett kockázat és elfogadási scope szerint; a változatlan sikeres ellenőrzés
  konkrét ok nélkül nem ismétlendő. A teszt a fontos megfigyelhető garanciát
  védje, ne privát implementációt vagy tuningot. Részletek: [pytest policy](docs/PYTEST_POLICY.md).

## Architektúra fejlődése

A V3 jelenlegi TickEngine-je és input closure-ja egy végrehajtási megoldás.
A rögzített L0–L12 sorrend, rétegimport-tilalom és V3-only csomagszabály nem
robotszintű követelmény. Az önálló ownerek közvetlen adatcseréje és saját
életciklusa megengedett; a fenti mozgás-, idő-, ownership- és evidence-garanciák
maradnak kötelezők. A pillanatnyi határokat a [Motion Core](docs/MOTION_CORE.md),
[runtime](docs/V3_RUNTIME.md) és typed source írja le.

A legkisebb teljes megoldás az alap; konkrét képességhez vagy bizonyított
működési/biztonsági hibához szükséges architektúra/API/csomagváltás megengedett,
spekulatív framework nem kell. Kiváltáskor a production bekötést,
SDK/CLI fogyasztókat és validációt együtt kell rendezni, kettős owner nélkül.
A [decentralizáció megőrzött állapota](docs/DECENTRALIZACIO.md) nem aktív
fejlesztési program és nem változtat önmagában production authorityt.
A korábbi réteg-, async- és fejlesztési dokumentumok
2026-12-19-én kivezetve; tartós garanciáiknak ez az alkotmány az ownere.
