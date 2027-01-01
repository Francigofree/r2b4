# R2B4 — agent belépő

Egyszemélyes hobbi K+F projekt: működő, érthető, jó robotikai minőségű rendszer,
kevés fejlesztési kvótával és karbantartási teherrel. Ipari minőségbiztosítás,
formális bizonyítás és minden elképzelhető hibamód lefedése nem alapkövetelmény.

**Következő fejlesztési irány (2026-12-28): HOME / `home_life`.**
Az [egyetlen aktív roadmap és új session-belépő](docs/HOME_KEPESSEGEK.md)
konkrét otthoni tevékenységeket valósít meg a meglévő robotikai és kognitív
ownerekben. A fejlesztés az aktív HOME-roadmap LVL0–LVL3 hierarchiájára épül.
A közös LVL2 tárgylátogatás és a H4 visszatérési szelete implementált;
a H1-M tartós tárgy-/eseménymemória és emlékből keresés motormentes szelete is
implementált, teljes kikapcsolás utáni fizikai visszakeresése még NOT PROVEN;
a 13:59-es HOME futás humán elfogadású GOLDEN alap; a H2 szoftveres szelete implementált, fizikai minősítése és az emberhez vitt beszámoló a következő cél;
szűk source-check után implementálj, ne állj meg új auditnál/tervnél.
A [GOLDEN funkcionálisan lezárt, humán elfogadású alap](docs/AGENTIKUS_KEPESSEGEK.md).
Az elfogadott RC/FP, az M1 30 s / 5 s fizikai demonstrációja és a 2026-12-23-án
funkcionálisan lezárt M2/M3 megőrzendő alap, saját mérési korlátaival.
A HYPERACTIVE LIFE működő integrációja megőrzendő; a `home_life` még fejlesztendő.
A korábbi teljes K01–K15 mérési verdict NOT PROVEN marad; a felhasználó
funkcionális lezárása nem hiányzó vizsgálatok PASS-ra átminősítése.
Architektúra-, SDK-, lifecycle-, mozgás- és infrastruktúraváltozás csak konkrét
HOME-funkcióhoz vagy bizonyított működési/biztonsági hibához szükséges scope-ban
végezhető. A korábbi GOLDEN-kapuk és lezárási programok nem aktív feladatok.

- Dolgozz az aktuális working tree-ben; kezdéskor `git status --short`.
  Őrizd meg a meglévő felhasználói módosításokat. Commit/push csak kifejezett kérésre.
- Source-first, az érintett működésre szűkítve: symbol → hívó → production
  bekötés → aktív config → célzott ellenőrzés. A [dokumentumtérkép](docs/README.md)
  útbaigazít; mock, régi jelentés és régi fájlnév nem bizonyít aktív működést.
  Robot/functionality-first és replay/simulator-first: a képesség működési
  minősége vezessen; meglévő komponensből és evidence-ből indulj. A konkrét
  implementációs és validációs módszert önállóan, a cél és a kvóta alapján válaszd.
- A feladathoz szükséges architektúra-, API-, csomag- és ownership-változás
  a fejlesztés része. A legkisebb teljes megoldást keresd összetettségben és
  fenntartási költségben. Indokolt szerkezeti javítást ne helyettesíts adapterek
  halmozásával; kapcsolódás nélküli refaktort és feltételezett igényre frameworköt ne építs.
- A [robotalkotmány](ROBOT_ALKOTMANY.md) az aktuális robotszintű szerződés.
  Indokolt szabályváltáskor az alkotmányt a source, bekötés, fogyasztók és
  tesztek átvezetésével együtt módosítsd. A jelenlegi réteg-, processz- és
  csomaghatárok fejleszthetők.
- Az agent feladatot és skillt választ, nem motorparancsot vagy motorjogot.
  A HYPERACTIVE LIFE és a rá épülő HOME az alsóbb képességeket használja, nem birtokolja őket.
  A meglévő LCE/Brain, planner, lifecycle és memória ownereit fejleszd;
  párhuzamos implementációt ne építs. PASSIVE/ACTIVE/CUSTOM profil most nem készül.
  A világmodell megfigyelést/tudást ad; a geometriai térkép ownere a SLAM Toolbox.
  Egy állapottartó felelősségnek egy ownere legyen; a természetes adatfüggőségek
  maradhatnak. A kliens a saját igényét engedje el; más fogyasztó működését őrizze meg.
  Új funkcionális skillhez ne kerüljön feladatspecifikus ág a LifeExecution,
  LifePolicy, Brain, Planner vagy RobotRuntime kódjába: a skill és a repository
  katalógus legyen a bővítési pont. Részletek: [skill-ownership](docs/analysis/20270101_skill_ownership.md).
  A [korábbi decentralizációs eredmények](docs/DECENTRALIZACIO.md) háttéranyagok,
  nem aktív fejlesztési program.
- Jelentős új driver vagy algoritmus előtt célzottan ellenőrizd a karbantartott
  megoldásokat és a hardver natív képességeit, hivatalos forrásokból.
  Újrafelhasználás, adaptáció és saját kód között a teljes költség alapján válassz.
- Mozgáskérés a canonical CommandGateway úton, egyetlen végső pozitív
  motorengedélyező authorityval történjen. STOP/cancel/ownerhalál vagy a
  lease/watchdog lejárata szüntesse meg az érintett kimenetet. Régi pending munka
  vagy stale/invalid adat ne adhasson új mozgásjogot. A kritikus motor/safety út
  legyen bounded, blokkoló device I/O és nagy vagy változó Python compute nélkül.
  Motor/GPIO kerülőút nincs.
- Fizikai robotmozgást csak az adott feladatban megadott kifejezett felhasználói
  engedéllyel indíts. Technikai runtime approval ezt nem helyettesíti.
  Mozgást indító autostart enable/deploy/reboot is ide tartozik. Az IMU nem
  költözik a Picóra; a meglévő fúziós adatokból indulj.
- A működés fontosabb a megfigyelésnél. Capture, journal és diagnosztika passzív
  fogyasztó: nem tarthatja fel a feladatot, cleanupot, erőforrás-release-t vagy
  recoveryt. Konfliktus esetén a rögzítés veszítsen adatot; a hiány legyen jelzett.
- A [meglévő eszközökből](docs/TOOLS.md) válaszd a kérdéshez legolcsóbb megfelelő
  utat: közvetlen MCAP-elemzés, DIAG, Replay, Simulator vagy tuner. Nagy adatot
  helyben dolgozz fel; kontextusba csak szükséges mező, mérőszám és forrás kerüljön.
  Az eredeti MCAP marad a mérési forrás. Ideiglenes output a projekt `tmp/` alá,
  egyedi célba menjen. Kerüld a teljes dumpokat és az ismételt, változatlan auditot.
  Az 5 Hz FULL nem gyors dinamikai mérés; ehhez natív adat kell. A lossless
  Zstandard archívum külön garancia a capture-teljességtől, nem írhatja át a forrást.
- Érdemi kód-/konfigváltozás után célzott ellenőrzés és `./r test`.
  Közös command/safety/composition határnál vagy kiadás előtt `./r test release`.
  További packot, ROS-szimulációt, replayt vagy live próbát az érintett kockázat
  és elfogadási feltétel szerint válassz. A replay az érintett lezárt
  döntési/persistált határt ellenőrizze.
  Tisztán dokumentációs változásnál diff- és hivatkozásellenőrzés elég.
  Sikeres ellenőrzést csak érintett változás vagy konkrét bizonytalanság miatt ismételj.
- A teszt a fontos garanciát és megfigyelhető eredményt védje. Elavult fixture,
  privát implementációt befagyasztó assert és kiváltott teszt átvezethető vagy
  eltávolítható; szükséges garancia az aktív úton maradjon ellenőrzött.
  Részletek: [pytest policy](docs/PYTEST_POLICY.md), [validáció](ROBOT_ALKOTMANY.md#validáció-és-bizonyítási-határok).
- Csak tartós működési/API/architekturális változásnál frissítsd az érintett rövid
  leírást. Az elavult részt cseréld. Külön terv, audit, jelentés vagy checklist
  nem kell minden feladathoz; értékes részletes mérés a `docs/analysis/` alá kerülhet.
- A kvótát célzott olvasással, tömör tool-outputtal és meglévő eredmények
  újrahasználatával kíméld. Párhuzamos agentek elkülöníthető munkát végezzenek,
  ne ugyanazt az anyagot auditálják újra.
- Záráskor röviden: mi változott, mivel ellenőrizted, mi maradt nyitva.
  GOLDEN verdict: PASS / FAIL / NOT PROVEN; a főskill nem saját validátora.
  A GOLDEN funkcionális lezárása elfogadott; a régi K01–K15 hiányai nem
  automatikus HOME-előfeltételek. A HOME elfogadását a konkrét feladatok vezetik.
  Motormentes részmunka lezárása nem fizikai vagy teljes GOLDEN elfogadás.
  Teszt, sim, replay és live eredményét csak a tényleges scope-jában állítsd;
  hiányzó bizonyíték nem PASS. Csak a feladathoz tartozó korlátokat sorold fel.
