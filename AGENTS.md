# R2B4 — agent belépő

Egyszemélyes hobbi K+F projekt: működő, érthető, jó robotikai minőségű rendszer,
kevés fejlesztési kvótával és karbantartási teherrel. Ipari minőségbiztosítás,
formális bizonyítás és minden elképzelhető hibamód lefedése nem alapkövetelmény.

- Dolgozz az aktuális working tree-ben; kezdéskor `git status --short`.
  Őrizd meg a meglévő felhasználói módosításokat. Commit/push csak kifejezett kérésre.
- Source-first, az érintett működésre szűkítve: symbol → hívó → production
  bekötés → aktív config → célzott ellenőrzés. A [dokumentumtérkép](docs/README.md)
  útbaigazít; mock, régi jelentés és régi fájlnév nem bizonyít aktív működést.
- A feladathoz szükséges architektúra-, API-, csomag- és ownership-változás
  a fejlesztés része. A legkisebb teljes megoldást keresd összetettségben és
  fenntartási költségben. Indokolt szerkezeti javítást ne helyettesíts adapterek
  halmozásával; kapcsolódás nélküli refaktort és feltételezett igényre frameworköt ne építs.
- A [robotalkotmány](ROBOT_ALKOTMANY.md) az aktuális robotszintű szerződés.
  A [rétegcontract](STRUKTURALIS_RETEGEK_V3.md) és az
  [async contract](ASZINKRON_RUNTIME_CONTRACT_V3.md) az érintett V3 végrehajtóra
  érvényes. Indokolt szabályváltáskor az érintett contractot a source, bekötés,
  fogyasztók és tesztek átvezetésével együtt módosítsd. A jelenlegi réteg-,
  processz- és csomaghatárok fejleszthetők.
- Fejlesztési irány a [decentralizációs értékelés](docs/analysis/20261219_decentralizacio_szakmai_ertekeles.md):
  saját felelősségű és életciklusú alrendszerek, szemantikus publikus SDK,
  komponálható skillek és moduláris System Validation. Egy állapottartó
  felelősségnek egy ownere legyen; a természetes adatfüggőségek maradhatnak.
  A kliens a saját igényét engedje el; más fogyasztó működését őrizze meg.
  A konkrét következő lépést az aktuális feladat és a forrás alapján válaszd.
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
- A működés fontosabb a megfigyelésnél. Capture, journal és diagnosztika passzív
  fogyasztó: nem tarthatja fel a feladatot, cleanupot, erőforrás-release-t vagy
  recoveryt. Konfliktus esetén a rögzítés veszítsen adatot; a hiány legyen jelzett.
- A [meglévő eszközökből](docs/TOOLS.md) válaszd a kérdéshez legolcsóbb megfelelő
  utat: közvetlen MCAP-elemzés, DIAG, Replay, Simulator vagy tuner. Nagy adatot
  helyben dolgozz fel; kontextusba csak szükséges mező, mérőszám és forrás kerüljön.
  Az eredeti MCAP marad a mérési forrás. Ideiglenes output a projekt `tmp/` alá,
  egyedi célba menjen. Kerüld a teljes dumpokat és az ismételt, változatlan auditot.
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
  Részletek: [pytest policy](docs/PYTEST_POLICY.md), [validáció](docs/DEVELOPMENT.md).
- Csak tartós működési/API/architekturális változásnál frissítsd az érintett rövid
  leírást. Az elavult részt cseréld. Külön terv, audit, jelentés vagy checklist
  nem kell minden feladathoz; értékes részletes mérés a `docs/analysis/` alá kerülhet.
- A kvótát célzott olvasással, tömör tool-outputtal és meglévő eredmények
  újrahasználatával kíméld. Párhuzamos agentek elkülöníthető munkát végezzenek,
  ne ugyanazt az anyagot auditálják újra.
- Záráskor röviden: mi változott, mivel ellenőrizted, mi maradt nyitva.
  Teszt, sim, replay és live eredményét csak a tényleges scope-jában állítsd;
  hiányzó bizonyíték nem PASS. Csak a feladathoz tartozó korlátokat sorold fel.