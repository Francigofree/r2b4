# Új AGENTS.md — tervezet

2026-12-19. **Beilleszthető javaslat; az aktív `AGENTS.md` nem változott.**

A meglévő belépőből megtartjuk a source-first munkát, a felhasználói módosítások
védelmét, a működéselsőbbséget, a meglévő eszközök használatát és a konkrét
mozgásbiztonsági alapokat. Az adapterközpontú változtatási alapelvet, a contractok
merev értelmezését és az automatikus validációs/adminisztrációs terheket oldjuk.
Az alap a [decentralizációs értékelés](20261219_decentralizacio_szakmai_ertekeles.md)
magas szintű célja; az R0–R5 részleteit nem másoljuk napi agenteljárásrendbe.

## Javasolt teljes AGENTS.md

Az alábbi blokk hivatkozásai a projekt gyökeréből értendők.

```markdown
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
  A [rétegcontract](../../ROBOT_ALKOTMANY.md) és az
  [async contract](../../ROBOT_ALKOTMANY.md) az érintett V3 végrehajtóra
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
  Részletek: [pytest policy](docs/PYTEST_POLICY.md), [validáció](../../ROBOT_ALKOTMANY.md#validáció-és-bizonyítási-határok).
- Csak tartós működési/API/architekturális változásnál frissítsd az érintett rövid
  leírást. Az elavult részt cseréld. Külön terv, audit, jelentés vagy checklist
  nem kell minden feladathoz; értékes részletes mérés a `docs/analysis/` alá kerülhet.
- A kvótát célzott olvasással, tömör tool-outputtal és meglévő eredmények
  újrahasználatával kíméld. Párhuzamos agentek elkülöníthető munkát végezzenek,
  ne ugyanazt az anyagot auditálják újra.
- Záráskor röviden: mi változott, mivel ellenőrizted, mi maradt nyitva.
  Teszt, sim, replay és live eredményét csak a tényleges scope-jában állítsd;
  hiányzó bizonyíték nem PASS. Csak a feladathoz tartozó korlátokat sorold fel.
```

## Mi változik a jelenlegi belépőhöz képest?

| Jelenlegi hangsúly | Javasolt szabály |
| --- | --- |
| Először szűk adapter/runtime-edge javítás | A célhoz szükséges szerkezeti változás is rendes fejlesztés; az összetettséget és a teljes fenntartási költséget minimalizáljuk. |
| A normatív iratok authorityja könnyen megőrzési kényszerként olvasható | A contract az aktuális szerződés; indokolt váltáskor az implementációval együtt módosul. |
| Normál változás után általános gate-előírás | Kód/config: célzott ellenőrzés és kis gate; szövegjavítás: diff/linkellenőrzés. Szélesebb futás az érintett határhoz kötve. |
| Minden lezárásban replay/live és bizonyítási korlátok felsorolása | Rövid eredményközlés; csak a feladat szempontjából releváns evidence és nyitott ügy. |
| Implicit minőségi elvárás | Kifejezett hobbi K+F mérce: funkcionális eredmény, karbantarthatóság és konkrét robotikai garanciák. |

A decentralizáció elfogadása funkcionális legyen. Mozgássimaság, goldenhez
illesztés és CPU-optimalizálás külön cél lehet; végtelen HOLD, be nem fejeződő
navigáció vagy el nem engedett owner továbbra is javítandó működési hiba.

## Bevezetéskor szükséges szűk összhang

Az új `AGENTS.md` önmagában nem törli a többi dokumentum eltérő előírását.
A belépő cseréjével együtt két kis pontosítás indokolt:

- [docs/DEVELOPMENT.md](../../ROBOT_ALKOTMANY.md#validáció-és-bizonyítási-határok): az adapter/runtime-edge elsőbbségét
  váltsa a legkisebb teljes, indokolt megoldás; a validációs táblázat különítse el
  a dokumentációs módosítást, és a replayt az érintett lezárt döntési/persistált
  határhoz kösse (jelenleg 16–18. és 24–27. sor).
- [ROBOT_ALKOTMANY.md](../../ROBOT_ALKOTMANY.md): a V3-határ kiváltásakor előírt
  replay legyen az érintett döntési/replay-szerződéshez kötve (jelenleg 82–83. sor).
  Tisztán SDK-, csomag- vagy lifecycle-átvezetést célzott funkcionális teszt is
  igazolhat; megváltozott döntési/replay-határnál a releváns replay szükséges.

A pytest policy már a megfigyelhető garanciákat védi, nem a régi implementációt;
emiatt nem igényel előzetes reformot. A V3-contractokat a ténylegesen érintett
fejlesztéssel együtt kell pontosítani, ha egy előírásuk az új határral ütközik.
A STOP-, watchdog-, ownership- és eredeti mérésiidő-szemantika ettől megmarad.

Ez a feladat a belépő megtervezése. A normatív iratokat, a production kódot és
konfigurációt ez a tervezet nem módosítja, a decentralizáció megvalósítását nem indítja el.
