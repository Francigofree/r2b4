# R2B4 — agent belépő

- Dolgozz az aktuális working tree-ben; kezdéskor `git status --short`, a meglévő
  felhasználói módosításokat őrizd meg. Commit/push csak kifejezett kérésre.
- Source-first: érintett symbol → közvetlen hívó → production wiring → aktív
  config → célzott teszt. A [dokumentációs térkép](docs/README.md) segít odatalálni;
  test/mock/történeti jelentés nem bizonyít live bekötést.
- A robotarchitektúra authorityja a [robotalkotmány](ROBOT_ALKOTMANY.md).
  A [V3 rétegcontract](STRUKTURALIS_RETEGEK_V3.md) és az
  [async contract](ASZINKRON_RUNTIME_CONTRACT_V3.md) a V3 végrehajtó részletszabálya.
  Konkrét adaptert, algoritmust és konfigurációt a forrásból ellenőrizz.
- Jelentősebb új robotikai funkció, driver vagy algoritmus előtt vizsgáld meg a meglévő, karbantartott megoldásokat és az adott hardver aktuális natív képességeit. Elsődleges, hivatalos és megbízható források alapján válassz újrafelhasználás, adaptáció és saját implementáció között. Ne vezess be szükségtelen függőséget.
- A legkisebb teljes változtatást végezd. Stabil kódot ne refaktorálj mellékesen;
  előbb keress szűk adapter/runtime-edge megoldást. Ne építs feltételezett igényre
  frameworköt vagy agent-admin workflow-t. Contract csak valódi szabályváltozáskor
  változzon, az érintett source-szal együtt.
- A control island maradjon kicsi: nincs új blokkoló device I/O, változó/nagy Python
  compute vagy indokolatlan raw payload. Command csak canonical CommandGateway;
  nagy evidence lehetőleg közvetlen producer → observation/sidecar.
- Robotikai hibakereséshez és fejlesztéshez használd a meglévő [eszközöket](docs/TOOLS.md): közvetlen MCAP-elemzés, DIAG, Replay, Simulator és tuner. A konkrét kérdéshez válaszd a leghatékonyabb utat; ne építs párhuzamos infrastruktúrát vagy kötelező feldolgozási láncot.
- Nagy mérési adatokat helyben dolgozz fel; a modellkontextusba csak a konkrét kérdéshez szükséges mezőket, mérőszámokat és forrásreferenciákat emeld be. Az eredeti MCAP marad a mérési forrás. Kerüld a teljes adatmásolatokat, a felesleges Base64/JSON-kiírást és a változatlan vizsgálatok ismétlését.
- Normál változás után `./r test`; további célzott pack/replay és indokolt release:
  [pytest policy](docs/PYTEST_POLICY.md), [validáció](docs/DEVELOPMENT.md).
  Sikeres, azóta változatlan ellenőrzést ne futtass újra konkrét ok nélkül.
- Fizikai robotmozgást csak az aktuális feladatban adott kifejezett felhasználói
  engedéllyel indíts. Runtime approval ezt nem helyettesíti. Canonical runtime,
  command és safety út; motor/GPIO kerülőút nincs. Elsőként motormentes mérést
  használj. 
- Ideiglenes diagnosztikai output: egyedi cél a projekt `tmp/` könyvtárában.
- Minden jelentős fejlesztési lépés végén aktualizáld az érintett dokumentációt
  a tényleges forráskód alapján. Az aktuális rendszerleírások és fejlesztési
  tervek maradjanak tömörek, redundanciamentesek és naprakészek. A tervekben
  csak a cél, a fázisok, az aktuális állapot és az elfogadási feltételek
  szerepeljenek. A részletes hibaanalízisek, mérési eredmények és validációk
  dátumozott dokumentumokba kerüljenek a `docs/analysis/` alatt, az aktív
  dokumentációból rövid hivatkozással. Az elavult tartalmat aktualizáld
  vagy archiváld, ne újabb kiegészítésekkel halmozd.
- Záráskor röviden: változás, validáció/eredmény, replay/live evidence, mi nem
  bizonyított, konkrét fennmaradó probléma.
