# R2B4 — agent belépő

- Dolgozz az aktuális working tree-ben; kezdéskor `git status --short`, a meglévő
  felhasználói módosításokat őrizd meg. Commit/push csak kifejezett kérésre.
- Source-first: érintett symbol → közvetlen hívó → production wiring → aktív
  config → célzott teszt. A [dokumentációs térkép](docs/README.md) segít odatalálni;
  test/mock/történeti jelentés nem bizonyít live bekötést.
- A robotarchitektúra authorityja a [V3 rétegcontract](STRUKTURALIS_RETEGEK_V3.md),
  az async/process elhelyezésé az [async contract](ASZINKRON_RUNTIME_CONTRACT_V3.md).
  Konkrét adaptert, algoritmust és konfigurációt a forrásból ellenőrizz.
- A legkisebb teljes változtatást végezd. Stabil kódot ne refaktorálj mellékesen;
  előbb keress szűk adapter/runtime-edge megoldást. Ne építs feltételezett igényre
  frameworköt vagy agent-admin workflow-t. Contract csak valódi szabályváltozáskor
  változzon, az érintett source-szal együtt.
- A control island maradjon kicsi: nincs új blokkoló device I/O, változó/nagy Python
  compute vagy indokolatlan raw payload. Command csak canonical CommandGateway;
  nagy evidence lehetőleg közvetlen producer → observation/sidecar.
- Hibakeresésnél az első hibás tick/boundary/értékig menj vissza. Timingnál különítsd
  el a fizikai I/O-t, GIL-terhelést, transportot, CPU/schedulert és L0–L12 időt.
  Csak konkrét nyitott kérdés miatt szélesíts; változatlan vizsgálatot ne ismételj.
- Normál változás után `./r test`; további célzott pack/replay és indokolt release:
  [pytest policy](docs/PYTEST_POLICY.md), [validáció](docs/DEVELOPMENT.md).
  Sikeres, azóta változatlan ellenőrzést ne futtass újra konkrét ok nélkül.
- Fizikai robotmozgást csak az aktuális feladatban adott kifejezett felhasználói
  engedéllyel indíts. Runtime approval ezt nem helyettesíti. Canonical runtime,
  command és safety út; motor/GPIO kerülőút nincs. Elsőként motormentes mérést
  használj. Váratlan safety/health/fault/process-death/timing után ne próbáld újra automatikusan.
- Ideiglenes diagnosztikai output: egyedi cél a projekt `tmp/` könyvtárában.
- Záráskor röviden: változás, validáció/eredmény, replay/live evidence, mi nem
  bizonyított, konkrét fennmaradó probléma.
