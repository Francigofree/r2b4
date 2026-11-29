# Lassú mozgás encoder elfogadási tesztje

A skill explicit indításakor **élő robotmozgást kér**. Importálás és mentés nem indít mozgást.

Indítás a projekt gyökeréből:

```bash
./r skill robot_skills/slow_test.py --json
```

Kemény padlón, megjelölt futás:

```bash
./r skill robot_skills/slow_test.py --parameters '{"surface":"hard"}' --json
```

Az indítás háttérben futó skillt és `run_id`-t ad. Az eredmény lekérése:

```bash
./r execute skill.status --parameters '{"run_id":"AZ_INDÍTÁSKOR_KAPOTT_ID"}' --json
```

Opcionálisan a `surface` paraméter `hard` vagy `soft` értéke megjelöli a padlót;
a sebességprofilt nem módosítja. Alapértéke `unspecified`.

## Menetsor

| Szakasz | Egyenes előremeneti cél | Tartás az ALLOW admission után |
| --- | --- | --- |
| 1 | 0,15 m/s | 4 s |
| 2 | 0,20 m/s | 2 s |
| 3 | 0,15 m/s | 4 s |

A TELEOP SDK-művelet új missiont indít, ezért szakaszváltáskor a canonical
controller STOP-ot és új indulást végez. A három tartás összesen 10 s;
a runtime indulása, admissionök, szakaszközi megállások, shutdown és offline
elemzés ezen felül időt igényelnek. A sebesség-alapjelek időintegrálja 1,6 m,
de ez nem garantált fizikai úthossz. Mindhárom szakasz előre halad, nincs visszatérés.
A végén a skill STOP-pal leállítja a runtime-ot és véglegesíti a capture-t.

Az eredeti 0→0,20→0 háromszög nem volt alkalmas erre a tesztre: a nulla TELEOP
tiltott, az ismételt TELEOP nem streaming sebességállítás, és a production
tartós kerékminimum 0,15 m/s. Ennél lassabb mozgás az indulási átmenetben,
illetve a fizikai terhelés miatt jelentkezhet; a skill nem kerüli meg ezt a minimumot.

## Bizonyítás és megszakítás

A skill leállított runtime-ból indul, saját FULL 50 Hz capture-t készít.
Az SDK-val ellenőrzi a friss runtime-státuszt, a kritikus encoder/IMU/LiDAR
health-et, az aktív missiont és az ALLOW-t. Váratlan hibánál megszakítja
a menetsort, leállít és nem próbálja újra.

A mozgás, felügyelet és capture-életciklus kizárólag SDK-műveleteket használ.
A health-szűrés a meglévő canonical kritikus eszközlistát fogyasztja.
A részletes encoderadat az SDK-státuszból nem olvasható, ezért a **már
leállított futás** kiértékelése a közvetlen offline MCAP-olvasó,
ellenőrzött query és native Replayer API-kat használja. A captured config
és kalibráció az authority; az elemzés nem nyit hardvert és nem ad commandot.
A `result.json` és `replay.json` egyedi projektbeli
`tmp/r2b4-slow-test-*` könyvtárban keletkezik; útvonala az eredményben szerepel.
Köztes evidence bundle nem készül.

- `PASS`: teljes, ellenőrzött raw/replay capture; három megvalósult canonical
  mozgásreferencia (legalább 0,5 s szakaszonként) és
  pozitív signed kerékelmozdulás; helyes count/time sebesség, fizikai fitablak,
  trust és publikált sebesség; mindkét keréken legalább 1 s összefüggő,
  friss accepted élekkel megújuló bizonytalan-fit feed-forward PI-korrekció
  nélkül; canonical replay `MATCH`.
- `INCONCLUSIVE`: nincs bizonyított eltérés, de valamely szükséges evidence
  vagy a tartós bizonytalan-fit helyzet hiányzik. A láthatóan sikeres mozgás
  ilyenkor nem bizonyítja a hiba elleni tartós toleranciát.
- `FAILED`: live megszakítás, bizonyított encoder/control eltérés vagy replay
  mismatch. Az első megnevezett tick/mező vagy live hiba az eredményben szerepel.

A replay a már számított encoder DeviceSample-ből indul: önmagában a MATCH
nem bizonyítja az encoder-adapter algoritmusát. Ezért külön szükséges az
intervallumképlet ellenőrzése. A capture nem tartalmaz minden nyers GPIO-élt;
az összes fizikai pulse és a residual uncertainty teljes rekonstrukcióját
ez a teszt nem állítja. Az encoderből származó sebesség/út nem független mérés:
abszolút sebességpontossághoz padlójelölés vagy független videós mérés szükséges.

Az egyenes TELEOP iránytartása L8-ban korrekciót alkalmazhat: a két kerék
célja eltérhet, a középsebesség pedig a heading-hiba miatt csökkenhet.
A kiértékelés a kért L5 sebességet és az L8 referencia L10 középsebességgel
történő realizálását ellenőrzi, valamint a kalibrált tartós kerékminimumot;
nem követeli a bal/jobb kerékcél pontos egyezését.

## Várható fizikai mozgás

Elvárt: három rövid, egyenes előremenet, indulási gyorsulással, köztes
STOP/indulásokkal és végső megállással. A normál 0,6 m/s² gyorsuláskorláttal
a 0,15 m/s elérése legalább kb. 0,25 s; a tényleges admission és talajhatás
ezt módosíthatja. A STOP nem ígér lassú, háromszögprofil szerinti fékezést.

Kemény padlón várhatóan hamarabb indul, egyenletesebben és az alapjelhez
közelebbi sebességgel halad. Puha padlón későbbi indulás, kisebb sebesség,
kerékenként eltérő lassulás, irányeltérés vagy szakaszos mozgás is előfordulhat.
Ezek feltételes fizikai várakozások. Az ép, friss accepted élek melletti
bizonytalan fit nem okozhat hibás PI-korrekciót; valódi beragadás vagy
élvesztés továbbra is jogos STOP/FAULT-hoz vezethet.

## Forrás és korábbi eredmények

[Skillforrás](slow_test.py), [célzott teszt](../tests/packs/feature/test_slow_test.py),
[SDK](../docs/ROBOT_SDK_AND_SKILLS.md). A
[2026-10-12-i élő eredmények](../docs/history/20261012_slow_test.md) külön
történeti lapon vannak; a mai konfigurációra nem általánosíthatók.
