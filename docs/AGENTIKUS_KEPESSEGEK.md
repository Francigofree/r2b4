# GOLDEN roadmap — funkcionálisan lezárva

**Lezárás: 2026-12-28 · Humán elfogadással megőrzött fejlesztési alap.**
[AGENTS](../AGENTS.md) · [Robotalkotmány](../ROBOT_ALKOTMANY.md) ·
[HOME roadmap és következő session](HOME_KEPESSEGEK.md) ·
[Korábbi GOLDEN-követelmények](history/20261228_golden_roadmap.md)

## Lezárási döntés

A felhasználó 2026-12-28-i döntésével a **GOLDEN / LVL3 HYPERACTIVE LIFE
funkcionális fejlesztési program lezárt**. A robot működése elfogadott alap:
a megjelölt futás az eddigi legjobb GOLDEN élmény, természetesebb, életszerűbb
viselkedéssel és megfelelő irányba fejlődő önálló tevékenységválasztással.
Az elfogadott RC/FP, M1, M2/M3 és az integrált helyi robotélet eredményei
megőrzendők. A következő fejlesztés az **otthoni feladatokat végző `home_life`**.

Ez kifejezett funkcionális lezárás és prioritásváltás. A korábbi S0–S7 teendők,
A1–A6 coverage-mátrix és K01–K15 mérési program a linkelt archívumban maradnak;
nem a következő session végrehajtandó feladatai. A HOME csak a konkrét otthoni
tevékenységekhez szükséges bővítéseket végzi el a meglévő ownerekben.

**A teljes korábbi K01–K15 mérési szerződés verdictje: NOT PROVEN.**
A humán funkcionális elfogadás nem alakít hiányzó vizsgálatot PASS-szá,
és nem töröl ismert capture-integrity hibát. A korábbi kötelező teljes
K-PASS lezárási feltételt a felhasználó ezzel a funkcionális döntéssel váltotta fel;
a mérési definíciókat és eredményeket nem írjuk át visszamenőleg.

## Az elfogadás forrása és eredménye

Eredeti [MCAP](../runtime/captures/v3_20261228_001302_21887_capture.mcap):
`v3_20261228_001302_21887_capture.mcap`, **367 217 249 byte**.
SHA-256: `b566f4ffc4c8cd7d754be473439b8ea057dc7a437dca720d05e400f1d9a52241`.
Run-id: `694cc57031734f6a8e6c3b3b2624b529`.
A lezáráskori szűk, eredeti eseményekből készült
[forráskivonat](../tmp/20261228_golden_home_handoff/source_summary.json)
megerősíti az alábbi számlálókat; ez nem új teljes GOLDEN-validálás.

| Eredmény | Forrás és értelmezés |
| --- | --- |
| 23 kiválasztott, 22 befejezett activity | Eredeti Brain-események. A kiválasztottak: 12 szenzoros mérés, 7 RC és 4 környezetvizsgálat. Ez nem 22 fizikai mozgásfeladat. |
| 7/7 sikeres mozgásfeladat | Hét eredeti `room_cruise` behavior `REQUESTED_DURATION_REACHED` eredménnyel. |
| 6/7 lezárt TaskGraph, 3 sikeres új környezetvizsgálat | Eredeti plan-/activity-események, négy függőségi továbblépéssel. A vizsgálat nem önmagában három megnevezett tárgy fizikai felkeresésének bizonyítéka. |
| 1599 környezeti megfigyelés | 1524 OBSERVING, 72 STARTING, 3 DEGRADED esemény. Működő környezetfigyelés és képességváltozásra adott alkalmazkodás. |
| 32,5 m út, 85,01% átlagos CPU, 49,5 Hz Motion Core, 11/12 igazolt hangos lejátszás | A felhasználó által átadott korábbi elemzés eredményei. Új út-/CPU-/audio-/frekvenciamérést a lezárási session nem végzett. A becsült út nem külső pozíciós ground truth; lejátszás és hallhatóság külön bizonyíték. |
| Önálló tervezés, párhuzamos működés, kogníció és fizikai végrehajtás | A futás és a humán értékelés alapján elfogadott funkcionális integráció; az EKF, SLAM, Nav2, érzékelés és Motion Core megőrzendő együttműködése. |

A korábbi elemzésben szereplő **245,5 s** a teljes capture időtartamához
áll közel: az MCAP első és utolsó üzenete között **245,655 s** van.
Az eredeti `LIFE_READY=7033831355614` ns és az utolsó MCAP-üzenet
`7258963522389` ns között **225,132 s** telik el. Az előkészítés nem autonóm
munkaidő. `LIFE_WINDOW_ENDED` vagy teljes root-lezárási esemény nincs a
rögzített journalban; az utolsó tevékenységet nem minősítjük sikeresnek.
Ez a pontosítás a funkcionális elfogadást megőrzi, az időablak mérési jelentését tisztázza.

A final capture-esemény `capture_hz=5`, `capture_mode=append_only`, 1200
rögzített tick mellett **integrity.complete=false / status=FAIL** értéket ad:
`PUBLIC_RUNTIME_EVENT_SEQUENCE_GAP`, `PUBLIC_RUNTIME_PRODUCER_LOSS`.
A pozitív, meglévő eseményláncok megőrizhetők; hiánytalan eseményrögzítés,
folytonos replay, három 300 s-os FULL futás és az összes K-kritérium nem
következik ebből. A közölt 85,01% CPU a korábbi ≤85% feltételt sem igazolja.
A jelen lezárás nem CPU-optimalizálási vagy capture-javítási program indítása.

## Átadás a HOME fejlesztésnek

A [HOME roadmap](HOME_KEPESSEGEK.md) az egyetlen új session-belépő.
A `home_life` még megvalósítandó: tárgypéldányok egyszeri, 1 m-es, feléjük
forduló felkeresése és megnevezése; futáson belüli emberi bemutatkozás és
névmegőrzés; informatív kommunikáció; öt perc munka utáni emberkeresés,
beszámoló és visszatérés a teljes kezdőpózra.

A Brain, World/Spatial, TaskGraph, Robot SDK, skill-, perception-, voice- és
motion-ownerek maradnak az alapok. Nincs párhuzamos kognitív architektúra.
Az ismert működési/safety hibák a szükséges HOME-funkció scope-jában javítandók;
a lezárt GOLDEN történeti hiányai nem automatikus HOME-előfeltételek.
