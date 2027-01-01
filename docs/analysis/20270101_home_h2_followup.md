# HOME H2 — 18:05 utáni folytatás

2027-01-01. [Aktív HOME-roadmap](../HOME_KEPESSEGEK.md) ·
[HRI-szerződés](../HRI_PROTOCOL.md).

A felhasználó szerint két ember mellett nem indult interakció a
[18:05-ös eredeti MCAP-ban](../../runtime/captures/v3_20270101_180538_4110_capture.mcap)
(`1be9873823f14d9887e2f0bd207d919a`). H2: **FAIL**. A sikeres tárgyfeladat és
visszatérés külön eredmény, nem személyinterakció. A 13:59-es HOME GOLDEN
humán funkcionális elfogadása megmarad.

A capture teljes szerkezettel olvasható. A 1480 host-perception snapshotból
40 adott személytracket a 350 ms-os kapuval, 148 az észlelő saját 500 ms-os
`OBSERVED` tartományán belül. Ezek snapshot-előfordulások, nem külön képek.
Az egyetlen friss személyes döntési ablakban egy meglévő tárgygráf `name`
lépése megelőzte a találkozást. A rövid észlelési ablakok a worker 250 ms-os
reviewjai közé is estek. Szűk, eredeti mérésből futtatott qualification replay:
[tmp evidence](../../tmp/h2_1805_followup/perception_replay.json); ez nem fizikai
vagy teljes stack replay.

A HOME LVL3 programja a Brain-goalon legfeljebb 2 s-os találkozási szándékot
őriz, kizárólag cancel/STOP/álló várakozás céljára. Új mozgást továbbra is csak
friss, forráskötött személyből kérhet. A már futó tárgygráf igazolt STOP-os
lépéshatáron felfüggeszthető, újraminősítve folytatható. A HYPERACTIVE saját
LVL3 döntései megmaradnak a közös végrehajtó mellett.

A megközelítés és az álló hangforduló az észlelő natív 500 ms-os `OBSERVED`
határát használja. A megközelítés Nav2-előkészítés után új adatot vár. Egy
már kiadott véges cél a meglévő tracker változatlan identitását rövid,
legfeljebb 1 s-os kimaradásnál megtarthatja; prediction nem indít célt és
nem igazol odaérést. A HOME review nem épít második célvesztési szabályt a
behavior mellé. A névtanítás szűkebb 350 ms-os kapuja megmarad; a mikrofon
kikapcsolt állapotában rövid frissadat-várakozás engedett. Hiányzó evidence
nem névtanulási siker.

A köztes élő próbák célvesztés és az egymásra futó planner/behavior cancel
hibáját is megmutatták; ezek nem H2 elfogadások. Elfogadott új H2 fizikai
próba nincs; az ezt követő ownership-rendezés motormentes fejlesztési szelet.
A fotók alapértelmezett
helye immár `/home/alba/project_r2b4/pic`; ott élő JPEG is létrejött. A korábbi
`/Pic/home` anyagokat nem mozgattuk át.
