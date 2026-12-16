# Following Server: bekötés és első evidence

2026-12-16. Ez részállapot, nem a teljes decentralizáció elfogadása.

## Production változás

Az upstream Nav2 Jazzy 1.3.13 `opennav_following` külön overlayből fut.
A reprodukálható build és pin a `deploy/build_nav2_following.sh` fájlban van.
A szűk patch a jelenlegi upstream mintájára a legutolsó elkészült,
korhatárral ellenőrzött robot-TF-et használja. A collision detection nélkül
futó docking-controller diagnosztikai trajektóriaépítése nem feltétele a
vezérlésnek. Az algoritmus a natív SmoothControlLaw marad.

A Following bridge full-Nav2 módban közvetlen PERSON sessionből és ROS
scanből állítja elő az eredeti idejű lokális targetet. Az L4-ből kiemelt
fúzió és tracktároló a V3-független `r2b4_perception` csomagban van;
a pose history csak completed odometriából, rövid bracketen interpolál.
L6 követési szándékot küld és a visszakapott kötött személy/worker,
mérésidő és lejárat alapján fogadja el a javaslatot. Nincs V3 rollout, lokális pivot/search vagy planner-handoff.
A natív parancs, annak ideje, az alkalmazott detekció ideje és a stand-off
jelölés egyetlen bounded proposal-packetben érkezik; a külön feedback/topic
sorrendjéből nem származhat motion authority. A detekció eredeti ideje konkrét, változatlan publikált targethez és a
parancskori mission-heartbeathez kötődik. A fúzióban használt scan eredeti
lejárata is korlátozza az engedélyt. A stand-off nulla a meglévő L9 lassítást használja;
actionhöz kötött hard-zero revokáció zárja ki a késői pozitív újraengedélyezést.
STOP, hibás/stale guidance és célvesztés nem lágyul. Új action a natív
detekciós és filtersnapshotot is visszaállítja; a régi subscription callbackje
nem írhat az új action detekciójába.

A Following és a navigáció ugyanannak a meglévő supervisornak két konkrét
service-e. Külön PID-csoport, endpoint, demand és lifecycle manager tartozik
hozzájuk; nem osztoznak bridge-processzen. A ROS/MCU biztonsági út változatlan.
A Following nem tervez akadálykerülő útvonalat; a LiDAR/L12 megállítás megmarad.

## Szimuláció és replay

Az aktuális natív stand-off port bevezetése utáni, változatlan forrású futások:

| Artifact a projekt `tmp/` alatt | Eredmény |
| --- | --- |
| `fp_following_20261216_semantic_d/run` | PASS, replay MATCH; 1,446 m út; 592 ACTIVE tick mind ALLOW, normál stand-off miatti hard revoke nélkül |
| `fp_following_20261216_semantic_occluded_d/run` | PASS, replay MATCH; 37 célvesztési tick, új action az újraengedélyezéshez |
| `rc_following_20261216_stable_d/run` | PASS; valódi mentett RC-skill SUCCEEDED; 3,988 m út; replay MATCH |

Ezek a service-szétválasztás előtti funkcionális referenciák. A szimulátor
ideális képi detekciója nem bizonyítja a valódi perceptiont. A mozgásminőség
és a fizikai fékút külön mérési kapu; a szimulációs PASS nem emberi elfogadás.

A service-szétválasztás után `fp_following_split_20261216_e2/run` PASS/MATCH,
1,422 m úttal. `rc_following_exit_20261216_e2/run` a Following Server injektált
elvesztése mellett is PASS/MATCH: a mentett RC-skill végigfutott, 4,080 m úttal.
Ez a service-ek külön processz- és action-adatútját bizonyítja; a szimulátor
nem futtatja a production supervisor teljes újraindítási ciklusát.

Az atomikus target-provenance bevezetése után a korábbi L4-perceptionnel
`fp_following_provenance_20261216_f/run` PASS/MATCH (1,392 m), a takarásos
`fp_following_provenance_occluded_20261216_f/run` PASS/MATCH (37 célvesztési
tick, két natív dispatch). Ezek az önálló perception bekötése előtti referenciák.

Az önálló PERSON/ROS-scan adatúttal `fp_external_20261216_g/run` PASS/MATCH:
12 s, 1,420 m, ütközés nélkül, a személy minimumtávolsága 1,301 m. 573 ACTIVE,
23 kezdeti STALE és 4 PENDING tick; egy native action, 228 parancs, bridgehiba
nélkül. A mérés 50 Hz-es motormentes capture-t használ. A teljes maximum jerk
128,49 m/s³ a végi explicit STOP-hoz tartozik, nem normál követési átmenethez;
a fizikai mozgásminőség ezzel nem bizonyított. Validáció: 113 célzott teszt,
24 gate és 34 release sikeres az önálló perception első bekötése után.

## Élő hiba reprodukciója

Eredeti forrás: `runtime/captures/v3_20261216_124932_29106_capture.mcap`.
Integritás PASS. Mindegyik rögzített motoroutput nulla. A 3656–5030 tick
FOLLOW_PERSON szakasz natív replayje MATCH; az elemzés a meglévő algoritmust
változatlanul futtatta. Artifactok: `tmp/decentralization_20261216/` alatt
`live_fp12_diag.json`, `live_fp12_replay.json`, `live_fp12_fusion.json`.

340 eredeti detektormérésből 101 jelzett személyt. 290 méréshez nem volt a
150 ms-os határon belüli LiDAR-geometria; 33-nál nem volt képi személy, 17
adott térbeli mérést. A képi confidence maximuma 0,5234; a térbelié 0,50,
miközben a követési belépési küszöb 0,60. Ezért natív following action nem indult.

A LiDAR safety helyesen megtartja az újabb raw scan állapotát. A később
elkészült korábbi scan deskew-geometriája a ROS felé kimehet, de a központi
latest safety cache-t nem írhatja vissza. A V3 ezen a compact cache-en keresztül
csak 30 geometriai scant kapott 281 health scanhez. A következő kiváltásnak
a közvetlen ROS scan/vision adatútról kell fogyasztania; a safety állapotának
visszaléptetése nem megoldás.

A második 12 s-os skill szintén `REQUESTED_EXECUTION_UNPROVEN` hibával zárult,
a megfigyelt státuszokban track és mozgás nélkül. Capture-je shutdownkor nem
véglegesült: a `.partial` forrás megmaradt, teljes replay nem állítható róla.
A felhasználó kérésére a további élő futások 5 Hz capture-t használnak.

## Fennmaradó kapuk

Az önálló személyfúzió új adatútjának élő bizonyítása; önálló perifériák,
L4/legacy L6 kivezetés, V3-tól független
Motion Core és alrendszerek; követési és navigációs minőség; új, felhasználó
által elfogadott 60 s RC és 60 s FP. Egyik élő elfogadási kapu sem teljesült
ebben az iterációban.
