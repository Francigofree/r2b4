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

A takarásos `fp_external_occluded_20261216_h/run` PASS/MATCH: 1,406 m,
1,305 m minimumtávolság, 10,90 s ACTIVE és 0,86 s STALE; két dispatch,
azonos kötött személy, 110 térbeli mérés, bridgehiba és
eldobott wire-adat nélkül. Az `rc_external_following_exit_20261216_h/run`
PASS/MATCH, mentett RC-skill SUCCEEDED, 3,952 m út a Following service
4 s-nál injektált kiesése mellett. A production supervisor teljes recoveryje
ezzel továbbra sem bizonyított.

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

## Az önálló perception első élő futása

A cold launch hibáját a ROS Python 3.12 környezetében indított natív kameraowner
okozta: ott hiányoztak a kamera meglévő Python 3.11-es függőségei. A Following
indítója a natív host interpreterét adja át a vision kliensnek; a kameraowner
indításakor a ROS library/Python környezeti felülírásait elhagyja. Nincs új
driver vagy telepített párhuzamos függőség. A kezdeti, kép nélküli cold
próbák miatt minden cold readiness-eset sikerét még nem állítjuk.

Álló robot mellett a `v3_20261216_182135_6579_capture.mcap` integritása és
runtime-zárása PASS. A közvetlen ROS/PERSON próba 18 s alatt 277 képet,
143 scant és 179 térbeli mérést dolgozott fel, kötött személyt talált;
hiba és wire-eldobás nélkül. Ez a production perception adatút bizonyítéka,
motorparancs nélkül.

A mentett `follow_person` skill első új, 12 s-os élő futása SUCCEEDED:
`v3_20261216_182356_6914_capture.mcap`, 5 Hz, integritás és runtime-zárás
PASS, canonical STOP. A mintavett lokális odometriából becsült út 0,519 m;
67 FP-mintából 39 ACTIVE/ALLOW, 24 STALE és 4 PENDING. Kilenc natív dispatch,
nyolc köztes cancel és nulla sensor-hold látszott. A személyazonosság megmaradt,
169 térbeli mérés és 154 natív parancs érkezett. A felhasználó túl lassúnak
találta, és nem tudta eldönteni, valóban követett-e. Ez nem elfogadott FP-futás.
A 0,15 m/s-os próbakorlát mellett a gyakori újraindítások is vizsgálandók.

A forrásban talált FIFO-blokkolást javítottuk: a pose/scan nélkül várakozó régi
kép nem tarthat fel újabb, önállóan kvalifikált mérést. Az eredeti kép- és
scanidő, valamint lejárat változatlanul korlátozza az engedélyt. A célzott
teszt reprodukálja a blokkolást; a kilenc élő dispatch gyökérokaként még
nem bizonyított. A passzív Following snapshot már tartalmazza a hold okát
és eredeti targetidőt; az 5 Hz-es compact tick a kicsi Nav2-inputot is
megtartja. Nincs új raw payload vagy aktív diagnosztikai adatút.
Az 5 Hz-es élő profil mintavett behavior-evidence, nem teljes tick replay.

A FIFO-javítás utáni takarásos `fp_external_freshness_20261216_m/run`
PASS/MATCH: 1,409 m, minimum személytávolság 1,304 m, két dispatch és nulla
sensor-hold. A 20 s-os élő próba viszont továbbra is szaggatott:
`v3_20261216_183752_8495_capture.mcap`, 5 Hz, integritás PASS, skill SUCCEEDED,
canonical STOP. Becsült út 0,805 m; 103 FP-mintából 36 ACTIVE, 62 STALE,
5 PENDING. Tizenegy dispatch és tizenegy rögzített hold-esemény, mind
`TARGET_MEASUREMENT_EXPIRED`, az eredeti kép után 350–356 ms-nál;
sensor-hold továbbra sincs. Felhasználó: „Követett, de sokszor megállt”.
A FIFO-javítás ezért önmagában nem magyarázza vagy oldja meg a hibát.

A következő álló próba `v3_20261216_184248_9526_capture.mcap` integritása
PASS, motorparancs nélkül, 5 Hz-es compact időzítési mintákkal. A személy
megkötése után 73 mintában folyamatosan érvényes cél; a kamerás 84 mintában
mind volt személy. A képeredmény elkészülési kora medián 75 ms, a scan kora
234 ms, az odometriáé 91 ms. A scan–kép párosítás késhet, de ebben a
szembenálló próbában nem okozott célvesztést. A mozgás alatti detekciós,
párosítási és asszociációs kihagyások elkülönítéséhez a passzív perception
snapshot a legutóbbi fogadott és feldolgozott kép eredeti idejét külön tartja.

A detektor előfeldolgozása a hivatalos TFLite Task mintájára bilineáris
átméretezésre váltott; képarány és küszöb nem változott. A telepített modell
névtelen scalar count kimenetét már figyelembe veszi; nulla detekció üres
eredmény, nem output-felismerési hiba. Az álló próba ugyanazon JPEG-jén a
nearest/bilinear személy-score 0,586/0,668; egy másik, eltérő jelenetű képen
egyik sem adott küszöb feletti találatot. Ez két képes offline összevetés,
nem recall- vagy élő mozgásminőségi bizonyítás. Részletek és elsődleges
referencia: [perception](../PERCEPTION_AND_VOICE.md).

## 2026-12-17-i forrásellenőrzés és új evidencia

A korábban elindított `fp_external_preprocessing_20261216_q/run` eredménye
FAIL (`EXCESSIVE_STATIONARY_INTERVAL`), miközben a core replay MATCH.
2,4 s ACTIVE után 9,2 s FAILED állapot következett. Az eredeti natív hiba
`TF_ERROR=901`: a completed robot-TF körülbelül 228 ms-os volt, túllépte
a Following Server 200 ms-os korlátját. Ez a 4 s-nál kezdődő takarás előtt
történt; nem a detektor előfeldolgozása okozta. A bridge eddig minden natív
abortot terminális missionhibává alakított. A completed TF-abort most a
meglévő, véges sensor-hold/revalidation útra kerül. A régi action hardzero
revokációja és eredményfence megmarad; új action csak friss, hold utáni
szenzorokkal és heartbeattel indulhat. Más natív hiba továbbra is FAILED.
Célzott validáció: 30 teszt sikeres, canonical zero/resume és replay MATCH;
az új ROS-szimulációs bizonyítás még hátravan.

Egy további megőrzött élő forrás is rendelkezésre áll:
`v3_20261216_190358_8495_capture.mcap`, 5 Hz, integritás PASS. A behavior
60 s-ot kért és `REQUESTED_DURATION_REACHED` okkal COMPLETED lett; ez nem
felhasználói elfogadás. A 362 mintavett FP-tickből 91 ACTIVE, 268 STALE,
3 PENDING; az odometriai útbecslés 1,315 m. A 355 élő Following-mintában
a legutóbbi képeredmény kora medián 152 ms, maximum 231 ms, 206 mintában
nem volt detektált személy. Hat rögzített lejárati hold közül öt első
megfigyelésekor üres detektoreredmény volt; egynél új kép várt geometriai
párosításra. Ezek 5 Hz-es megfigyelések, nem a hold pillanatának teljes
perception replayje. A friss képeredmény ezért önmagában nem jelent friss
személymérést. A bilineáris előfeldolgozás élő hatása ebből sem igazolt.
Helyi részletek: `tmp/decentralization_20261217/person_190358_analysis.json`.

A forrásaudit további eredménye: a standard ROS Odometry nem hordozta az
eredeti odometria session/PID/generation adatait; a Following a request
epochját írta rá a beérkező pózokra. A producer és consumer között ennek
atomikus, eredeti időhöz kötött átvezetése szükséges. A kamera/vision
V3-független csomaghatára és konfigurációja külön fejlesztési szelet;
önmagában nem oldja meg a sensor-ownerek V3-függő életciklusát.

A vision leválasztása után a valódi IMX708 kamerán is futott motormentes
cold próba, minden `v3` importot tiltó friss Python-folyamatból, a production
owner és SDK socket használatával. PASS: 23 db 5 Hz-es compact minta,
20 eredeti idejű detektorsnapshot, 43 680 bájtos SDK JPEG; képeredmény-kor
medián 90,5 ms, maximum 117,8 ms. A PERSON/IMAGE fogyasztók elengedése után
camera OFF, nulla consumer; a saját owner szabályosan lezárult. Eredeti
helyi mérési artifact: `tmp/decentralization_20261217/vision_native_independence_result.json`.
Ez a valódi kamera/detektor V3-független indulásának és életciklusának
bizonyítéka, nem személydetekciós recall vagy FP-mozgásminőségi elfogadás.

## Fennmaradó kapuk — frissítve 2026-12-18

Az aktuális source- és mérési állapotot a [Motion Core/owner jelentés](20261218_motion_core_owner_flight_recorder.md)
és az [aktív decentralizációs lap](../DECENTRALIZACIO.md) írja le.
A vision owner már V3-import nélkül fut; a natív producer folyamatos
kerék/IMU → EKF → deskew/SLAM adatútja nem igényel Core-t. A full-Nav2
production Core nem hív L4-et vagy legacy trajectory plannert. FACE, keresés,
névtanítás és kötött FP közös külső tracker-epochot használ.

A végleges minimális Core, a resolver/host többi V3-függősége és a kiváltott
legacy források törlése még hátravan. Az új ROS/Pico-szimulációk és 5 Hz-es
sampled replay sikeresek; az álló hardveres próba nem mozgásminőségi elfogadás.
A jelenlegi felhasználói kilépési cél elfogadott 60 s-os RC és megfelelő FP
stabilitás/mozgásminőség. Új RC-elfogadás és az új FP-kombináció fizikai
minőségi elfogadása még nincs.
