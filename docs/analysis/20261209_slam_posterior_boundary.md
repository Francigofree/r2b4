# ROS2 / SLAM Toolbox: a globális quality regresszió javítása

## Source-first összevetés

A `d95ce1d` és `0cef300` commit önmagában dokumentációt változtatott; a
hozzájuk tartozó működő source-snapshot L3-ja azonos. A lokális EKF
tényleges állapotátmenetét használta a map-alignment/lokális állapot
keresztkovarianciájának továbbviteléhez. Globális korrekciókor a közös
lokális bizonytalanság kiesett: a map-póz a Joseph-posterior kovarianciáját
kapta, miközben a lokális póz, sebesség és szűrőállapot változatlan maradt.
Ezt a snapshotok `test_v3_single_ekf_map_alignment.py` packje is specifikálja.

A `cb23101`-ben bevezetett ROS EKF-határ és a későbbi external ág már
margókovarianciát ad át, tényleges időbeli átmenetet/keresztkovarianciát nem.
A konzervatív `2*(alignment + local)` korlát korrektül kerüli a hamis
függetlenséget, de a host globális Kalman-korrekciója után ismét hozzáadja
a közös kumulatív odom-bizonytalanságot. Elveszett az a garancia, hogy egy
új, pontos globális eredmény helyreállítja a globális lokalizáció minőségét.
A SLAM Toolbox már korrigált posteriorának ismételt host-fúziója emellett
két globális állapotgazdát eredményezett.

A változtatás előtti motormentes reprodukció:
`tmp/ekf_correlation_audit_20261209_cLbkM3/result.json`.
`P_local,xy=0,1`, `R_fix,xy=0,01` mellett az első ACCEPTED fix után
`global_sigma_m=0,6467`, az ismételt friss fixekkel is `0,6403`: DEGRADED.
A megfelelő joint Joseph-posterior első varianciája `0,009524` lett volna;
a tényleges external map-variancia `0,418257` volt.

Megmaradt: a lokális állapot függetlensége a globális korrekciótól; az
eredeti mérési idő, duplicate/stale kapuk; az elutasított fix nem frissít
anchort; a külső lokális eredmény checkpointolása, natív predikció nélkül.

## Döntés és production út

A felhasználó által kért ROS2/SLAM Toolbox megoldás:

- `conf/vezerles.json`: `local_provider=robot_localization`,
  `global_provider=slam_toolbox`.
- A ROS EKF az egyetlen lokális odometriai becslő. A SLAM Toolbox az
  egyetlen globális posterior- és map→odom-owner. Nincs új függőség.
- A meglévő SLAM bridge a scanhez kötött `/pose` eredményt, kovarianciát,
  sessiont, odom-generationt és bridge-generationt validálja. A kompakt
  LiDAR-adapter ezeket együtt adja L3-nak.
- L3 az eredeti scan-idejű lokális pózzal veszi át a determinisztikus
  `map_T_odom = map_T_base(scan) * inverse(odom_T_base(scan))` kapcsolatot.
  Az aktuális map-póz ennek és az aktuális ROS odometriának a kompozíciója.
  Nincs második Kalman-gain/Joseph-lépés vagy párhuzamos mozgásbecslés.
- Csak új, érvényes, azonos sessionből és generációból származó posterior
  frissíthet anchort. A source idejét sem receive time, sem TF-újraküldés
  nem fiatalíthatja meg. Más session/bridge az adott futásban elutasítandó.
  Lokális generation-vesztés az eltárolt globális anchort is visszavonja.
  A korábbi host-NIS helyett a matching/outlier döntés a natív SLAM ownere;
  host és SLAM közötti függetlenséget nem feltételezünk.

Az upstream [SLAM Toolbox Jazzy source](https://github.com/SteveMacenski/slam_toolbox/blob/jazzy/src/slam_toolbox_common.cpp)
a korrigált scan-pózból publikál globális pose/covariance eredményt és
állítja elő a map→odom transzformációt. Ezt a meglévő ROS-adatot használjuk;
nem épül új lokalizációs algoritmus.

## Kovarianciascope és a megmaradó korlát

A `LocalizationQuality.global_position_basis=SLAM_SCAN_POSTERIOR` mellett
`global_sigma_m` a natív scan-posterior minőségét jelenti, eredeti ideje
`global_fix_last_accepted_ns`. A navigáció ehhez friss, megfelelő lokális
transzlációt és headinget is megkövetel. A küszöbök és freshness-budgetek
nem változtak. A szabály a V3 rétegcontractban is explicit.

A jelen idejű map-póz kovarianciája külön megmarad a `RobotEstimate`-ben.
A meglévő bounded local-pose history a hozzá tartozó 3×3 margót is őrzi;
interpolációnál konvex margókorlátot használ. Ismeretlen keresztkorreláció
esetén az alignment és az aktuális map-póz lineárizált hibáját külön-külön
a `Cov(A+B) <= 2 Cov(A) + 2 Cov(B)` korláttal képezzük. Ez szándékosan laza,
nem a SLAM posteriora, és nem töröltük/nulláztuk ki.
A korlát a meglévő determinisztikus pózinterpoláció linearizált hibájára
vonatkozik; a valódi köztes robotmozgás interpolációs modellhibáját nem méri.

Az **egzakt aktuális joint map-kovariancia garanciája nem állt helyre**:
a standard ROS margóhatárból az időbeli keresztkovariancia nem nyerhető ki.
Ennek pótlására nincs host EKF, feltételezett állapotátmenet vagy
odometriakülönbségből kitalált process noise. A helyreállított működési
garancia a natív globális anchor minőségének közvetlen, időhelyes átvétele,
a lokális folytonosság és a stale/identity fail-closed szabály megtartásával.

## Validáció

- Célzott ROS acceptance / SLAM covariance / Nav2 integration: **51 PASS**.
- `./r test`: **24 PASS**; `./r test release`: **34 PASS**.
- Az első live indítás mozgás előtt elutasította az új config-mezőt: a
  hosszú életű public host processz régi kódot tartott memóriában.
  Canonical STOP/shutdown után, explicit forrásfrissítési karbantartással
  új host processz töltötte be a javítást. Nem MCU-faultot töröltünk.

## Élő eredmények és következő iteráció

Az első tényleges **20 s** próba `COMPLETED / REQUESTED_DURATION_REACHED`.
Eredeti MCAP: `runtime/captures/v3_20261209_122704_18352_capture.mcap`,
SHA-256 `0d77f75d67e2f3807b53ee825ebd4787e8b84ddebf288008d6e9fd5af867451e`.
Mind az **1989 tick MATCH**, `verify-result` **PASS**.
Mindkét oldalon 17,052 s nem nulla MCU-output, 0,400 m lokális becsült út;
mind az 1336 EXPLORE tickben local/heading/global GOOD és a négy kritikus
forrás OK. A globális sigma 0,282843 m, az adapter korábbi varianciafloorja.
32 tick NAV2_STALE restrictive STOP maradt. Az utolsó 1,998 s 95 különböző,
friss MCU-mintája nulla outputot és állandó countokat mutat.

Az ezt követő **60 s-ra kért** futás nem teljesült: `FAILED / DURATION_LIMIT`
az abszolút 90 s-os session-budget végén. MCAP:
`runtime/captures/v3_20261209_123037_19012_capture.mcap`, SHA-256
`bca8142d36a1365c08fbfb1ed1fbdec5905f1dbbd52459bc890849cf7ad32103`.
Mind az **5009 tick MATCH**, hat független checkpoint-ablakban.
Mindkét oldalon 35,660 s output és 4,636 m lokális becsült út után a
SLAM/relatív eredmények elmaradtak. A natív posterior sigma végig 0,282843 m:
ez más hiba, nem a javított kumulatív kovariancia-regresszió.

A forráskimaradás előtt rövid ROS-mérési elmaradás és L3 quality-romlás
látszik. A production `publish_tick_result` csak teljesen GOOD L3 minőségű
odomot minősített deskew-bemenetnek. Az így letiltott geometryból nem
keletkezhetett a quality helyreállításához szükséges új scan-eredmény:
visszacsatolási kör. A scan-forrás érvényessége és a mozgásminőség külön
authority. A meglévő ROS acceptance ezért explicit `local_odometry_valid`
értéket továbbít ugyanazon adapterélen; mindkét scan/SLAM odom-publikáló
ezt használja. Az eredeti idő, frame, kovariancia, sensor-age, continuity,
generation és teljes scanablak-lefedés követelménye megmarad. A LOST motion
quality nem enged mozgást, de az érvényes ROS-adat feldolgozható helyreállításhoz.
Nincs új becslő, ROS-fallback, yaw-fúzió vagy V3-függőség az önálló ownerekben.

A 60 s-os sikertelen futás utolsó két másodpercében 99 friss MCU-minta
nulla outputot mutat; mindkét count egy countnyi tartományban változik.
Ez nem állandó countú nyugalombizonyíték. A fizikai coast/encoder-határzaj
ebből nem különíthető el; a 20 s-os próbán ilyen változás nem volt.

Részletes helyi mutatók és eredeti replay-eredmények:
`tmp/slam_native_cruise_20261209_sow5id6r/` (`analysis20/60.json`,
`rootcause60.json`, `replay20/60.json`). A natív ROS-forrás-érvényességi
és scan-feedback regressziócsomag **39 PASS**.

A source-validity javítás utáni új **60 s** próba **COMPLETED**.
MCAP: `runtime/captures/v3_20261209_123749_20171_capture.mcap`, SHA-256
`b583f7257f75519c1e233b858f561adda72c0af34bb98a80e690d024128d4a3a`.
3395 EXPLORE tickből 3392-ben mindhárom quality GOOD; három tickben
heading DEGRADED, utána helyreállás. Global végig GOOD, a négy kritikus
forrás végig OK. Bal/jobb output 39,027/39,086 s, lokális becsült út
1,144 m. Az utolsó 1,980 s 95 különböző MCU-mintája nulla outputot és
állandó countokat mutat. A 423 tick NAV2_STALE és 491 tick NAV2_PENDING
megtartott restrictive STOP; ezek a következő timing-vizsgálat tárgyai.
A teljes futás nem folyamatos 60 s hajtás, hanem véges cruise-session.
Mind a **3939 tick MATCH**, `verify-result` **PASS**, folyamatos natív replay.

A végső **120 s-ra kért** próba **nem teljesült**, a runtime MCU-faulttal
zárt. MCAP: `runtime/captures/v3_20261209_124223_21133_capture.mcap`, SHA-256
`8b518f4ed6b7056249f1c54dad7267fa895d8b3cf04f92079b2a124793c10b14`.
Mind a **3246 tick MATCH**, `verify-result` **PASS**, capture integrity complete,
terminal status FAULT. A mozgás a faultig mindkét oldalon 42,223 s outputot,
3,973 m lokális becsült utat adott. Az utolsó teljes L3-tickig 2800 EXPLORE
tickből 2798-ban mindhárom quality GOOD; két tick heading DEGRADED után
helyreállás. Global végig GOOD, a négy kritikus forrás OK. A hiányzó L3-at
tartalmazó terminal fault-tick nem kerül be ezekbe a quality mutatókba.

A felhasználó megfigyelése szerint a robot a szőnyegre felugráskor állt meg.
A firmware enum szerint `fault=5` **R2_MISSING_EDGE**: aktív kerékcél mellett
150 ms-ig nincs encoderél. A 3244. tick utolsó MCU-mintájában a jobb count
77792-n állt, utolsó éle 132838 µs-os, miközben jobb output 129013 ppm;
a bal count közben változott. Ez jobb oldali elakadással konzisztens;
önmagában nem különíti el a fizikai kerékállást az encoderjel hiányától.
Nem encoder-acquisition-faultot és nem covariance-HOLD-ot jelent.
A `drive_core.c` védelmi küszöbét vagy a drive paramétereit nem módosítottuk.

Az owner hibája: `ProtocolFault: control ACK rejected or invalid
(result=2, kind=8, state=3, fault=5); shutdown STOP acknowledged=True`.
A végső rögzített MCU-minták még fault előttiek; **nincs** post-fault 2 s-os,
friss nulla-output/count-nyugalmi mintaablak. A STOP-ACK, a processzek
elengedése és a humán megállásmegfigyelés eltérő bizonyítási scope.
Nem történt automatikus CLEAR/rearm vagy új mozgás a fault után.

A shutdown public-host hibája további szűk lifecycle-regressziót fedett fel:
a `RobotInterface._preempt_upper` hibakezelője egészséges IDLE-ra várt,
és ezzel megakadályozta az `operator.runtime.stop` végrehajtását. A stopping
lifecycle műveleteknél a canonical STOP fallback most `wait_idle=False`;
az erőforrás-lezárást a meglévő `runtime_stop` fejezi be. A normál mozgás-
admission várakozása változatlan. Három stopping action × működő/hibás public
owner célzott eset, a teljes interface-pack **38 PASS**. A végső `./r test`
**24 PASS**, `./r test release` **34 PASS**, posterior-pack **14 PASS**.

A decentralizációs terv következő slice-ához motormentes ellenőrzés is készült:
canonical runtime-stop után a resident/ROS-localization/SLAM/Nav2 bridge és
EKF/node processzek nincsenek jelen, a public host megmaradt, a `world.snapshot`
olvasás `R2B4_PUBLIC_WORLD_MODEL_V1` eredményt adott V3 nélkül.
`resource_release.json` tartalmazza a mérést. Ez cached public-world/read
életciklus-evidence, nem friss perception vagy teljes capability-demand A–B.

Fennmaradó konkrét feladatok: szőnyegszéli kerékterhelés kontrollált vizsgálata;
Nav2 scan-age/producer késés (a 60 s-os stale példákban 420–455 ms-os scan,
friss guidance publication mellett); teljes drift/CPU-RSS A–B és fizikai
akadály-STOP/kifutás. A lokalizáció egzakt current-joint covariance korlátja
a fenti standard ROS-határon továbbra sem bizonyított.
