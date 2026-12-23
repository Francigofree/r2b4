# L3 natív lokalizációelfogadás — 2026-12-23

Forrás: `runtime/captures/v3_20261223_144224_10788_capture.mcap`, SHA-256:
`2191d1624ba5307e887dd614f6eb41b491485949192ccdbdee6ce2b74974ff06`.
Az MCAP strukturálisan teljes, 2522 üzenettel, scannerhiba nélkül. A megőrzött
317 önálló döntési checkpoint 63,102 s-ot fog át. A külön
`v3.navigation_decision` eseményekből 532 szerepel; ezek sűrűbb állapotváltási
evidence-t adnak, de nem pótolják a köztes döntések checkpointját.

## Konkrét okok

A [korábbi L3](../../r2b4_motion/state_acceptance.py) a 250 ms-os natív
odometria-frissességi kereten belül külön, **125 ms-os IMU-korhatárral** is
DEGRADED-re váltotta a headinget. A decision-eseményekben 23 ilyen epizód
látszik: mindegyikben érvényes natív odometria, 125,240–186,159 ms-os IMU-kor,
10,136–47,832 ms-os DEGRADED időszak; medián 18,584 ms. A helyi transzláció
GOOD maradt. Ez a második minősítés nem a natív EKF hibajelzése volt.

19 epizód közben a globális anchor is friss volt. Az L6 `heading == GOOD`
feltétele mégis HOLD-ot és nulla kimenetet okozott; 15 epizód első helyreálló
döntése még `NAV2_SUPERSEDED` volt a hold során felállított időbélyeg-gát miatt.
A rámpa újraindítása tovább növelte a rövid minősítési váltás mozgáshatását.
A natív Nav2-kérés közben megmaradt: az aktív szakasz megfigyelt cancellation
számlálója nulla; az első cancellation a lezárásnál, 62,592 s-nál látszik.
Ebben a capture-ben tehát nem ismételt action-törlés okozta a lüktetést.

Külön jelenség a globális fix 2 s-os frissességi kapujának átlépése, nagyjából
41–44 s és 58–60 s között. A natív SLAM-telemetria itt
`POSE_MEASUREMENT_STALE` elutasításokat mutat az 500 ms-os pose-budget felett.
Például a 394-es scan teljes késése 725,658 ms: mérés→ingress 150,523 ms,
scan-publikálás→natív pose-küldés 570,120 ms, DDS 3,190 ms, callback-sor
0,729 ms. 41,397 és 43,058 s között a visszaadott pose-ok száma 36 maradt,
a stale elutasításoké 31-ről 37-re nőtt. Ez upstream késés, nem L3-állapotzaj;
a forrásfrissességi védelmet nem lazítottuk fel. A telemetria nem bontja tovább
a natív pose előállításának belső CPU-/solver-/várakozási okát.

## Átvezetett működés

Az aktív `robot_localization` + `slam_toolbox` L3-ág csak a natív eredményeket
fogadja el: nincs második kerék/IMU-, sodródás-, relatív scan-/slip- vagy
yaw-becslés és kovarianciaküszöbös minősítés. Megmarad az eredeti source idő,
frame, owner-/odom-/SLAM-generáció, sorrend, folytonosság és anchor-frissesség.
A natív lokális kovariancia pontosan elérhető az `in_local_frame()` nézetben;
a map–odom kompozíció és konzervatív kovarianciatranszport nem új fúzió.
A régi filter az explicit történeti/offline providerúton maradt meg.

[L6](../../r2b4_motion/navigation.py), TELEOP és
[L9](../../r2b4_motion/constraints.py) közös capability-feltételt használ.
Helyi DEGRADED nem HOLD és nem sebesség-/gyorsulásszorzó. A map-mozgás továbbra
is friss globális anchort igényel. Valódi kiesés megállítja a kimenetet, azonos
generációjú kérését megőrzi, és új controller-javaslatot követel a folytatáshoz.
STOP, folytonosság- és identity-hiba továbbra is visszavonja a régi munkát.

## Ellenőrzés és bizonyítási határ

- Változtatás előtti canonical sampled replay: **317/317 MATCH**, kétszeri
  újraszámolással. A kiinduló forrás tehát reprodukálta a capture döntéseit.
- Új kóddal ugyanazon eredeti input/checkpoint párok: mind a hét megőrzött
  heading-DEGRADED minta GOOD; hat HOLD helyett ACTIVE, a hetedik továbbra is
  a stale globális fix miatt HOLD. L6 ACTIVE 119→125, localization HOLD 124→118.
  A globális állapot, elfogadott fix ideje/státusza, odom-generáció és
  folytonosság mind a 317 mintában változatlan. 168 STOP/globális-hiányos
  mintában a final kimenet továbbra is tiltott. A javaslat eredeti lejárata
  egyik újonnan elfogadott mintában sem hosszabbodik meg.
- Az új canonical sampled replay kétszer azonos eredményt ad mind a 317
  mintára. Az eredeti döntésekkel szemben **MISMATCH** az elvárt eredmény:
  az L3 és az érintett mozgásdöntések szándékosan változtak.
- Célzott natív lokalizáció/SLAM/Core/Nav2 tesztek: 62 PASS; az új 110–140 ms-os
  jitter-esetben nincs sebességmegszakítás, és az új capture replaye MATCH.
  Külön sampled-replay és kerékadapter ellenőrzés is futott; az elavult
  MPPI-/DEGRADED-fixture az aktív RPP-/rámpaszerződésre lett átvezetve.
- `./r test`: 24 PASS; `./r test release`: 34 PASS.

A replay minden megőrzött mintát saját eredeti előállapotából számol, nem
folyamatos új fizikai futás. A köztes tickeket nem rekonstruálja, és az
upstream ROS/SLAM folyamatot nem futtatja. Fizikai mozgás és új live mérés nem
történt; a megmaradt SLAM-késés és a fizikai sebességgörbe új mérést igényel.
Az ideiglenes számítások: `tmp/l3_simplify_20261223/`; a mérési authority az MCAP.
