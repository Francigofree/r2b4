# Follow Person: első source-first audit és mérési alap

2026-12-09. Kapcsolódó aktív terv: [decentralizáció](../DECENTRALIZACIO.md).

**Eredmény:** az aktív full Nav2 konfigurációban az FP előremenete nem működik:
a natív FP-ág a már kikapcsolt L4 costmapet kéri. Ezt valódi ROS EKF/SLAM/Nav2
folyamatokkal és virtuális Pico firmware-rel reprodukáltuk. Ez az első
fejlesztési iteráció; természetes, stabil fizikai követés még nincs elfogadva.

## Ellenőrzött production adatút

| Határ | Owning source / tényleges működés |
| --- | --- |
| Skill → host behavior | [follow_person](../../robot_skills/follow_person.py) előbb SDK observer-igényt tart; a [közös timed behavior](../../robot_skills/room_cruise.py) a kért időt a detector-readiness után indítja |
| Host → canonical command | [BehaviorSystem](../../r2b4_orchestration/behavior_system.py) `follow_person` → `v3.command.follow_person`; [V3 adapter](../../v3/adapters/v3_control.py) → [OperatorController.followperson](../../v3/operator_controller.py) → [resident command gateway](../../v3/adapters/resident_command.py) |
| Kamera/detektor owner | [CameraVisionOwner](../../v3/adapters/vision_owner.py), [ProcessVisionPort](../../v3/adapters/process_vision_port.py); a [hardware composition](../../v3_hardware_runtime.py) csak kompakt fogyasztói igényt tart. A kamera és inference nem V3-owned lifecycle |
| Perception → track | [L4._without_mapping / _update_person_tracks / _localize_people](../../v3/layers/l4_world_model.py): eredeti kameraidőhöz közeli scan és észleléskori póz, projected bearing, legközelebbi LiDAR-cluster; [TemporalTrackStore](../../v3/layers/l4_temporal_tracking.py) geometriai/képátfedési társítás és alpha-beta predikció |
| FP motion | [TrajectoryNavigator.evaluate_with_nav2](../../v3/layers/l6_navigation.py) csak NAVIGATE/EXPLORE/STOP esetén használja a Nav2 acceptance-et. FOLLOW_PERSON a régi `_follow_person_plan_impl` útra jut |
| Aktív térképtulajdonos | [NativeControlComposition](../../v3/composition/native_control.py) full Nav2 mellett `mapping_enabled=False`; az L4 person tracket ad, `local_costmap` nélkül |
| Hibás függőség | `_follow_person_plan_impl` előremeneti ága `local_costmap is None` esetén `LOCAL_COSTMAP_MISSING` eredményt ad. A pivot, stand-off HOLD és rövid keresőfordulás ettől még létező ág |

Az aktív [hardverconfig](../../conf/hardver.json) IMX708 wide NoIR kamerát,
640×360 lores képet, 16 fps-t, rögzített 1,0 lens positiont és empirikus
intrinsic/extrinsic kalibrációt választ. A detektor LiteRT SSD-kompatibilis
EfficientDet-Lite0, egy inference thread, 0,45 score threshold, maximum öt
detekció. A [vezérlés](../../conf/vezerles.json) FP capje 0,25 m/s és
0,30 rad/s; acquisition 0,60, retention 0,45 confidence. Track-predikció
legfeljebb 350 ms; aktív track 500 ms, dormant újratársítás 2,5 s.

Ez nem vizuális személyazonosítás. A lock másik track automatikus kiválasztását
tiltja, de ugyanazon ID geometriai újratársítása nem garantál emberazonosságot.
A nearest-cluster/minimum egy LiDAR-pont és az előtérben levő tárgyak hatása
külön élő kérdés. A kamera önmagában nem szolgáltat mért mélységet a jelenlegi
inputúton; az FP range-et a LiDAR-társítás adja.

## Az első változtatás

- A meglévő ROS-szimulátor `followperson` behaviorje canonical parancsot küld.
  Explicit mozgó személy, fal általi takarás és időzített képoldali takarás
  adható meg. A személy mindvégig valódi szimulált LiDAR/collision test.
- A 10 Hz-es ideális kamera bearinget ad; a range-et a production L4 számolja.
  Az ismételt sample megtartja eredeti idejét és sequence-ét. Nincs truth-range
  vagy ingyenes truth-track a control inputban.
- A timeline FP evidence-et és külön truth center-distance-et, az eredmény
  állapotidőket és center-distance alapú stand-off RMS-t tart. Ez az RMS a
  középpont és a konfigurált stand-off különbsége; nem a LiDAR-személyfelület
  tracking-hibája vagy testek közötti clearance.
- A takarásos próba feltárta a vegyes `None`/szöveges navigation reason kulcsok
  eredménymentési hibáját; a report most egységes szöveges kulcsokat használ.
- Az L6 publikus kiértékelései elején törlődik az előző FP evidence.
  Capability/localization korai HOLD, illetve Nav2 STOP/módváltás így nem
  közli újra az előző céladatot. Track-state és actuation nem változott.

Nem került be új dependency, V3 mapping/planning owner, scheduler vagy broker.
Az RC golden konfiguráció, Nav2 BT/controller/planner és a hajtás nem változott.

## Szimuláció és replay

```bash
./r sim doctor --output tmp/fp_audit_20261209_doctor
./r sim simulate --scenario follow_person --drive-model pico --output tmp/fp_audit_20261209_baseline
./r sim simulate --scenario follow_person_occluded --drive-model pico --output tmp/fp_audit_20261209_occluded_fixed
```

Az alaphelyzet 1,8 m-re álló, 0,08 m/s előre és 0,02 m/s oldalra mozgó
0,18 m sugarú személy. A takarás 4–5 s között friss üres képi detekciót ad;
ez nem kamerakimaradás. Mindkét futás 12 s aktív idő, 50 Hz; izolált ROS domain,
aktív külső lokalizáció, natív Pico C-mag és production L1–L12 út.

| Mérés | Alap | Takarás |
| --- | ---: | ---: |
| Aktív tick | 600 | 600 |
| `LOCAL_COSTMAP_MISSING` | 600 | 563 |
| `OCCLUDED_HOLD` idő | 0 s | 0,42 s |
| `SEARCH` idő | 0 s | 0,32 s |
| Truth út | 0 m | 0,000106 m |
| Ütközés | 0 | 0 |
| Végső STOP / body settled | igen / igen | igen / igen |
| Teljes canonical replay | MATCH, 762 tick | MATCH, 779 tick |
| Behavior-eredmény | FAIL | FAIL |

Mindkét FAIL oka `INSUFFICIENT_PROGRESS` és `EXCESSIVE_STATIONARY_INTERVAL`.
Az alapfutás minden aktív tickjében locked person track volt. A takarásos futás
visszatért FOLLOW-ba. Ez észlelés/track/HOLD/SEARCH evidence, **nem** mozgás
közbeni fékút vagy jó követési minőség bizonyítása. A végső STOP a véges
szimulátor lezárásához tartozik.

Eredeti mérési források és összefoglalók:
[alap MCAP](../../tmp/fp_audit_20261209_baseline/run/capture.mcap),
[alap result](../../tmp/fp_audit_20261209_baseline/run/result.json),
[takarás MCAP](../../tmp/fp_audit_20261209_occluded_fixed/run/capture.mcap),
[takarás result](../../tmp/fp_audit_20261209_occluded_fixed/run/result.json).
A futások saját source/config snapshotot tartalmaznak. A korábbi
`tmp/fp_audit_20261209_occluded` próba replaye MATCH volt, de a reportmentés
elhasalt; nem minősül lezárt behavior-eredménynek.

## Motormentes élő evidence és szoftverellenőrzés

A meglévő production owneren, `AsyncRobotSDK.observe` útján hat másodperces
megfigyelés futott. Öt `qualified_presence` esemény érkezett, 95–170 ms mért
adatkorral. Ezek jelenlétbe lépési események, nem inference-frekvenciamérés.
A mintázott események confidence-e 0,457–0,543: egyik sem éri el az FP 0,60-as
acquisition küszöbét. Nem igazolt, hogy ekkor a kijelölt tesztember állt a képen;
ez nem stabil detektálási elfogadás vagy indok a küszöb lejjebb állítására.

A `DEGRADED` geometry okának külön, kompakt `ProcessVisionPort` vizsgálata
34 új eredményt rögzített 2,065 s alatt: `UNIT_CELL_MISSING`, 45,4–47,6 ms
inference, legfeljebb 109,3 ms adatkor. Ebben az ablakban nem volt személyjelzés.
A hiányzó szenzormetadata nem bizonyított kalibrációhiba. Nyers képet nem
mentettünk; motoros runtime nem indult. Az igények elengedése után a detektor leállt; a kamera
idle grace után OFF, nulla consumer, hiba nélkül.

[SDK összefoglaló](../../tmp/fp_audit_20261209_vision/summary.json),
[kompakt detector összefoglaló](../../tmp/fp_audit_20261209_vision/control_summary.json).
A vizsgálat nem mérte a LiDAR-ral társított élő személyrange-et vagy a robot
fizikai követését. Fizikai robotmozgás nem indult.

`./r test`: **24 passed**. Célzott új szimulátorteszt: **2 passed**;
kibővített kamera/FP egészségi és evidence-scenario: **1 passed**.
`./r test release`: **34 passed**. A gate/scenario manifest nem változott.

## Következő megvalósítás és elfogadási határ

Az upstream [Nav2 Jazzy dynamic following tutorial](https://docs.nav2.org/jazzy/tutorials/general_tutorials/navigation2_dynamic_point_following/navigation2_dynamic_point_following/)
`GoalUpdater`, folyamatos replanning és `KeepRunningUntilFailure/FollowPath`
útja használható ugyanazzal a planner/controllerrel, külön per-goal BT-ben.
A telepített 1.3.13 prefixben `follow_point.xml`, GoalUpdater és TruncatePath
node létezik. A [Following Server](https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/others/configuring_following_server/)
szintén karbantartott megoldás, de az aktuális prefixben nincs telepített
following server/library. A FollowObject üzenettípus jelenléte nem server.
Első választás a már telepített natív komponensek szűk adaptációja.

A személy foglalt costmap-cellájára tervezés a path-truncation előtt elbukhat;
a stand-off célképzést ugyanebben a személytestes szimulátorban kell ellenőrizni.
Egy FP epizód egy actiont és sessionhöz/trackhez kötött goal-update-et kapjon.
Detekciónkénti action-cancel/restart helyett a natív folyamatos követés legyen
az owner. Régi mérés újrapublikálása nem hosszabbíthat jogosultságot; az eredeti
személymérés lejárata a visszaérkező natív parancsot is korlátozza. Célvesztés,
közeli személy, STOP és módváltás a korábbi pozitív munkát visszavonja.

A következő mérés álló/távolodó/oldalazó/megálló személy, elvesztés és
akadály mellett igazolja a távolságtartást, parancsfolytonosságot és megállást.
Utána, az aktuális feladatra adott kifejezett mozgásengedéllyel következhet
rövid egyemberes padlós FP próba. RC és FP egyaránt elfogadott referencia legyen
a későbbi Motion Core refaktor előtt; a jelenlegi FP még nem az.
