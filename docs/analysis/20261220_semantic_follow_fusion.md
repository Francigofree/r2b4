# Szemantikus memória és Follow Person — 2026-12-20

Állapot: fejlesztés és fizikai visszamérés folyamatban. A korábbi néhány
centiméteres elmozdulások nem elfogadott követési eredmények. A skill időtartamának
lejárta, a replay MATCH és a fizikai követés minősége külön állítás.

## Külső komponensek: implementáció alapján hozott döntés

A vizsgált források a `tmp/external-components-20261220/` alatt is megvannak.
Célhardver: RPi5/aarch64, natív Python 3.11, RoboStack ROS2 Jazzy/Python 3.12,
monokuláris IMX708 wide NoIR és C1 2D LiDAR. A SLAM Toolbox marad a geometria
ownere; a szemantikus memória nem kerül a motorengedélyezés függőségei közé.

| Komponens, rögzített upstream | Tényleges implementáció, illeszkedés | Költség, kiválthatóság és döntés |
| --- | --- | --- |
| [Canopy `065f458`](https://github.com/Adyansh04/canopy/tree/065f45847d1c30515aecf3b0b37b27a4730a8cf3), 2026-12-19, BSD-3-Clause | Lyrical/Ubuntu 26.04, C++20. `camera_lift.cpp`: RGBD+maszk → 3D; külső Detection3D is támogatható. Voxel-/objektumfúzió, helyiségszegmentálás OccupancyGridből, jelenetgráf és tartós mentés. A GPU-s frontend opcionális. | Értékes teljes szemantikus owner lehetne, de Jazzy-port és valódi 3D bemenet/adaptáció kellene; a jelenlegi monokuláris kamera+2D scan nem pótolható kitalált mélységgel. Az ARM64/Jazzy és RPi5 futási költség nem igazolt. Mély, kockázatos ownercsere a jelenlegi hiba javításához. **Most nincs integráció.** |
| [scan_detection_fusion `0d7de31`](https://github.com/HexboxRC/scan_detection_fusion/tree/0d7de316f49db2ee76e43866b3f07f1aba51444b), 2026-09-06, Apache-2.0 | Jazzy-kiadás, NumPy-fuser. `lidar_camera_fuser.py`: szögablak, parallaxiskorrekció, egyetlen kvantilis/medián range; osztály és kerekített 0,75 m-es helybin szerinti EMA-regiszter, receipt-time. | Könnyű geometriai komponens, de nem ad személyazonosságot, eredeti mérési időhöz kötött admissiont vagy több radiális felület közötti folytonos társítást. Cseréje az aktív út garanciáiból venne el. **Nem váltotta ki a fúziót.** |
| [Stone Soup `b91d00e`](https://github.com/dstl/Stone-Soup/tree/b91d00e8518c27ee8daf6fc7607864e2b6d44e3a), 2026-12-14, MIT | Python ≥3.11, eredeti datetime-alapú Kalman-prediktor, CV mozgásmodell, globális Hungarian-asszociáció. Érett, aktív projekt. NumPy/SciPy mellett matplotlib, plotly, rtree és további csomagok. | Elvileg alkalmas a saját állapotbecslés/asszociáció kiváltására; a jelenlegi képi owner már OpenCV Kalman+SciPy Hungarian alapú. A címke-, geometriai és előfeldolgozási hibát nem oldja meg. ARM64 deploymentet és teljes RPi5-terhelést nem benchmarkoltunk. **Most nincs új framework-függőség.** |
| [ROS2 Leg Detector `b4be35a`](https://github.com/mowito/ros2_leg_detector/tree/b4be35a2f540c0e72cb8718e99fd9a23dc31f501), 2021-01-15 | Foxy, CMake-ben OpenCV 3.4.12; RF-klaszterező, 0,33°-os lézeradatokra tanított modell. Kezdeti személyhez 0,5 m elmozdulást vár. Alapból latest TF, `publish_occluded=true`. A package licencmezője TODO. | Önálló LiDAR-észlelés később hasznos lehet; Jazzy-port, C1-felbontás/mérési sík és tanított modell validációja kell. Új detektor saját megfigyeléseket adhatna a meglévő ownernek, de a csomag trackerének és lokális térképének párhuzamos futtatása megkettőzné a felelősséget. **Most nincs integráció.** |

A négy keretrendszerhez nem készült párhuzamos próbaimplementáció. A döntés
forrás- és bemenetkompatibilitáson alapul; becsült kis számításigény nem
RPi5-benchmark. Az együttműködés helye továbbra is: detektorok → egyetlen
objektumazonosság/range-owner → Following, illetve passzív szemantikus memória.

## Feltárt hibák és elvégzett fejlesztések

- A kizárólag vízszintes ROI több, egymást takaró osztályhoz is hozzárendelhette
  ugyanazt a LiDAR-támaszt. Az aktív út teljes kalibrált box-látókúpot használ,
  a felhasználó által megadott kb. 26 cm-es lézersíkkal és 19 cm-es kamerával.
  A bizonytalan közös pontok elmaradnak, az egyértelmű saját támaszok megmaradnak.
  Egy pont legfeljebb egy objektum range-ét frissíti. A range- és képazonosság
  külön életciklusú marad.
- A modell szótárának bevezetése után a `dining table` címkéből szóközös
  `ObstacleTrack.track_id` keletkezett. Az első fizikai capture konkrét
  `ContractValidationError` kivétellel bizonyította ezt. A technikai ID most
  tokenizált; az emberi címke megmarad. A javítás regressziós tesztet kapott.
- A Lite0 személy/szék osztályozása és detekciós folytonossága a helyszínen
  elégtelen volt. Egyetlen aktív detektor maradt, hivatalos CPU-kvantált
  EfficientDet-Lite1 súlyokkal, ugyanazzal a LiteRT-backenddel. A telepítő a
  súlyokat és a 90 osztályú szótárat külön hash-sel ellenőrzi, további ML-csomag
  nélkül. Nem történt chair→person átnevezés vagy másik személyre átkötés.
- A választott [Coral referencia](https://github.com/google-coral/pycoral/blob/master/pycoral/adapters/common.py)
  képaránytartó, top-left, jobb/alsó nullakitöltéses bemenetet használ. A korábbi
  négyzetre nyújtás kivezetve. A modell boxai visszavetülnek az eredeti képre,
  kitöltésből önmagában nem keletkezik objektum. Két tárolt robotképen végzett
  kontrollált összevetés: az egyik fő személy-score 0,719→0,719, a másik képen
  a jobb oldali személyé 0,543→0,664. Ez képi bizonyíték, nem recall-mérés.
- A felhasználó processzorterhelési kérése szerint az aktív kamera és az
  alapértelmezés 5 Hz. Az új képek hajtják a rectificationt és inference-t;
  nincs külön gyorsabb feldolgozó hurok. A szimulátor ugyanazt a kamera-configot
  fogyasztja a korábbi rögzített 10 Hz helyett.
- A kötött személyhez legfeljebb 2 s-os, nulla sebességű becslés tartja az utolsó
  mért pozíciót. Nem sebesség-extrapoláció. A mérés 500 ms után PREDICTED,
  lejáratkor DEGRADED; új kötés predikcióból tiltott. A lejárat a kép/scan közül
  a korábbi eredeti időhöz kötött. A natív PoseFilter csak új eredeti mérésre
  korrigál, a 20 Hz-es vezérlés ismételt hívásaira nem. A friss safety-scan,
  odometria, heartbeat, command TTL és canonical motorengedély továbbra is kell.
- A meglévő `PublicWorldModel`/`SpatialService` bővült valódi, generikus
  objektumpozíciók tartós memóriájával, forrás- és frame/epoch-kötéssel.
  A host a már elkészült Following snapshot passzív fogyasztója; nincs új
  kamera-demand vagy párhuzamos világmodell. Új `objects.state` olvasat a
  meglévő shared ownerből. Kvalifikált mentett SLAM-térkép és azonos odometriai
  epoch esetén globális térképi pozíció, egyébként sessionhöz kötött odom-adat.
  Személymemória/névadás csak legfeljebb 350 ms-os valódi mérést fogad; a hosszabb
  becslési horizon nem hosszabbítja a szemantikus frissességet.

## Bizonyíték és validáció

A részletes, helyi artifactok a `tmp/semantic-follow-20261220/` alatt vannak.
Az eredeti MCAP-ok változatlan mérési források.

| Vizsgálat | Eredmény, határ |
| --- | --- |
| `v3_20261220_193822_5581_capture.mcap` | Követés FAIL; kb. 0,026 m út, whitespace-ID kivétel. Core-replay 204 minta MATCH; stateless fúzió 8/8 MATCH. |
| `v3_20261220_194245_6504_capture.mcap` | ID-kivétel nélkül is FAIL; kb. 0,046 m út, 9/90 target, kötött identitás lejárt. Stateless fúzió 80/80 MATCH. |
| Natív 5 Hz kamera-próba, 30 új frame | 5,0004 Hz; eredménykor medián 122,6 ms, maximum 197,9 ms; inference medián 103,1 ms, maximum 163,0 ms. Ez időzítési scope, nem követési minőség. |
| `sim-5hz-occluded/run/result.json` | ROS/Pico virtuális integráció PASS, 1 s takarás, 1,381 m út, 0 ütközés, végső STOP; core-replay 80/80 MATCH. Ideális képi irányokat használ, fizikai detektort nem igazol. |
| `v3_20261220_200706_11678_capture.mcap` | 5 Hz/Lite1, nyújtott előfeldolgozással: FAIL, 0 target, 0 m út; 145/145 acquiring. Stateless fúzió 124/124 MATCH. Skill helyesen `REQUESTED_EXECUTION_UNPROVEN` hibával zárult. |
| Célzott szoftvertesztek | Range/identitás, predikció, eredeti idő, ownerátadás és tartós objektummemória: 67 PASS. Képarányjavítás után érintett packok: 51 PASS. |
| Kötelező kapuk | `./r test`: 24 PASS; `./r test release`: 34 PASS. A natív Following overlay a rögzített Jazzy upstreamből újraépült. |

A fúzió új passzív, zárt bemeneti mintája az eredeti képi detekciót, scanpontokat,
két mérési pózt, configot és várt jelölteket tárolja. A `tools.replay_object_fusion`
csak ezt a stateless geometriát és ponttulajdont számolja újra. Nem bizonyít
képi asszociációt, range-előéletet, natív ROS-szabályozást vagy kihagyott frame-eket.
Az eredetileg szigorú float-összevetés a 3.11/3.12 összegzésben 5e-16 eltérést
jelzett; a geometriai összevetés most 1e-12 toleranciájú, a ponttulajdon pontos.

## Megmaradt korlátok

A teljes autonóm szemantikus térkép még nincs igazolva. A meglévő tanított
helyek/helyiségek mentett SLAM-térképhez kötve tartósak; automatikus helyiség-
szegmentálás és konyha/nappali szemantikus osztályozás nem készült. A generikus
objektumok track-ID-ja sessionhöz kötött, újraindítás utáni fizikai újraazonosítás
nincs. Eltűnés, áthelyezés és állandó/mozgó jelleg nem következik egyszerű
hiányzó detekcióból; ezekhez további megfigyelési bizonyíték kell. A tárolt
lokális odom-pozíció új lokalizáció után önmagában nem navigálható globális hely.

Az ülő személy lábmagasságú LiDAR-támasza székláb is lehet; boxba esés nem
független ground truth. A 26 cm közelítő fizikai adat. A 2 s-os pozíciótartás
rövid osztályozási rést hidalhat át, hosszú takarást vagy gyors irányváltást nem
old meg. A természetes, egyenletes fizikai követőmozgás elfogadása még nyitott.
