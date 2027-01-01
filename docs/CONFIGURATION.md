# Konfiguráció, hardver és telepítési belépők

[Dokumentációs térkép](README.md) · [V3 runtime](V3_RUNTIME.md)

## A futó robot beállításának feloldása

A [ConfigResolver](../r2b4_orchestration/config.py) startup előtt egyszer olvassa a négy robotfájlt,
szigorúan validál és immutable feloldott értékeket ad a komponenseknek. A
dataclass fixture-default nem production alapérték. Hardverindítás nélküli nézet:

```bash
python -m v3.control_cli config
```

| Fájl | Tartalom |
| --- | --- |
| [hardver.json](../conf/hardver.json) | Pico identity/pinek, encoder polaritás, LiDAR soros kapcsolat, BNO055, kamera/detektor |
| [fizika.json](../conf/fizika.json) | Nyomtáv, encoder lépéshossz, testkörvonal, LiDAR extrinsic és IMU tengelyek |
| [speed_map.json](../conf/speed_map.json) | Négy kerék/irány PWM–sebesség görbe, tartós minimum |
| [vezerles.json](../conf/vezerles.json) | Behavior profil, rétegparaméterek, freshness, runtime/process budget, ingress, PWM és affinity |

A konfigurációs típusok a végrehajtó algoritmusok importja nélkül tölthetők be;
a perifériaproducer, a SLAM/EKF és a Motion Core cold konfigurációs útja
V3-importtiltással tesztelt. A korábbi `v3.config` ugyanennek a resolvernek
átmeneti importútja, külön parser nélkül.

A kamera intrinsic/mount a `hardver.json` `camera.geometry` mezőjében van.
A mount 2027-01-01-i humán becslése alapján a kamera névleges magassága
0,21 m, felfelé néző dőlése +10°; az x/y offset változatlan.
Ez közelítő extrinsic adat, nem geometriai kalibráció. A pozitív pitch a
meglévő transzformációban horizont fölé néző optikai tengelyt jelent.
A backup-fájlok nem vesznek részt a feloldásban.

**Aktív repository-állapot, 2026-12-18:** globális LiDAR-backend `slam_toolbox`,
teljes `runtime.nav2_navigation`, planner-only `runtime.nav2_planner=null`,
`drive.provider=motor.pwm_backend=pico2w`, `lidar_driver.provider=slamtec_sdk`,
`layers.estimation.local_provider=robot_localization`, `runtime_affinity.enabled=false`.
Ez source/config, nem friss firmware/readiness ellenőrzés. A korábbi fizikai
elfogadás és encoder-integritási hiányok a [megőrzött állapotban](DECENTRALIZACIO.md)
szerepelnek; nem automatikus [GOLDEN](AGENTIKUS_KEPESSEGEK.md) előfeltételek.
A processzekre bontás nem CPU-izoláció. Configmódosítás nem frissíti a futó snapshotot.

A [GOLDEN célállapot](AGENTIKUS_KEPESSEGEK.md) automatikus HYPERACTIVE indulást
kér; a meglévő wake systemd unit csak a voice service belépője. Telepített/enabled
bootlánc és autonóm főskill ebből nem következik. Mozgó autostart deploy/enable/reboot
fizikai engedélyhez kötött. PASSIVE/ACTIVE/CUSTOM profil és IMU Picóra költöztetése
nem része a fejlesztésnek. Az IMU meglévő fúziós adatai hostoldalon maradnak.

Az encoder kizárólag `X4_BOTH_EDGES`, **2652 X4 count /
kerékfordulat**. A feloldott lépéshosszt a `fizika.json` és az oldalankénti
korrekció adja. A `lepes_hossz_m` már ezt az
X4 egységet jelenti; a resolver nem osztja újra néggyel. X1 live módot elutasít;
régi replay a rögzített skálát őrzi. A Pico PIO counter és Gray-monitor adja a
count/integrity evidence-et. A korábbi RP1 speed map kiinduló kalibráció,
nem a Pico PWM teljes fizikai tartományának elfogadása.

## Explicit Pico-provider

A [resolver](../r2b4_orchestration/config.py) a négy canonical fájlból építi a
[PicoDriveConfig](../r2b4_hardware/pico_config.py) értéket. A választás összetartozó:

- `hardver.json`: `drive={"provider":"pico2w","port":"/dev/serial/by-id/…","board_id_hex":"…"}`.
  A port egyetlen tényleges stabil eszköznév, a board ID 16 kisbetűs hex karakter.
  Az encoder GPIO-k GP0/1 és GP2/3, a motorbemenetek GP4/5 és GP6/7.
- `vezerles.json`: `motor.pwm_backend="pico2w"`, továbbá `drive.provider="pico2w"`,
  teljes typed `drive.timing` ([PicoTiming](../v3/adapters/pico_drive_config.py)),
  `config_revision`, `maximum_feedback_age_ns`, `ready_timeout_s`,
  `stop_timeout_s`, `poll_interval_s`. A timing, PI és kalibráció a generált
  firmware-CONFIG-ban ugyanebből a feloldott konfigurációból származik.
- A resolver ebből származtatja az MCU-feedbacket kötelezővé tevő L11 servo módot.
  Önálló `layers.servo_control` kapcsoló nincs. Féloldalas provider-választás,
  téves pin vagy a GPIO-writer és servo párosítása startup előtt hibát ad.

A bounded és resident hajtás-composition ugyanazt a `PicoDriveProcess` objektumot kéri
encoderforrásként és final writerként. Nincs második USB- vagy GPIO-owner.
Boot/config/arm-epoch egyezés és friss, lezárt feedback nélkül nincs ARM/GOAL.
A konfigurációban megadott eszközazonosítókat fizikai ellenőrzés nélkül nem
helyettesítjük kitalált névvel. Az aktív `R2B4 Pico Drive` board-ID
`292e685cd76c649a`, GP0–3 encoder és GP4–7 motor; CONFIG revision **3**.
Konfigurált szervóperiódus **1 ms**, maximum lease és feedbackkor **100 ms**.
RP1 fallback nincs. A [DRC1 generátor](../v3/adapters/pico_drive_config.py) a négy
görbét, PI-t, hardver- és időparamétereket atomi revision/CRC/hossz ACK-val adja át.
Offline build/configgenerálás nem indít eszközt és nem fizikai elfogadás.

A feltöltött firmware támogatja a kizárólag tiltott hajtásnál engedett
szoftveres BOOTSEL-t. A [frissítőeszköz](../tools/pico_drive_update.py)
STOP-bizonyíték, exact board identity és kizárólagos hardware guard mellett
automatikusan feltölt, verify-ol és újraindít; ARM/GOAL/CLEAR nincs benne.
Korábbi build/frissítési evidence a [történeti Pico-jelentésben](analysis/20261206_pico2w_integration_history.md).

## Aktív ROS lokális EKF

A `layers.estimation.local_provider=robot_localization` a canonical resident
native producert igényli. A [source](../r2b4_hardware/robot_localization.py)
közvetlenül a producer mérési ciklusából küld bounded kerék/IMU-adatot a külön ROS bridge-nek;
a Nav2-prefixből indított, **3.8.3** verzióra ellenőrzött `ekf_node` adja a becslést.
A [robot_localization.yaml](../conf/robot_localization.yaml) külön ROS-paraméterfájl:
2D, névleges 50 Hz, kerék-vx és vy=0 kényszer, gyro-wz; nincs control input vagy TF.
L3 a lezárt eredményt validálja és a map–odom viszonyt kezeli; natív lokális EKF
ezen az úton nem fut. Nincs automatikus fallback/restart. Odom/TF és telepítési pin:
[ROS-leltár](ROS2_COMPONENTS.md). Replay a rögzített snapshotot használja ROS nélkül.

## Explicit SLAMTEC LiDAR-provider

A [LiDAR-driver](../v3/adapters/slamtec_lidar.py) az SDK
[rögzített forrását és egyetlen szűk adaptációját](../native/rplidar_sdk/UPSTREAM)
használja. Offline build és helyi telepítés, már letöltött SDK-fából:

```bash
cmake -S native/rplidar_sdk -B tmp/EGYEDI_LIDAR_BUILD \
  -DSLAMTEC_SDK_DIR=/abs/rplidar_sdk-99478e5fb90de3b4a6db0080acacd373f8b36869 \
  -DCMAKE_BUILD_TYPE=Release
cmake --build tmp/EGYEDI_LIDAR_BUILD -j2
cmake --install tmp/EGYEDI_LIDAR_BUILD --prefix "$PWD/runtime/deps/slamtec"
```

A CMake ellenőrzi a forrás- és adaptációs hasheket; nincs automatikus letöltés.
A kiválasztás a `vezerles.json` `lidar_driver` részében
`provider="slamtec_sdk"`, `sdk_library_path="runtime/deps/slamtec/libr2b4_slamtec.so"`,
`scan_mode="Standard"`; a relatív library path a projekt gyökeréhez képest értendő.
A `hardver.json` `lidar.port` egy tényleges `/dev/serial/by-id/…` név,
`baudrate=460800`. Hibánál nincs driver- vagy eszközkereső fallback.
A régi konfiguráció explicit providermezők nélkül `python_standard` értéket
jelent; ehhez az SDK-library path `null`. Az aktív config 2026-12-03-tól
az SDK-provider és a tényleges CP2102N by-id port explicit kiválasztását őrzi.

A pinnelt SDK C1 Standard időbélyege `SDK_HOST_ESTIMATE`. Az aktív
`lidar_driver.sdk_timestamp_uncertainty_ns=20000000` üzemi mérnöki ráhagyás:
az SDK első mintájából és névleges periódusából becsült sugáridő safety/SLAM
úton használható, freshness/fedettség mellett. `physical_time_qualified=false`;
a 20 ms nem mért fizikai hibahatár. Hiányzó ráhagyásnál nincs pozitív authority.

A közös local/ROS SE(2) deskew elfogadott pontidőt és azonos
generációjú, megfelelő minőségű lokális odometriát kér. Az opcionális
`lidar_runtime.maximum_deskew_uncertainty_ns` nemnegatív egész ns-tolerancia;
hiányában a resolver **0**-t választ, aktívan **20000000**. Az uncertainty nem haladhatja meg,
és a teljes, uncertaintyvel bővített scanhez pózfedettség kell. A tolerancia
nem fizikai időminősítés; receipt vagy hiányzó idő nem lesz tőle sugáridő.

A BNO055 opcionális `imu.maximum_sample_latency_ns` értéke minősített felső
korlát a burst kezdetekor elérhető gyro- és fused-heading adat teljes korára,
a belső feldolgozási késéssel együtt. Hiányában `None`: a driver rögzíti a
burst tényleges kezdetét/végét, de `sample_time_qualified=false`. A névleges
100 Hz-es kimenetből nem származtat késéskorlátot. Explicit korlátnál a fizikai
intervallum `[read_start − latency, read_end]`, és a freshness az alsó határból
számítandó; a health-register olvasás nem tolja előre a felső határt.

Az opcionális `layers.estimation.maximum_wheel_imu_skew_ns` a natív EKF
közös kerék–gyro heurisztikáinak toleranciája, alapértéke **0**, legfeljebb az
L3 freshness-budgetje. Teljes minősített IMU-intervallum és kerékablakok nélkül
nincs joint keresztellenőrzés/ZUPT/bias/hold. E policy nem az aktív ROS EKF-é;
az saját YAML-t és eredeti kerék/IMU-forrásidőket használ. Az IMU-latenciakorlát
és a skew nincs explicit beállítva; fizikai időminősítést nem állítunk.

## Fizikai referencia

A forrás a Raspberry Pi/DRV8871 differenciális platformot, RPLIDAR C1-et,
BNO055-öt és Picamera2/IMX708 kamerát célozza. A kameramodell és GPIO/szenzorok
létezését a helyi config és a startup ellenőrzi; e dokumentáció nem hardverleltár
egy távoli hostról.

| Mennyiség | Aktív érték | Forrás |
| --- | --- | --- |
| Test hossza/szélessége, tengelyhez képesti X középpont | 0,36 / 0,36 / +0,08 m | `fizika.json` |
| Nyomtáv, LiDAR X offset | 0,3557 / −0,005 m | `fizika.json` |
| Operatív kerékminimum | 0 m/s — letiltott alsó korlát | `speed_map.json` |
| L9 célminimum-tartalék / L6 planner minimum | 0 / 0 m/s | `vezerles.json` |
| L12 minimum test-clearance | 0,10 m | `layers.lidar_safety` |

Ezek a jelenlegi kalibráció/config értékei, nem invariánsok és nem más robotra
átvihető ajánlások. A mission-, platform-, ingress- és kerékkorlátok metszete
határozza meg az engedélyezhető mozgást: [hangolási térkép](MOTION_TUNING.md).

A nulla minimum nem új kalibráció: a négy görbe első tárolt pontja továbbra is
0,08 m/s. Ez alatt a meglévő maintenance-PWM horgonyból történő extrapoláció
érvényesül; a nulla cél külön letiltott kimeneti út. Az integrált Pico DRC1
konfigurációjának revíziója **3**, és ugyanazt a nulla operatív minimumot kapja.
A 0,13–0,15 m/s encoder-megbízhatósági sáv külön minőségi policy; nem
mozgásengedélyezési alsó korlát. A Pico eredeti count/window, velocity-valid
és uncertainty mezői megmaradnak, a GPIO-fit policy nem helyettesíti őket.

## Függőségek és telepítés

- Natív Python-csomagok: [requirements.txt](../requirements.txt). A Picamera2,
  kernel/PWM, I2C és eszközjogosultságok hostfüggők; a requirements önmagában nem
  készít működő robotot.
- Külön ROS 2 Jazzy/RoboStack prefixek és C++ overlayek:
  [ROS-komponensek és reprodukció](ROS2_COMPONENTS.md). Nem szükséges ROS-t importálni
  a control interpreterbe.
- Launcher/completion és voice user-service telepítés: `./r install`,
  [host_cli](../v3/host_cli.py), [systemd unit](../deploy/systemd/r2b4-wake.service).
  A telepítés nem kapcsolja be automatikusan a voice wake-et.
- Alternatív RP1-provider overlay/pinmux: [sebesség és PWM](SPEED_PATH_AND_RP1_PWM.md).
- A [requirements-interop.txt](../requirements-interop.txt) független MCAP-olvasója
  tesztfüggőség, nem robot-runtime telepítési igény.

LLM/STT/TTS modell- és credential-választás külön hostoldali kérdés:
[perception/voice](PERCEPTION_AND_VOICE.md). A
[wake.env.example](../deploy/systemd/wake.env.example) csak példa; titkos helyi
fájl és OAuth-cache nem dokumentációs forrás. A tényleges credentialértékeket
nem kell dokumentációba másolni.

## Állományok helye

`conf/` a bemenet, `deploy/` a reprodukálható telepítési/build forrás.
`runtime/` socketeket, státuszt, memóriát, helyi providerállapotot,
függőségprefixeket és capture-öket is tartalmazhat; a jelenlétük nem friss readiness.
`pic/` és `video/` médiaartifactok, `tmp/` egyedi fejlesztői output.
A repo backupjai és korábbi logjai nem aktív konfigurációk.
