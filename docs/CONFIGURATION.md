# Konfiguráció, hardver és telepítési belépők

[Dokumentációs térkép](README.md) · [V3 runtime](V3_RUNTIME.md)

## A futó robot beállításának feloldása

A [ConfigResolver](../v3/config.py) startup előtt egyszer olvassa a négy robotfájlt,
szigorúan validál és immutable feloldott értékeket ad a komponenseknek. A
dataclass fixture-default nem production alapérték. Hardverindítás nélküli nézet:

```bash
python -m v3.control_cli config
```

| Fájl | Tartalom |
| --- | --- |
| [hardver.json](../conf/hardver.json) | GPIO/encoder polaritás, LiDAR soros kapcsolat, BNO055, kamera és detektor provider/kalibráció |
| [fizika.json](../conf/fizika.json) | Nyomtáv, encoder lépéshossz, testkörvonal, LiDAR extrinsic és IMU tengelyek |
| [speed_map.json](../conf/speed_map.json) | Négy kerék/irány PWM–sebesség görbe, tartós minimum |
| [vezerles.json](../conf/vezerles.json) | Behavior profil, rétegparaméterek, freshness, runtime/process budget, ingress, PWM és affinity |

A kamera intrinsic/mount a `hardver.json` `camera.geometry` mezőjében van.
A backup-fájlok nem vesznek részt a feloldásban.

**Aktív repository-állapot, 2026-12-03:** globális LiDAR-backend `slam_toolbox`,
teljes `runtime.nav2_navigation`, planner-only `runtime.nav2_planner=null`,
`motor.pwm_backend=pico2w`, `lidar_driver.provider=slamtec_sdk`,
`runtime_affinity.enabled=false`. A Pico motoros firmware-je feltöltve és
visszaellenőrizve, a motoros élő elfogadás még nyitott; aktuális evidence és
blokkolók a [terv 23.17. pontjában](PICO2W_HAJTAS_INTEGRACIOS_TERV.md).
A processzekre bontás
nem jelent CPU-izolációt; a konkrét maszkot a policy és a host környezete
adja. A konfiguráció módosítása nem frissíti egy már futó runtime snapshotját.

2026-11-29-i encoder-változás: kizárólag `X4_BOTH_EDGES`, **2652 X4 count /
kerékfordulat**, **0,0001611073155807535 m/count**. A `lepes_hossz_m` már ezt az
X4 egységet jelenti; a resolver nem osztja újra néggyel. Az encoder history
2048 él, a velocity-fit minimuma 16 count; a fizikai 40–160 ms ablak megmaradt.
Az X1-specifikus debounce/guard/iránymegerősítő policy megszűnt; X1 live módot
a resolver elutasít. Régi capture replayje a rögzített méter/countot őrzi.
Az aktív motorút a Pico-provider. A korábbi RP1 speed map változatlan
kiinduló kalibráció; az új PWM-en még nem fizikai kalibráció. A Pico-provider
kiválasztása az alábbi explicit konfigurációt igényli.

A 2026-11-30-i [bináris Pico mérőút](PICO2W_HAJTAS_INTEGRACIOS_TERV.md#23-bináris-pico-mérőút-és-szinkron-gray-monitor)
a feloldott encoder-konfiguráció SHA256-ját és picométer/count skáláját is
publikálja. A két counter mellé szinkron PIO Gray-monitor került. Ez továbbra
is motorletiltott firmware. A [teljes drive CONFIG](PICO2W_HAJTAS_INTEGRACIOS_TERV.md#235-atomi-teljes-config-és-natív-controlmodell--2026-11-30)
már natívan tesztelt, explicit `--drive-revision` mellett generálható a négy
görbével, PI-vel, hardverparaméterekkel és offline MCU-időpolicyval. Atomi
revision/CRC/hossz ACK tartozik hozzá. A
[P3-integráció](PICO2W_HAJTAS_INTEGRACIOS_TERV.md#238-p3-szoftveres-integráció-typed-mcu-feedback-és-egyetlen-usb-owner--2026-11-30)
a production compositionben is együtt választja a typed encoderforrást és
servo-kimenetet; a motorletiltott próbakép mellett külön motoros build-target van.
A firmware lefordítása és a config feloldása offline művelet; ezek nem jelentenek
fizikai elfogadást vagy eszközindítási engedélyt.

## Explicit Pico-provider

A [resolver](../v3/config.py) a négy canonical fájlból építi a
[PicoDriveConfig](../v3/pico_config.py) értéket. A választás összetartozó:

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

A bounded és resident composition ugyanazt a `PicoDriveProcess` objektumot kéri
encoderforrásként és final writerként. Nincs második USB- vagy GPIO-owner.
Boot/config/arm-epoch egyezés és friss, lezárt feedback nélkül nincs ARM/GOAL.
A konfigurációban megadott eszközazonosítókat fizikai ellenőrzés nélkül nem
helyettesítjük kitalált névvel. A 2026-12-03-i átálláskor a ténylegesen
enumerált `R2B4 Pico Drive`, board-ID `292e685cd76c649a` került a configba,
GP0–3 encoder- és GP4–7 motorpin-párral; CONFIG revision 2. RP1 fallback nincs.

A feltöltött firmware támogatja a kizárólag tiltott hajtásnál engedett
szoftveres BOOTSEL-t. A [frissítőeszköz](../tools/pico_drive_update.py)
STOP-bizonyíték, exact board identity és kizárólagos hardware guard mellett
automatikusan feltölt, verify-ol és újraindít; ARM/GOAL/CLEAR nincs benne.
Használat és élő eredmény a [terv 23.18. pontjában](PICO2W_HAJTAS_INTEGRACIOS_TERV.md#2318-tiltott-hajtás-melletti-szoftveres-bootsel-és-automatikus-feltöltés--2026-12-03).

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

A pinnelt SDK C1 Standard időbélyege hostbecslés; a USB-késés igazolt felső
korlátja ismeretlen. Az új driver ezt `measurement_timing_valid=false`
állapottal adja tovább: raw capture készülhet, pozitív safety authority,
matcher-, SLAM- vagy map-evidence nem. Az idő/fedettség P5 kapuja nyitott.

A közös local/ROS SE(2) deskew eredeti, minősített pontmérési időt és azonos
generációjú, megfelelő minőségű lokális odometriát kér. Az opcionális
`lidar_runtime.maximum_deskew_uncertainty_ns` nemnegatív egész ns-tolerancia;
hiányában a resolver **0**-t választ. A mérési uncertainty nem haladhatja meg,
és a teljes, uncertaintyvel bővített scanhez pózfedettség kell. Ez a geometriai
elfogadás korlátja, nem a driver időadatainak minősítése: `None` vagy
receipt-idő továbbra sem lesz minősített sugáridő. A jelenlegi C1 SDK-út ezzel
sem kap automatikusan SLAM- vagy mozgásengedélyt.

A BNO055 opcionális `imu.maximum_sample_latency_ns` értéke minősített felső
korlát a burst kezdetekor elérhető gyro- és fused-heading adat teljes korára,
a belső feldolgozási késéssel együtt. Hiányában `None`: a driver rögzíti a
burst tényleges kezdetét/végét, de `sample_time_qualified=false`. A névleges
100 Hz-es kimenetből nem származtat késéskorlátot. Explicit korlátnál a fizikai
intervallum `[read_start − latency, read_end]`, és a freshness az alsó határból
számítandó; a health-register olvasás nem tolja előre a felső határt.

Az opcionális `layers.estimation.maximum_wheel_imu_skew_ns` nemnegatív egész,
legfeljebb az L3 freshness-budgetje; alapértéke **0**. Közös kerék–gyro
heurisztikához a teljes minősített IMU-intervallumnak mindkét eredeti GPIO
velocity-ablakba kell férnie, ezzel az explicit toleranciával. Ismeretlen
IMU-idő, hiányos kerékablak vagy a történeti MCU-ablakidők még hiányzó hostoldali
korlátja esetén nincs új joint keresztellenőrzés/ZUPT/bias/hold. A kumulatív
count-odometria és az önálló heading/rate ettől nem vész el. A két új érték
nincs beállítva az aktív négy configfájlban; fizikai minősítés továbbra is kell.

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
- RP1 overlay/pinmux: [sebesség és PWM](SPEED_PATH_AND_RP1_PWM.md).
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
