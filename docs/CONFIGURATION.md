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

**Aktív repository-állapot, 2026-11-25:** globális LiDAR-backend `slam_toolbox`,
teljes `runtime.nav2_navigation`, planner-only `runtime.nav2_planner=null`,
`motor.pwm_backend=rp1`, `runtime_affinity.enabled=false`. A processzekre bontás
nem jelent CPU-izolációt; a konkrét maszkot a policy és a host környezete
adja. A konfiguráció módosítása nem frissíti egy már futó runtime snapshotját.

2026-11-29-i encoder-változás: kizárólag `X4_BOTH_EDGES`, **2652 X4 count /
kerékfordulat**, **0,0001611073155807535 m/count**. A `lepes_hossz_m` már ezt az
X4 egységet jelenti; a resolver nem osztja újra néggyel. Az encoder history
2048 él, a velocity-fit minimuma 16 count; a fizikai 40–160 ms ablak megmaradt.
Az X1-specifikus debounce/guard/iránymegerősítő policy megszűnt; X1 live módot
a resolver elutasít. Régi capture replayje a rögzített méter/countot őrzi.
Pico-motor-provider még nincs bekötve; az új [mérőfirmware és build](PICO2W_HAJTAS_INTEGRACIOS_TERV.md#22-első-megvalósítási-mérföldkő--x4-és-pico-alapok)
motor-output nélkül készült, a live motorút egyelőre a fenti RP1 baseline.

A 2026-11-30-i [bináris Pico mérőút](PICO2W_HAJTAS_INTEGRACIOS_TERV.md#23-bináris-pico-mérőút-és-szinkron-gray-monitor)
a feloldott encoder-konfiguráció SHA256-ját és picométer/count skáláját is
publikálja. A két counter mellé szinkron PIO Gray-monitor került. Ez továbbra
is motorletiltott firmware. A [teljes drive CONFIG](PICO2W_HAJTAS_INTEGRACIOS_TERV.md#235-atomi-teljes-config-és-natív-controlmodell--2026-11-30)
már natívan tesztelt, explicit `--drive-revision` mellett generálható a négy
görbével, PI-vel, hardverparaméterekkel és offline MCU-időpolicyval. Atomi
revision/CRC/hossz ACK tartozik hozzá. A motorletiltott USB/control-képbe már
be van kötve; a production provider még hátravan. A
[typed servo-output](PICO2W_HAJTAS_INTEGRACIOS_TERV.md#237-typed-servo-cél-eredeti-authority-és-teljes-v3-replay--2026-11-30)
egyelőre explicit offline composition-opció. A resolver nem fogad
`layers.servo_control` kapcsolót, a GPIO physical composition configja
elutasítja a servo módot. Új aktív configfájl vagy implicit backend-váltás nincs.

## Fizikai referencia

A forrás a Raspberry Pi/DRV8871 differenciális platformot, RPLIDAR C1-et,
BNO055-öt és Picamera2/IMX708 kamerát célozza. A kameramodell és GPIO/szenzorok
létezését a helyi config és a startup ellenőrzi; e dokumentáció nem hardverleltár
egy távoli hostról.

| Mennyiség | Aktív érték | Forrás |
| --- | --- | --- |
| Test hossza/szélessége, tengelyhez képesti X középpont | 0,36 / 0,36 / +0,08 m | `fizika.json` |
| Nyomtáv, LiDAR X offset | 0,3557 / −0,005 m | `fizika.json` |
| Tartós kerékminimum | 0,15 m/s | `speed_map.json` |
| L9 célminimum-tartalék | 0,19 m/s | `vezerles.json` |
| L12 minimum test-clearance | 0,10 m | `layers.lidar_safety` |

Ezek a jelenlegi kalibráció/config értékei, nem invariánsok és nem más robotra
átvihető ajánlások. A mission-, platform-, ingress- és kerékkorlátok metszete
határozza meg az engedélyezhető mozgást: [hangolási térkép](MOTION_TUNING.md).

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
