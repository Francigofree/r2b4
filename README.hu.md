# R2B4

Az R2B4 Raspberry Pi alapú, differenciális hajtású kutatórobot. A natív V3
vezérléshez ROS 2 térképezés/navigáció, helyi kognitív végrehajtó (LCE), Python
skillek és opcionális nyelvi/képi modellkapcsolat tartozik.

[English overview](README.md) · [Dokumentációs térkép](docs/README.md)

Működő kutatási rendszer; a felügyelet nélküli megbízható autonómia nincs általánosan
igazolva. A forrás és az aktív konfiguráció a bekötést írja le, a teszt, replay és
a dátumozott fizikai mérés eltérő, korlátozott bizonyíték. A dokumentáció ellenőrzésének
időpontja: **2026-11-25**.

## Áttekintés

| Terület | Jelenlegi megvalósítás | Részletek |
| --- | --- | --- |
| Fizikai vezérlés | Lezárt inputú L0–L12, névleges 50 Hz, egyetlen végső motor/safety út; encoder-, BNO055- és RPLIDAR-processz; RP1 PWM | [V3 runtime](docs/V3_RUNTIME.md) |
| Térképezés/navigáció | Izolált ROS 2 Jazzy SLAM Toolbox és Nav2; jelenleg SmacPlanner2D + WheelAwareMPPIController; Room Cruise frontier és ismerttér-lefedettségi célokkal | [ROS-komponensek](docs/ROS2_COMPONENTS.md) |
| Helyi kogníció | PublicRobotRuntime, BrainCore célok/feladatgráfok, behaviorök, szemantikus/térbeli memória, felügyelt Python-workerek | [LCE és agent](docs/PUBLIC_ROBOT_SYSTEM.md) |
| Skill/SDK | Mentett Python-modulok, közös async SDK, observer/media sessionök, motormentes tanulási próbák | [SDK](docs/ROBOT_SDK_AND_SKILLS.md), [skillkönyvtár](robot_skills/README.md) |
| Észlelés/interakció | Független, igényvezérelt kamera/detektor-owner, média, voice és opcionális modellprovider/ER2 | [Perception és voice](docs/PERCEPTION_AND_VOICE.md) |
| Fejlesztési evidence | MCAP, explicit EVI compiler, DIAG, natív replay, virtuális szenzoros ROS-szimulátor és célzott tesztkapuk | [Toolok](docs/TOOLS.md), [tesztek](docs/PYTEST_POLICY.md) |

Az ember, agent és skill a közös RobotInterface/canonical CommandGateway útján
kérhet V3 műveletet. A ROS navigáció időbélyegzett guidance-ot ad; a végső
motorengedély L12-é. Az authority részleteit a [rétegcontract](STRUKTURALIS_RETEGEK_V3.md)
és az [async contract](ASZINKRON_RUNTIME_CONTRACT_V3.md) tartalmazza.

## Belépés

Már konfigurált hoston a forrásból követett parancskatalógussal érdemes kezdeni:

```bash
./r help
./r commands --json
./r test
```

A klónozás nem telepíti a ROS-környezeteket, kameracsomagokat, modelleket,
hardverbeállításokat vagy credentialöket. Üzemeltetés előtt:
[konfiguráció/telepítés](docs/CONFIGURATION.md), [launcher](docs/R_LAUNCHER.md).
Fizikai mozgáshoz az aktuális feladatra adott kifejezett engedély és a canonical
safety út szükséges.

A [dokumentációs térkép](docs/README.md) külön kezeli a jelenlegi működést,
meglévő contractokat, bizonyítási korlátokat és történeti jelentéseket.
Az [AGENTS.md](AGENTS.md) rövid fejlesztői belépő; runtime-adat, capture és backup
nem aktuális rendszerleírás.
