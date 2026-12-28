# R2B4

Az R2B4 egy általános célú, kognitív autonóm mobilrobot és kísérleti robotikai kutatási platform. Egyesíti az autonóm navigációt, a multimodális környezetérzékelést, a tartós térbeli és szemantikus memóriát, az ember–robot interakciót és a helyi kognitív döntéshozatalt.

A projekt célja egy agentikus mobilrobot létrehozása, amely képes önálló tevékenységválasztásra, proaktív viselkedésre, adaptív feladattervezésre és saját működésének felügyeletére.

A rendszer a kognitív robotika, az autonóm mobilrobotika és az Embodied AI metszetében helyezkedik el.

[English overview](README.md) · [Dokumentációs térkép](docs/README.md) ·
[HOME roadmap és új session-belépő](docs/HOME_KEPESSEGEK.md)

**2026-12-28-tól a következő fejlesztési irány a HOME / `home_life`.**
A [GOLDEN / HYPERACTIVE LIFE funkcionálisan lezárt, humán elfogadású alap](docs/AGENTIKUS_KEPESSEGEK.md):
helyi autonómia, környezetfigyelés, feladattervezés és kommunikáció működő integrációja.
A korábbi teljes K01–K15 mérési verdict NOT PROVEN marad. A HOME konkrét otthoni
feladatokat valósít meg a meglévő Brain, World, TaskGraph, SDK és skill ownerekkel;
a `home_life` H0/H1 első szelete implementált; fizikai elfogadása és H2–H5 még nyitott.
Az elfogadott RC/FP, az M1 rövidített fizikai demonstrációja és az M2/M3
2026-12-23-i funkcionális elfogadása megőrzendő alap, saját mérési korlátaival.
Szerkezeti és infrastruktúraváltozást konkrét HOME-funkció vagy bizonyított működési/
biztonsági probléma indokolhat; a korábbi programok megőrzött háttéranyagok.

Működő kutatási rendszer; a felügyelet nélküli megbízható autonómia nincs általánosan
igazolva. A forrás és az aktív konfiguráció a bekötést írja le, a teszt, replay és
a dátumozott fizikai mérés eltérő, korlátozott bizonyíték. A Pico és lokalizáció
bekötésének ellenőrzése: **2026-12-09**.

## Áttekintés

| Terület | Jelenlegi megvalósítás | Részletek |
| --- | --- | --- |
| Fizikai vezérlés | Névleges 50 Hz Motion Core, V3 ingress; egy FinalSafetyGate engedélyezi a Pico 2 W kerékcéljait; helyi encoder/FF/PI/PWM és lease az MCU-n | [Motion Core](docs/MOTION_CORE.md), [runtime](docs/V3_RUNTIME.md) |
| Lokalizáció/navigáció | ROS 2 Jazzy robot_localization EKF, SLAM Toolbox és Nav2 Smac/RPP; Room Cruise frontier- és lefedettségi célokkal | [ROS-komponensek](docs/ROS2_COMPONENTS.md) |
| Helyi kogníció | PublicRobotRuntime, BrainCore célok/feladatgráfok, behaviorök, szemantikus/térbeli memória, felügyelt Python-workerek | [LCE és agent](docs/PUBLIC_ROBOT_SYSTEM.md) |
| Skill/SDK | Mentett Python-modulok, közös async SDK, observer/media sessionök, motormentes tanulási próbák | [SDK](docs/ROBOT_SDK_AND_SKILLS.md), [skillkönyvtár](robot_skills/README.md) |
| Észlelés/interakció | Független, igényvezérelt kamera/detektor-owner, média, voice és opcionális modellprovider/ER2 | [Perception és voice](docs/PERCEPTION_AND_VOICE.md) |
| Fejlesztési evidence | MCAP, közvetlen MCAP-olvasó, DIAG, natív replay, virtuális szenzoros ROS-szimulátor és célzott tesztkapuk | [Toolok](docs/TOOLS.md), [tesztek](docs/PYTEST_POLICY.md) |

Az ember, agent és skill a közös RobotInterface/canonical CommandGateway útján
kérhet V3 műveletet. A ROS navigáció időbélyegzett guidance-ot ad; a végső
hostengedély L12-é, a Pico helyben tovább korlátoz. Az egész-robot authority a
[robotalkotmány](ROBOT_ALKOTMANY.md), amely a végrehajtás, ownership, safety és validáció alapelveit is rögzíti.
A [decentralizáció eredményei](docs/DECENTRALIZACIO.md) megőrzött háttéranyagok.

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
