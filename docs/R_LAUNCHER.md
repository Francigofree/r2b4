# Az r launcher

[Dokumentációs térkép](README.md) · [toolok](TOOLS.md) · [SDK](ROBOT_SDK_AND_SKILLS.md)

A [r](../r) a [launcher_cli](../v3/launcher_cli.py) facade-ja.
Robotműveletet az [interface_cli](../v3/interface_cli.py), hostsegédet a
[host_cli](../v3/host_cli.py), külön belépőket a
[launcher_extras](../v3/launcher_extras.py) kezel. A launchernek nincs saját robot-state-je.

## Felfedezés

```bash
./r help
./r help skill
./r commands --json
./r caps --json
./r tools
./r test list
```

A `command_entries()` az owning argparse parserből, host COMMAND_HELP-ből és
launcher-metadata-ból képezi a súgó/katalógus/completion közös listáját.
A mentett skilleket AST discovery követi. A `commands` nem live readiness;
a `caps` az adott host állapotát is mutatja.
A help/discovery nem indít skillt, fizikai runtime-ot, authot vagy evidence-feldolgozást.

Véges manual mozgásnál a parancsproducer a kért másodpercben lejáró abszolút
sessionhatárt ad minden heartbeatnek. ACK-várakozás nem indít új teljes
mozgásablakot. Pico-ágban ALLOW + saját mission + friss, azonos permithez kötött
nem nulla MCU-alkalmazás a mozgás-visszaigazolás; az ARM-zero önmagában nem az.
A transport `v3.control_cli` indulási receiptje `STARTING`, még az első lease
kiadása előtt. A tényleges ACTIVE/ALLOW visszaigazolást továbbra is a host
az élő runtime-ból olvassa. Lassú stdout/log nem tarthatja fel a már kiadott
parancs heartbeatjét; a TTL és a session abszolút határa változatlan.

| Feladat | Belépési pont / részletek |
| --- | --- |
| Állapot / STOP / shutdown | `s`, `d`, `x`, `sd`, `panic`; a saját súgó szerint |
| Runtime/capture | `rt`, `cap`; [flight recorder](FLIGHT_RECORDER_P0.md) |
| Fizikai mozgás/behavior | Például `rc`, `fp`, `f`, `b`, `t`; a katalógus motion mezőjét is ellenőrizd |
| RobotInterface / LCE | `read`, `execute`, `skill`; [publikus rendszer](PUBLIC_ROBOT_SYSTEM.md) |
| ROS életciklus | `slam`, `nav2`; [ROS-leltár](ROS2_COMPONENTS.md) |
| Kamera | `cam` / `camera`; [perception](PERCEPTION_AND_VOICE.md) |
| Offline evidence | `mcap`, `diag`; [MCAP](MCAP_EVIDENCE.md), [DIAG](DIAG.md) |
| Szemantikus térkép JPG | `map export` / `map export --offline`; [források és használat](TOOLS.md#szemantikus-világtérkép-jpg) |
| Szimuláció / tanulás / tuning | `sim`, `learn`, `tune`; [eszköztérkép](TOOLS.md) |
| Host/fejlesztő | `test`, `pytest`, `tools`, `tool`, `host`, `cpu2`, `git`; aktuális lista a katalógusban |
| Szöveg / voice / modell | szöveges kérés, `route`, `voice`, `chatgpt`, `er2`; [voice](PERCEPTION_AND_VOICE.md) |

A top-level `diag` offline MCAP-elemző; a `d` és `rt diag` élő runtime-diagnosztika.
A `tool` tetszőleges felsorolt segédet futtathat; a név nem állít motormentességet.
A `git`/gitre elérhetősége nem felhasználói commit/push engedély.

Az `rc SECONDS` a mentett `room_cruise` skillt indítja és a bizonyított
végállapotig vár. `rc` / `rc 0` 300 s-os háttérskillt indít, visszaadja a run ID-t;
STOP: `./r x`. A host végzi a saját runtime cleanupját, az idegen session megmarad.

## Tipikus állapot- és skillút

```bash
./r s
./r skill
./r execute skill.source --parameters '{"name":"monitor_region"}' --json
./r execute skill.status --parameters '{"run_id":"ID"}' --json
./r execute skill.stop --parameters '{"run_id":"ID"}' --json
```

`./r skill NAME --parameters '{...}' --json` indítás. Név, `NAME.py`,
`robot_skills/NAME.py` és könyvtáron belüli abszolút út megadható; tetszőleges
könyvtárból nem lesz mentett skill. A launcher validál, majd `skill.run`-t kér,
a host felügyeli tovább. Paraméterekhez a konkrét skillforrás/descriptor tartozik.
Fizikai művelethez [aktuális mozgásengedély](../AGENTS.md) kell.

## Bővítés

Új robotopció az owning parserben, új hostparancs a host definiálta útban,
új skill a libraryben jelenik meg. Önálló CLI új launcher-delegálást igényel;
ez nem automatikus tetszőleges plugin-import.
A [Bash completion](../deploy/bash-completion/r) a Python hint-protokollt rajzolja,
nem második kézi parancslista. Telepítés: `./r install`; részletek a
[host source-ban](../v3/host_cli.py).

Célzott ellenőrzések: [launcher discovery](../tests/packs/feature/test_launcher_discovery.py),
[skills](../tests/packs/feature/test_launcher_skills.py). Az aktuális opciókat
a saját `./r help PARANCS` felület adja; e lap szándékosan nem másolja a teljes helpet.
