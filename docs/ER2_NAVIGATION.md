# ER2 és a véges mozgási actionök

[Dokumentációs térkép](README.md) · [LCE/agent](PUBLIC_ROBOT_SYSTEM.md)

## Két külön belépés

Az agent [`er2.delegate`](../r2b4_orchestration/agent_tools.py) explicit
felhasználói ER2-triggerhez kötött reasoning delegáció. A specialistánál a fizikai
toolok tiltottak; az eredmény az Agent/Brainhez tér vissza. Kötelező reason:
`visual_observation`, `multi_step_physical`, `continuous_feedback` vagy
`open_ended_spatial`. Egyetlen canonical mozgás nem delegálási indok.

A külön [ER2 CLI](../r2b4_er2/cli.py) preview/streaming útja
[Er2RobotTools](../r2b4_er2/tool_bridge.py) felületet is használhat. A
`--tools`-szal engedélyezett fizikai művelethez aktuális felhasználói
mozgásengedély kell. A két út jogosultsága nem vonható össze.
Provider/model/watchdog: [config](../r2b4_er2/config.py),
[preview](../r2b4_er2/preview.py), [streaming](../r2b4_er2/streaming.py).

```bash
./r er2 status
./r help er2
```

## Közös véges végrehajtó

A metrikus `v3.command.move_relative` és `v3.command.turn_by` canonical actionök
ER2 nélkül is elérhetők. A [FiniteNavigationExecutor](../v3/finite_navigation.py)
hostoldalon képez célt, követi a mission/navigation identityt és vár a terminal
eredményre; nem a control tickben és nem az ER2-ben fut második vezérlő.

| ER2 tool | Cél |
| --- | --- |
| robot_status / robot_stop | Canonical állapot / STOP |
| robot_navigate_to_pose | Abszolút metrikus pose; opcionális yaw |
| robot_move_relative | Induló pose-hoz viszonyított forward/left cél; left nem oldalazó hajtás |
| robot_turn_by | Szög fokban, pozitív balra; tartomány/normalizálás a bridge-ben |

A debug `robot_drive` nem az alap toolkészlet része. A streaming fizikai toolok
blocking jellegűek; egy körben legfeljebb egy fizikai művelet indulhat.
Az aktuális műveletsémák: [action_catalog](../v3/action_catalog.py),
[ER2 bridge](../r2b4_er2/tool_bridge.py).

```text
ER2 → ExternalRobotGateway → RobotInterface → finite action
    → OperatorController → control CLI → resident CommandGateway → L5…L12
```

A relatív transzláció egyszer képez rögzített globális célt friss, megfelelő
minőségű induló pose-ból; nincs automatikus lokális fallback. A helyben forduló
relatív yaw lokális célt használhat. Runtime/session, odom-generation vagy
frame-váltás nem élesztheti tovább a korábbi cél bindingját.
A kért cap és a feloldott kerékminimum összeegyeztethetőségét a finite executor
ellenőrzi; a provider default capje önmagában nem teljes manőverképesség.

## Befejezés és korlát

COMPLETED csak az adott command/mission/navigation befejezése és sikeres
canonical STOP után lehetséges. Timeout, cancel, frissességhiány, idegen mission,
runtime/frame-váltás, navigation-hiba vagy váratlan safety STOP megszakítás.
Relatív transzlációnál a STOP utáni új globális fix és az álló/tolerancián belüli
végállapot megfigyelése is része a hostellenőrzésnek; nincs automatikus
utókorrekciós mozgás. A return megtartja a request/start/target/final pose-t,
source-időt és frame/session provenance-t.

A sima `v3.command.navigate` acceptance után is visszatérhet; a finite
`wait_for_completion` más host lifecycle. A heartbeat/TTL/watchdog ownere a
canonical producer; ER2 nem publikál második motorparancsot.
A becsült pose-tolerancia nem független fizikai pontosságmérés.

Forráskapuk: [finite navigation](../v3/finite_navigation.py),
[operator](../v3/operator_controller.py), [gateway](../v3/external_gateway.py).
Korábbi finite/HRI eredmények: [2026-10-06](history/20261006_finite_goal_hri.md).
A dokumentációs refaktor nem végzett új élő LLM-routingot vagy fizikai COMPLETE mérést.
