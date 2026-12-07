# Robot SDK és Python-skill futtatás

[Dokumentációs térkép](README.md) · [LCE](PUBLIC_ROBOT_SYSTEM.md) ·
[mentett skillek](../robot_skills/README.md)

A konkrét async API a [robot_sdk.py](../r2b4_orchestration/robot_sdk.py);
a hostprotokoll és limitek a [robot_runtime.py](../r2b4_orchestration/robot_runtime.py)
fájlban vannak. Az SDK hostkliens, nem control worker vagy motor-driver.

A [robotalkotmány](../ROBOT_ALKOTMANY.md) szerint a szemantikus SDK a
technológiafüggetlen klienshatár. A jelenlegi `v3.command.*` nevek kompatibilitási
API-k; eltávolításuk és a providerfüggetlen capability-routolás a
[decentralizálási terv](DECENTRALIZACIO.md) további fázisa. Az első fázisban a
skillek ugyanazt a canonical motion/STOP utat használják. A friss Pico-mérés
nem ad új motorjogot; typed final és fizikai alkalmazás külön visszaigazolás.

## Felület

| API | Használat |
| --- | --- |
| `await robot.capabilities()` | Publikált resource/action sémák és readiness |
| `await robot.read(resource)` | Canonical resource állapot |
| `await robot.query(...)`, `spatial_query(...)` | Bounded szemantikus/térbeli lekérdezés |
| `await robot.call(action, **parameters)` | Publikált action; `execute` alias |
| `await robot.stop()` | Host preemption és canonical STOP |
| `robot.observe(region=..., object_kind="person", ...)` | Owning async observer context manager |
| `robot.events.wait(source, timeout_s=..., kinds=...)` | Observer- vagy hostesemény-várás |
| `robot.skill.list/create/update/run/invoke/test/status/stop` | Skillkönyvtár és futtatás |
| `robot.media.event_recorder(observer, ...)` | Owning async recorder context manager |
| `await robot.result(run_id)`, `cancel(run_id)` | Skill status/stop kényelmi alias |
| `await robot.close()` | A kliens saját observer/media sessionjeinek lezárása |

Minden request külön bounded Unix-socketet használ. Eseményvárakozás nem foglalja
el a host request slotját; STOP kérhető, miközben más művelet vár. A skillworker
`invocation_id`-t kap; visszavonás után a host elutasítja az új normál kéréseit.
Az SDK közvetlenül nem indítja el a hiányzó publikus hostot:
külső klienshez működő host/socket szükséges.

A `vision.observe` kivételes nagyadat-útja közvetlen
[VisionClient](../v3/adapters/vision_media_socket.py) → kérő skill. A kép és videó
nem a compact host socketen vagy a control tickben utazik. Az observer/media
állapot, asset-hivatkozás és semantic event a hoston is követhető.

A publikált software capability-k is `call`-lal érhetők el, például MCAP-query,
MCAP-olvasás, DIAG és replay. A nehéz műveletek host guardját a
[közös evidence adapter](../r2b4_orchestration/agent_evidence_tools.py) alkalmazza;
ez nem fizikai mozgásengedély. Paraméterek és hatókör: [tooltérkép](TOOLS.md).

## Egy mentett skill

```python
async def run(robot, *, limit=4):
    caps = await robot.capabilities()
    facts = await robot.query(limit=limit, require_current=True)
    return {"facts": facts, "interface_schema": caps.get("schema")}
```

Mentés: `robot_skills/NAME.py`, opcionális rövid `NAME.md` és
`robot_skills/tests/test_NAME.py`. A [SkillLibrary](../r2b4_orchestration/skill_library.py)
AST-ből fedezi fel a paramétereket; listázáskor nem importálja a modult.
A futás a beolvasott source hash-éhez kötött; szerkesztés a következő futásra hat.
Az opcionális `.md` **runtime által is olvasott skillleírás**, ezért legyen rövid,
aktuális és a konkrét skillhez tartozó. Általános rendszerleírás ide linkelhető.

```bash
./r skill
./r execute skill.source --parameters '{"name":"monitor_region"}' --json
./r execute skill.test --parameters '{"name":"lce_coop_probe_261011"}' --json
```

A `./r skill NAME --parameters '{...}' --json` **végrehajtja** a skillt;
a pontos paramétereket a forrás/descriptor mutatja. Mozgást kérő skillhez aktuális
felhasználói engedély kell. Indítás után `run_id` érkezik; lekérés:
`./r execute skill.status --parameters '{"run_id":"ID"}' --json`.
Leállítás: `skill.stop`, illetve teljes canonical STOP: `./r x`.

## Worker és megszakítás

A [SkillRuntime](../r2b4_orchestration/skill_runtime.py) egyszerre egy aktív skillt
felügyel. A [worker](../r2b4_orchestration/skill_worker.py) külön CPython-processz,
saját process group és parent-liveness guard mellett futtatja a mentett modult.
A host visszavonása nem a skill együttműködésétől függ: bounded SIGTERM/kill,
gyermekfolyamat-cleanup, output/result korlátok. A STOP és a producer-demand
elengedése a host lifecycle része; a worker kilövése önmagában nem fizikai STOP.

Másik skill közös invocationben történő hívására `robot.skill.invoke` szolgál;
nem új párhuzamos `skill.run`. A pontos nested-run és behavior ownership
elutasításokat a host dispatch határozza meg.

A Python-kód megbízható fejlesztői kódként fut. **A processz nem security sandbox**:
fájl/hálózat/import hozzáférést a környezet szabályozza. A teszt nem bizonyítja
egy tetszőleges generált modul veszélytelenségét.

## Observer és media

```python
async def run(robot, *, timeout_s=2.0):
    async with robot.observe(object_kind="person") as observer:
        event = await observer.wait(timeout_s=timeout_s)
        return {"observed": event is not None}
```

Az observer `source_sequence`, measurement/completion idő, generation és coverage
információt ad. A session lezárása elengedi a saját camera/detector igényt.
A recorder clip-admissionje és a tényleges kész MP4 külön állapot; gap, hiányzó
prebuffer és unfinished clip nem jelenthet sikeres megfigyelést.
Véges intervallumhoz a `finish_events` és recorder `finish` a mérés lezárását
szolgálja; részletes példa a [monitor_region](../robot_skills/monitor_region.py).

A megfigyelt region normalizált képkoordináta, nem automatikusan egy elnevezett
szoba. Person detector nem egér-/ajtóállapot-detektor.
Tesztek: [SDK](../tests/packs/feature/test_robot_skill_sdk.py),
[SDK observation](../tests/packs/feature/test_skill_sdk_observation.py),
[worker lifecycle](../tests/packs/feature/test_skill_runtime_lifecycle.py),
[Python runtime](../tests/packs/feature/test_python_skill_runtime.py).
Motormentes tanulás: [skillfejlesztés](SKILL_DEVELOPMENT.md).
