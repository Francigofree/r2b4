# PWM és encoder — 2026-11-16-i evidence

> Történeti fejlesztési/mérési feljegyzés. Az állítások és tervek az eredeti
> időszakra vonatkoznak; nem aktuális üzemeltetési utasítások és nem új validáció.
> Az artifactok elérhetősége hostfüggő. [Mai dokumentáció](../README.md),
> [történeti mutató](README.md).

## Validáció és élő evidence

- `r test release`: **28 passed**. Az RP1 STOP és owner-death/hang invariáns
  tudatosan bekerült a kis gate-be; a manifest 14 logikai bejegyzés.
- A legutolsó kalibrátorjavítás után `r test`: **18 passed**.
- PWM + kalibrátor célzott csomag: **17 passed**; encoder célzott csomag:
  **25 passed**; Nav2/L8/L9/minimum célzott ellenőrzés: **21 passed**.
- Motor nélküli teljes Nav2/SLAM room baseline és azonos scene regression:
  mindkettő PASS, cél elérve, nulla collision, a comparison nem jelzett regressziót.
  Mindkét szimuláció natív replayje MATCH. Ez rövid szintetikus AMR evidence;
  az első tracking kerék konkrét mechanikai ellenállását nem validálja.
- Első live: `runtime/captures/v3_20261116_184931_4720_capture.mcap`.
  2 s / 0,15 m/s előre, 106 mozgó tick, nincs layer fault. 1438 tick,
  teljes raw/debug evidence; EVI COMPLETE, natív replay MATCH.
- Sweep: `runtime/captures/v3_20261116_185533_5655_capture.mcap`.
  Csak előre, 0,15 / 0,26 / 0,35 m/s célok, legfeljebb 3,5 s/lépés.
  Első eltérés **tick 1034, L12, `LIDAR_CLEARANCE_LOW`**:
  front/left body-clearance **0,09947349281116619 m < 0,10 m**.
  A megállított kerekek accepted edge-einek hiánya miatt **tick 1074, L11**
  watchdog FAULT következett. Minden tiltó final output nulla volt; a kernel
  mind a négy PWM csatornán nulla duty-t mutatott.
  1075 tick, teljes integrity, EVI COMPLETE, natív replay MATCH.
- A hibából következő javítás: a mérőhost már az aktív TELEOP első safety
  STOP-jánál canonical STOP-ot küld és nem folytatja a sort. Ezt célzott
  teszt igazolja.
- Új engedéllyel végzett motor nélküli preflight:
  `runtime/captures/v3_20261116_190508_6723_capture.mcap`, 675 tick,
  minden final output nulla, teljes integrity. A felhasználó megerősítette az
  áthelyezést és a mindkét irányban legalább 2 m szabad pályát.
- Ismételt kétirányú sweep:
  `runtime/captures/v3_20261116_190934_7144_capture.mcap`.
  Tervezett célok 0,15 / 0,19 / 0,26 / 0,35 m/s, 4 s/lépés, előre/hátra.
  Az első három lépés lefutott; a **második hátramenet 1397. tickjén L11
  `MISSING_EDGE:left;MISSING_EDGE:right`** FAULT keletkezett. Az elfogadott
  saját élek kora 512/514 ms volt. Előtte az L12 ALLOW és kb. −0,24665
  normalized output maradt kiadva, nem előzetes L12 safety STOP történt.
  A felhasználó fizikai megállást, nem forgó motort látott, és külön jelezte
  az első tracking kerék mechanikai hatását; a hajtott kerekek is álltak.
  A tracking kerék kb. 1 s-os átfordulása lehetséges terhelési ok,
  **nem bizonyított gyökérok**: a driveráram, motorbusz-feszültség és a
  megállás alatti fizikai PWM-hullámforma nincs mérve. A LiDAR relatív
  mozgásbecslése eközben nem egyezik teljesen az encoderrel; ebből nem
  állítható bizonyított folyamatos haladás vagy tisztán encoderes hiba.
  Az első hátramenet alatt a bal quadrature-rejection számláló **11 548**-cal
  nőtt, így az érintett bal intervallumok kalibrációra nem alkalmasak.
  1398 tick, teljes integrity, EVI COMPLETE, natív replay MATCH.
  Evidence: `tmp/speed_bidir_first_fault_20261116.json`,
  `tmp/speed_bidir_legs_20261116.json`,
  `tmp/speed_bidir_replay_20261116_2`, `tmp/speed_bidir_evi_20261116_2`.
  A runtime STOPPED; a négy kernel-PWM duty nulla, 125000 ns periódus,
  enabled=true, normal polarity. A Pi `get_throttled` értéke `0x0`;
  ez nem motorbusz-feszültségmérés.

A sweepből elfogadott részpontok pl. left-forward **0,16471 m/s ↔ 0,17445 duty**,
right-forward **0,28290 m/s ↔ 0,23959 duty**. Ezek különböző plateau-k;
nem teljes kalibráció. Az 1,25 s settle-lel újraértékelt ismétlésből egy-egy előremeneti és egy jobb
hátrameneti stabil részpont maradt. A szigorított quadrature-kapu 190 bal és
4 jobb measurementet kizárt; bal hátrameneti pont nincs. Az offline jelentés
`tmp/speed_bidir_caster_settle_20261116/report.json` továbbra is
`INSUFFICIENT_EVIDENCE`; nem készült aktiválható térkép. A régi map és a
PI-gain emiatt változatlan.

A sweepben a motorírás mért wall mean **0,690 ms**, max **10,212 ms**;
thread-CPU mean **0,123 ms**, max **0,308 ms**. A teljes pipeline wall max
**19,701 ms**. Ez region timing; wall−CPU nem választja külön a kernel I/O-t,
GIL-várást és scheduler preemptiont. Azonos feltételű régi PWM live baseline
hiányában performance/jitter javulás nem állítható.

Következő lépés először a tracking kerék szabad gördülésének/irányváltási
viselkedésének és a bal encoder zajának tisztázása, motor-output nélkül.
A tracking kerék indulási/irányváltási terhelését külön kell kezelni az
állandósult Speed Maptől: automatikus duty-boost, PI-emelés vagy a missing-edge
watchdog lazítása nem következik a mostani evidence-ből. Új motoros próba
előtt az első megállás körülményét kell tisztázni, majd megfelelő oldal- és
hosszirányú szabad pályán stabil, ismételt négygörbés mérés; Speed Map
validálás; ebből plant
step-response és PI-hangolás; fokozatos felsőhatár-emelés és fékút/LiDAR/nav
envelope újramérés; végül teljes-range AMR elfogadás. Az L12 STOP miatti
upstream wheel-loop uncertainty és az újraindulási rámpa általános
összehangolása nyitott: nem lett safety-bypass vagy új L12→L11 rejtett adatél.
