# Nav2-cél, Pico állapot és encoder-akvizíció — 2026-12-09

**Állapot: szoftveres javítás validált, fizikai elfogadás NEM teljesült.**
A felhasználó javított encodert, tesztpályát és élő mozgásengedélyt jelzett.
Három 25 s-ra kért Room Cruise próbából egyik sem teljesítette a legalább
20 s hibamentes élő működés és az azt követő fizikai STOP közös követelményét.
A legutóbbi próbában ismét bal encoder-integritási hiba jelent meg.
A felhasználó ezután megtiltotta a további élő tesztet, és offline refaktort
kért; az ezt követő ellenőrzések nem nyitnak fizikai eszközt.

## Source és aktív bekötés

`CommandGateway → L5 → Nav2 → _l6_nav2.accept_nav2_guidance → L7…L10 →
WheelServoController → FinalSafetyGate → PicoDriveProcess → PicoFinalPump →
PicoControlSession → drive_control_protocol → drive_core`.

Az aktív `conf/vezerles.json` és `conf/hardver.json` együtt választja a
`pico2w` motor/encoder providert. A `v3_hardware_runtime.py` egy USB-ownert
ad encoder-forrásként és L12 final portként; nincs közvetlen ROS→motor él.
A hosttick 20 ms, MCU-szervó 1 ms, maximális lease 100 ms, aktív
sample-gap határ 3 ms. Az eredeti Nav2/scan/odom lejárat továbbra is korlátozza
a célt. L6/L7, a Nav2 controller, L9/L10 és L12 algoritmusa nem változott.

## Konkrét csatolási hibák és javítás

1. **Parancslejárat teljes sessionhibává vált.** A pending ARM/GOAL lejárata
   `PicoControlSession._fail`-t hívott. A korábbi MCU-lease lejárata miatt
   elutasított következő GOAL ACK-ja szintén terminális volt. Mindkettő
   restrictive STOP-ra fut ki; a régi ACK nem állíthatja vissza a célt.
   A korreláció, boot/session/config/epoch ellenőrzés és a valódi 500 ms-os
   válasz-timeout továbbra is szigorú. MappingUnavailable is STOP, nem új lease.
2. **L11 másolta a drive belső életciklusát.** L11 a kért mozgás helyett
   `arm_zero`-t állított elő a pillanatnyi MCU-state alapján. Most az eredeti
   kerékcélt és a lezárt MCU-permitet őrzi. L12 annak tényleges irányára
   ellenőrzi a safetyt. A meglévő Pico-owner kezeli a zéró CLEAR/CONFIRM/ARM
   lépéseket; ARM elfogyasztja a célt, nemnulla GOAL csak új, aktuális epochra
   lezárt L12-permitből készül. Azonos identity/config mellett bármely korábbi
   epochú, késve érkező cél eldobandó; nincs külön hostoldali STOP-epoch másolat.
   Idegen identity és jövőbeli epoch nem válik engedéllyé. A saját CLEAR régi
   permitje csak a korrelált DISARMED zéró lépésekhez használható.
   STOP-generáció minden pending helyreállítást visszavon.
3. **Motor-STOP mérési invalidálást végzett.** A firmware STOP/CLEAR már
   nem törli az ép acquisitiont. A motorengedély baseline-je külön marad;
   ARM előtt új páros mérés szükséges. ACK nem hoz létre mérési időpontot.
4. **Időhiba után önfenntartó mérési befagyás volt.** `r2_drive_step` a
   túl nagy előremenő sample-gapnél a mérési idő frissítése előtt visszatért;
   ezért minden következő minta ugyanazt a régi határt sértette. Most a
   hiteles páros count saját eredeti időponttal feldolgozható. Aktív/armed
   motor mellett a control-időhiba hard timing-fault és nulla kimenet marad;
   stopped/disarmed állapotban nincs élő motorszervó-határidő. Nemmonoton idő,
   PIO-integritási hiba és overspeed továbbra is elutasítás. A recoverable
   STOP/lease ok nem maszkolhat későbbi valódi hardfaultot.
5. **Ismételt STOP zavarta a technikai időszinkront.** Már igazolt STOP és
   pending pozitív tranzakció hiányában az owner összevonja a redundáns
   STOP-okat. Az encoder idejéhez szükséges TIME_SYNC így nem supersedálható
   minden hosttickben. Pending CLEAR/ARM/GOAL továbbra is visszavonható.

Nincs új processz, broker, algoritmus, dependency vagy motorút. A helyi FF/PI,
PIO-integritásellenőrzés, watchdog és abszolút lejárat megmaradt. Az
`arm_zero` wire/capture mező kompatibilitási és explicit zero-only célként
megmaradt; az aktuális L11 nem erre építi a drive-state kezelését.

## Offline és firmware-validáció

Artifactgyökér: `tmp/nav_drive_20261209/`.

| Ellenőrzés | Eredmény / artifact |
| --- | --- |
| Első L11/full-V3/capture regresszió | 149 PASS, `targeted_second.log` |
| Végső owner/session/encoder/provider regresszió | 124 PASS, `targeted_offline_final.log` |
| Tiszta plant/safety/STOP/replay és két ACK-lejárati sorrend | 11 PASS, `targeted_offline_fix.log` |
| Normál kapu | 24 PASS, `gate_final.log` |
| Release kapu | 34 PASS, `release_final.log` |
| Natív C core/protocol/control/motor | 4 PASS, `ctest_final.log` |
| Pico 2 W firmware build | PASS, `firmware_build_v3.log` |
| STOP-gated load/verify és új boot | PASS, `firmware_update_v3/report.json` |
| Végleges host, ROS EKF/Nav2, virtuális Pico, 25 s Room Cruise | PASS, `sim_explore_final/run/result.json` |

A végső UF2 SHA256:
`0b48185a20807e5c2879f2922263c4b0f40e59341b858b5ce4dc00757a044716`.
A friss bootazonosító `10018330620505964945`; az aktív CONFIG revision 3,
CRC32 69896105, hossza 716. A mérték/polaritás/hash változatlan.
Az encoder-PIO program és integritási küszöbei nem változtak.

A további offline iteráció a Pico `INVALID` (lejárat dispatch előtt) és
`STATE` (lejárat goal acceptance közben) negatív ACK-ját egyaránt teszteli.
A régi epochú célok eldobásához eltűnt két hostoldali epoch-másolat.
Az utolsó hostváltozat új élő próbát nem kapott. A tiszta plant pack
explicit natív lokális becslőt választ, mert nem indít ROS-t; a teljes
Nav2-szimuláció az aktív külön `robot_localization` ownert használja.

A végleges hosttal futó `./r sim simulate --scenario explore --duration-s 25
--drive-model pico` eredménye **PASS**, `physical_output=false`, 1250 aktív
minta, 25,0 s aktív idő, 0 virtuális ütközés, 1,776 m modellút, végső STOP
és virtuális testnyugalom. Az eredeti szimulált MCAP
`sim_explore_final/run/capture.mcap`; **1413 tick replay MATCH**, két azonos
offline trace. Ez a maintained Nav2/ROS EKF és C/Python owner integrációját
igazolja a modellben; elektromos PIO/encoder-integritást nem minősít.

Az első update-kísérlet csak STOP-ig jutott: az SDK-build picotoolja USB
támogatás nélkül készült. A már meglévő USB-képes picotool használatával
a load/verify sikerült. Nem történt motorparancs a firmware-frissítésben.

## Élő mérés és gyökérok szerinti iteráció

Mindhárom próba canonical `./r rc 25 c full c 50` kérés volt, előzetesen
elindított resident runtime-mal, teljes 50 Hz-es capture-rel. A kért 25 s
nem azonos a ténylegesen teljesített végrehajtással.

| Eredeti MCAP a `runtime/captures/` alatt | Eredmény |
| --- | --- |
| `v3_20261209_000304_3124_capture.mcap` | 1116 tick. Első hiba tick 1115, `msg-000000002198`: GOAL ACK result 2 / state 3 / fault 2 → teljes Pico-session → L12 writerhiba. Shutdown STOP-ACK True. Ezt követi a session/owner javítása. |
| `v3_20261209_000957_5739_capture.mcap` | 6799 tick. Nincs layer-FAULT, de tick 2213-tól encoder feedback hiányzik. Az utolsó egészséges mérési idő 98 376 156 µs; a közvetlen későbbi Pico-diagnosztikában feedback sequence 224704 mellett capture 98 384 156 µs maradt, HEALTHY nincs. Ez támasztja alá a gap utáni önfenntartó befagyást. Ezt követi a C acquisition/timing és redundáns STOP javítása. |
| `v3_20261209_001641_7547_capture.mcap` | Végső firmware, 869 tick. Első hiba tick 868, `msg-000000001632`. MCU acquisition fault 3, bal counter IRQ + bal Gray IRQ, maszk 5. EXPLORE span 6,841 s, nemnulla MCU-output span 1,281 s: a 20 s feltétel nem teljesült. |

Kompakt, az eredeti MCAP-ból helyben számított eredmények:
`baseline_summary.json`, `fixed_summary.json`, `validation_v3_summary.json`.
Az első javított mérés summaryjának `final_two_seconds` mezője az utolsó
rendelkezésre álló MCU-minták ablakát jelenti; az encoder elvesztése utáni
chassis-STOP bizonyítására nem használható. A végső summary a capture tényleges
utolsó tickjéhez köti az ablakot. Nincs nyers mérési export vagy MCAP-másolat.

Végső runtime log: `validation_v3_runtime.log`. Konkrét ok:
`MCU acquisition fault 3 (left_counter_irq|left_gray_irq); explicit recovery required`.
A későbbi közvetlen, motormentes USB-diagnosztika
`validation_v3_pico_diag/application.json` és eredeti `wire.bin` artifactja
ugyanezt a faultot/maszkot őrzi; fault-clear vagy új mozgáskérés nem történt.
A maszk egyéb elektromos/mechanikai gyökérokot önmagában nem azonosít.

## STOP, replay és bizonyítási korlát

A végső hardfault után a runtime leállt. A motormentes diagnosztika
korrelált STOP-ACK-ot és **az ACK után alkalmazott** 0/0 MCU-outputot igazol:
`output_applied_us=122071522`, `acquisition_fault_detail=5`, state 3/fault 3.
A motor command plane letiltott. Az encoder HEALTHY hiányzik és a PIO
latched, ezért állandó countból nem állítunk hiteles fizikai megnyugvást.

A végső eredeti MCAP canonical replaye **869 tick MATCH**, két offline futás
azonos trace-szel: `validation_v3_replay.json`. A capture állapota **FAULT**,
egy writer failure-rel. Ez a lezárt hostdöntés reprodukciója, nem sikeres
Room Cruise, nem teljes MCU-replay és nem chassis-ground-truth.

A konkrét fennmaradó blokkoló az ismételt bal encoder-integritási jelzés.
Új élő próbát a felhasználó megtiltott. Későbbi fizikai elfogadáshoz új
kifejezett engedély, táp/jel/csatlakozó ellenőrzés és friss readiness kell,
majd a kért legalább 20 s hibamentes Room Cruise és az azt követő STOP új
mérése. A szoftveres eredményt nem minősítjük fizikai elfogadássá.
