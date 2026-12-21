# R2B4 fizikai vezérlés — Pico 2 W, LiDAR és AMR refaktorterv (történeti)

**Történeti terv és megvalósítási napló, 2026-11-29–2026-12-06.**
A korabeli source/config, mérés, engedély és „következő lépés” az akkori
állapothoz tartozik; nem aktuális rendszerleírás vagy mozgásengedély.
A későbbi [decentralizációs program](../DECENTRALIZACIO.md) 2026-12-21-től
felfüggesztve; az aktív irány az [agentikus képességek / M1](../AGENTIKUS_KEPESSEGEK.md).
Mai bekötés:
[V3 runtime](../V3_RUNTIME.md), [konfiguráció](../CONFIGURATION.md).

---

**Státusz:** megvalósítás folyamatban, frissítve 2026-12-03. **P3 szoftveresen
integrált:** typed MCU-feedback, L3 MCU-időalap, szigorúan együtt választott
Pico input/output provider, egyetlen USB owner-processz, eredeti L8→L12
motion-validity és L12 által engedélyezett nulla ARM-cél. A Pico FF/PI és
DRV8871 PWM/irányváltás külön motoros firmware-targetben fordul; a próbakép
motorletiltott marad. **P4 offline driverút elkészült:** pinnelt SLAMTEC SDK,
kis C ABI, tényleges SDK-dekóderes fixture és a meglévő LiDAR-processzbe kötött
explicit provider. Ismeretlen időbizonytalanság esetén az új út fail-closed;
**P5 irányonkénti safety-idő/fedettség integrált**, és elkészült az explicit
SDK-s, motor-/encoder-owner nélküli C1 + opcionális BNO055 kézi mérőmód.
A minősített mérési időhöz kötött közös SE(2) deskew szoftveresen integrált;
a BNO055 burst-időbizonyítéka és az L3 közös kerék–gyro időkapuja is integrált
(23.12.). Az MCU velocity-ablakok konzervatív hostidő-határa és a meglévő
szimulátor opcionális, közös C-magos Pico-sinkje is elkészült (23.13.);
a fizikai időkorlát, teljes fúziós és P6 elfogadás még nyitott. Az aktív fizikai
konfiguráció 2026-12-03-tól Pico2W és SLAMTEC SDK; ez konfigurációs átállás,
nem sikeres motorpróba (23.17.). Az X1 portolása kikerült a tervből.
A végrehajtási sorrend a 12., a LiDAR a 18., az elfogadás a 20., a konkrét
megvalósítás/validáció és build a 22–23. fejezetben található; a legfrissebb
P3 és szenzoros/szimulátoros mérföldkő a 23.8–23.13. pont. A Pico első élő
firmware/USB-integrációja és a sikeres motormentes protokollpróba a
23.14–23.15. pontban szerepel. A teljesen bekötött robot első bakos próbájának
előkészítése és a friss motormentes mérés a 23.17. pontban szerepel. Nincs új roadmap.

**Aktuális feladat és fizikai állapot, 2026-12-03:** a felhasználó szerint a
Pico, motorok, encoderek, C1 és IMU bekötése, valamint a tartós feszültség alatti
próba elkészült. A robot bakon van. Kifejezett engedély van néhány másodperces,
alacsony sebességű integrált Pico-motorpróbára és az adatból végzett javítások
utáni ismétlésre; a kézi encoderpróba ezzel összevonandó. Padlón végzett
mozgás előtt meg kell állni és összegezni. **Motorpróba még nem történt:**
a javított Pico-acquisition nyugalomban egészséges, az automatikus, tiltott
hajtás melletti firmware-frissítés élőben PASS. A legutóbbi canonical indulást
a BNO055 elérhetetlensége megállította (23.17–23.18.); a C1 fizikai
mérésiidő-minősítése továbbra is nyitott.
A 2026-12-01-i C1/IMU-mérések korábbi, külön sensor-only futások voltak. A sikeres élő
C1-próba és az SE(2) slice eredménye a 23.11., az új C1+IMU mérés és időkapu
eredménye a 23.12. pontban szerepel;
a [motormentes próbaleírás](../LIDAR_MOTOR_NELKULI_PROBA.md) továbbra is használható.
Az SE(2) slice meglévő evidence-et dolgozott fel, új eszköznyitás nélkül.
A fizikai P2/P3 kapuk nyitottak maradnak; hiányuk nem blokkolja P3–P6
szoftveresen megvalósítható és ellenőrizhető részeit.


A meglévő Pi 5 mellé **egyetlen Raspberry Pi Pico 2 W** kerül, amely mindkét kerék encoderét, sebességbecslését, feed-forward/PI szabályozását és PWM-kimenetét kezeli. A mérés–szabályozás–PWM belső hurok saját MCU-időalapon, Linux-szolgáltatás nélkül működik. A Pi 5 megtartja a navigációt, a mozgáskorlátokat, a lifecycle-t és a felső szintű mozgásengedélyezést. Fizikai hajtás csak a hostengedély és a Pico helyi engedélyének együttes fennállásával lehet.

Az önállóság érvényes felső szintű engedélyen belüli szabályozást jelent. Hosthiba vagy kommunikációvesztés után a Pico helyben lejáratja a célt és letiltja a hajtást.

## 1 Cél és tervezési döntések

- Egy Pico kezeli együtt a két kereket; közös órából és összetartozó célpárból dolgozik.
- **RP1-fejlesztési ág nincs.** A jelenlegi output csak az átállás előtti baseline; Pico után nincs automatikus vagy üzemi RP1-fallback. A hajtás integrációs kapuját a LiDAR-driver és teljes adatút korszerűsítése követi, majd közös AMR-elfogadás.
- A firmware a hivatalos Pico C/C++ SDK-ra épül. PIO és szükség szerint DMA végzi az időzített jelmegfigyelést; RP2350 C-kód a dekódolást, becslést és szabályozást; a dedikált PWM periféria a jelgenerálást.
- Az encoder kizárólag **X4**, mindkét A/B csatorna mindkét élével. X1 driver, X1 firmware-port vagy live fallback nincs. A kerékfordulatonkénti count és a méter/count skála együtt változik; a rögzített régi capture mértékegysége változatlan.
- A Pi 5 és Pico közti kapcsolat vezetékes USB CDC, kis bináris keretekkel. A rádió az első változatban kikapcsolt.
- A motorhidak megmaradnak. Pico módban kizárólag a Pico hajthatja a négy motorvezérlő bemenetet; nincs párhuzamos RP1-író vagy automatikus visszaállás.
- A repository feloldott konfigurációja a paraméterek authorityja. A Pico csak disarmed állapotban kap és ellenőriz hajtásparamétereket.
- A V3 rétegszámozás megtartható; a motorhurkot hostprocesszhez kötő szabály változik. Új IPC-framework, agent-admin workflow vagy több MCU-s felügyelet nem szükséges.

## 2 Jelenlegi csatlakozási pontok

| Terület | Jelenlegi forrás és szerep |
| --- | --- |
| Encoder owner | [process_encoder_backend.py](../../v3/adapters/process_encoder_backend.py): külön processz, lgpio callbackek, számláló és sebességbecslő |
| Encoder-szemantika | [gpio_counter.py](../../v3/adapters/gpio_counter.py): X4 Gray-dekódolás mindkét A/B élen, fizikai eseményidő, azonnali irányváltás és latchelt integritáshiba |
| Sebességbecslés | [counter_encoder.py](../../v3/adapters/counter_encoder.py), [live_encoder.py](../../v3/adapters/live_encoder.py): RAW count/távolság és külön velocity/trust |
| L11 | [l11_actuator_control.py](../../v3/layers/l11_actuator_control.py): kalibrációs görbék, PI-állapot, kerékenkénti evidence és uncertainty policy |
| L12 | [l12_safety_final.py](../../v3/layers/l12_safety_final.py): final safety, latch és egyetlen normál writer-hívás |
| Motor output | [motor_output.py](../../v3/composition/motor_output.py), [motor_writer.py](../../v3/adapters/motor_writer.py), [rp1_motor.py](../../v3/adapters/rp1_motor.py): RP1 PWM0 és külön zero-only watchdog |
| Production wiring | [v3_hardware_runtime.py](../../v3_hardware_runtime.py): encoder owner és fizikai input/output összekötése |
| Konfiguráció | [config.py](../../v3/config.py), [CONFIGURATION.md](../CONFIGURATION.md): egyszeri, szigorú feloldás a négy canonical configfájlból |

A jelenlegi encoder bekötése bal GPIO23/24, jobb GPIO25/16; a motorvezérlő
GPIO12/13/18/19 marad. A count mode `X4_BOTH_EDGES`, 2652 count/kerékfordulat,
0,0001611073155807535 m/count, a két geometriai szorzó 1,0. A bal encoder és a
jobb motor invertált. A régi 663 A-rising count és 0,000644429262323014 m/count
csak a történeti mértékegység; a négyszeres count nem négyszeres elmozdulás.
A PWM 8 kHz, `brake` decay; a tiltott final kimenet minden bemeneten nulla.
Encoder-publikálás és V3 tick 20 ms. A host velocity-fit legalább 16 count és
40–160 ms ablak; history 2048 él, a bounded fit legfeljebb 512 élt vizsgál.
Az X1-specifikus debounce, B guard és háromélű iránymegerősítés megszűnt.
A velocity uncertainty/trust 0,13/0,15 m/s sávhatára egyelőre megmaradt.


Ezek átvételi baseline-ok a [hardver.json](../../conf/hardver.json), [fizika.json](../../conf/fizika.json), [speed_map.json](../../conf/speed_map.json) és [vezerles.json](../../conf/vezerles.json) alapján. Nem új tuningajánlások és nem friss fizikai kalibráció.

## 3 Célarchitektúra és állapottulajdonosok

```text
Pi 5: CommandGateway → lezárt TickInputs → L0 … L10 → L11 → L12
                                                        │
                                      egy final célpár és engedély
                                                        ↓
                              nem blokkoló Pico motor-port
                                                        ↓
                             külön USB owner-processz
                                                        ↓
Pico 2 W:       határidős cél → helyi FF/PI → PWM → motorok
                                      ↑               │
                         count / élidő / becslő ← encoderek

Pico mérési snapshot → USB owner → bounded history → input closure
Pico részletes debug evidence → owner / capture sidecar
```

| Felelősség | Egyetlen owner a Pico módban |
| --- | --- |
| Mission, navigáció, motion selection, chassis-kinematika | Meglévő V3 rétegek |
| Mozgási cél, engedélyezett sebesség/átmenet és lejárat | L9–L11 meglévő előrefelé vezető útja |
| Final safety és pozitív mozgásengedély | L12 |
| USB, keretezés, technikai kapcsolat és időillesztés | Pi 5 Pico owner-processz |
| Elfogadott encoder-count, valódi élidőtörténet, becslő | Pico firmware |
| Kalibrációs görbék végrehajtása, PI-integrátor, saturation/anti-windup | Pico firmware |
| Fizikai PWM és irányváltás | Egyetlen Pico motor-driver komponens |
| Hiányzó/lejárt cél, encoderhiba, helyi időzítési hiba miatti tiltás | Pico helyi védelme |

A helyi védelem az L12 engedélyét csak szűkítheti. Nem választhat missiont, útvonalat vagy új mozgáscélt. L11-ben nem maradhat második, ugyanazon kerekekre dolgozó PI vagy feed-forward korrekció.

## 4 Szükséges V3 contractmódosítás

A [rétegcontract](../../ROBOT_ALKOTMANY.md) és az
[async contract](../../ROBOT_ALKOTMANY.md) a 23.7–23.8. pont source-változásával
együtt már tartalmazza az önálló MCU-hurok célzott kivételét és a typed
aktuátorhatárt. Az alábbi 1–7. pont offline megvalósult, a production
input/output bekötéssel együtt. A 8. pont irányonkénti safety-határa is
megvalósult; fizikai timestamp-minősítés és a teljes P5 még nyitott.

1. **L11 Pico módban** typed keréksebességcélt, korlátokat és az eredeti mozgásengedély időbeli határát validálja. Az actuator-owned PI- és mérési állapot a Picón van.
2. **L12** továbbra is egyetlen final döntést hoz és tickenként legfeljebb egy összetartozó célpárt ad az egyetlen normál kimeneti portnak. A Pico a már engedélyezett célhoz több helyi PWM-frissítést végezhet.
3. **A writer sikeres visszatérése** Pico módban a bounded helyi parancsátvételt jelenti, nem fizikai alkalmazási visszaigazolást. Az alkalmazott parancssorszám, output és fault a későbbi typed feedback része. Remote STOP esetén a fizikai tiltásnak külön, mért határideje van.
4. **Konkrét `WheelServoTarget` payload** tartozik az `ActuatorRequest`/`FinalActuation` sebességcél-változatához. A régi normalized-duty változattal kölcsönösen kizáró; m/s érték nem kerülhet `left_normalized` vagy `left_output` mezőbe. Az egységet és módot a típus hordozza.
5. **A motion-validity határa** a meglévő L8→L9→L10→L11→L12 úton megmarad. A `WheelVelocitySetpoint` az eredeti teljes source-validityt tartalmazza. A driver nem találhat ki új lejáratot egy korábban lejárt objective vagy uncertainty-átmenet helyett.
6. **L12 LiDAR mozgásvizsgálata** az új sebességcélból dolgozik. A normalized mezők servo módban `None` értékűek; a sebességből vizsgált irány/coverage és bármely nem nulla cél safety ellenőrzése nem kerülhető meg. A kapott wheel-setpoint és a servo-cél kontextusának, sebességének, validityjének, átmenetének és revocationjének egyeznie kell.
7. **L3 és a hostoldali readiness** az eredeti MCU-mérésből, a lezárt clock-mappingből és healthből dolgozik. Az MCU-időalapú változat az eredeti count/capture időt és kvalifikált sebességablakot használja, külön uncertaintyvel; duplikált ablak nem új mérés. A `count + last_edge_age` pár nem válik teljes élhistóriává vagy új hostoldali sebességbecslővé.
8. **LiDAR safety idő/coverage:** L12 megkapja a releváns sugarak konzervatív korát és irányonkénti lefedettségét. Az új policy nem használhat scan-midpoint freshness-fallbacket; hiányzó sugáridő/uncertainty nem motion-authority. A typed sample és történeti replay kezelése a source-ban jelen van, a normatív időszabályt a 23.10. pontban egyeztetett rétegcontract tartalmazza. A C1 fizikai időkorlátja még nincs minősítve.

A CommandGateway, az egyetlen V3 TickEngine, a Pi 5-ön maradó layer-state és az input closure megmarad. A firmware a helyi aktuátor szabályozási ownere lesz; ez önmagában nem kíván új számozott architektúragenerációt.

## 5 Hardver és bekötési terv

A Pico a két meglévő DRV8871 logikai bemenetét vezérli. A Pi 5 korábbi PWM-vezetékei fizikailag lekerülnek ezekről a bemenetekről; encoder módban is egyetlen fizikai owner marad. Átkötés csak motor-output nélküli, ellenőrzött állapotban történhet.

| Funkció | Előzetes Pico GPIO-kiosztás |
| --- | --- |
| Bal encoder A/B | GP0 / GP1 |
| Jobb encoder A/B | GP2 / GP3 |
| Bal DRV8871 IN1/IN2 | GP4 / GP5 |
| Jobb DRV8871 IN1/IN2 | GP6 / GP7 |
| Pi 5 kapcsolat | Dedikált USB device port |

Ez megvalósítandó kiosztás, nem a jelenlegi bekötés leírása. A kapcsolási rajzban ellenőrizni kell a PWM slice-párokat, közös PWM-indítást, PIO-erőforrásokat, jelszinteket, encoder-kimenettípust és lehúzásokat. A Pico 2 W GPIO-ja 3,3 V-os; az encoder tápfeszültségéből nem következik a kimeneti jelszint. [R1: board-adatlap](https://datasheets.raspberrypi.com/picow/pico-2-w-datasheet.pdf). A két encoder szomszédos pinpárja későbbi hivatalos kvadratúraprogram használatát is lehetővé teszi.

A tervezett végleges tápellátás külön szabályozott Pico-tápág, ellenőrzött USB/VSYS táplálással és visszatáplálás elleni kialakítással. Az USB-only prototípus Pi 5 tápvesztésekor maga is leállhat. A közös föld, motorzaj és resetviselkedés a kapcsolási terv része; a külön MCU nem jelent automatikus tápfüggetlenséget.

**Tiltott állapot:** mindkét motor mindkét IN bemenete LOW. A DRV8871-nél ez High-Z/coast, majd sleep; az IN1=IN2=HIGH ezzel szemben brake. A PWM decay `brake` elnevezését nem szabad STOP-állapotként értelmezni. [R6: DRV8871 igazságtábla](https://www.ti.com/lit/ds/symlink/drv8871.pdf). A Pico bootja, resetje, BOOTSEL módja, tápvesztése és a vezeték bontása alatt is bizonyítani kell a LOW bemeneteket a tényleges motorpanelen. Szükség esetén külső lehúzás kell; feltételezett enable lábra a terv nem támaszkodik.

A LOW bemenet a motor gerjesztésének megszüntetését jelenti, nem pillanatnyi mechanikai megállást. A coast fékútját külön mérni kell. Ha resetig fennmaradó PWM sem fér a megengedett hibareakcióba, külön hardveres kimeneti letiltás szükséges; ezt nem pótolja egy további szoftveres watchdog.

## 6 Firmware és encoderfeldolgozás

A firmware kis, platformfüggetlen C algoritmusmagból és Pico-specifikus PIO/DMA/timer/PWM/USB adapterekből álljon. Ugyanaz az algoritmusmag fusson natív tesztben és a firmware-ben. Új RTOS vagy többmagos keretrendszer nem előfeltétel; az első kiosztás egy bounded, időzített végrehajtás. A második mag később csak mért jitterprobléma miatt válassza le a kommunikációt.

### 6.1 X4 acquisition, X1 port nélkül

A hivatalos Pico substep PIO program adja a nyers X4 countot és az utolsó
átmenet korát. Az átvett számlálóprogram három illegális kétbites ugrást
IRQ-ba vezet; a negyedik a FIFO-full ággal közös. Ezt a PIO1 companion monitor
fedi le: a két számláló és két monitor az RP2350 több PIO-blokkra kiterjedő
szinkron indításával azonos, 13 ciklusos mintavételi fázisban fut. Minden
mintavételezett kétbites ugrás IRQ-t reteszel, normál FIFO-full nem hiba.
A C adapter mindkét PIO IRQ-ját és véges FIFO-timeoutot vizsgál.
A 23. fejezet megkülönbözteti az offline digitális bizonyítást a fizikai
bemeneti szinkronizálás és jelalak még nyitott HIL-kapujától.
A változtatás és licenc a [vendor eredetjelölésben](../../firmware/pico_drive/vendor/UPSTREAM)
szerepel. Nem vesszük át a példa motor-tesztprogramját vagy blokkoló FIFO-helperét.

A Pico mérés egy 32 bites nyers counter körbefordulását signed 64 bites,
boothoz kötött elmozdulássá bontja ki. Az első fázis nem elmozdulás. A skála
az új X4 méter/count; nincs count/4 csonkolás, mesterséges X1 vagy interpolált
raw pozíció. A számláló, a sebesség és a mérési idő külön állapot. Az új
irány első éle számít, sebessége azonban előző azonos irányú időintervallum
nélkül még nem minősített. A teljes kétkerék-snapshot atomi.

A prototípusban a Pico algoritmusmag count/élidő alapú becslése és dt-alapú
FF/PI-je natívan tesztelhető. A négy kalibrációs görbe és a polarity/geometria
átvételekor egyetlen ConfigResolver maradjon a production authority; a teljes
CONFIG-transzfer már a 23.6. pont motorletiltott USB-képébe is be van kötve.
A 23.6. pont motorletiltott image-e generált inicializáló CONFIG-blobot is kap;
ez nem alkalmazott CONFIG, hostjóváhagyást továbbra is külön igényel. Nincs X1
összehasonlító port. A meglévő speed map új PWM-mel való fizikai érvényessége
és a helyi szabályozó hangolása továbbra is külön mérés.

### 6.2 Helyi szabályozás és védelem

Minden helyi ciklus: aktuális MCU-idő → teljes encoder-snapshot → health/határidő ellenőrzése → sebesség/trust → feed-forward/PI → saturation → összetartozó PWM-frissítés. A célpár csak ciklushatáron változhat. Nincs blokkoló USB, fájlírás, flashművelet, printf vagy korlátlan backlog a szabályozási úton.

A két PWM-pár azonos frekvenciával és összehangolt számlálóindítással működjön. A Pico PWM compare értékei hardveresen puffereltek; a két slice frissítésének időzítését és a kétkerék-kimenet eltérését mérni kell. [R3: PWM API](https://github.com/raspberrypi/pico-sdk/blob/079c6f39023649b154152db30f1d781e884879bc/src/rp2_common/hardware_pwm/include/hardware/pwm.h). Irányváltáskor a meglévő fizikai inaktív szakasz követelményét időzített állapotgép tartsa be; motor-driverben nincs blokkoló sleep.

STOP/FAULT, lejárt cél vagy explicit motion-revocation azonnali tiltó ágra megy, nem PI-simításra. A normál, L9 által engedélyezett lassítás külön eset. A helyi védelmi korlát nem emelhet sebességet, nem hosszabbíthat transitiont és nem gyárthat új útvonalat. Egyik kerék biztonságkritikus hibája az első verzióban mindkét kereket letiltja.

Nincs új él álló keréknél: ez önmagában nem encoderhiba. Nem nulla cél és kimenet melletti tartós accepted-edge hiány, hibás időrend, acquisition-stall vagy bizonyított integritáshiba külön helyi hiba. Új snapshot vagy a másik kerék mozgása nem frissítheti a saját kerék liveness idejét. Hiányzó visszacsatolás nem értelmezhető mért nulla sebességként.

A hardveres watchdogot csak befejezett, megfelelő healthű szabályozási ciklus után szabad etetni; a kommunikációs task nem tarthatja életben az elakadt szabályozót. Production buildben debug halt sem állíthatja meg a watchdogot (`pause_on_debug=false`). A watchdog-reset utáni LOW állapot és teljes hibareakció külön HIL-mérés. [R4: watchdog API](https://github.com/raspberrypi/pico-sdk/blob/079c6f39023649b154152db30f1d781e884879bc/src/rp2_common/hardware_watchdog/include/hardware/watchdog.h).

Reteszelt hibában a bizonyítottan futó, LOW kimenetet fenntartó safety-ciklus
etethet WDT-t; a latchelt domainhiba nem indokol végtelen rebootot. Az etetés
a végrehajtás előrehaladását és biztonságos kimenetét igazolja, nem törli a faultot.

### 6.3 X4 sebességbecslés és a későbbi gyorsítás

A baseline offload után 1 ms-os helyi szabályozási periódus a fejlesztési cél. Ez nem hardvergarancia: worst-case ciklusidő, jitter, encoder-információkor, PI-stabilitás és leállítás alapján fogadható el. A 20 ms-os V3 célkiadás és kezdeti feedback-frekvencia ettől külön marad. A gyorsabb PI nem jelent új mérést minden ciklusban.

A 0,161107 mm/X4 count mellett a `countkülönbség / dt` sebességkvantuma
20 ms-nál kb. 0,00806 m/s, 1 ms-nál 0,1611 m/s. Az 1 kHz-es PI ezért nem
alapozható egyetlen 1 ms-os countablakra. A hivatalos PIO count+átmenetkor
referencia rövidítheti az információkésést; a fázisok egyenetlensége és a jelzaj
mérendő. A host meglévő 40–160 ms fitje átmenetileg megmarad, a Pico-mag már
helyi count/élidő becslést használ. Kisebb ablak/gyorsabb PI csak mért követési
hibával, jitterrel és megállítással fogadható el. X4 már a kiindulás, nem későbbi
opció; nincs visszaút X1-re.


## 7 Kapcsolat és kicsi hajtásprotokoll

Egy, a robothoz kötött Pico USB device azonosítás szükséges; az első megtalált `/dev/ttyACM*` nem production identitás. A firmware TinyUSB/SDK-alapú dedikált CDC bináris csatornát használjon; debug kimenet ne keveredjen rá. [R5: hivatalos CDC példa](https://github.com/raspberrypi/pico-examples/tree/0d62f75bafc2c8120d3276c3343d1a9195e909e9/usb/device/dev_multi_cdc). Az USB owner külön hostprocesszben van, bounded parserrel, RX/TX budgettel és nem blokkoló control-oldali mailboxszal. Státuszolvasás nem foglalhatja el a STOP-küldés útját.

| Üzenet | Minimális szerep |
| --- | --- |
| `HELLO` | Protokoll- és firmware-verzió, board identity, friss boot identity, aktuális állapot |
| `TIME_SYNC` | Host/MCU időpontok és a konkrét időillesztés megfigyelései |
| `CONFIG` | Disarmed hajtásparaméterek; alkalmazott drive-config revision és ellenőrzőösszeg |
| `ARM_ZERO` | Új arm-generationhöz kötött explicit engedélyezés, nulla célpárral |
| `GOAL` | Együtt alkalmazandó bal/jobb m/s cél, korlátok, eredeti döntési idő és lejárat |
| `STOP` | Idempotens, reteszelt tiltás; nincs pozitív kimeneti payload |
| `FEEDBACK` | Összetartozó kétkerék-mérés, health és az alkalmazott cél azonosítója |

A frame fix felső méretű, verziózott fejlécből, típusból, hosszból, identity/sequence mezőkből, konkrét payloadból és CRC-ből álljon. Production command/feedback keret kezdeti felső méretcélja 256 byte. A teljes négygörbés config ennél nagyobb lehet: csak disarmed állapotban, korlátos blokkokban, rögzített teljes méretlimittel tölthető; kizárólag a teljes, ellenőrzött paraméterkészlet aktiválható. A parser resync, részleges frame és hibás hossz esetén is bounded legyen. A wire mértékegységei explicit egész értékek: MCU-idő µs, sebesség µm/s, signed 64 bites count; az SI-konverzió a határon történik. A végleges mezőszélesség és overflow-viselkedés a protokollteszt része.

`GOAL` identity: boot identity + host kapcsolatgeneráció + arm-generation + monoton command sequence + drive-config revision. Régi vagy ismételt frame nem újít érvényességet. A host owner csak új, lezárt L12 döntést továbbíthat; nem ismételheti friss sorszámmal a legutóbbi ALLOW-t. A határidő az eredeti döntésből és source-validityből származik, nem a soros küldés idejéből.

A control→owner oldalon legfeljebb egy legújabb, még nem küldött mozgási cél maradjon. STOP felülírja és üríti azt. A már USB-be jutott bájtok átugrására nincs garancia; a rövid frame, bounded küldés, reteszelt STOP és helyi lejárat együttesen adja a hibaviselkedést. Nincs végtelen reliable mozgásparancs-sor. Heartbeat és státuszkérés nem mozgásengedély.

## 8 Időillesztés és mérési feedback

A firmware saját 64 bites monoton időből dolgozik; a Pico SDK `time_us_64()` erre hivatalos felület. [R3: timer API](https://github.com/raspberrypi/pico-sdk/blob/079c6f39023649b154152db30f1d781e884879bc/src/rp2_common/hardware_timer/include/hardware/timer.h). PIO ciklusszámot vagy DMA-mintaindexet a helyi timerhez is igazolt felbontással és folytonossággal kell hozzárendelni. Overflow, stall, újraindulás vagy hibás időalap esetén nincs látszólag folytonos mérés.

A host/MCU időillesztés több, oda-vissza mért időpontból ad offset-/drift-tartományt és mapping revisiont. Nem feltételez szimmetrikus USB-késést. Az uncertainty a szinkron korával növekszik, és a cél teljes jövőbeli lejárati horizontjára is tartalmaznia kell a drift korlátját; a helyi szabályozás közben nem vár szinkronválaszra.

- A host measurement time az eredeti MCU-mérésből származik. Receipt time külön adat. Konzervatív freshnesshez a lehetséges legkorábbi measurement idő használható; a már lezárt snapshot ideje később nem módosulhat.
- Ha egy hostoldali lejárat MCU-időbeli megfelelője `[Dmin, Dmax]`, a Pico legkésőbb `Dmin`-nél járassa le. Az első alkalmazáskor tárolt helyi határidőt egy későbbi clock-update nem tolhatja ki.
- A helyi célhatáridő a hosthatáridő konzervatív megfelelőjének és a helyi maximális cél-élettartamnak a minimuma. Túl nagy uncertainty, hiányzó mapping vagy már lejárt cél nem engedélyez mozgást.
- Új szinkron vagy heartbeat önmagában nem hosszabbítja meg az aktív célt. Új tick sem lépheti túl az eredeti objective vagy átmenet időbeli jogosultságát.

A `FEEDBACK` együtt tartalmazza a snapshot sequence-t, boot/count generationt, MCU capture-időt, mindkét signed countot és távolságot, sebességet/trustot/bizonytalanságot, valódi accepted-edge időt és irányt, acquisition/timing healtht, állapotot/faultot, alkalmazott command sequence-t és tényleges outputot. A host ehhez adja a saját receipt- és mapping-metaadatát; a firmware nem állíthat hostoldali időpontot.

A Pico bounded élhistóriája és a részletes helyi trace nem kerül teljes egészében a control interpreterbe. Oda csak a L3/health számára szükséges kész skalárértékek és bizonyíték kerülnek. Raw debug kizárólag explicit demandre, bounded producer→owner→capture/sidecar útvonalon megy. Snapshot és fitted-edge idő külön fogalom; új acquisition önmagában nem qualified wheel–gyro intervallum. Reset után új count-generation és odometriai baseline kell, nem kitalált elmozdulás. A numerikus timestamp visszafelé lépését nem szabad csendes clampeléssel javítani.

A hostoldali contractot a szükséges állításból kell levezetni: kumulatív count,
boot/count-generation, kétkerék-snapshot, külön becslési ablakazonosság és
időhatárok, uncertainty, continuity/loss és health. **Teljes élhistória szállítása
nem kötelező** a minősített sebesség fogyasztásához. A `GPIO_EDGE_HISTORY`
literal helyett a valóban igazolt MCU-mérési módot fogadja el L3; a host nem
futtat második sebességbecslőt. Teljes estimator-reprodukció csak a külön
debug scope-ból állítható. A 256 byte-os normál keretbe nem illeszkedő opcionális
diagnosztika a debug ágra kerül, a kötelező mezők pontos wire-méretezése P1 kapu.

## 9 Állapotgép és hibareakció

```text
BOOT_SAFE → DISARMED → ARMED_ZERO → ACTIVE
     hiba / STOP / lejárat ───────→ STOP_LATCHED
STOP_LATCHED → explicit törlés, új arm-generation → DISARMED
```

ARM feltétele: ellenőrzött LOW kimenetek, kompatibilis firmware/protokoll, teljes és visszaigazolt config, érvényes clock-mapping, egészséges acquisition és explicit canonical hostengedély. A konfiguráció, üres kapcsolat vagy USB-reconnect nem ARM. Normál nulla cél nem feltétlenül disarm; explicit STOP/FAULT és motion-revocation viszont azonnali tiltás.

Az egészséges `DISARMED` különbözik a hibás device healthtől: a Pico már ekkor publikálhat érvényes encoder-mérést és readiness-t. A host L11 a még nem armed hajtáshoz nulla HOLD-célt ad; az első `ARM_ZERO` csak az ACTIVE lifecycle mellett safety által jóváhagyott L12 zéródöntésből származhat. A nem nulla missioncél addig függőben marad. Az arming visszajelzése egy későbbi input closure-ben válik láthatóvá; addig nincs nem nulla `GOAL`. Így nem keletkezik „nincs ARM, mert nincs healthy feedback; nincs feedback, mert nincs ARM” indulási kör, és nincs transport-owner által önállóan létrehozott engedély. STOP/FAULT alatt arming sincs.

A függő `ARM_ZERO` egyetlen kérelem marad ugyanazzal az identityvel és arm-generationnel, amíg eredmény, STOP vagy fault le nem zárja. Az egymást követő 20 ms-os hosttickek és az esetleges újraküldések nem hozhatnak létre új arm-generationt. A queue átvételi eredménye nem helyettesíti az arming fizikai állapotának feedbackjét.

Az első latched STOP új arm-generationt hoz létre; az ismételt STOP idempotens. Így a STOP előtt kiadott, de úton lévő ARM/GOAL nem indíthat újra. Reset és reconnect után nincs automatikus resume. A host fault/lifecycle állapotot a Pico reteszének feloldása nem oldhatja fel. A technikai rearm csak a meglévő runtime/readiness és CommandGateway eredményeként történhet.

| Esemény | Következmény |
| --- | --- |
| Host/control/USB owner megáll | Cél helyben lejár, mindkét motor LOW, STOP latch |
| USB bontás vagy torlódás | Belső hurok nem blokkol; határidő önállóan érvényesül |
| Régi, duplikált vagy sérült frame | Elutasítás, a meglévő cél élettartama változatlan |
| Config/identity mismatch vagy nem értelmezhető cél | Nincs pozitív alkalmazás; az explicit contracthiba tiltó állapot |
| Encoder acquisition-stall, időhiba vagy lokális safety fault | Mindkét motor LOW és latch; nincs végtelen automatikus recovery |
| Nincs impulzus álló keréknél | Nem device fault; mozgási cél esetén a külön feedback-uncertainty policy dönt |
| Pico-loop elakad, PWM tovább fut | Hardveres watchdog-reset és bizonyított biztonságos boot; teljes idő mérendő |
| Pico reset/brownout/BOOTSEL | LOW bemenetek, új boot/count generation, disarmed indulás |
| Host feedback stale | V3 fail-closed STOP, emellett a Pico céllejárata is működik |

A kimeneti tiltás, a PWM hullámforma megszűnése és a mechanikai megállás három külön mérés.

## 10 Konfiguráció és tervezett source footprint

A meglévő négy configfájl marad a bemenet. Új, konkrét `drive.provider=pico2w` és Pico connection/timing/pinout beállítás kell a strict resolverben. A `pwm_backend=rp1` nem nevezhető át csendesen Pico módra. Az encoder- és motor-provider együtt választott; eltérő fizikai ownerek kombinációját a startup utasítsa el.

A firmware drive-configja a feloldott geometriát, polaritást, négy speed-map görbét, PI/encoder policyt, PWM módot/frekvenciát, fizikai korlátokat és timeoutokat tartalmazza. A host küldi, a Pico verzió és tartomány szerint ellenőrzi, és alkalmazott revisionnel válaszol. Disarmed állapotban atomi configcsere; aktív menet közben nincs curve-, polarity- vagy gaincsere. Nincs kézzel párhuzamosan karbantartott második paraméterforrás.

| Érintett vagy tervezett hely | Változtatás a megvalósításkor |
| --- | --- |
| Két V3 gyökércontract | A helyi drive-loop kivétele, final célkiadás és fizikai alkalmazás/STOP külön határa |
| `v3/contracts/messages.py`, `v3/ports.py` | Konkrét servo payload, eredeti validity, final port szemantikája |
| `v3/layers/l11_actuator_control.py` | Providerhez választott servo-célvalidáció; nincs kettős PI-owner |
| `v3/layers/l12_safety_final.py` | Ugyanazon final safety, sebességcélból mozgásvizsgálat, egy writer-hívás |
| `v3/layers/l3_state_estimation.py`, `v3/adapters/live_encoder.py` | MCU mérési idő/evidence, reset/generation és source-specifikus timebase |
| Új `v3/adapters/pico_drive.py` és `pico_drive_process.py` | Kicsi typed protocol, USB owner, kész feedback és final command proxy |
| `v3/composition/native_control.py`, `motor_output.py`, `v3_hardware_runtime.py` | Egy közös Pico kapcsolat lifecycle-ja; encoder- és motorport injektálása |
| `v3/config.py`, `config_types.py`, `config_hardware.py`, `conf/` | Szigorú provider-/timing-/hardware-validáció és firmware-paraméterfeloldás |
| Új `firmware/pico_drive/` | C algoritmusmag, Pico SDK adapterek, CMake és board target `pico2_w` |
| Capture/replay codec és checkpoint érintett típusai | Új payload és feedback támogatása, régi capture-ek explicit kompatibilitása |
| `docs/CONFIGURATION.md`, `SPEED_PATH_AND_RP1_PWM.md`, `MCAP_EVIDENCE.md` | Megvalósított provider, fizikai átállás és új replay-scope leírása |

A régi capture-ek normalizált outputja offline sinkkel replayelhető; ehhez nem kell RP1 fizikai provider. A régi RP1/GPIO source az átállásig befagyasztott baseline. A Pico fizikai elfogadása után a live RP1/encoder-process wiring, telepítés és kizárólag ezeket szolgáló kód kivezetendő, a releváns robotinvariánsok megtartásával. Átmeneti fizikai rollback csak disarmed, motormentes állapotban, ellenőrzött visszakötéssel és explicit provider-váltással lehetséges; ez nem párhuzamosan fejlesztett termékág.

## 11 Időzítési és leállítási elfogadási keret

| Mennyiség | Kezdeti terv |
| --- | --- |
| V3 tick és célkiadás | 20 ms, megtartva |
| Pico baseline PI/fit ciklus | 20 ms, szemantikai port összevetéséhez |
| Gyorsított helyi szabályozás | 1 ms cél, mért WCET/jitter és újrahangolás után |
| Helyi lejárat/STOP vizsgálata | Legfeljebb 1 ms ütemezési cél, a PI-periódustól függetlenül |
| PWM | Kezdetben 8 kHz és a meglévő decay/polarity |
| Host felé mérési snapshot | Kezdetben 20 ms, eredeti MCU-idővel |
| Maximális cél-élettartam | Motormentes prototípushoz 100 ms kezdőérték; release előtt megengedett megállási távolságból méretezendő |
| Watchdog és clock-uncertainty határ | A fizikai leállítási budgetből és mért driftből méretezendő; nem másolandó automatikusan a régi 250 ms |

Ezek fejlesztési célok. A release paraméterekhez külön bizonyítani kell a megengedett sebesség, összes késleltetés és coast megállás együttese melletti biztonságot. Lejárati út: utolsó jogos cél határideje + helyi felismerés + kimeneti tiltás. Hang út: watchdog felismerés + reset + LOW pinállapot + motorhíd válasz. Sikeres USB-küldésből egyik fizikai határ sem következik.

A teljesítménymérés külön bontsa a PIO/acquisition időt, MCU algoritmus/IRQ időt, USB transportot, host collector/closure időt, Pi 5 CPU/GIL/scheduler hatást és L0–L12 futásidőt. A fő cél bizonyítéka: Pi 5 terhelése vagy USB-késés nem változtatja meg a helyi ciklus időzítését; lejárt céllal mégsem marad pozitív kimenet.

## 12 Egységes prioritás, függőségek és kilépési feltételek

Sorrend: **P0 → P1 → P2 → P3 → P4 → P5 → P6**. Az offline LiDAR-kutatás
és fixture-előkészítés előre elvégezhető; production drivercsere P3 után indul.
A motormentes fejlesztéshez P3 fizikai része nem előfeltétel: P4–P5 virtuálisan
folytatható, a fizikai release azonban mindkét hardveres kaput megköveteli.

| Prioritás / csomag | Konkrét eredmény és owning hely | Hol végezhető? | Kilépési feltétel |
| --- | --- | --- | --- |
| P0 — baseline és határok | Aktív négy config, source-ref, teljes/hiányos MCAP-készlet, mértékegység- és állapottulajdonos-leltár; 4./17. fejezet contractdeltái; kapcsolási terv és megállási budget | PC, meglévő artifactok; bekötés ellenőrzése motor nélkül | Minden követelmény source/config/evidence vagy explicit nyitott kérdés; nincs RP1-fejlesztési tétel; protokoll és tiltóút reviewelhető |
| P1 — offline hajtásmag | `firmware/pico_drive/`: natívan fordítható X4 algoritmusmag, hivatalos substep PIO-adaptáció, parser/állapotgép/időillesztés | PC; kezdeti dependency-letöltés után hálózat nélkül | Count/irány/state exact; fit/PI referencia max. abszolút eltérés `1e-6` azonos egységben, eltérő floating-point buildnél dokumentált tolerancia; faultmátrixban nulla jogosulatlan célalkalmazás |
| P2 — Pico motormentes HIL | PIO/PWM/USB adapter, valódi pinjelek, reset/watchdog/host-kill/flood; meglévő encoder-probe és capture illesztése | Egy Pico + jelgenerátor/logikai analizátor; motorhíd kimenete leválasztva | A 13./20. fejezet terhelési és időzítési feltételei teljesülnek; biztonságos LOW boot/brownout/BOOTSEL; két kerék együtt vizsgálva |
| P3 — V3 Pico-integráció | Új typed cél/feedback, host L11 egyszerűsítés, L12 permit/STOP, L3 idő/generation, strict config; C magot használó opcionális simulator-sink | PC/ROS és motormentes Pico; külön fizikai kalibráció | `r test release`, célzott packok, teljes V3 replay, régi capture-kompatibilitás, virtuális faultok; fizikai részhez 20. fejezet motor-/fékútgate |
| P4 — LiDAR-driver és idő | Pinnelt SLAMTEC SDK kis C ABI adapterrel a meglévő LiDAR-owner processzben; C1 azonosítás/mód/health/időforrás; `rplidar_c1.py` live parser kiváltása | PC fixture + motormentes C1 | A 18. fejezet szemantikai/time/coverage A–B kapui; nincs két serial owner vagy újrajátszáskor device-open |
| P5 — teljes LiDAR-adatút és fúzió | Közvetlen safety/raw/ROS ág, egyszeri geometria/deskew; meglévő L3, SLAM map–odom és Nav2 integráció | MCAP + production ROS simulator; szenzoros hardverellenőrzés motor nélkül | Timestamp/frame/extrinsic/coverage konzisztens; drop/delay/process-loss fail-closed; map-save/load/eltérő kezdőhely regresszió átmegy |
| P6 — közös AMR-elfogadás és takarítás | Kalibrált teljes envelope, room/corridor/akadály/recovery/restart; utána régi fizikai provider és felesleges másolatok törlése | Offline holdout, majd külön engedélyezett fizikai mérés | 20. fejezet pontosság/stabilitás/megállás; nincs rejtett resume, hamis MATCH vagy aktiválatlan fallback; docs a megvalósult source-szal együtt frissül |

P3 eredménye külön legyen **szoftveresen integrált** és **fizikailag elfogadott**.
P4 kezdéséhez az előbbi elegendő; a Pico fizikai hibái a LiDAR-cserével nem
minősülhetnek megoldottnak. Az X4 kötelező kiindulás. Az 1 kHz, EKF-csere és új collision node csak
akkor kerül a kötelező scope-ba, ha a mérés az AMR-célhoz szükségesnek mutatja.

A firmware build/feltöltés motor-output nélkül történjen; aktív menet közben
nincs flash vagy OTA. Ez a terv nem ad fizikai mozgásengedélyt. Váratlan safety-,
health-, fault- vagy timing-eredmény után nincs automatikus live ismétlés.

## 13 Tesztek és replay

A [pytest policy](../PYTEST_POLICY.md) és a canonical `./r test` út érvényes. Az implementáció közös typed boundaryt, L11/L12-t, composition rootot és aktív konfigurációt érint, ezért a megvalósítás elfogadásához `./r test release` is kell. Új implementációs packteszt nem válik automatikusan permanent gate-követelménnyé.

Közvetlen fejlesztői evidence: a jelenlegi encoder velocity/notification/counter, motor PWM és RP1 tesztek releváns invariánsai; új Pico parser/deadline/state, határidős command, kétkerék-fault és transport tesztek. Az új provider nem örökölheti mechanikusan a korábbi helper- vagy tuningassertionöket. Külön szükséges a LiDAR gate sebességcél melletti tesztje és a régi normalizált payloadtól való egységbeli elválasztás.

A 15. fejezet referenciaelemzése alapján a motorokról leválasztott HIL kötelező terhelési esetei:

| Terhelés vagy fault | Bizonyítandó eredmény |
| --- | --- |
| Két encoder együtt a méretezett maximális élfrekvencián, rögzített tartalékkal; zajos burstök | Count/irány/idő helyes; nincs IRQ- vagy backlog-starvation; túlcsordulás felismerhető és tilt |
| Host nem olvas USB-t; RX-flood; részleges/hibás frame; szándékos 100–200 ms kommunikációs késés | Bounded memória és feldolgozás; a helyi control/safety nem vár a kommunikációra |
| Parancskiadó megáll, miközben a kapcsolat és státuszforgalom él | Eredeti célhatáridő lejár; a heartbeat, debug és státusz nem tartja fenn a mozgást |
| Későn beérkező, új sorszámú GOAL; STOP után régi ARM/GOAL | Lejárt vagy korábbi generationhöz tartozó cél nem alkalmazható; függő ARM ismétlése idempotens |
| Szabályozó előrehaladása megszűnik, miközben a kommunikáció még működhet | A watchdog nem etethető puszta kommunikációval; a valódi kimenet a rögzített hibahatáron belül LOW |
| Változó dt, kimaradt ciklus, telítés → nulla → irányváltás | Meghatározott időzítési fault, anti-windup és integrátor-reset; nincs korlátlan integrállépés vagy újraindulási rántás |

A szoftveres log mellé a tényleges PWM/IN jelek független időmérése kell. A 20 ms-os baseline PI, az 1 ms-os safety és a későbbi 1 ms-os PI eredménye külön közlendő; átlagos frekvencia egyiknél sem helyettesíti a legrosszabb ciklusidőt és jittert.

**V3 replay:** a lezárt Pico feedback, mapping revision/uncertainty, capability-state, source validity és kezdeti V3 state/config alapján ugyanazt a final célpárt és engedélyt adja. Visszajátszáskor sem USB, sem motorvezérlő nem indul. Resetnél a counter-generation és odometriai újrabázisolás megőrzendő.

**Firmware replay:** helyi encoderesemények, idő, fogadott célok/STOP/config és induló algoritmusállapot alapján a C mag reprodukálja a belső döntéseket és outputot, rögzített numerikus toleranciával. A 20 ms-os host capture önmagában nem rekonstruálja az összes 1 ms-os PI/PWM-lépést. Ehhez külön, bounded firmware-debug scope kell, közvetlen capture útvonalon.

Releváns capture esetén a [natív Replayer és közvetlen MCAP-olvasó](../MCAP_EVIDENCE.md) használatos. Exact V3 MATCH nem bizonyítja a fizikai fékutat vagy a firmware worst-case idejét. Hiányos debug scope-ból nem állítható teljes MCU-hurok-reprodukció.

## 14 Megvalósítás előtt lezárandó kérdések

- Tényleges encoder-kimeneti jelszint és jelalak, panellehúzások, végleges Pico pinout és táp/USB kialakítás.
- A PIO/acquisition kiválasztott időfelbontása, garantáltan felismerhető legrövidebb állapot, FIFO-tartalék, X4 fázis/zaj/reversal és az IRQ-latch határeseteinek eredménye.
- Megengedett motor- és hosthiba utáni elmozdulás; ebből a cél-élettartam, watchdog és fizikai tiltóút követelménye.
- Mért MCU↔host időillesztési uncertainty és a lezárt feedbackre alkalmazható freshness-határ.
- Az új PWM-mel használható kalibráció és a rövidebb helyi ciklushoz elfogadható PI/becslő hangolás.

A bekötés/jelszint, acquisition és kommunikáció alapmérései motor-output nélkül vizsgálhatók. A tényleges coast-fékút és motoros kalibráció külön mozgási engedélyhez kötött mérés. A kapcsolási terv, protokoll és firmware mag elkészítéséhez nem szükséges előre megengedett robotmozgást feltételezni.

## 15 Külső referenciaarchitektúrák értékelése

**A Linorobot2 és a KUKA iDo kutatása egyaránt segíti a tervezést.** A 2025-ös iDo munka különösen közeli hardveres precedens, a Linorobot2 pedig közvetlenül olvasható firmware-referencia. A megvalósítás authorityja továbbra is az R2B4 source és contract, a hardver lehetőségeié a Raspberry Pi/TI dokumentáció.

A forrásellenőrzés időpontja 2026-11-25. Az alábbiak a projektgazdák saját repositoryi, a gyártó saját dokumentációja és az egyetem eredeti dolgozatai. Az iDo-dolgozatok kutatási eredmények, nem KUKA által kiadott vezérlőspecifikációk. A 2023-as anyag történeti hibatanulság; nem aktuális RP2350-teljesítményadat.

| Referencia | Ellenőrzött bizonyíték | Felhasználás az R2B4 tervében |
| --- | --- | --- |
| Linorobot2 hardware, `jazzy`, `fbbbb922f4bd778e23268210b7bd7a6ac4c75d83`, 2026-10-31 | Pico 2 W build target; PIO encoder; helyi encoder→PID→motor út; 20 ms timer és 200 ms stale-command vizsgálat | Driver-/encoder-határ, board target, paraméterezés és helyi lejárat összehasonlítási alapja; 6–7. fejezet |
| Mol, KUKA iDo, 2023, 6.2.1, nyomtatott 27–28. oldal | Az Arduino encodermegszakításai körülbelül 17 000 tick/s mellett elvették a főloop futását; a leírás szerint a motorparancs beragadhatott | Encoderterhelés, control-elakadás és fizikai watchdog-reakció kötelező tesztje; 13. fejezet |
| Vargas Cruz, KUKA iDo, 2025, 4.3 és 5.2.4–5.2.6 | Pico 2 W/RP2350, hivatalos Pico SDK/CMake, helyi PID, bumper-retesz és parancstimeout; mért átlag 83 Hz a célzott 100 Hz helyett | Az egy MCU-s hajtás és a táp-/jelszintillesztés közeli referenciája; külön WCET/jitter és hibateszt szükséges |
| ROBOTIS TurtleBot3/OpenCR és DYNAMIXEL XL430 gyártói anyag | A host/OpenCR célsebességet ad, a DYNAMIXEL saját belső PI-je PWM-et képez és állapotot ad vissza | Typed cél és ténylegesen alkalmazott állapot elkülönítése; 4. és 7. fejezet |

### 15.1 Linorobot2: átvehető minták és eltérő követelmények

A [`platformio.ini` Pico 2 W célpontja](https://github.com/linorobot/linorobot2_hardware/blob/fbbbb922f4bd778e23268210b7bd7a6ac4c75d83/firmware/platformio.ini#L362) ténylegesen létezik. A [`PICO` encoderág](https://github.com/linorobot/linorobot2_hardware/blob/fbbbb922f4bd778e23268210b7bd7a6ac4c75d83/firmware/lib/encoder/encoder.h#L80) `PioEncoder` számlálóból, két lekérés közti countkülönbségből és `micros()` időből számít RPM-et. Ez hasznos perifériareferencia; a teljes időbélyegzett élhistóriát és az R2B4 acceptance/trust szabályait nem valósítja meg. Az egyciklusos sebességbecslés kvantálási korlátját a 6.3 fejezet számszerűsíti.

A [`firmware.ino`](https://github.com/linorobot/linorobot2_hardware/blob/fbbbb922f4bd778e23268210b7bd7a6ac4c75d83/firmware/src/firmware.ino#L269) kommunikációs állapotgépe pinget és executorfuttatást végez; a 20 ms-os control callback ugyanott hívja a `moveBase()` és `publishData()` függvényeket. A 100 ms-os API-timeout paraméterekből nem következik, hogy minden hívás ennyit blokkol; a közös végrehajtás azonban nem igazolja a szabályozás határidejét kommunikációs hiba alatt. Az R2B4 helyi controlja és safetyje ezért külön időkeretet kap, a transport minden lépése bounded.

A [`PID::compute()`](https://github.com/linorobot/linorobot2_hardware/blob/fbbbb922f4bd778e23268210b7bd7a6ac4c75d83/firmware/lib/pid/pid.cpp#L27) ciklusonként összegez hibát és számít hibakülönbséget, explicit dt nélkül. Ez rögzített periódushoz hangolható diszkrét szabályozás; változó tényleges periódus mellett külön vizsgálat kell. Kódja/gainjei nem cserélhetik le ellenőrzés nélkül az R2B4 dt-alapú PI-jét és anti-windupját. A 200 ms-os, fogadáskor újraindított timeout helyett az eredeti céllejárat marad. A [`Generic2` motoradapter](https://github.com/linorobot/linorobot2_hardware/blob/fbbbb922f4bd778e23268210b7bd7a6ac4c75d83/firmware/lib/motor/default_motor.h) PWM+IN-A+IN-B interfésze sem azonos a két IN-es DRV8871-gyel.

A referencia buildje Arduino/PlatformIO-ra, külső encoderkönyvtárra és micro-ROS-ra épül; ezek a Raspberry Pi által kiadott SDK-n kívüli függőségek. E referencia nem indokol middleware-cserét: az R2B4 első firmware-je továbbra is hivatalos Pico SDK + kis USB CDC hajtásprotokoll. Az odometriai authority az L3-ban marad; a firmware referencia-odometriája legfeljebb külön diagnosztika lehet.

### 15.2 KUKA iDo: közeli hardver, behatárolt mérési bizonyíték

A [2025-ös eredeti dolgozat](https://essay.utwente.nl/fileshare/file/108544/vargas2025msc.pdf) 4.3 fejezete Pico 2 W/RP2350-t nevez meg. A [szerző portfóliója](https://jesusvargas.studio/projects/low-level-control) Pico W/RP2040-t ír; ezt a forráseltérést nem szabad elhallgatni. A jelen összevetés a részletes dolgozat hardverazonosítására épül. Az említett GitLab firmware-forrás itt nem volt ellenőrizhető, ezért a kutatás implementációs állításait nem tekintjük source-szal igazolt real-time garanciának.

A dolgozat 5.2.6 tesztje a parancskiadó megszakítását vizsgálta tovább futó micro-ROS agent mellett, 200 ms-os cél-nullázással. Ez nem igazolja a teljes host-/USB-/MCU-hang vagy a LOW00 tiltás határidejét. Az R2B4-ben a lejárat közvetlen tiltás és latch; az újracsatlakozás külön engedély nélkül nem indít hajtást. A 83 Hz-es átlag pedig nem bizonyít 1 kHz-es ciklust vagy legrosszabb időt.

A [2023-as eredeti dolgozat](https://essay.utwente.nl/fileshare/file/97166/Mol_BA_EEMCS.pdf) starvation-hibájából a bizonyítandó követelmény: nagy encoder-/kommunikációs terhelés és megszűnő új célok mellett sem maradhat korlátlan ideig PWM. Ezt a 13. fejezet motormentes terhelési és watchdog-mérései fedik le. A 17 000 tick/s nem a Pico méretezési frekvenciája.

### 15.3 Hasonló gyártói referencia: TurtleBot3/OpenCR

Az [OpenCR kétkerék-sebességírója](https://github.com/ROBOTIS-GIT/OpenCR/blob/68ec75d8a400949580ecf263e0105ea9743b878e/arduino/opencr_arduino/opencr/libraries/turtlebot3_ros2/src/turtlebot3/turtlebot3_motor_driver.cpp#L190) közös SyncWrite csomagban küldi a két motor célsebességét; ebből nem következik egyidejű fizikai alkalmazás. Az [XL430 gyártói velocity-loop leírása](https://emanual.robotis.com/docs/en/dxl/x/xl430-w250/#velocity-pi-gain76-78) külön kezeli a célsebességet, belső PI/PWM-et és a mért állapotot. Ez jó példa az intelligens aktuátorhatárra; itt a belső szervót maga a DYNAMIXEL tartalmazza, az R2B4-ben a Pico valósítja meg a meglévő motorhidakhoz.

A [gyártói bus-watchdog](https://emanual.robotis.com/docs/en/dxl/x/xl430-w250/#bus-watchdog98) kommunikációs aktivitást figyel. Az R2B4 ezzel szemben az új, érvényes mozgáscél hiányát is felismeri: működő státuszforgalom mellett sem élhet tovább a régi cél. A konkrét buszprotokollt, gainértékeket és fékezési viselkedést nem vesszük át.

## 16 Hivatalos és elsődleges megvalósítási források

A Raspberry Pi és TI forrásai a hardver/SDK lehetőségeit támasztják alá; a projekt- és egyetemi források összehasonlítási alapok. A fenti kiosztás, állapotgép, protokoll és timingbudget R2B4-tervezési döntés.

- **[R1] Raspberry Pi:** [Pico 2 W adatlap](https://datasheets.raspberrypi.com/picow/pico-2-w-datasheet.pdf), 2026-11-19-i build. Board pinout, 3,3 V I/O, USB és tápellátás.
- **[R2] Raspberry Pi:** [quadrature_encoder_substep](https://github.com/raspberrypi/pico-examples/tree/0d62f75bafc2c8120d3276c3343d1a9195e909e9/pio/quadrature_encoder_substep). Helyi count/irány/átmenetkor, egy SM/encoder, 32 utasítás; a bounded kiolvasás és integritásfelügyelet R2B4-adaptáció.
- **[R3] Raspberry Pi:** [SDK hardware API](https://www.raspberrypi.com/documentation/pico-sdk/hardware.html); ellenőrzött SDK-ref `079c6f39023649b154152db30f1d781e884879bc`, [PWM](https://github.com/raspberrypi/pico-sdk/blob/079c6f39023649b154152db30f1d781e884879bc/src/rp2_common/hardware_pwm/include/hardware/pwm.h), [timer](https://github.com/raspberrypi/pico-sdk/blob/079c6f39023649b154152db30f1d781e884879bc/src/rp2_common/hardware_timer/include/hardware/timer.h).
- **[R4] Raspberry Pi:** [watchdog API](https://github.com/raspberrypi/pico-sdk/blob/079c6f39023649b154152db30f1d781e884879bc/src/rp2_common/hardware_watchdog/include/hardware/watchdog.h). Resetfelület; nem teljes motorleállítási garancia.
- **[R5] Raspberry Pi:** [SDK/TinyUSB CDC példa](https://github.com/raspberrypi/pico-examples/tree/0d62f75bafc2c8120d3276c3343d1a9195e909e9/usb/device/dev_multi_cdc). A saját bounded hajtásprotokollhoz felhasználható USB-példa.
- **[R6] Texas Instruments:** [DRV8871 aktuálisan közzétett adatlap, Rev B](https://www.ti.com/lit/ds/symlink/drv8871.pdf), különösen a H-bridge igazságtábla. A tényleges motorpanel kapcsolása külön ellenőrizendő.
- **[R7] Linorobot projekt:** [linorobot2_hardware, ellenőrzött jazzy commit](https://github.com/linorobot/linorobot2_hardware/tree/fbbbb922f4bd778e23268210b7bd7a6ac4c75d83). A 15.1 fejezet a konkrét build/encoder/PID/motor/firmware fájlokra mutat. Projektgazdai forrás, nem Raspberry Pi gyártói támogatási ígéret; buildet és hardvertesztet itt nem futtattunk.
- **[R8] University of Twente, G. Mol, 2023:** [Developing a platform for the KUKA iDo social robot](https://essay.utwente.nl/fileshare/file/97166/Mol_BA_EEMCS.pdf), különösen 6.2.1. Történeti encoder-ISR-starvation és helyi vezérlés.
- **[R9] University of Twente, J. M. Vargas Cruz, 2025. augusztus:** [Towards a modular and easily reconfigurable robotic platform](https://essay.utwente.nl/fileshare/file/108544/vargas2025msc.pdf), 4.3, 5.2.4–5.2.6 és C függelék. Pico 2 W-s low-level board, firmware-felépítés és a közölt mérések határai.
- **[R10] ROBOTIS:** [OpenCR ellenőrzött master commit](https://github.com/ROBOTIS-GIT/OpenCR/tree/68ec75d8a400949580ecf263e0105ea9743b878e), 2023-08-01; [XL430 gyártói kézikönyv](https://emanual.robotis.com/docs/en/dxl/x/xl430-w250/), 2026-11-25-én ellenőrizve. Referencia a cél–szervo–feedback határhoz, nem R2B4 motor-driver implementáció.

## 17 Source-first rendszerkép és a V3 egyszerűsítése

### 17.1 Mihez csatlakozik a refaktor?

Az alábbi láncokat a jelenlegi source-ban ellenőriztük. A hozzájuk tartozó
teszt fejlesztői bizonyíték, nem önmagában production-wiring igazolás.

| Symbol → hívó/wiring → aktív config | Következmény / célzott meglévő ellenőrzés |
| --- | --- |
| `WheelActuatorController` → [native control composition](../../v3/composition/native_control.py) → [L11](../../v3/layers/l11_actuator_control.py); `wheel_pi`, speed map és sensor-policy | A host ma ténylegesen FF/PI-t futtat. A Pico céladapterének bevezetésekor ezt kell megszüntetni, nem mellé tenni még egy hurkot. [PWM contract teszt](../../tests/packs/core/test_v3_motor_pwm_contract.py) |
| `FinalSafetyGate.finalize/_lidar_stop` → ugyanaz a composition → `NativeMotorOutputComposition` → `NativeMotorWriter` → `Rp1MotorFrameSink`; `motor.pwm_backend=rp1` | L12 ma normalized duty-t ír, a mozgásvizsgálat nullatesztje is ehhez kötött. A typed sebességcél és az enqueue/apply különválasztása kötelező. [L12 testkörvonal](../../tests/packs/feature/test_v3_lidar_body_clearance.py), [writer timing](../../tests/packs/feature/test_v3_motor_writer_timing.py) |
| `ProcessEncoderSource` → [hardver input owner](../../v3_hardware_runtime.py) → `lgpio` callback/fit → L3/L11; X4, 20 ms publikálás | A callback-processz a Pico saját acquisitionjával megszűnik. A callback-latency mezők nem nevezhetők át MCU-mérésnek. [Encoder adapter](../../v3/adapters/live_encoder.py), [counter](../../v3/adapters/counter_encoder.py) |
| `NativeRplidarC1` → `open_native_lidar_port` → [process_lidar_factory](../../v3_process_runtime.py) / [ProcessLidarPort](../../v3/adapters/process_lidar_port.py) → compact input + raw evidence + SLAM datagram | Saját Python standard 5-byte parser, host receipt alapú pontidő, midpoint scan, processzhatáron már külön raw ág. A driver cserélendő, a meglévő szétválasztás újrahasznosítandó. [Driver](../../tests/packs/feature/test_v3_rplidar_c1.py), [process edge](../../tests/packs/feature/test_v3_latest_lidar_backend.py) |
| L3 `_PoseFilter` → [StateEstimator](../../v3/layers/l3_state_estimation.py) → completed local odom → [SLAM bridge](../../v3/slam_toolbox_bridge.py) → Nav2; `global_backend=slam_toolbox` | Már van egy lokális, ötdimenziós wheel/IMU EKF és külön map–odom alignment; nem hiányzó fúziós rendszert kell nulláról építeni. [EKF/alignment](../../tests/packs/feature/test_v3_single_ekf_map_alignment.py) |

A [hardverconfig](../../conf/hardver.json) BNO055-öt, 460800 baud C1-et, a
[vezérlésconfig](../../conf/vezerles.json) 20 ms V3/encoder/IMU inputütemet,
NDOF módot, 0,10 m LiDAR body-clearance küszöböt és 0,45 m/s Room Cruise capet
választ. A LiDAR 20 ms-os **pollja nem 50 Hz-es fizikai scan**. Az affinity
listák megvannak, de `runtime_affinity.enabled=false`; CPU-izoláció nem
állítható pusztán a listákból. Egyik configérték sem fizikai teljesítménygarancia.

Újrahasznosítandó friss eredmények:

- **November 18–19:** encoder integrity/liveness és a raw debug visszaszorítása;
  a [történeti minimális probe](20261119_encoder_minimal_probes.md)
  konkrét hibakeresési tudás. A notification-stall és a tracking kerék terhelése
  külön nyitott ok; a Pico nem bizonyítja automatikusan a mechanika javulását.
- **November 29, `96fb52a`/`6505acf`:** közvetlen MCAP-reader, bounded projekció,
  közös read-session, strict replay-batch/verifier, interop és virtuális ROS smoke.
  [Eredmény és korlát](20261129_agent_infrastructure_refactor.md).
  Nincs új EVI, adatbázis, scheduler vagy export-előfeltétel.
- **November 29, `20c7475`/`1f038e8`:** SLAM natív map save/load/continuation,
  tartós map-id, külön graph revision, indulási hint és eltérő kezdőhelyes
  szimuláció. Ezeket kell megtartani; az ATLAS/saját térképrendszer nem tér vissza.
  [Meglévő négy virtuális futás](../SLAM_TOOLBOX_INTEGRACIO.md#ellenőrzési-határ).

Ezek a hivatkozott korábbi futások, itt nem újrafuttatott live bizonyítékok.
Az 5 Hz-es régi capture alkalmas lehet hibakeresésre, teljes replayre továbbra sem.

### 17.2 A rétegek végleges felelőssége

```mermaid
flowchart LR
  C[CommandGateway] --> H[Pi: mission / Nav2 acceptance / L8–L10]
  H --> A[Host L11: typed kerékcél]
  A --> S[L12: safety + rövid engedély]
  S --> U[USB owner: egy célpár]
  U --> M[Pico: helyi gate + FF/PI + PWM]
  E[Két encoder / PIO] --> M
  M --> F[Időzített count / velocity / health]
  F --> I[Input closure / L2–L3]
  I --> H
  L[C1 owner: nyers mérés] --> I
  I --> S
  L --> R[SLAM Toolbox / Nav2]
  R --> H
```

| Határ | Döntés a megvalósításhoz |
| --- | --- |
| L0–L2 | Megmarad a mérés/admission/closure; device-idő és receipt külön. A Pico és LiDAR külön ütemű, ismételt snapshot nem új mérés. |
| L3 | Egy lokális fúziós owner és egy map–odom alignment; MCU countot és minősített sebességet fogyaszt. Nem tartozik a motor szervóhurkába. |
| L4–L8 | SLAM/Nav2 a meglévő edge; V3 a mission- és guidance-elfogadás ownere. Full Nav2 mellett nincs második natív map/path tracker. |
| L9–L10 | Egy fizikai sebesség/gyorsulás/envelope és chassis→wheel átalakítás. A Pico biztonsági clamp csak szűkíthet; nincs új, egymással versengő normál rámpagenerátor. |
| L11 | Logikai aktuátor-alrendszer: a stateful FF/PI/encoder estimator a Picón; a hostoldali rész kicsi typed target-adapter. Nincs host integrátor, host missing-edge servo-watchdog vagy második calibration map végrehajtás. |
| L12 | Hostoldali felügyeleti safety, lifecycle és célhoz kötött permit. Egy tickben egy final célpár/STOP. A tényleges fizikai alkalmazás és helyi hibavédelem a Picón történik. |
| Runtime/observation | USB és LiDAR technikai ownerek; kész kompakt input a controlnak, raw közvetlenül a meglévő capture sidecarnak. Nem lesz új pozitív command authority. |

A változó szabály: a „minden motorállapot és safety ugyanabban a TickEngine-ben”
helyett **egy host döntési lánc és egy autonóm, korlátozott aktuátor** működik.
Az L11 servo-state elhelyezése valódi új ownership-szabály, nem authority-free
compute-worker kivétel. Az async contractban az MCU külön időzítési/hibatartomány;
a „legfeljebb egy write/tick” a host célkiadására vonatkozik. Fizikai STOP-ra
véges, mért határidő kell, nem azonnali USB-hatást feltételező állítás.

A rétegszámozás nem indokol külön objektumot, processzt vagy codecet minden
lépéshez. A tiszta host L10/L11 adapter közös modulba szervezhető; a L7–L10
általános újraírása nem feltétele a Pico-integrációnak. A két gyökércontract
4. és 17. fejezet szerinti módosítása P3-ban, az érintett source-szal együtt
történjen. A terv nem tartja fenn a Linux-motorhurok kényszerét, és nem írja
előre át megvalósultként a hatályos rendszerleírást.

### 17.3 Watchdogok és a ténylegesen alkalmazott állapot

| Detektor / owner | Mit figyel? | Reakció és korlát |
| --- | --- | --- |
| L12 / host | Lifecycle, friss szenzor, guidance/mission validity, LiDAR body-clearance | STOP/revocation; az eredeti source-határidő nem újul receiptből. Linux-hang esetén önmagában nem véd. |
| Pico command lease | Új, még jogos final cél hiánya; élő státuszforgalom mellett is | Mindkét kimenet LOW, latch. Nem egyszerű USB-activity watchdog. |
| Pico helyi health | Saját kerék accepted-edge életképessége terhelés alatt, acquisition progress, idő/overflow, konfiguráció | Közös kétkerék-tiltás. Disabled vagy nulla célú állás nem missing-edge fault. |
| Pico deadline monitor | Cikluselőrehaladás/WCET, safety ütem | Tiltás; elakadt vagy IRQ-t is blokkoló kód esetén a hardveres WDT marad. |
| Pico hardveres WDT | A kritikus helyi munka befejezése; nem egy önjáró timer/USB heartbeat | Reset + igazolt LOW boot. Nem független MCU-hiba ellen védő safety controller. |
| Host supervisor | USB/LiDAR/ROS processzhalál és bounded technikai recovery | Health/HOLD/STOP; pozitív motorengedélyt nem gyárthat. Pico módban az RP1 zero-watchdog kivezethető. |

L12 tiltása után az integrátor és liveness a **tényleges végrehajtási állapothoz**
igazodik a Picón; nem a host egy korábbi nem nulla kívánságához. Ez megszünteti
a „LiDAR STOP → tovább váró L11 → missing-edge FAULT” téves okozati láncot.
Normál nulla cél, recoverable sensor HOLD, explicit cancel és MCU-fault külön
typed ok. Minden letiltás nulláz; csak az engedélyezett, újraellenőrzött host
policy kérhet később rearmot. Lease/WDT/reset után nincs automatikus resume.
Recoverable LiDAR-HOLD folytatása is új, friss cél és sikeres revalidáció;
reteszelt MCU-faultot nem old fel.

## 18 Pico után: a C1-driver és a teljes LiDAR-adatút

### 18.1 Kutatási döntés: gyártói SDK, szűk helyi adapter

Első választás a [SLAMTEC C++ SDK](https://github.com/Slamtec/rplidar_sdk/tree/99478e5fb90de3b4a6db0080acacd373f8b36869)
egy kis C ABI adapterrel a **meglévő LiDAR-owner processzben**, a Python
packet parser helyén. Fix kapacitású natív scan-buffer, explicit élettartam,
bounded lekérdezés és idő/health metadata elegendő; a control nem kap C pointert.
Ez nem igényel új processzt vagy C++↔Python IPC-protokollt. Külön natív
owner-bináris csak mért, másként nem megszüntethető előny esetén indokolt,
ugyanennek a portnak a helyén, nem második driverként.
A C ABI nem enged át C++ exceptiont vagy már újratöltött bufferre mutató
referenciát; a downstream snapshot immutable. Kapacitás, visszaadott elemszám,
truncation és overflow validálandó, a close/reconnect ideje bounded. ABI-verzió,
SDK-ref, scan-mode és az időforrás a meglévő capture metadata része legyen.
A gyártó C1/Linux támogatást közöl. A serial kezelés, standard/express csomagok,
health és scan-mode lekérdezés újrahasznosítandó; új C1 packet parser nem készül.
Az SDK BSD-2-Clause és a demoalkalmazások GPLv3 licence külön kezelendő a
[gyártó leírása](https://github.com/Slamtec/rplidar_sdk/blob/99478e5fb90de3b4a6db0080acacd373f8b36869/README.md) szerint.

Az alternatíva a gyártói [`sllidar_ros2`](https://github.com/Slamtec/sllidar_ros2/tree/34300099fadfc772965962dec837bf436706188f).
Pinnelt [C1 launchja](https://github.com/Slamtec/sllidar_ros2/blob/34300099fadfc772965962dec837bf436706188f/launch/sllidar_c1_launch.py)
460800 baud/Standard módot ad; ez egyezik a jelenlegi baudrate-tel. A
[node](https://github.com/Slamtec/sllidar_ros2/blob/34300099fadfc772965962dec837bf436706188f/src/sllidar_node.cpp)
a `grabScanDataHq` hívás körüli hostidőből és rendezett pontokból épít scan-t.
Ez önmagában nem igazolja a fizikai első sugár idejét. Egy további ROS→native
visszaút és a safety DDS-függése nélkül a közvetlen SDK-adapter kisebb változás.
Ha a motormentes A–B mérés szerint a gyári node kis adaptációval ugyanazokat a
követelményeket teljesíti kevesebb fenntartott kóddal, P4-ben az választható;
két production driver vagy két serial olvasó akkor sem marad.

A jelenlegi SDK [időbélyeges API-ja](https://github.com/Slamtec/rplidar_sdk/blob/99478e5fb90de3b4a6db0080acacd373f8b36869/sdk/include/sl_lidar_driver.h#L439),
`grabScanDataHqWithTimeStamp`, a scan első node-jához tartozó host-domain µs
értéket ad. Hardware timestamp nélküli modellen ezt az SDK becsli. **A C1
hardveres timestamp-képessége és a konkrét firmware időpontossága itt nem
bizonyított.** Az SDK óraepochját/folytonosságát, delay-kompenzációját és az
adat eredetét is ellenőrizni kell; az µs mező nem automatikusan a Python
`monotonic_ns` ezredrésze. Típust/serialt/firmware-t/healtht/támogatott módokat
csatlakozáskor kell rögzíteni, stabil by-id identitással; az első `/dev/ttyUSB*`
vagy by-id eszköz kiválasztása a Pico megjelenése után különösen hibás lehet.

### 18.2 Egy acquisition, három fogyasztási ág

```text
C1 → meglévő LiDAR-owner + SLAMTEC SDK → eredeti scan + idő/quality/generation
                         ├→ közvetlen BODY_OUTLINE safety → compact input → L12
                         ├→ bounded geometria/deskew → LaserScan → SLAM / Nav2
                         └→ eredeti raw + feldolgozási lineage → meglévő MCAP sidecar
```

A safety nem vár SLAM-re, posegraphra, Nav2-re vagy a recorderre. A közös
reader továbbra is közös hibaforrás: stall/loss esetén a freshness gate tilt.
Kemény serial/SDK-hiba vagy elégtelen irányfedettség az érintett capabilityt
azonnal UNKNOWN/DEGRADED állapotba teszi; a régi szabad szektor nem frissül.
Normál, nem blokkoló „még nincs kész scan” poll nem önmagában fault: a mérési
kor és az elvárt fizikai scanütem szerinti határ dönt.
A natív relative matcher csak akkor marad aktív számítás, ha van konkrét
production fogyasztója; a SLAM kimenete mellé nem építünk új térképezést.
A mostani compact/raw IPC, capability/generation, pose-history és sidecar
szerződését kell illeszteni; új üzenetbusz vagy shared-memory framework nem cél.
Egy processzbe vonás csak mért serialization/CPU megtakarításért indokolt.

Kötelező adatútváltozások:

1. **Idő:** megmarad a scan kezdet/vég, eredeti sorrend, sugárindex/relatív idő,
   source-time jellege és bizonytalansága; a receipt/processing/publication külön.
   Safetyhez a szükséges sugarak legrégebbi lehetséges mérési ideje számít;
   az egész scan midpointja nem teheti fiatalabbá az első akadálymérést.
   SDK/monotonic/ROS mapping, óraugrás és reconnect új generationnel járó
   revalidációja kötelező; becsült scan-end esetén a késésmetrika is uncertaintyt kap.
2. **Geometria:** egy feloldott extrinsic/testkörvonal, egység és előjel; a
   sensor polar CW → ROS CCW átalakítás egyszer történik. Rebin után ne
   származtassunk hamis időrendet a szög szerinti indexből. Hiányzó/érvénytelen
   return nem szabad tér; safety irányonkénti coverage és érvényesség is kell.
   A coverage minimum valid mintaszámot, maximum szögrést és quality-küszöböt
   jelent a feloldott extrinsic szerint, nem pusztán nem üres pontlistát.
3. **ROS-idő:** a nyers [`LaserScan`](https://github.com/ros2/common_interfaces/blob/jazzy/sensor_msgs/msg/LaserScan.msg)
   stampje az első sugár, nem a publish vagy a midpoint; `time_increment` csak
   igazolt sorrendhez rendelhető. A jelenlegi midpoint/`time_increment=0`
   export szándékos pillanatfelvétel-közelítés. Kompenzált virtuális scan kapjon
   explicit referenciaidőt és lineage-t; nem állítható róla nyers forgó scan-idő.
4. **Deskew:** a meglévő [rotation deskew](../../v3/adapters/process_lidar_port.py)
   és [geometria](../../v3/lidar_geometry.py) az első összehasonlítási alap.
   Közös időre interpolált **lokális** odommal egyszeri SE(2) kompenzáció
   vizsgálandó, fordulási és transzlációs taggal. A map-korrekció nem mozgatja
   vissza a scan pontjait. Hiányos pose-history nem extrapolált jó minőség;
   explicit uncompensated/degraded eredmény és konzervatív speed/HOLD policy kell.
5. **Sorok:** controlhoz latest snapshot, SLAM-hez korlátos friss backlog;
   evidence teljessége külön számláló/integrity. Scan kiesés, supersede, hibás
   packet és consumer-drop elkülönül. Több másodpercnyi FIFO nem elfogadható.
6. **Visszaút:** a globális pose továbbra is a ténylegesen exportált scanhez és
   session/generationhöz korrelált. Ugyanarra a nyers mérésre új geometry revision
   nem új fizikai scan; az eredeti MCAP megmarad, régi capture nem íródik át.

P4–P5 A–B bemenete ugyanaz a rögzített standard/hibás bytefolyam, azonos scan
határokkal; SDK-hoz kis in-memory channel fixture elegendő. Az SDK új scan
módja külön datasetet igényel. Régi MCAP raw pontokból nem rekonstruálható
utólag egy sosem rögzített soros bytefolyam vagy valódi sugáridő: ilyen kapu
**BLOCKED**, nem szintetikusan teljesített fizikai összevetés.

## 19 Szenzorfúzió és bevált robotikai komponensek

A Pico két kerék helyi szervóját végzi; a BNO055 kezdetben a jelenlegi Pi/I²C
edge-en marad. Nem kell IMU-, SLAM- vagy map-state a motorfirmware-be.
A [Bosch BNO055](https://www.bosch-sensortec.com/en/products/smart-sensor-systems/bno055)
már saját fúzióval rendelkező szenzor; a saját lokális EKF szerepe a robot
wheel/IMU odometriája. Az NDOF yaw és gyro nem két független IMU; mágneses
zavar és belső késés mérendő, rate-only működés a meglévő policyval vizsgálandó.
A [device read-time](../../v3/adapters/bno055_device.py) nem bizonyított hardveres
sample-time; host read-intervallum és belső szenzorkésés alapján uncertainty kell.

Első lépés a jelenlegi L3 adaptereinek pontosítása: count-generation/rebase,
becslési ablakok egyszeri felhasználása, kerék/gyro időillesztés, slip és
kovariancia. A kumulatív elmozdulás nem tűnhet el gyenge velocity-fit miatt;
az ismételt ablak nem független új megfigyelés. Ugyanabból a countból képzett
pose/twist, illetve az odomot felhasználó LiDAR-fix korrelációját kezelni kell.
A globális SLAM-fix csak a map–odom illesztést korrigálja, a lokális odom
folytonosságát nem. A [`REP-105`](https://github.com/ros-infrastructure/rep/blob/master/rep-0105.rst)
frame-szemantikája követendő, a meglévő R2B4 frame-azonosítók megtarthatók.

| Megoldás | Újrahasznosítási döntés és indok |
| --- | --- |
| Pico SDK + PIO substep + TinyUSB | Elsődleges periféria-/encoder referencia. A hivatalos count+élkor PIO átvéve; saját kód a bounded kiolvasás, IRQ-health, count-idő becslő és drive-safety mag. Nincs X1-port vagy teljes DMA-eseményframework. |
| Linorobot2, OpenCR | Meglévő részletes 15. fejezet; friss Linorobot ref lent. Hasznos MCU cél–feedback és motorhatár; teljes firmware/micro-ROS átvételhez nincs igazolt előny a jelenlegi rendszerben. |
| [`diff_drive_controller`](https://control.ros.org/jazzy/doc/ros2_controllers/diff_drive_controller/doc/userdoc.html) | Bevált wheel-velocity, hardware-feedback, timeout és geometria referencia. Most a teljes controller_manager bevezetése L9/L10/odom duplikációt okozna; ezért nincs ROS2→motor kerülőút. Későbbi teljes stackcsere csak kimutatható fenntartási előnnyel. |
| [`control_toolbox::Pid`](https://github.com/ros-controls/control_toolbox/blob/master/doc/control_toolbox.md) | dt, saturation és anti-windup referencia. A jelenlegi header ROS/real-time függőségei miatt nem közvetlen Pico dependency; kis PI-mag/adaptáció, ellenőrzött numerikával. A Jazzy és új API-kat nem szabad keverni. |
| [`robot_localization`](https://github.com/cra-ros-pkg/robot_localization/blob/b1e373177cc8190f2a424243a73a1023c882140f/doc/configuring_robot_localization.rst) | Bevált 2D fusion és korrelált wheel pose/twist kezelés referencia; offline összehasonlító jelölt. Most nincs második production EKF. Csere csak pontosság/CPU/karbantartás javulásával és a checkpoint/replay határ előzetes rendezésével. |
| SLAM Toolbox + Nav2 MPPI + explore_lite | Megmarad a friss map-persistence, wheel-aware controller és frontier infrastruktúra. A jobb drive-response után azonos holdouton vizsgálandó, mely saját wheel-minimum/projection kompenzáció válik feleslegessé; előzetes törlés nincs. |
| [Nav2 Collision Monitor](https://docs.nav2.org/rolling/configuration_and_development/configuration_guide/core_servers/collision_monitor/configuring_collision_monitor_node/) | Sebességfüggő polygon/time-to-collision minták újrahasznosítandók. Új node csak akkor, ha kivált meglévő saját környezeti ellenőrzést; nem kerül automatikusan L12 mellé. Host CPU-n fut, nem minősített hardveres safety vagy MCU-watchdog helyettesítője. |

A Pico kiépítése után a Linux encoder-delivery watchdog megszűnik; a megmaradó
host feedback-age, helyi acquisition-liveness és MCU lease más hibát figyel.
A régi 150 µs debounce, 40–160 ms fit, 0,13/0,15 m/s trust és 500 ms uncertainty
nem örök szabály. P1/P3 mérje a kvantálást és a jelalakot; a kisebb sebességű
AMR-manőver célját a ténylegesen szabályozható tartományhoz kell kötni.
Nem használható nagyobb PI vagy automatikus boost a mechanikai elakadás elfedésére.
A precíz manőverezés külön fejlesztési célja a stabil **0,05 m/s** mindkét
irányban, ha a motor/áttétel/encoder ezt lehetővé teszi. Ennek hiányában a
valós minimumot kell visszaadni a Nav2 envelope-ba, és a kis sebességű AMR-cél
nyitott marad; a 0,15 m/s baseline teljesítése önmagában nem zárja le.

## 20 Közös mérhető elfogadás és offline végrehajtás

Az alábbi számok **tervezett kezdeti kapuk**, nem mért eredmények vagy ipari
szabványértékek. A kisebb megengedett hibatávolság szigoríthatja őket. Ha egy
kapu nem tartható, okfeltárás és kisebb üzemi envelope kell; freshness/lease
észrevétlen lazítása nem megoldás. Minden mérés source/config/build-, inputhash-,
időtartam-, terhelés- és scenario-azonosítóval, p50/p95/p99/max értékkel készüljön.

| Terület / scope | Elfogadási cél |
| --- | --- |
| Offline C-mag | Azonos zárt eseménysor és induló state → azonos count/irány/fault/target identity; numerika P1 tolerancián belül. Véges zaj/reversal/zero/saturation/dt/overflow sorok, parser fuzz és natív sanitizer-futtatás; nulla nem engedélyezett output. |
| MCU időzítés, P2 | 30 perc motormentes kétkerék + max. tervezett élfrekvencia kétszeres tartalékkal + USB flood/backpressure. 1 ms safety ciklusnál megfigyelt max. indítási jitter ≤100 µs, WCET ≤500 µs, nulla kihagyott deadline egészséges terhelésen. Későbbi 1 kHz servo ugyanezt külön teljesíti; a 20 ms baseline nem nevezhető 1 kHz elfogadásnak. |
| Elektromos STOP, P2 | Dekódolt STOP/észlelt helyi fault → mind a négy IN LOW ≤1,2 ms alatt, független pinméréssel. Lejáratkor a Dmin előtt ennyi reakciótartalékot le kell vonni, hogy Dmin után már ne legyen drive. Prototípus WDT 50 ms; loop/IRQ-hang → LOW cél ≤60 ms. Sikertelen mérésnél nincs motoros release. |
| Transport/idő, P2–P3 | Prototípus célmaximum 100 ms, az eredeti validity ennél lehet rövidebb. Óraillesztés uncertainty cél ≤2 ms a teljes lease-horizonton; felette tilt. Egészséges és terhelt hoston final submit→MCU apply p99 ≤20 ms, max ≤40 ms; feedback mérés→closure p99 ≤40 ms, max ≤60 ms. Kimaradás nem friss nullamérés, hanem explicit loss/stale. |
| Host időzítés, P3 | Ugyanazon terhelt scenario és mérési ablak: 20 ms tick, p99 pipeline ≤10 ms, megfigyelt max ≤20 ms; USB/LiDAR lassítás nem blokkolja. Túllépés/fagyás esetén a helyi lease igazoltan tilt. A mért maximum nem Linux hard real-time garancia. |
| Állapotgép, P1–P3 | Minden 13. fejezetbeli fault, régi boot/arm/config, késői/dupla/újrarendezett frame, STOP utáni backlog: nulla jogosulatlan újraindulás. A target és permit együtt érvényes. Enqueue nem application-ACK; arming és tényleges tiltás feedbackje külön mérés. |
| LiDAR szemantika, P4–P5 | Fixture-en scan/pont/quality/invalid/coverage egyezés a közös módban: távolság ≤0,25 mm, szög ≤1/64° eltérés a standard wire kvantumán belül, scan identity és node-megfeleltetés exact. Ez parser-egyezés, nem C1 fizikai pontosság. Álló geometria deskew után ugyanilyen toleranciával változatlan. Nincs hamis max-range free space; CW/CCW/extrinsic transzformáció analitikus fixture-rel egyezik. |
| LiDAR késés/loss, P4–P5 | 30 perc álló szenzoros mérésen, nyugalmi és CPU/I/O-terhelt hosttal nulla nem jelzett loss; safety/raw/ROS scan lineage 100%-ban elszámolva. Scan-end→safety publication p99 ≤10 ms, max ≤20 ms, **scan-idő + időbizonytalanság ezen felül számít**. Friss consumer backlog legfeljebb egy scan; stalled consumer nem állítja meg a safety ágat. CPU/RSS és p99 nem romlik >10%-ot a páros baseline-hoz képest, vagy dokumentált pontosságnyereség indokolja. |
| Fúzió/deskew, P5 | Szintetikus független truth: egyenes/ív/forgás/slip/drop/reset; nincs countvesztés vagy reset-ugrás, kovariancia véges és pozitív szemidefinit. Frissítés pontosan egyszer ablakonként. Ferde síkfalas mozgási holdouton a kompenzáció medián geometriai hibája legalább 20%-kal javul a kimutathatóan torzult baseline-hoz képest, más esetben p95 legfeljebb 10% regresszió; időadat hiányában nincs igazolt deskew. |
| Szoftveres AMR, P3/P5/P6 | `room`, `corridor`, `moving_obstacle`, `lidar_dropout`, `explore`, map-save/load/continuation és eltérő kezdőhely; legalább 3 rögzített seed, tuningból kizárt holdout. Normál esetek feladatsikere 100%, collision 0, végső STOP és nyugalom; faultnál helyes HOLD/STOP/FAULT és nulla jogosulatlan resume. Teljes capture-en verified replay MATCH; latency/goal-time/jerk p95 regresszió ≤10%. |
| Fizikai drive/AMR, P3/P6, külön engedéllyel | Mindkét irányban legalább 3 ismétlés a validált minimum, közép és maximum sebességen; állandósult 1 s szakaszban kerékenként abszolút bias ≤max(0,01 m/s; cél 5%-a), RMSE ≤max(0,02 m/s; cél 10%-a), overshoot ≤10%. Referencia 1 m egyenes végponteltérés ≤0,05 m, ±90° fordulás ≤3°, mentett térképes végcél ≤0,10 m/5°. Külön külső kerék-/chassis-mérés kell, nem az EKF vagy ugyanazon encoder saját becslése. |
| Hosszú üzem, P6 | Offline 2 h vegyes virtuális scenario és később 30 perc felügyelt fizikai AMR: nulla nem tervezett fault/deadline/loss, nincs tartós RSS/backlog növekedés; warmup utáni utolsó/első 10 perc RSS különbsége ≤5%, a node-ok deklarált memóriabudgeten belül. Ez véges acceptance, nem többnapos garancia. |

A megállási envelope minden üzemileg engedett sebességre és fordulásra:

```text
v_corner = |v| + r_corner * |omega|
T_react = legrégebbi releváns sugár kora + időbizonytalanság
          + safety/host ütemezés + transport + MCU/kimeneti reakció
d_required >= v_corner * T_react + d_coast(v, omega, terhelés)
              + geometriai/mérési bizonytalanság + rögzített tartalék
```

A lease- és WDT-hibautat külön kell számolni; az üzemi envelope a legrosszabb
releváns esetből származik. A mért coast-fékút, táp/terhelés és kilendülő sarkok
nem helyettesíthetők névleges gyorsulással. A mostani 0,10 m fix küszöb önmagában
nem igazolja a 0,45 m/s capet. P3/P5-ben speedfüggő féktávolság/engedélyezett
sebesség és konzervatív coverage kell; közelben irányváltás és forgás is vizsgálandó.
LOW00 coast és HIGH11 brake külön fizikai állapot; áram-/fékhatásmérés nélkül
nem váltunk safety STOP-ot brake-re. A DRV8871 saját túláram/hővédelme nem
host által olvasható motoráram-telemetria. Ha a watchdog-reset + coast nem elég,
közvetlen hardveres hajtásletiltás/E-stop és szükség esetén más motorhíd kell;
egy új Linux-watchdog nem csökkenti ezt a fizikai hiányt.

**Offline előkészítés:** a meglévő [ROS lockok](../ROS2_COMPONENTS.md), SDK/TinyUSB
submodule-refek, fordító/CMake és SLAMTEC source/build artifactok egyszeri
letöltése/pinnelése után P1, P3 szoftveres része, P4 fixture-ei és P5 virtuális
része hálózat és robot nélkül futtatható. Az ARM/ROS prefix nem x86 bináris;
natív C-teszt a fejlesztőgépen, ROS-próba az előkészített támogatott hoston fut.
Nem szükséges új konténerplatform, Gazebo, micro-ROS agent vagy kötelező rosbag2.

A [meglévő simulator](../LOCAL_NAVIGATION_SIMULATOR.md) virtuális plantje független
marad a firmware C-magtól. Csak a sink kap opcionális Pico servo modellt, ugyanazt
a C-magot natív kötésben; serial/device-open nélkül. Ha P3 indulásakor még csak
fake cél-ACK sink van, az kizárólag host boundary acceptance, nem zárt motorhurok.
Nincs új szimulátor, új replay szolgáltatás vagy új capture-adatbázis.
A firmware-debug a meglévő MCAP producer/sidecar út új, konkrét payloadja;
teljes 1 kHz trace csak véges diagnosztikai ablakban, lossjelzéssel szükséges.

A meglévő [CLI-k](../MCAP_EVIDENCE.md) sorrendje: célzott `mcap inspect/query`
vagy DIAG → csak releváns teljes inputon `v3.replay replay` + `verify-result`;
új closed-loop kérdésre `r sim doctor` és kijelölt scenario. Nincs minden
vizsgálat előtt kötelező teljes adatfeldolgozási lánc. Hosszú replaynél a már
megvalósított strict batch/verifier használatos; a
`continuous_state_comparison=false` korlát megmarad. A V3 replay a rögzített
MCU/ROS inputot, a firmware replay a belső C-magot ellenőrzi, a simulator az
újrafuttatott ROS és virtuális plant viselkedését: egyik eredmény sem bizonyítja
a másik teljes hatókörét. Kimenet egyedi `tmp/` célba; eredeti MCAP változatlan.

## 21 Kutatási frissítés és nyitott fizikai kapuk

A 16. fejezet alapjai megmaradnak. 2026-11-29-én a gyártói SDK- és példarefek
ismét ellenőrizve: Pico SDK `079c6f3`, pico-examples `0d62f75`; a 16. fejezet
teljes commitlinkjei érvényesek. A hivatalos
[substep leírás](https://github.com/raspberrypi/pico-examples/blob/0d62f75bafc2c8120d3276c3343d1a9195e909e9/pio/quadrature_encoder_substep/README.md)
count+átmenetkor hibridet, fáziskalibrációt és encoder/SM erőforrást ismertet;
ez kutatott újrahasznosítási alap, nem fizikai X4/drop/health elfogadás. A friss
[Linorobot2 jazzy ref](https://github.com/linorobot/linorobot2_hardware/tree/c8435d51a7154e9e8535d554b1e99a5df86251e3)
Pico 2 W targetet, 20 ms timeres helyi szabályozást és 200 ms command-timeoutot
továbbra is tartalmaz. A 15. fejezet régebbi, pinnelt kódelemzése történetileg
reprodukálható; az új refből sincs R2B4-re igazolt WCET vagy teljes safety garancia.

A kutatásból választott irány: **gyártói periféria/driver és meglévő ROS
algoritmus újrahasznosítása; saját kód csak a robothoz kötött kis adapter,
engedélyezési/időzítési határ és tesztelhető algoritmusmag**. SDK API létezése
nem hardverteszt. Az eredeti tervezési kutatás nem fizikai bizonyíték; az azóta elkészült
fordítás és offline ellenőrzések a 22. fejezetben szerepelnek.

A konkrét fennmaradó bizonyítás: encoder jelszint/jelalak és panelkapcsolás;
tracking kerék mechanika, buszfeszültség/terhelés és négygörbés kalibráció;
Pico resetkori LOW/WDT-idő; C1 időforrás/óraillesztés/coverage; külső ground
truth melletti pontosság és coast-fékút. Ezekhez a 14./20. fejezet mérési kapui
tartoznak; hiányuk nem akadályozza az offline implementáció előkészítését,
de fizikai AMR-release nem jelenthető ki nélkülük.


## 22 Első megvalósítási mérföldkő — X4 és Pico alapok

**2026-11-29, megvalósítva; nem teljes Pico production-integráció.**

Ez az első csomag állapota; a mérőimage kommunikációját és a PIO-korlát
kezelését a **2026-11-30-i 23. fejezet** aktualizálja.

- A jelenlegi [GPIO encoder owner](../../v3/adapters/gpio_counter.py) X4-only:
  mindkét A/B él, Gray-fázissorrend, azonnali signed irányváltás, nyers bounce
  esetén helyes nettó count. Hibás/dupla/nem monoton értesítés a counter healtht
  reteszelten letiltja; nem keletkezik kitalált mozgás. A delivery-watchdog
  mindkét fázist vizsgálja. Az X1 runtime-policy és driverág megszűnt.
- A három érintett aktív configban count mode/skála/history/fit minimum együtt
  váltott; a resolver X1-et és a törölt heurisztikamezőket elutasítja. A
  [motormentes A/B probe](../../tools/v3_encoder_ab_probe.py) ugyanebből a resolverből
  dolgozik. Régi replay-configból csak a már nem futó acquisition-policy mezői
  maradnak ki; a rögzített count/méter és decision-input nem skálázódik át.
- A [C hajtásmag](../../firmware/pico_drive/src/drive_core.c) tartalmazza az X4 count
  unwrap/élidő becslőt, páros acquisitiont, négygörbés FF/PI-t, anti-windupot,
  irányváltási nulla szakaszt, lease/boot/session/epoch/sequence validációt és
  közös kétkerék-tiltást. Natív build és független egyszerű motorplant-próba van;
  nem állít teljes régi L11-szemantikai vagy fizikai PI-ekvivalenciát.
  Új arm-epochban a sequence újraindulhat; visszalépő API-idő és az első,
  még nem minősített sebességű minta fizikailag lehetetlen countugrása is tilt.
- A [Pico 2 W mérőimage](../../firmware/pico_drive/src/encoder_probe.c) a két PIO
  X4-számlálót olvassa, eredeti MCU-idővel és boot-idvel. **Nincs ARM/GOAL vagy
  PWM-kimeneti út**: GP4–GP7 végig LOW, a telemetria `motor_enabled=false`.
  Ez véges FIFO-várakozással és 50 ms WDT-vel fordított diagnosztikai image,
  nem a canonical USB hajtásprotokoll. Az előzetes Pico pinout GP0/1 és GP2/3;
  a Pi GPIO23/24/25/16 bekötését nem nevezi át automatikusan.

A Linux X4 owner konzervatívan hibának veszi az azonos időbélyegű két értesítést;
a valós lgpio időfelbontás/értesítési sorrend még nincs motormentes méréssel
igazolva. A teljes kimaradt A/B ciklus pusztán a fázissorrendből nem észlelhető.
A kezdeti Pico substep PIO-adaptációban **négyből három** illegális kétbites átmenet
IRQ-t reteszel. A `11 → 00` átmenet a 31-es címen a FIFO-full ággal közös,
így nem észlelhető; a telemetria ezt `transition_integrity=partial_3_of_4`
mezővel jelezte. Ezt az NDJSON image-et a 23. fejezet bináris image-e váltja.
A négy átmenet és a telt FIFO külön HIL-próbája, valamint az alias megszüntetése
a motorvezérlés engedélyezési kapuja. A mérőimage nem bizonyít teljes
quadrature-integritást, resetkori LOW-szintet vagy fizikai sebességpontosságot.

Natív és Pico build, új egyedi `tmp/` céllal:

```bash
cmake -S firmware/pico_drive -B tmp/EGYEDI_PICO/native -DCMAKE_BUILD_TYPE=Debug
cmake --build tmp/EGYEDI_PICO/native
ctest --test-dir tmp/EGYEDI_PICO/native --output-on-failure
python -m tools.pico_drive_config --output tmp/EGYEDI_PICO/config
PICO_SDK_PATH=/abs/pico-sdk cmake -S firmware/pico_drive -B tmp/EGYEDI_PICO/arm -DR2B4_PICO_FIRMWARE=ON -DR2B4_CONFIG_DIR="$PWD/tmp/EGYEDI_PICO/config"
cmake --build tmp/EGYEDI_PICO/arm
```

A Pico SDK/TinyUSB/picotool refeket a [build dependency fájl](../../firmware/pico_drive/cmake/dependencies.cmake)
rögzíti; a configure a helyi SDK/submodule refet ellenőrzi. A cross compiler
`arm-none-eabi-gcc` és newlib telepített vagy külön kicsomagolt fejlesztői
függőség; utóbbinál `PICO_TOOLCHAIN_PATH` adható meg. Wireless stack nem kell.
Az első picotool-letöltés után cache-elt/buildelt tool használható offline.
A parancsok csak fordítanak, nem töltenek firmware-t és nem nyitnak eszközt.

Offline evidence ebben a munkában: `r test` 18 és `r test release` 28 sikeres;
X4/config/encoder célzott packok **71**, a Simulator pack **25** sikeres teszttel;
natív C contract és ASan/UBSan; tényleges
RP2350/Pico 2 W ELF/UF2 fordítás. A korábbi ROS-smoke eredeti, 528 tickes
MCAP-ja az új kóddal **MATCH**, `verify-result` PASS. Az eredeti forrás-MCAP
nem változott. Ez a régi egységek/replay megőrzését bizonyítja, nem új fizikai
X4-mérést. Artifactok: `tmp/pico_x4_20261129_8AgK/`.

Egy szélesebb opcionális deep pack TTL-tesztje
(`test_command_issue_follows_staging_and_publication_timing_cannot_refresh_ttl`)
hibás: ugyanaz a hiba az érintetlen HEAD-ből kiemelt teszttel is reprodukálható.
A teszt minden `O_CREAT` nyitást késleltet, a publikálás utáni lockfile-nyitást
is; így a friss cél olvasásáig lejár. A command gateway forrása nem változott,
ezt az elkülönült baseline-problémát ez a csomag nem javítja.

**A mérföldkő idején következő munka** (friss eredmények: 23. és 23.5. pont): P1 fennmaradó bináris framing/CRC/config/clock
mapping és host USB owner; P2 ismert A/B jellel motormentes Pico HIL, majd
P3 typed cél/feedback és L11/L12/composition integráció. A tényleges PWM-driver
csak e határon kaphat canonical engedélyt. A jelenlegi motor-provider még a
befagyasztott RP1 baseline; a Pico még nem hajtja a robotot. Flash, GPIO/
soros hardvernyitás és fizikai mozgás ebben a munkában nem történt.

## 23 Bináris Pico mérőút és szinkron Gray-monitor

**2026-11-30, megvalósított offline/Pico-build mérföldkő.** A production
motor-provider továbbra is a befagyasztott RP1 baseline. A firmware GP4–GP7-en
csak LOW értéket állít; a C/Python protokoll nem nyit canonical motorutat.

### 23.1 Megvalósított wire és USB adapter

A [C protokoll](../../firmware/pico_drive/include/drive_protocol.h) és
[Python codec/session/owner](../../v3/adapters/pico_drive.py) ugyanazt a kísérleti
v1 wire formátumot használja. Minden integer little-endian, nincs C struct dump.
A 16 byte fejléc: `R2` magic, u8 verzió, u8 típus, u16 payloadhossz,
u16 reserved=0, u64 sequence. Ezt payload és CRC-32/ISO-HDLC követi, majd
COBS és nulla delimitálás. Payload maximum 232, raw maximum 252, teljes wire
maximum **254 byte**. Túlméretes csomagnál a parser a következő nulláig eldob;
hibás COBS/CRC/verzió/típus/hossz/sequence nem módosít sessiont vagy időillesztést.

| Üzenet | Megvalósított payload és szerep |
| --- | --- |
| HELLO | Kérés 8 byte host-session; válasz 80 byte: boot/session u64, board-id 8 byte, encoder-config SHA256 32 byte, két u64 picométer/count, firmware ABI u32, capabilities u32. A SHA az encoder-konfigurációé, nem teljes drive CONFIG-ACK. |
| TIME_SYNC | Kérés 24 byte: boot/session és host-TX ns; válasz 40 byte: ugyanez + MCU-RX/TX µs. Csak az egyetlen pending kérés pontos sequence/session/echo egyezésével fogadható el. |
| STOP / ACK | STOP 16 byte boot/session. ACK 32 byte: boot/session/epoch u64, eredmény és eredeti típus u32. STOP reteszelt és idempotens; duplikáció nem lépteti újra az epochot. |
| FEEDBACK | 88 byte: boot/session/capture/applied-sequence/epoch u64; két i64 count; két u64 valódi utolsó élidő; két i32 µm/s; u32 flags; u8 state/fault, u16 reserved. Nincs interpolált count vagy hamis friss nullamérés. |
| CONFIG / ARM_ZERO / GOAL / CLEAR_STOP | A motorletiltott USB endpoint kizárólag `COMMAND_DISABLED=1` ACK-ot ad. Nincs PWM-setup, pozitív GPIO-írás vagy a C hajtásmag ARM/GOAL függvényének hívása. Az offline controlmodell eltérő capabilityvel már teljes CONFIG-ot és szabályozást tesztel: 23.5. pont. |

A header sequence **két explicit tartományban** él: kérés/válasz esetén a
host-request azonosítója, FEEDBACK esetén a booton belüli MCU acquisition
sorszáma. Az ACK nem globális telemetry-sequence. Nincs u64 wrap; telítődés
után a host új explicit sessiont igényel. A HELLO capabilities `GRAY_MONITOR=2`,
`MOTOR=1` bitje nincs beállítva. FEEDBACK flags: health=1, bal/jobb velocity-valid
=2/4, Gray-monitor=8; motor-enabled=16 sosem állítható. Health és sebességvaliditás
külön fogalom; az első count még nem mért, minősített sebesség.

A [TinyUSB CDC adapter](../../firmware/pico_drive/src/encoder_probe.c) SDK stdio,
debugszöveg és USB-reset interface nélkül működik. A descriptor SDK Pico CDC
VID/PID-t és a flashből származó egyedi board sorozatszámot használ; VID/PID vagy
`ttyACM` név önmagában nem identitás. A host a HELLO board-id/config hash/capability
egyezését is ellenőrzi. USB-bontás csak a kapcsolat sessionjét törli, a latchelt
STOP/acquisition faultot nem. Nincs automatikus rearm vagy reconnect.

Egy safety ciklusban legfeljebb **4 TinyUSB queue event, 64 RX és 64 TX byte**
dolgozható fel. A TinyUSB `tud_task_ext(0, false)` önmagában teljes queue-drain:
az IRQ újratöltheti a véges queue-t. A szűk
[queue-budget adapter](../../firmware/pico_drive/src/usb_task_budget.h) kizárólag
a rögzített SDK `device/usbd.c` fordításába kerül forced include-ként; az eredeti
event-handlerek és upstream forrás változatlanok. A tényleges compile command és
objektum bekötése ellenőrzött. Ez eseményszám-korlát, **nem WCET- vagy 1 ms-os
hardveres timing-bizonyíték**; a callback- és USB IRQ-terhelés HIL-mérendő.
Egy részleges TX-frame maradhat függőben; nincs növekvő telemetria-backlog.
A Release compiler stack-reportban a főág 984, a wire decode 560 byte,
együttes parser-hívási útja kb. 1580 byte az IRQ-k előtt. Ezért a firmware
explicit 4 KiB stacket kap; a tényleges IRQ-nesting/watermark továbbra is HIL-kapu.

Újrafelhasználás: a [cmcqueen COBS C](https://github.com/cmcqueen/cobs-c/tree/b83b9217a49263954da5fcaec294551bd17f1a36)
és [pure Python](https://github.com/cmcqueen/cobs-python/tree/56f7499b3c962ae35c6366641102034a792ea84b)
implementációi módosítás nélkül, MIT licenccel, rögzített eredetjelöléssel kerültek
be. Nincs új pip/runtime csomag. A keretezés alapja a
[Cheshire–Baker COBS algoritmus](https://www.stuartcheshire.org/papers/COBSforToN/),
a CRC egyezési referenciája a [stdlib zlib](https://docs.python.org/3/library/zlib.html#zlib.crc32).
A USB descriptor a rögzített SDK MIT forrásának szűk adaptációja.

### 23.2 Host idő és bounded I/O owner

A TIME_SYNC offsetintervallumot ad, szimmetrikus késleltetés feltételezése nélkül.
A több megfigyelés drift szerint bővített metszete, a µs kvantálás és a jövőbeli
lejárati horizont együtt számít. A prototípus korlátja 1 s mapping-age,
2 ms maximális intervallumszélesség és **feltételezett 100 ppm relatív drift**.
Utóbbi a két oszcillátort és a host CLOCK_MONOTONIC frekvenciaszabályozását is
érinti; jelenleg nem mért garancia. Production előtt a clock-választás és ez a
korlát igazolandó. A `deadline_us` a korábbi MCU-határt használja, alapból
1200 µs reakciótartalékkal; már létrehozott keretet új mapping nem ír át.

A `ProbeObservation` csak friss, healthy feedbackből és elfogadható mappingből
záródik. MCU capture-time és host receipt külön mező; a konzervatív legkorábbi
host measurement-idő rögzül, és későbbi sync nem írja át. A 100 ms korhatárt
minden `latest()` újraszámolja, új csomag nélkül is. STOP-ACK az előző epoch
cache-elt observationjét is visszavonja; késői régi epoch/sequence nem éleszti újra.
Boot-, mérési idő-, epoch- vagy hostóra-regresszió explicit hibát eredményez.

A `PicoProbeOwner` a már azonosított, konfigurált **nonblocking fd-t átvevő**
`FdTransport`tal vagy teszttransporttal fut. Nem keres/nyit hardvert és nincs
production composition-be bekötve; a későbbi USB owner processz magja.
RX/TX budget 64 byte/poll. Egy félkész frame és egy STOP latch fér el;
STOP a még el nem kezdett státuszkérést felülírja, megkezdett frame-et befejez.
A host-TX bélyeg az első írás előtt, RX az utolsó válaszbyte olvasása után készül.
100 ms TX és 500 ms válasz-timeout van; csorgó haladás sem indítja újra a TX órát.
Hibakor close és terminal session, önálló retry/recovery nélkül. Ezt a pumpot
nem szabad a control interpreterben futtatni.

### 23.3 A negyedik illegális Gray-átmenet lefedése

A számláló 31-es címének FIFO-aliasát nem írjuk át hibára. A külön
[PIO1 monitor](../../firmware/pico_drive/src/encoder_gray_monitor.pio) FIFO nélkül,
ugyanazzal a 16 állapotátmenettel dolgozik. PIO0 SM0/1 a két counter, PIO1 SM0/1
a két monitor; összesen **4 SM, 2×32 utasítás**, egy Pico 2 W. Nincs második MCU,
RTOS vagy további natív dependency. A counter PC9, a monitor PC8 címen indul,
azonos kezdeti GPIO-mintából. Az SDK RP2350
[`pio_enable_sm_multi_mask_in_sync`](https://github.com/raspberrypi/pico-sdk/blob/079c6f39023649b154152db30f1d781e884879bc/src/rp2_common/hardware_pio/include/hardware/pio.h)
egy hívással indítja a négy SM-et. Mindkettő első IN-je a relatív 5. ciklusban
van, szabályos állapotoknál a következő minták 13 ciklusonként következnek.

A monitor mind a négy mintavételezett kétbites ugrás után 4 PIO-ciklussal
IRQ-t reteszel, a counter normál FIFO-full ága egészséges marad. A host nem
polled GPIO-ból próbál hiányzó élt pótolni. A snapshot elején/végén és a teljes
kétkerék-pár lezárásakor is mindkét blokk IRQ-ja számít; fault/timeout után nincs
IRQ-clear vagy automatikus source recovery. A legutóbbi jó count és annak
eredeti capture ideje marad diagnosztika, healthy jelzés nélkül.

Az összeszerelt opkódokon futó kis [tesztmodell](../../tests/packs/feature/test_pico_encoder_pio.py)
49 esetben igazolja a dispatchot, countot, ciklusszámot és fázisegyezést:
16 átmenet három FIFO-drain viselkedéssel, majd ismételt bounce/irányváltás.
Ez **nem** bizonyítja a két PIO bemeneti szinkronizátorának fizikai apertúráját,
metastabilitást, legrövidebb garantált állapotidőt vagy a kimaradt teljes ciklus
észlelését. A jelgenerátoros/analizátoros P2 kapu ezekre továbbra is kötelező.

### 23.4 Validáció és következő munka

A 22. fejezet buildparancsai érvényesek; natív buildhez már elegendő a C compiler,
C++/ASM csak a Pico SDK buildben kell. A PIO-modellhez opcionális SDK tool:

```bash
R2B4_PIOASM=/abs/pioasm ./r test tests/packs/feature/test_pico_encoder_pio.py
./r test tests/packs/feature/test_pico_drive_protocol.py
```

Ebben a csomagban: 55 wire/session/clock/fd-owner teszt, 49 assembled-PIO
modellteszt, 28 korábbi X4/konfigurációs teszt; natív CTest 2/2, új protokoll
ASan/UBSan és 100 000 zajbyte; valódi RP2350/Pico 2 W ELF/UF2 build.
Mandatory gate **18**, release **28** sikeres. A source/build/dependency hash-ek:
`tmp/pico_transport_20261130_xZIh/`. Socketpair + natív C endpoint szoftveres
interop történt; USB/GPIO hardvernyitás, flash és fizikai mozgás nem történt.
A production L1–L12 input/output és aktív config nem változott, ezért a 22.
fejezet 528 tickes MCAP MATCH-e korábbi baseline evidence; erre a nem bekötött
transportcsomagra nem állítunk új live vagy teljes Pico replay-bizonyítékot.

**E mérföldkő utáni P1/P3 munka** (USB/host eredmény: 23.6.): a 23.5. pont natív CONFIG/control végpontjának
motorletiltott USB-integrációja és host sessionkezelése; typed
servo-cél/feedback contract; canonical L11/L12/composition választás és külön
USB owner processz a meglévő mailbox/capture infrastruktúrán. Aktiválási kapu:
igazolt clock-drift/inputjel/reset-LOW/USB-jitter, majd külön engedéllyel fizikai
hajtásmérés. P2 motormentes HIL csak külön engedéllyel végezhető; a LiDAR P4
offline része a 12. pont szerint a fizikai Pico-kaputól függetlenül fejleszthető.
Új service, logger vagy replay-rendszer
nem jött létre.

### 23.5 Atomi teljes CONFIG és natív controlmodell — 2026-11-30

A [CONFIG codec](../../v3/adapters/pico_drive_config.py) ugyanabból a feloldott
snapshotból épít **DRC1** blobot, amelyből ma a production runtime indul.
A négy görbe sorrendje LF/LR/RF/RR; a gépi kerékmaximum **0,582 m/s**, nem
a test 0,45 m/s lineáris korlátja. A host L9/mission korlátozása később is
megmarad. A blob a C mag összes jelenlegi paraméterét, a nyomtávot,
encoder-skálát/polaritást/pullt, PWM-frekvenciát/brake módot és motor-invertet
tartalmazza. Startup/maintenance metadata nem külön szabályozóút: a C mag a
kalibráció pontjait használja, minimuma 0,15 m/s; a PWM új hardveren érvényes
kalibrációját ez nem bizonyítja.

Az explicit `PicoTiming` jelenleg **offline mérnöki policy**: servo 1000 µs,
sample-gap 3000 µs, command-lease legfeljebb 100000 µs, missing-edge 150000 µs,
irányváltási nulla szakasz 2000 µs. Nem örökli a Linux 250/500 ms-os
watchdogjait, és nem válik rejtve aktív robotbeállítássá. Production provider
bevezetésekor ezt a policyt is a canonical resolved/capture snapshotba kell
zárni és HIL-lel igazolni; új kézzel karbantartott configfájl nincs.

```bash
python -m tools.pico_drive_config --output tmp/EGYEDI_PICO/config --drive-revision 7
./r test tests/packs/feature/test_pico_drive_config.py
```

A generátor a korábbi encoder-header mellé opcionális `.bin` és provenance
`.json` artifactot ír. A pozitív u32 revisiont a hívó adja meg; booton belül
nem csökkenhet. A jelenlegi blob **652 byte**, 32 pont/görbe esetén 2188 byte,
fix stagingkapacitás 2200 byte. Az explicit little-endian IEEE-754 binary64
nem C struct dump; a C decoder ellenőrzi az ábrázolást, minden scalar
érvényességét, négy görbe hosszát/monotonitását/fedését, enumokat és policyt.
A vevő a **teljes blob CRC32-jét** ellenőrzi; a SHA256 hostoldali provenance,
nem MCU-n ellenőrzött hash és nem kommunikációs hitelesítés. A meglévő
COBS/CRC codec és C hajtásmag újrafelhasználása nem hoz új függőséget.

Az [I/O-mentes C controlmodell](../../firmware/pico_drive/src/drive_control_protocol.c)
ugyanazt a framinget használja, külön **CONTROL_MODEL=4** capabilityvel;
`MOTOR=1` nincs. A jelenlegi `PicoProbeSession` ezt nem fogadja mérőfirmware-ként.
A 23.5. mérföldkőben a modell még nem volt az `encoder_probe.c` hívási útján;
ezt a 23.6. pont motorletiltott integrációja váltja fel. A PWM/pull/invert
metaadat validálása továbbra sem fizikai alkalmazás-ACK vagy production provider.

| Művelet | Végrehajtás és elfogadási feltétel |
| --- | --- |
| CONFIG BEGIN/CHUNK/APPLY | Boot/session/epoch prefix; BEGIN transaction-id=request-sequence, teljes hossz/CRC/revision. CHUNK pontos következő offsettel, legfeljebb 192 adatbyte; sem duplikált, sem átfedő vagy hiányos chunk nem alkalmazható. Az 1 s timeout az eredeti BEGIN-től számít, új chunk nem hosszabbítja. Csak DISARMED állapotban. |
| APPLY | CRC és teljes szemantikai validálás után egy commit. Az image által használt encoder-skála/polaritás/pull nem változtatható CONFIG-gal. A signed boot-local count megmarad, velocity qualification és integrátor törlődik, epoch nő. Kizárólag a commitnál **később készült** friss páros mérés adhat baseline-t. Hibás apply nem módosítja az aktív configot/countot. |
| Modell ACK | 60 byte: boot/session/epoch; result/request-type; alkalmazott revision/CRC/hossz; staged progress/transaction; state/fault/baseline-ready és nulla reserved byte. Az APPLY ACK baseline-ready=false. Hostoldalon egyetlen pending kérés; rossz vagy elveszett ACK terminális, automatikus retry/ARM nincs. |
| STOP / CLEAR_STOP / CONFIRM | STOP idempotensen nulláz és megszakítja a staginget; az aktív config megmarad, session-approval elvész. CLEAR csak friss egészséges acquisition után, új epochhal és új baseline-követelménnyel. A disarmed CONFIG CONFIRM az elvárt revision/CRC/hosszt igazolja újra, újrafeltöltés nélkül; önmagában nem ARM. Disconnect ugyancsak STOP, sessioncsere után nincs folytatott cél. |
| ARM_ZERO / GOAL | Prefix mellett config revision/CRC és eredeti MCU issued/expires. ARM nulla párral, friss baseline után; saját határideje sem számolható újra vételi időből. GOAL két signed i32 µm/s célt ad együtt a meglévő C magnak; hibás kerékcél mindkét oldalt tiltja. A safety step bejövő forgalom nélkül vagy hibás/stale frame-ek mellett is önállóan lejáratja a célt. Státuszforgalom nem frissíti a lease-t. |
| Modell FEEDBACK | A korábbi 88 byte mellé revision/CRC/hossz: összesen 100 byte. Eredeti páros capture-time, applied-goal sequence és state/fault; a MOTOR_ENABLED flag mindig hiányzik. |

Konkrét generációs sor: APPLY `1→2`, STOP `2→3`, explicit CLEAR `3→4`,
CONFIRM után friss mérés és külön ARM szükséges. Az epoch nem körbeforgó
számláló; u64 maximumon nincs további engedélyezés. Késői/dupla APPLY nem
okoz második commitot. Ez natív protokoll- és állapotgép-bizonyíték, nem a
canonical L12 motorengedélyének vagy az USB hardvernek az igazolása.

Új validáció: 73 C/Python CONFIG/control eset; korábbi protocol/X4 packkal
együtt **156 sikeres** teszt. Normál gate **18**, release **28** sikeres. Natív CTest 3/3;
ASan/UBSan alatt 50000 blobmutáció, 100000 parser-zajbyte és 20000
szemantikai request. Új RP2350/Pico 2 W build a már pinnelt SDK/TinyUSB/tool
cache-ből, hálózat nélkül. Artifact: `tmp/pico_config_20261130_uism/`.
Fizikai eszköznyitás, flash és mozgás nem történt. A production config és
decision-input változatlan, ezért új MCAP replay vagy live/Pico-integrációs
evidence nincs; a 22. fejezet 528 tickes MATCH-e továbbra is korábbi baseline.

### 23.6 Motorletiltott USB/control-integráció és host session — 2026-11-30

Az [encoder_probe](../../firmware/pico_drive/src/encoder_probe.c) már a teljes
`r2_control_protocol` végpontot hívja. A páros PIO-acquisition az eredeti MCU-idővel
közvetlenül a C mag `r2_control_step()` bemenete; ugyanaz a mag fut a natív
modellben és a Pico ELF-ben. CONFIG/ARM/GOAL most a modellt gyakorolja, de
**fizikai PWM-driver továbbra sincs**: GP4–GP7 minden írása LOW, nincs PWM-setup,
`MOTOR` capability és `MOTOR_ENABLED` flag. HELLO capability **6**, azaz
`GRAY_MONITOR | CONTROL_MODEL`; a régi `PicoProbeSession` ezt szándékosan
elutasítja. A production provider, L11/L12, input closure és aktív config nem
változott; ez nem a P3 production-integráció elfogadása.

A [generátor](../../tools/pico_drive_config.py) az encoder-fejléc mellett
`pico_drive_bootstrap.h` inicializáló DRC1-blobot is készít ugyanabból a
ConfigResolver-snapshotból, 1-es kezdeti revisionnel. Ettől a végpont
`configured=false` marad: külön host CONFIG-tranzakció vagy egy korábban már
alkalmazott config explicit CONFIRM-je szükséges. Induláskor a firmware
összeveti a bootstrap encoder-skáláját, polaritását, pullját és kerekített
picométer/count értékét a generált acquisition-fejléccel. Későbbi CONFIG sem
változtathatja meg a tényleges PIO-acquisition paramétereit.

A [közös C stream-adapter](../../firmware/pico_drive/src/drive_control_link.c)
a korábbi USB parser/TX-állapot szűk kiemelése, a Pico és a natív tesztek
azonos hívási útján. Egy részleges TX-frame és egy STOP-ACK fér el; RX/TX
legfeljebb 64 byte/ciklus, TinyUSB legfeljebb négy queue event/ciklus. STOP
visszatorlódás alatt is azonnal a modell tiltóágára megy; a részleges frame
után az ACK megelőzi a következő telemetriát. Több külön STOP esetén a
legújabb ACK felülírja a még függő STOP-ACK-ot, a latch/epoch idempotens;
a host eleve csak egy függő STOP-ot enged. Nincs telemetria-backlog vagy
új logger/service. Disconnect törli a parser/TX/session állapotot és STOP-ot
reteszel; visszacsatlakozás nem állít vissza célt. A control-feedback health
bitje a friss acquisition épségét jelenti, a latchelt drive faulttól külön:
CLEAR-hez új jó mérés kell, a fault önmagától nem törlődik.

A [PicoControlSession és PicoControlOwner](../../v3/adapters/pico_drive_control.py)
az előző codecet, clock-mappinget és nonblocking transporthatárt használja.
Csak azonosított, már átadott transportot fogad; nem keres és nem nyit eszközt,
nincs production process/wiring. HELLO és TIME_SYNC automatikus technikai
forgalom lehet; CONFIG, STOP, CLEAR, CONFIRM, ARM és GOAL explicit. Egy kérés
függhet; STOP visszavonja az előzőt, eldobja a még el nem kezdett frame-et,
a részlegest befejezi. Elveszett/hibás korrelált ACK, 100 ms teljes-frame TX-,
500 ms válasz- vagy 1 s teljes CONFIG-timeout terminális close, retry/rearm
nélkül. A helyi MCU-lease ettől függetlenül lejár; a close nem fizikai STOP-ACK.

ARM/GOAL az eredeti host döntési és lejárati időt kapja; a mapping konzervatív
MCU-határt képez, a lejáratnál 1200 µs mérnöki reakciótartalékkal. Kész frame
nem időzítődhet újra; az eredeti lejárat után érkező ACK nem állíthat vissza
aktív hostengedélyt. Az ACK a kéréskor mentett epochhoz és config
revision/CRC/hosszhoz kötött; nem fizikai alkalmazás-visszaigazolás.
APPLY/CLEAR ACK után a host még az ACK host-receiptjénél is későbbi,
konzervatívan illesztett capture-t igényel ARM-hoz. STOP után új CLEAR,
CONFIG CONFIRM, friss baseline és külön ARM kell. Régi epoch/ACK vagy a STOP
előtt részben elküldött ACTIVE telemetria nem oldhatja fel a visszavonást.

Offline ellenőrzés: az új host/stream pack **45** tesztje a tényleges C
végponttal fut, a korábbi wire/CONFIG packokkal együtt **173** eset.
Natív CTest **3/3**, ASan/UBSan **3/3** sikeres; az új stream-flood teszt
1 280 000 zajbyte és nem olvasó peer mellett is igazolja az eredeti modellcél
lejáratát és a bounded buffereket. Gate **18**, release **28** sikeres.
A release első két futásán meglévő processz/watchdog tesztek időkorlátjai
buktak erős IDE-indexelési terhelés mellett; az elkülönített teljes futás
28/28, 9,50 s. A meglévő tesztküszöbök és driverek nem változtak.

Valódi RP2350/Pico 2 W ELF/UF2 build készült a pinnelt SDK/TinyUSB és a
cache-elt fordító/picotool használatával. A linkerben a control handle/step/link
szimbólumok ténylegesen jelen vannak; PWM driver-szimbólum nincs. Release
stack-report: main 192, stream receive 576, wire decode 560 byte; a parserút
kb. 1,4 KiB a kis calleekkel, IRQ-k előtt. A 4 KiB stack megmaradt. Ezek
fordítási és szoftveres bizonyítékok, nem WCET-, USB-jitter-, stack-watermark-
vagy fizikai LOW-garanciák. Artifactok: `tmp/pico_session_20261130_78HL/`.
Hardvernyitás, firmware-feltöltés és mozgás nem történt. Új teljes V3 MCAP
replay vagy live evidence nincs; a korábbi 528 tickes MATCH baseline marad.

A következő output-contract lépés megvalósítását és a fennmaradó P3 munkát
a 23.7. pont részletezi.

### 23.7 Typed servo-cél, eredeti authority és teljes V3 replay — 2026-11-30

A [WheelServoTarget](../../v3/contracts/messages.py) az eredeti `MotionValidity`,
az összetartozó m/s pár, az eredeti abszolút átmeneti határ és egy véges helyi
lease typed hordozója. A validity már az L8→L9→L10 úton megmarad, STOP esetén
is; új tick-context nem cseréli le a forrásét és nem hosszabbítja meg a cél
lejáratát. Az `ActuatorRequest` és `FinalActuation` servo-változatában a duty
mezők `None` értékűek; vegyes egységű payload érvénytelen.

Az új [stateless L11](../../v3/layers/l11_servo_control.py) az offline
`NativeControlCompositionConfig.servo_control` explicit opciója. A canonical
kerékkorlátokat használja; nincs második host PI, FF vagy encoder-becslő.
A lease az eredeti authority, az explicit maximális idő és az eredeti
transition határ minimuma. Lejárt/visszavont vagy időben nem határolt subfloor
cél tiltott finalt ad; a szabályos nulla kerék nem subfloor.

Az [L12](../../v3/layers/l12_safety_final.py) továbbra is egyetlen final döntést
és egyetlen normál writer-hívást végez. Servo módban a tényleges m/s párból
vizsgál LiDAR-freshnesst, irányt és coverage-et; a duty-epsilon nem nyomhat el
kis sebességű mozgást. A wheel-setpoint teljes authority-metadata eltérése,
illetve a duty/servo mód téves párosítása latchelt FAULT. A writer hibája után
nincs második, kerülő írás. A két normatív architektúracontract és a
`MotorWriter` port e source-változással együtt frissült: bounded handoff
elfogadása továbbra sem fizikai alkalmazás-ACK.

A [host final→GOAL fordítás](../../v3/adapters/pico_drive_control.py) megőrzi az
eredeti issue/expiry/transition időket, a meglévő konzervatív clock-mappinggel
és reakciótartalékkal képez MCU-határokat. Tiltott final explicit STOP, ARM
sosem automatikus. A C endpoint a régi 56 byte-os GOAL mellett 64 byte-os
változatot fogad, amelynek utolsó u64 mezője az MCU-időre illesztett transition
határ. Nem nulla, minimum alatti kerékcél csak véges, még élő átmenetben és
azon belüli lejárattal fogadható el; hibás subfloor cél mindkét kimenetet
tiltja aktív korábbi cél után is, applied-sequence előreléptetése nélkül.
A lease lejárata önállóan nulláz. A motorletiltott capability továbbra is 6.

A strict JSON resolver nem enged `layers.servo_control` kapcsolót, és a bounded,
illetve resident GPIO physical composition már a config létrehozásakor
elutasítja a servo módot. A duty PWM-planner ugyancsak elutasítja a servo
payloadot. Ez megakadályozza az új cél és a régi fizikai writer véletlen
párosítását; új aktív provider vagy implicit backend-váltás nincs.

A capture tárolja az új authorityt, servo payloadot és stateless checkpointot.
A régi duty capture L9/L10 mezőinek bővítése kizárólag a **rögzített L8**
validityből történik; nincs aktuális végrehajtásból vagy időből pótlás.
Servo capture-re ez a migráció nem alkalmazható: hiányzó authority vagy
megváltoztatott source-expiry replay-divergenciát okoz.

Offline validáció:

- Az új servo pack **33** eset; a wire/CONFIG/session és Nav2 integrációval
  együtt **235 sikeres** teszt. A teljes V3 duty/servo lánc mozgást, LiDAR
  STOP-ot, elavult guidance miatti tiltást, checkpoint-restore azonosságot és
  ismételt exact replay MATCH-et vizsgál. Valódi C maggal is fut a
  L12→host GOAL→modell kimenet→eredeti transition/lease lejárat út.
- Normál gate **18**, release **28** sikeres. Natív CTest **3/3**,
  ASan/UBSan **3/3**; bounded subfloor és hibás cél mindkét kerékre tesztelve.
- Az eredeti `tmp/infra_refactor_20261129_ros_smoke/simulation/run/capture.mcap`
  új natív replayje **528 tick MATCH**, ismételt trace egyezéssel és
  `verify-result` PASS-szal. Ez duty/ROS-szimulációs kompatibilitási evidence;
  az új servo lánc evidence-e szintetikus, nem fizikai mérés.
- Új RP2350/Pico 2 W ELF/UF2 fordult a pinnelt SDK/TinyUSB/picotool alapján.
  A hiányzó korábbi compiler-cache csomagjai azonos verziójú, SHA256-ellenőrzött
  Debian csomagokból, helyi `tmp/` toolchainként álltak helyre; letöltés történt,
  rendszertelepítés és új runtime-függőség nem. A linkerben a control/goal/link
  út jelen van, PWM-szimbólum nincs. Text 47432, BSS 15356 byte; stack-report:
  main 192, receive 576, wire-decode 560, control-handle 200, goal-accept 80 byte.

Artifactok és ellenőrzési manifest: `tmp/pico_servo_20261130_pBS4/`.
Eszköznyitás, firmware-feltöltés, motoraktiválás és új live evidence nincs.
Az ELF/UF2 és a stack-report nem fizikai LOW-, WCET- vagy watermark-bizonyíték.

Az itt még fennmaradó P3 szoftveres munkát a 23.8. pont lezárja; a LiDAR-driver
folytatása a 23.9. pont. P2/P3 fizikai kapu továbbra is külön engedélyt igényel,
és nem blokkolja a hátralévő P4–P6 offline munkát.

### 23.8 P3 szoftveres integráció: typed MCU-feedback és egyetlen USB-owner — 2026-11-30

A [McuWheelMeasurement](../../v3/contracts/mcu.py) a lezárt inputban viszi a board,
encoder-config, boot/session/arm-epoch és config revision/CRC identitást,
az acquisition sequence-et, eredeti MCU count/capture/élidőket, kvalifikált
sebességablakot és uncertaintyt, valamint a tényleges output/commit metadata-t.
A [PicoEncoderSource](../../v3/adapters/pico_encoder.py) csak a bounded cache-t
olvassa; nincs device I/O vagy második hostoldali sebességbecslő a controlban.
Duplikált snapshot nem kap új mérési időt. Az [L3](../../v3/layers/l3_state_estimation.py)
MCU-időkülönbséggel validálja a countot, azonos sebességablakot egyszer használ;
az arming epoch váltása önmagában nem törli a folyamatos count-anchor állapotát.
A tick időbélyege és a mailbox olvasása között érkező feedback legkorábban
a következő tickben új mérés. Addig csak a még friss, korábban ismert minta
ismételhető eredeti authorityvel; új fault/epoch vagy CONFIG/baseline-visszavonás
nem rejthető el így. Első vagy stale mérésnél explicit várakozás marad.
Korábban már jelzett kiesés után azonos régi sequence nem állíthatja vissza
a cache érvényességét; valódi új acquisition szükséges.

A [PicoDriveProcess](../../v3/adapters/pico_drive_process.py) az egyetlen USB-owner.
A bounded és resident production composition ugyanazt az objektumot kéri
encoderforrásként és L12 final writerként; nincs GPIO-writer párhuzamosan.
A [strict provider](../../v3/pico_config.py) a canonical resolverben együtt
választja a két irányt, explicit stabil by-id porttal és board ID-val, fix
GP0–3 encoder/GP4–7 motor kiosztással. A runtime Pico módban nem importál
`lgpio`-t a motor/encoder úthoz. Az aktív négy configfájl RP1 maradt.

Az owner technikai CONFIG-ot csak DISARMED állapotban állít be; ez nem ARM.
A [L11](../../v3/layers/l11_servo_control.py) az L12 számára explicit nulla
ARM-célt képez, a lezárt MCU-feedbackből másolt
`McuActuatorPermit(boot, session, arm_epoch, config_revision, config_crc)` értékkel
és eredeti motion-validityvel. Csak ACTIVE lifecycle és L12 ALLOW indíthatja
a CLEAR→CONFIRM→friss post-commit baseline→ARM folyamatot. Idegen epoch,
régi config/permit vagy lejárt cél tilt; a saját, korrelált CLEAR pontosan egy
epoch-lépése követhető. A STOP külön generációs csatornája megszakítja a
pozitív munkát. Egy részleges USB-frame befejeződhet, majd STOP elsőbbséget kap.
Nincs automatikus reconnect/retry/rearm. Hibás vagy meghalt processz cache-e
nem readiness; a child zárásának befejezése nem fizikai STOP-ACK.

Tiszta host-újrainduláskor a STOP_REQUESTED állapotú, már pontosan egyező
alkalmazott config read-only mérésként elfogadható. Nem egyező config esetén
a startup explicit DISARMED CONFIG-ot igénylő hibával leáll; nem töröl faultot
és nem ír felül paramétert magától. A transport csak a konfigurált character
device-ot nyitja, exkluzív és HUPCL beállítással; a fájlleíró út offline
mockokkal ellenőrzött, valódi device-open nem történt.

A [firmware motoradapter](../../firmware/pico_drive/src/pico_motor.c) a hordozható
[DRV8871-policyt](../../firmware/pico_drive/src/drive_motor.c) használja. Az explicit
`R2B4_PICO_MOTOR_OUTPUT=ON` build létrehozza a `r2b4_pico_drive` képet; a
`r2b4_pico_encoder_probe` továbbra is motorletiltott. Capability 6/7 különül el,
a feedback 156 byte, az eredeti 100 byte-os prefix megmaradt. Az időzített
ablakbecslés és a helyi PI élkorból lecsengő visszacsatolása külön mező.
A link bounded response-bufferrel már részleges telemetria mellett sem
dobja el a normál requestet. Tényleges PWM/commit, watchdog és resetreakció
fizikai mérés nélkül nem elfogadott.

Offline bizonyíték:

- P3 végső célzott regresszió **369 PASS, skip nélkül**, benne typed encoder boundary 51,
  teljes V3 MCU-feedback integráció 8, provider/FD/startup 18 és owner recovery 8.
  Valódi natív C endpointtal pure-pump és spawn-process út is fut; régi permit,
  STOP CLEAR/CONFIRM/ARM közben, lease-lejárat, stale/death és clean restart tesztelt.
  Az assembleres PIO-modell 49 esete a firmware-build saját SDK `pioasm`
  eszközével ugyanebben a végső aggregált futásban is sikeres.
- A V3 teszt négy 13 tickes forgatókönyvön vizsgálja a source→L3→L11→L12
  láncot, checkpoint-restore-t, exact ismételt replayt és permit-tamper divergenciát.
- Natív CTest **4/4 PASS**, ASan/UBSan **4/4 PASS**. A pinnelt Pico SDK-val
  próba és motoros ELF/UF2 is fordult. Probe text/BSS 48320/15444,
  motoros 51160/17732 byte; a probe-ban nincs PWM-szimbólum. A motoros
  stack-report main 192, receive 584, motor-plan 64, Pico-apply 32 byte;
  ez statikus fordítói adat, nem watermark/WCET.
- Normál `./r test` gate **18 PASS**, `./r test release` **28 PASS**.
- Az eredeti, változatlan ROS-szimulációs MCAP új replayje **528 tick MATCH**,
  `repeated_trace_match=true`, `verify-result` **PASS**. Ez a régi duty-út
  kompatibilitását bizonyítja; az új MCU-integráció evidence-e szintetikus.

P3 szoftveresen integrált. Artifactok: `tmp/p3_integration_20261130_rOzT/`,
firmware és manifest: `tmp/pico_motor_20261130_Q6rN/`. Fizikai validáció,
eszköznyitás, firmware-feltöltés és motoraktiválás nem történt. Nyitott marad
a tényleges bekötés, reset/BOOTSEL/brownout LOW, PWM és watchdog reakció,
USB-jitter, encoder/mechanikai kalibráció és terhelt host időmérése.

### 23.9 P4 offline LiDAR-driver: pinnelt SDK és production process-integráció — 2026-11-30

A 18.1. pont döntése megvalósult: a [kis C ABI](../../native/rplidar_sdk/bridge.h)
a gyártói SDK `99478e5fb90de3b4a6db0080acacd373f8b36869` refjét használja;
68 forrás/header/licenc hash ellenőrzött. Az eredeti SDK-fa változatlan,
automatikus configure-letöltés nincs. Csak a BSD SDK linkelődik, a GPL
demoalkalmazások nem. A [UPSTREAM](../../native/rplidar_sdk/UPSTREAM) rögzíti
a refet, archive-hasht, Linux CLOCK_MONOTONIC időforrást és adaptációt.

A Standard dekóder fixture-je hibát tárt fel: a legalább 360°-os wire-szög
HQ-konverzió közben érvényes tartományba csordulhatott, hamis coverage-et adva.
A `standard-angle-guard-v1` szűk patch a buildbe másolt handlerben eldobja
a hibás folyamatban lévő scant, az eredeti SDK új sync node-on áll helyre.
Nincs saját packet-parser. A loader pontos SDK-refet, **ABI 2**-t és ezt az
adaptációt kéri; régi vagy ismeretlen könyvtárat elutasít. Fix 8192 node-os
native buffer van, a telítettség vagy csonkolás explicit hiba.

A [SlamtecRplidarC1](../../v3/adapters/slamtec_lidar.py) a meglévő driverfelületet
valósítja meg; a [factory](../../v3/adapters/native_lidar_port.py) explicit
`slamtec_sdk` provider esetén választja. C1 Standard/460800, stabil by-id,
pontos library path szükséges; nincs párhuzamos serial-owner vagy fallback.
A [LiDAR-processz](../../v3/adapters/process_lidar_port.py) SDK módban nem indítja
a Python serial readert. Reconnect új generation, idővisszalépés explicit hiba.
A raw scan eredeti pontsorrendjével együtt megőrzi az időforrást, SDK-refet,
első node becsült idejét, sample-durationt, generationt és bounded driver
metadata-t. A control-projekcióba csak a szükséges skalár lineage kerül.

A pinnelt SDK Linux-monotonic időből becsli a Standard node idejét; a native
timestamp támogatás false. USB-bufferelés/scheduling felső korlátja ismeretlen,
az SDK belső elveszett scanjeinek száma nem figyelhető meg ezen az API-n.
Ezért `measurement_timing_valid=false`, uncertainty `None`: raw capture és
diagnosztika megmarad, de a safety/readiness, matcher, SLAM és map-evidence
nem kap érvényes megfigyelést. A runtime health-frissítés sem írhatja ezt
OK-ra. Új receipt-időből nem lesz kitalált mérési vagy sugarankénti idő.

A tényleges SDK `ILidarDriver` in-memory `IChannel` fixture-rel futott:
nem saját vagy mock dekóder. Az offline fixture a protokollon adott device
info/health/módválaszokat, normál és hibás Standard node-okat használ.
A production factory, raw capture, control-projekció, L12 duty/servo safety,
natív/SLAM process export- és map-guard integrációja **14/14 PASS**;
benne a négy canonical config→resolver→capture/replay codec→SDK factory út.
A könyvtár helyben lefordult és a `runtime/deps/slamtec/` prefixbe települt;
az aktív konfiguráció továbbra is `python_standard`, stabil C1-port nélkül.

A szélesebb LiDAR-regresszió **186 külön tesztesete PASS** az aggregált és
célzott végső futások uniójában. Az első aggregált futás 179 PASS és hat
örökölt fixture-hibát adott; ugyanaz a hat hiba az izolált `ac3c1a5` baseline-on
is reprodukálódott, egyező érintett production-source hash mellett.
A két legacy pack konfigurációból származtatott grid/window geometriát,
az akadálycellát ténylegesen keresztező free-rayt és a valódi test+safety
burkolást vizsgál; a production térképezési/footprint kód változatlan.
A javított két pack és az SDK-integráció együtt **77 PASS**; a többi
109, változatlan teszteset korábbi sikeres ellenőrzését nem ismételtük.
Baseline-proof: `tmp/lidar_baseline_ac3c1a5_EmvK/`, végső log:
`tmp/lidar_sdk_20261130/fixture-integration-final.log`.

P4 offline driver és process-integráció kész; a 18. és 20. fejezet teljes
idő/fedettség, loss és fizikai A–B kapuja nem teljesült. Következő offline
feladat a P5 typed sugarankénti/irányonkénti idő- és coverage-szemantika,
a meglévő deskew és replay-határokon. Fizikai mérés hiánya ezt nem blokkolja,
de ismeretlen fizikai késésből nem származtatható pozitív safety authority.
SDK-fixture artifactok: `tmp/lidar_sdk_20261130/`; közös validációs artifactok
és manifest: `tmp/p3_integration_20261130_rOzT/`.

### 23.10 P5 safety-határ és motormentes C1/IMU mérési slice — 2026-12-01

A `639488d` source-állapotban már jelen volt a
[typed irányonkénti evidence](../../v3/contracts/lidar.py), az acquisition edge
[coverage/idő redukciója](../../v3/lidar_safety.py), az L12 legrégebbi lehetséges
sugáridőből számolt freshness-e és a történeti capture-kezelés. A dokumentált
státusz ezt még nem követte; a rétegcontract időszabályát most ehhez a
megvalósult határhoz egyeztettük. A policy az új élő configban közösen választott
producer/consumer érték; hiányzó evidence, sugáridő vagy uncertainty nem kap
midpoint-fallbacket. Régi capture kizárólag rögzített régi konfigurációjával
futhat. Ez az irányonkénti safety-rész, nem teljes P5-elfogadás.

A meglévő [sensor_measurement](../../tools/v3_sensor_measurement.py) explicit
`--lidar-port /dev/serial/by-id/... [--with-imu]` módot kapott. Egyetlen SDK
connectiont pollol a diagnosztikai edge-en, production matcher/control/encoder/
motor-owner nélkül. A gyártói dekóder, a driverrel megosztott tiszta
scankonverzió, az eredeti pontsorrend és érvénytelen returnök megmaradnak.
A BNO055 a meglévő register-driver és canonical busz/cím/mód konfiguráció
alapján opcionális; kért, de hiányzó/hibás IMU nem lesz csendben elhagyva.
Eszköz-/health-/óra-/stallhiba és kézi megszakítás után nincs automatikus
reconnect vagy újramérés. A launcher meglévő operator lockját a teljes
eszköz- és capture-lezárásig tartja. Az aktív négy configfájl változatlan.

A nyers scanek és IMU-események a meglévő ObservationHub → MCAP fogyasztón
mennek; a konzol másodpercenként kis geometriai/stream összegzést kap.
A saját `tmp/lidar_sensor_.../` könyvtárban `measurement.json` és az eredeti
`capture.mcap` marad. A capture append-only lezárása már control tick nélküli
szenzorfelvételt is kezel, a final idő megtartja a mérési óra tartományát;
ilyen felvétel **nem replay-complete**. A fixture valódi MCAP-visszaolvasással
és integritásellenőrzéssel vizsgálja ezt, nem mesterséges control tickekkel.

Offline validáció:

- A LiDAR-driver/integráció/directional safety célzott ellenőrzésének **76
  külön tesztesete PASS**, a végső futások uniójában. Benne az új mérőút 6
  esete: valódi pinnelt SDK-dekóder + MCAP + BNO055 register-fixture;
  transporthiba, visszalépő óra, kézi stop, hiányzó IMU és close-hiba.
  A fizikai SDK-open a fixture-ben tiltott. A szögkvantálást az SDK HQ-konverzió
  dokumentált fixture-toleranciájával ellenőrizzük, a sorrend/range/quality exact.
- A már meglévő teljes V3 directional duty/servo két szintetikus 13 tickes
  forgatókönyve checkpointtal, ismételt exact replay **MATCH**-csel futott;
  hiányzó/tamperelt evidence nem örököl pozitív motion-authorityt.
- A meglévő közvetlen MCAP-regresszió **12 PASS**; normál `./r test` **18 PASS**,
  `./r test release` **28 PASS**. A telepített helyi SLAMTEC könyvtár
  offline betöltése ABI 2 / a pinnelt SDK-ref / adaptáció egyezést ad;
  eszköznyitás nélkül. A guarded launcher-súgó és a port nélküli szenzoros
  kapcsolók elutasítása is ellenőrzött.

Artifactok és logok: `tmp/lidar_sensor_slice_20261201/`. Az első mérőút-fixture
a tick nélküli capture pre/post-window feltételét tárta fel; ez javítva.
A teszt külön kezeli a HQ-szögkvantálást, nem követel hamis bitazonosságot az
eredeti Standard szög és a HQ-visszavetítés között.

A mérföldkő idején következő fizikai lépés a [60 másodperces álló, majd opcionális IMU-s kézi
próba](LIDAR_MOTOR_NELKULI_PROBA.md) volt. Ebben a slice-ban még **nem volt új live evidence**;
az azóta sikeres C1-mérést a 23.11. pont rögzíti.
Az ismeretlen USB/scheduling felső késéskorlát és az SDK belső nem látható
scanvesztése miatt továbbra is `measurement_timing_valid=false`; a stream PASS
nem fizikai időminősítés vagy hajtásengedély. A szenzoros próbához kész a
belépés, de nyitott a fizikai idő/loss-kapu, a közös deskew/fúzió és a production
runtime elfogadása. A motormentes mérőmód nem jelenti e kapuk teljesítését.

### 23.11 Élő C1 PASS és mérési időhöz kötött közös SE(2) geometria — 2026-12-01

A felhasználó megerősítette az SDK-driver sikeres élő működését. Az eredeti
`tmp/lidar_sensor_1w20szt2/measurement.json` és `capture.mcap` alapján 15,017 s
alatt 131 scan, 8,723 Hz átlagos ráta és 105,624 ms legnagyobb receipt-rés
mérhető. Mind a négy irányszektor utolsó coverage-értéke megfelelő. C1 modell
65, firmware 258, hardver 18, Standard mód; az IMU ebben a mérésben nem vett
részt. Az eredeti MCAP közvetlen ellenőrzése **COMPLETE / PASS**, 135 üzenet,
nulla karantén. Ez a driver élő adatfolyamát és a rögzítés integritását igazolja;
control tick hiányában nem replay-complete, és nem fizikai időminősítés.

A [közös geometriai edge](../../v3/adapters/lidar_deskew.py) minősített, eredeti
`measurement_monotonic_ns` pontidőkből egyszeri SE(2) korrekciót végez a teljes
scan eredeti midpointjára. A [meglévő LiDAR-processz](../../v3/adapters/process_lidar_port.py)
ugyanazt az eredményt adja a bounded local-perception és a ROS/SLAM exportnak.
A LiDAR-offset a transzformációban szerepel, a kimenet továbbra is LiDAR-frame;
a downstream CW→CCW rebin nem új mérési időrend. A ROS virtuális scan midpoint
stampet és nulla `time_increment` értéket őriz. A nyers pontsorrend, safety
evidence és eredeti MCAP nem változik. A relatív matcher saját forgási
korrekciója megmarad, kerékodometriából származó transzlációt nem kap.

A megoldás a meglévő bounded pose-historyt használja: egyetlen immutable
history-snapshot a teljes derivált scanhez, eredeti lokális odom-generation és
heading/translation minőség minden mintán. Generációváltás üríti a shared
historyt; hibás köztes minta nem szűrhető ki interpolációs híd képzéséhez.
Lineáris x/y és rövid ívű yaw interpoláció, legfeljebb 100 ms pózmintaköz;
extrapoláció nincs. A bizonytalansággal kibővített teljes scanintervallumnak
azonos generációjú, megfelelő minőségű pózokkal fedettnek kell lennie.
Hiányos idő/póz/minőség esetén a teljes geometria visszatartott; a késői póz
csak az eredeti mérési freshness-budgeten belül oldhatja fel a pending állapotot.

A `lidar_runtime.maximum_deskew_uncertainty_ns` explicit, nemnegatív tolerancia;
a resolver alapértéke **0**, nincs kitalált fizikai késésbudget. A jelenlegi
SDK `timestamp_uncertainty_ns=None` és `measurement_timing_valid=false`
állapota megmarad. A sensor-only PASS, névleges sample-duration vagy friss
receipt nem aktiválhat SE(2) geometriát vagy pozitív safety-authorityt.

Újrafelhasználási ellenőrzés: a hivatalos
[laser_geometry](https://github.com/ros-perception/laser_geometry/blob/ros2/src/laser_geometry.cpp)
idő szerinti transzformációja és a
[REP-105 lokális odom-szemantikája](https://github.com/ros-infrastructure/rep/blob/master/rep-0105.rst)
az alap. A közvetlenül acquisition-ownerben szükséges robothoz kötött SE(2)
adapter nem kap új ROS/TF/Eigen függőséget. A
[LaserScan](https://github.com/ros2/common_interfaces/blob/jazzy/sensor_msgs/msg/LaserScan.msg)
nyers első-sugár időszabályát a midpointra kompenzált virtuális scan nem
állítja magáról: a reference-idő és a deskew-modell explicit lineage.

Validáció: `./r test` **18 PASS**, `./r test release` **28 PASS**; a végső
SE(2)/pose-feedback/SDK/directional ellenőrzés **68 külön tesztesete PASS**, a
végső futások uniójában; a process-recovery/ROS transport regresszió **25 PASS**.
A két teljes V3
duty/servo directional forgatókönyv checkpointtal és ismételt exact replay
**MATCH** eredménnyel futott. Független ferde fal truth: egyenes, ív, forgás,
álló holdout; az ív 20 ms pózinterpolációs maradékhibája <0,04 mm. Ez
szintetikus geometriai bizonyíték, nem a C1 fizikai pontossága. Az időhiány,
túl nagy uncertainty, pózrés, quality-vesztés és generation-reset fail-closed.
Artifactok és logok: `tmp/p5_se2_20261201/`.

Fennmarad: C1 fizikai idő/loss-minősítés; BNO055 sample-time/késés és a teljes
wheel/IMU fúziós elfogadás; mozgási deskew-holdout és production ROS/simulator
P5/P6 forgatókönyvek. Új élő IMU-mérés vagy motoros próba ebben a slice-ban nem
volt. A négy aktív konfiguráció változatlan, RP1/Python-driver baseline maradt;
az SDK-provider és a Pico aktívvá tétele külön nyitott integrációs kapu.

### 23.12 BNO055 időbizonyíték, kerék–gyro időkapu és élő C1+IMU mérés — 2026-12-01

A [BNO055 register-adapter](../../v3/adapters/bno055_device.py) külön rögzíti a
32 byte-os burst tényleges kezdetét/végét. Az acquisition referencia és a
konzervatív mintaidő egész nanomásodpercként megy tovább; a float `timestamp`
csak kompatibilitási mező. A későbbi calibration/status olvasások nem tolják
előre a burst végét. Az opcionális, canonical
`imu.maximum_sample_latency_ns` csak a gyro és fused heading teljes korát
lefedő minősített felső korlát lehet. Hiányában `None`, a fizikai sample-time
explicit ismeretlen. Minősített korlátnál a lezárt fizikai intervallum
`[read_start − latency, read_end]`, és a freshness az alsó határból számítandó.

A [meglévő IMU-processz](../../v3/adapters/process_imu_device.py) fix kapacitású
közös története együtt viszi az acquisitiont, a burst határait és a publication
idejét. Hibás vagy visszafelé mozgó idő nem publikálható. A szülő a publication
cutoffját ellenőrzi a cache használatakor is; eredeti mintát nem időzít újra.
Az új [IMU reading/source](../../v3/adapters/live_imu.py) kompakt skalármezői az
L2/L3 inputban és capture/replayben is megmaradnak. Részleges metadata nem
válhat történeti, metadata nélküli inputtá. Az L2 a még nem lezárt vagy hibás
minősített felső időhatárt elutasítja.

Az [L3 közös időkapuja](../../v3/layers/l3_state_estimation.py) csak akkor enged
új kerék–gyro keresztellenőrzést, ZUPT-ot, stationary-bias/hold frissítést,
ha a teljes minősített IMU-intervallum mindkét eredeti GPIO velocity-ablakba
belefér. A canonical `layers.estimation.maximum_wheel_imu_skew_ns` opcionális
tolerancia, alapértéke **0**, legfeljebb az L3 freshness-budgetje. Ismeretlen
vagy hibás idő a már aktív joint holdot is visszavonja, új kerékmérés nélküli
tickben is. Nincs gyro-resampling, új EKF vagy új slip-detektor. A kumulatív
count-odometria és az önálló, acquisition-időn alapuló heading/rate út megmarad;
ez utóbbi nem fizikai időminősítés. A történeti, új időmetadata nélküli input
az eredeti replay-szemantikával fut. MCU-feedbacknél a lezárt mapping egyelőre
a capture-időt határolja: a régebbi velocity-ablakvégek host-domain korlátja
nélkül az új joint heurisztikák tiltottak. Ez külön következő szoftveres tétel.

Újrafelhasználási ellenőrzés: a [Bosch BNO055 adatlap](https://www.bosch-sensortec.com/media/boschsensortec/downloads/datasheets/bst-bno055-ds000.pdf)
3.6.3. pontja névleges kimeneti rátákat ad; ebből nem származtatunk fizikai
késéskorlátot. A meglévő fused register-út, rate-only policy és egyetlen lokális
EKF maradt. A [robot_localization konfigurációs referencia](https://github.com/cra-ros-pkg/robot_localization/blob/b1e373177cc8190f2a424243a73a1023c882140f/doc/configuring_robot_localization.rst)
alapján továbbra sem kezeljük független IMU-ként a fused yaw-t és a gyrot;
új ROS-/I²C-/fúziós dependency nem került be. A két normatív contract a
source-szal együtt kapta meg a célzott időbizonyíték-szabályt.

**Élő, motormentes evidence:** az explicit engedéllyel indított egyetlen
sensor-only C1+IMU mérés **PASS**, 20,021 s, **182 scan / 9,090 Hz** és
**718 IMU-burst**. A LiDAR legnagyobb receipt-rése 106,489 ms; a négy utolsó
irányszektor coverage-e megfelelő. Az IMU SYS_STATUS=5, gyro calibration=3;
a system/accel/mag kalibráció a mérés végén 0, így az abszolút heading nincs
minősítve. Az eredeti MCAP **COMPLETE/PASS**, 904 üzenet, nulla karantén.
Mind a 718 mintán helyes az acquisition ≤ burst-start ≤ burst-end ≤ publication
időrend. Burst-medián **4,302 ms**, mért maximum **6,595 ms**; legnagyobb
burst-start rés **44,015 ms**. Ez a sensor-only diagnosztikai loop hostideje,
nem a production owner 50 Hz-es időzítési vagy a szenzor belső késésének
elfogadása. Mind a 718 fizikai mintaidő helyesen **minősítetlen** maradt.

Az új idő/transport és recovery pack **53 PASS**; a valódi SDK-dekóderes,
motor-/encoder-/Pico-nyitást tiltó C1+IMU fixture és a canonical config pack
**6 PASS**. A végső `./r test` **18 PASS**, `./r test release` **28 PASS**.
A nagyobb fúziós/Pico/SE(2)/pose-feedback regresszió a végső futások uniójában sikeres,
a config pack elavult planner-only fixture-je explicit változatválasztást kapott.
Két teljes V3 duty/servo időbizonyíték-forgatókönyv checkpointtal és ismételt
exact replayjel **MATCH**, az időminősítés átírása divergenciát okoz.
A korábbi `tmp/infra_refactor_20261129_ros_smoke/simulation/run/capture.mcap`
ismételt replayje **528 tick MATCH**, `verify-result` **PASS**.
Artifactok és logok: `tmp/p5_imu_time_20261201/`; a fizikai forrás az ottani
`live_c1_imu/capture.mcap`, a kis időelemzés `live_timing_analysis.json`.

Fennmarad: C1 fizikai idő/loss-korlát; BNO055 belső késés és teljes kalibráció;
MCU velocity-ablakok konzervatív hostidő-határa; teljes időillesztett wheel/IMU
fúziós és mozgási deskew-elfogadás; production ROS/simulator P5/P6 forgatókönyvek.
A sensor-only MCAP control tick nélkül nem replay-complete; az új fúziós
replay szintetikus. Motor-/encoder-/Pico-device, firmware-feltöltés és fizikai
robotmozgás nem történt. A négy aktív config változatlan, RP1/Python-driver
baseline maradt; P2/P3 fizikai és P5/P6 elfogadás nincs lezárva.

### 23.13 MCU-ablakok hostidő-határa és a meglévő Pico-szimulátor — 2026-12-01

A source-first ellenőrzés a `PicoControlSession._close_observation` →
`PicoEncoderSource` → L0/L2 → L3 és capture/replay útját, valamint a
`navigation_simulator.Plant` → `NativeControlComposition` → L12 → virtuális
sink bekötését követte. A négy aktív config RP1/Python-driver baseline maradt;
új fizikai provider nem lett aktiválva.

A [meglévő óraillesztés](../../v3/adapters/pico_drive.py) a lezárt capture-intervallumból
az eredeti MCU velocity-ablak mindkét végpontjára egész host-ns alsó/felső
korlátot ad. A két mikrosekundumos kvantálás és az explicit drift-korlát a
teljes történeti távolságon szerepel; a 160 ms-os régi végpont nem kapja meg
a capture 100 ms-os freshness-cutoffját. Negatív idő vagy túl nagy uncertainty
esetén nincs clamp vagy új receipt-alapú idő: az adott kerék időminősítése
hiányzik, a count/capture külön tovább használható. Új sync nem írja át a már
lezárt snapshotot. Ugyanaz az MCU-ablak új feedback-sorszámmal sem új velocity
measurement; a meglévő L3 ablakazonosság-kapu megmaradt.

A `McuWheelMeasurement` oldalanként négy host-ns határt őriz, az eredeti
MCU-időkkel és mapping revisionnel együtt. Az L3 az összes lehetséges kezdés
legkésőbbi és az összes lehetséges befejezés legkorábbi ideje közti biztos
intervallumot vizsgálja; mindkét keréknek tartalmaznia kell a teljes minősített
IMU-intervallumot, a már meglévő explicit skew-tolerancia szerint. Ismeretlen
vagy üres közös időablak nem enged joint korrekciót. Új hostoldali becslő,
gyro-resampling vagy EKF nem került be. A régi, mezők nélküli MCU-capture
eredeti encodingja/replayje megmarad; új minősítetlen IMU-idő nem kerülhet a
történeti kompatibilitási ágba.

A [meglévő szimulátor](../LOCAL_NAVIGATION_SIMULATOR.md) explicit
`--drive-model pico` módja natívan fordítja a közös firmware encoder/FF/PI,
protokoll/link és motor-plan C-kódját egy kis, példányonkénti memóriakötéssel.
A production `PicoMotorSession`, `PicoControlOwner`, `PicoFinalPump` és
`PicoEncoderSource` dolgozik a bounded 64 byte-os virtuális kapcsolaton.
A külön plant 1 ms-os lépésekben kapja a commitált PWM-et és ad kvantált X4
countot; L0–L12 továbbra is 20 ms-os lezárt inputból fut. A gyorsulás/jerk
riportja a meglévő control-kadenciát őrzi. Inicializáláskor csak DISARMED
acquisition/CONFIG fut; ARM kizárólag canonical L12 nulla permitből indulhat.
Alapértelmezett a korábbi duty-sink; nincs fizikai configátírás, portnyitás vagy
új framework/dependency.

A pillanatnyi raycast-scan minősített virtuális sugáridőt, az ideális IMU
explicit mintaidőt kapott. A LiDAR a production directional safety-redukciót
használja; a delay/drop az eredeti időt és coverage-evidence-et öregíti.
Nincs gördülő C1-scan vagy mozgási deskew-modell, így ez nem a fizikai idő- és
deskew-kapu elfogadása. A szimulátor sebességzajt count-módban elutasít;
USB/PIO/DMA, elektromos vagy fizikai watchdog-garanciát nem modellez.

A teljes ROS-próba két valódi integrációs hiányt tárt fel. A passzív
`NavigationDecisionRecorder` még duty-n hívott `abs()`-ot; most a typed
servo-célból figyeli a motion-átmenetet. A DRC1 átadásból kimaradt a canonical
görbe fenntartó PWM-je: az MCU sub-first-knot feedforwardja ezért a plant
maintenance-floorja alá esett, majd helyesen `R2_MISSING_EDGE` faultot adott.
A meglévő pontformátum első `(0, maintenance-floor)` anchorja pontosan a
host `WheelCalibrationCurve.interpolate` görbéjét viszi át. A nulla cél külön
LOW/LOW marad; PI-paraméter és fault-határidő nem változott. A canonical blob
most **716 byte**; a változatlan 32 pont/2188 byte maximumban az anchor is
számít (nem nulla floorral legfeljebb 31 pozitív pont). Nincs ponteldobás.
Régi pozitív-pontos blob az új firmware-rel érvényes; az új anchort a régi
firmware elutasítja, ezért a host/firmware build összetartozik.

Újrafelhasználási ellenőrzés: a hivatalos
[ros2_control DiffBot](https://control.ros.org/rolling/doc/ros2_control_demos/example_2/doc/userdoc.html)
páros kerékcél/állapot határát követjük a meglévő saját protokollon;
a firmware időalapja továbbra is a hivatalos
[Pico SDK timer API](https://github.com/raspberrypi/pico-sdk/blob/079c6f39023649b154152db30f1d781e884879bc/src/rp2_common/hardware_timer/include/hardware/timer.h).
Új ros2_control, Gazebo, micro-ROS vagy soros függőség nem szükséges.

Validáció:

- Aszimmetrikus, pozitív/negatív driftű független óra-oracle; kvantálási és
  régi ablakhatárok; typed input/capture megőrzés és hibás intervallumok;
  L3 közös időkapu; teljes V3 checkpoint és ismételt replay **MATCH**.
  Az ablakhatár eltüntetése nem marad MATCH. A végső kapcsolódó
  encoder/IMU/időkapu pack **104 PASS**.
- A protokoll/control/provider/recovery és teljes MCU-feedback pack
  **134 PASS**. A négy canonical FF-görbe a tényleges C-adapterben kis pozitív,
  negatív, knot feletti és nulla célon egyezik a hosttal; a reversal hold
  megmarad. A 31 pont + anchor maximális CONFIG ténylegesen átmegy;
  32 pozitív pont + floor világos hibát ad, nem csonkul.
- Egyenes és kétirányú íves, független plantes Pico/V3 zárt hurok,
  canonical STOP/nyugalom, teljes capture és ismételt replay **MATCH**;
  host tick nélküli lease-fault után nulla PWM és nincs automatikus rearm.
  A késleltetett LiDAR nem fiatalít safety-evidence-et. A natív CMake/CTest
  **4/4 PASS**; a passzív navigációs recorder regressziója sikeres.
- Production SLAM Toolbox/Nav2, eredeti `room` scenario, Pico-mód:
  **PASS / GOAL_COMPLETE**, collision **0**, végső STOP és nyugalom;
  **428 tick replay MATCH**, `verify-result` **PASS**, végponthiba **0,0175 m**.
  Eredeti `corridor`: **PASS / GOAL_COMPLETE**, collision **0**, STOP/nyugalom,
  **889 tick replay MATCH**, verifier **PASS**, végponthiba **0,0359 m**.
  Ez két seed-7 virtuális mérés; nem a több-seedes P6 vagy fizikai pontosság.
- Az eredeti `lidar_dropout` teljes ROS/Pico scenario **FAIL**:
  `TRUTH_GOAL_NOT_REACHED`, `EXCESSIVE_STATIONARY_INTERVAL`. A régi safety-idő
  kifutásakor STOP, majd `NAV2_STALE` → `NAV2_FAILED` és tartós
  `ACTUATION_REVOKED` következett. Collision **0**, végső STOP/nyugalom és
  **1284 tick replay MATCH**; ez a biztonságos leállást igazolja, a kiesés
  utáni feladatteljesítést nem. Automatikus újraküldés/rearm nem került be a
  sikertelen mission elfedésére; a recovery-elfogadás nyitott.
- Végső normál `./r test` **18 PASS**, `./r test release` **28 PASS**.
  A változatlan `tmp/infra_refactor_20261129_ros_smoke/simulation/run/capture.mcap`
  új replayje **528 tick MATCH**, verifier **PASS**; a régi duty/ROS capture
  kompatibilitása is ellenőrzött (`tmp/pico_sim_validation_20261201/legacy_replay.json`).

Az eredeti artifactok: `tmp/pico_sim_room_floor_20261201/run/`,
`tmp/pico_sim_corridor_20261201/run/`, `tmp/pico_sim_dropout_20261201/run/`;
natív build: `tmp/pico_sim_validation_20261201/native/`. A megelőző két
sikertelen ROS-próba is megmaradt (`tmp/pico_sim_room_20261201/`,
`tmp/pico_sim_room_fixed_20261201/`); az első recorder-hibával és incomplete
capture-rel, a második a hiányzó maintenance-floor miatti encoder-faulttal
zárult. E hibák után javítás és célzott ellenőrzés előzte meg az új virtuális próbát.

Fennmarad: az MCU drift-/USB-/STOP és encoder/drive fizikai kapui; C1 fizikai
idő/loss-korlát és mozgási deskew; BNO055 belső késés/kalibráció és teljes
időillesztett fúziós elfogadás; a P5/P6 recovery, több-seedes holdout,
map-save/load, eltérő kezdőhely és endurance csomagja. A virtuális
runtime-költség a natív modell, raycast és evidence teljes munkáját is méri;
több tick 20 ms fölé került, tehát ez nem production control-timing vagy a
≤10%-os P6 regressziós kapu elfogadása. Motor-/encoder-/Pico-device,
firmware-feltöltés és fizikai robotmozgás nem történt; új élő szenzormérés sem.
A négy aktív config változatlan.

### 23.14 Első élő Pico USB-integráció — 2026-12-02

**Az első próba állapota: a firmware-feltöltés és USB-enumeráció igazolt; a
protokollos elfogadás ekkor még nyitott.** A javítás utáni sikeres mérés a
23.15. pontban szerepel. A Pico 2 W USB-n a Pi 5-höz csatlakozik; a felhasználó
közlése szerint a motorok, encoderek, LiDAR és IMU leválasztva. Robot-runtime
nem futott, fizikai mozgás nem indult. A production konfiguráció RP1 maradt.

A source-first ellenőrzés az `encoder_probe.c` → `r2_control_link` /
`r2_control_step`, illetve `open_pico_transport` → `PicoControlOwner` /
`PicoControlSession` utat követte. A production bounded/resident runtime
`PicoDriveProcess`-t csak együtt kiválasztott encoder/motor-provider mellett
injektál; ezt most nem aktiváltuk. A külön diagnosztikai session pontosan
`capabilities=6` motorletiltott képet fogad, motoros firmware-t elutasít.

#### Elvégzett lépések és eredmény

- Kezdő working tree tiszta. USB: `2e8a:000f`, `RP2350 Boot`,
  `/media/alba/RP2350`; chip **RP2350 A2**, chip-ID `292e685cd76c649a`.
- A régi flash teljes **4 194 304 byte** tartománya mentve és visszaellenőrizve
  (`picotool save -r 0x10000000 0x10400000 -v`, OK). Nem csupa `0xff`;
  a programmetadata hiányából nem következett üres flash. Az automatikus
  méretfelismerés nem működött, ezért a Pico 2 W dokumentált 4 MB tartománya
  szerepelt az explicit mentésben. OTP-t nem módosítottunk.
- Friss `pico2_w` / ARM Secure Release build a rögzített SDK/TinyUSB/picotool
  refeken. `R2B4_PICO_MOTOR_OUTPUT=OFF`, cél `r2b4_pico_encoder_probe`.
  A linkerben control handle/step van; Pico-motor/PWM-writer nincs.
  Feltöltés és flash-verify **OK**, egyszeri alkalmazásindítás sikeres.
- A négy canonical config másolatából készült mérési snapshot egyetlen
  eltérése `encoderek.input_pull_up=true`. Ez a leválasztott GP0–3 bemeneteket
  stabilizálja; nem az encoder tényleges elektromos bekötésének elfogadása.
  A repository `conf/` fájljai változatlanok.
- Új USB-eszköz: `2e8a:0009`, **R2B4 Pico Probe**,
  `/dev/serial/by-id/usb-Raspberry_Pi_R2B4_Pico_Probe_292E685CD76C649A-if00`.
  A firmware és a BOOTSEL USB-serialja egyezik. A protokoll HELLO-egyezés
  ettől külön, még ellenőrizendő kapu.
- Az egyetlen, 20 s-ra tervezett USB-próba **FAIL**: egy HELLO ment ki,
  **0 feedback / 0 válasz**, CONFIG/STOP/ARM/GOAL/CLEAR nem ment ki.
  A host 0,024 s körül `ConnectionError: Pico transport EOF` hibával lezárt.
  Nem történt automatikus újranyitás, reset, fault-clear vagy új mérés.

**Konkrét hiba és javítás:** a production
[`open_pico_transport`](../../v3/adapters/pico_drive_process.py) a nem kanonikus
TTY-t `VMIN=0, VTIME=0` módban nyitotta. Linuxon az adat nélküli olvasás ekkor
`b''` lehet, amit a közös `FdTransport` EOF-nak tekint. Ugyanez valódi kernel
PTY-n hardver nélkül reprodukálható. A javítás `O_NONBLOCK` mellett `VMIN=1,
VTIME=0`: az üres kapcsolat `EAGAIN`-t ad, amit az adapter normál adatnélküliségként
kezel; a tényleges hangup továbbra is hiba. Nem lazítottuk a közös EOF-kezelést.
Az új PTY-regresszió a javítás előtt azonos EOF-hibával bukott, utána a kétirányú
bináris transzferrel és a valódi peer-close hibával együtt sikeres.

Validáció: natív CTest **4/4 PASS**; Pico provider/protokoll/control pack
**122 PASS**; `./r test` **18 PASS**, `./r test release` **28 PASS**.
A javított openerrel **új élő próba még nem történt**. A hibás
próbából a Pico healthje, config-állapota, STOP-visszaigazolása és az óraillesztés
nem ismert; a statikus firmware-LOW nem feszültségmérés. Teljes V3 MCAP és
canonical replay ebben a USB-only scope-ban nincs.

Artifactok: `tmp/pico_usb_20261202_jgszhfia/`. Eredeti források:
`flash_before.bin`, `build_manifest.json`, `firmware_info.txt`,
`flash_load.log`, `probe.py`, `wire.bin`, `wire_analysis.json`,
`feedback.jsonl`, `probe_report.json`. A futott script hashét és a firmware/config
hashéket a manifest rögzíti. A javítás utáni, még nem futott következő script
`probe_next.py`; ez már a production `open_pico_transport` függvényt használja,
és új output-könyvtárat követel. Ezek helyi diagnosztikai artifactok, nem új
runtime vagy külön command-infrastruktúra.

#### Következő élő lépések, ebben a sorrendben

1. **USB-only újraindítás, felhasználói művelettel.** Minden periféria és motor
   maradjon leválasztva. Húzd ki a Pico USB-kábelét, majd csatlakoztasd újra
   **a BOOTSEL nyomása nélkül**. A feltöltött motorletiltott firmware maradjon
   rajta; új flash nem szükséges. A lezárt hibás sessiont nem folytatjuk és
   nem törlünk reteszt automatikusan. Ezután külön indítható a javított,
   egyszeri 20 s-os próba. Ha ismét hiba van, az artifactot őrizzük meg és
   megállunk, nincs retry-loop.

   ```bash
   PYTHONPATH="$PWD" python tmp/pico_usb_20261202_jgszhfia/probe_next.py \
     --port /dev/serial/by-id/usb-Raspberry_Pi_R2B4_Pico_Probe_292E685CD76C649A-if00 \
     --board-id 292e685cd76c649a --duration-s 20 \
     --output-dir tmp/pico_usb_20261202_step2
   ```

   A parancs a projektgyökérből fut; a kimeneti cél nem létezhet előre. A
   meglévő hardware guard és kizárólagos TTY-open védi. Csak HELLO, TIME_SYNC,
   DISARMED CONFIG és STOP lehetséges; ARM/GOAL/CLEAR tiltott. Kilépéshez pontos
   HELLO board/hash/ABI/capability egyezés, teljes revision/CRC/hossz CONFIG-ACK,
   folytonos healthy és nulla outputú feedback, állandó leválasztott count,
   használható lezárt clock-mapping, majd STOP-ACK **után keletkezett** friss
   STOP_LATCHED/STOP_REQUESTED feedback kell. Ez még nem drift-/WCET-minősítés.

2. **Kimeneti alapállapot mérése, motor nélkül.** A következő fizikai eszköz
   multiméter, majd logikai analizátor/oszcilloszkóp. Ellenőrizd a GP4–GP7
   futás közbeni LOW szintjét; boot/reset/BOOTSEL/USB-bontás alatt is rögzíteni
   kell a jelet. A későbbi motorpanel-bemeneteken ugyanezt külön kell mérni,
   ellenőrzött külső lehúzással; a Pico működés közbeni LOW-ja nem igazolja a
   reset alatti magas impedanciájú pin biztonságát. Motorhíd/motortáp bekötése
   előtt a LOW és a földelés legyen tisztázva.

3. **Encoder-bekötés és kézi mérés.** Előbb az encoder típusa, tápja,
   A/B-kimenettípusa és mért jelszintje kell. Az első integráció 0–3,3 V-os
   A/B-jellel történjen; ismeretlen 5 V-os kimenet közvetlenül ne kerüljön rá.
   A tápfeszültségből nem következik az A/B jelszint. Az azonosított **A2**
   szilíciumot érinti az RP2350-E9 bemeneti szivárgási hiba: a valós driver és
   fel-/lehúzás LOW/HIGH jelalakját mérni kell, nem elég az idle-count.
   [Hivatalos A2/A4 errata-ismertető](https://www.raspberrypi.com/news/rp2350-a4-rp2354-and-a-new-hacking-challenge/).
   Áramtalanítva, közös GND-vel, először egy encoder köthető; a régi Pi GPIO
   jelvezetékei kerüljenek le. Motorenergia továbbra sincs. Ezután kézi
   kerékforgatás, irány/count/nyugalmi drift, majd mindkét oldal együtt mérendő.
   A jelenlegi USB-only script szándékosan hibának tekinti a változó countot;
   encoderforgatáshoz célzott, új mérési mód kell a meglévő session/feedback úton.

   | Jel | Pico GPIO | Fizikai header-pin |
   | --- | --- | --- |
   | Bal encoder A / B | GP0 / GP1 | 1 / 2 |
   | Jobb encoder A / B | GP2 / GP3 | 4 / 5 |
   | Későbbi bal DRV8871 IN1 / IN2 | GP4 / GP5 | 6 / 7 |
   | Későbbi jobb DRV8871 IN1 / IN2 | GP6 / GP7 | 9 / 10 |
   | Közös GND, például | GND | 3 vagy 8 |

   A számozást a [Pico 2 W board-adatlap](https://datasheets.raspberrypi.com/picow/pico-2-w-datasheet.pdf)
   pinoutja szerint ellenőrizd; GPIO-szám és fizikai pin külön adat. Az encoder
   polaritást és a geometriai/count skálát a tényleges bekötéshez kell minősíteni.

4. **Motormentes P2 HIL.** Ismert kétcsatornás kvadratúrajel, előre/hátra,
   két kerék együtt; illegális Gray-átmenetek, sebességablak/idő, reset és
   generation vizsgálata. Külön próba az USB/host-kill/backpressure és watchdog,
   analizátoron mért kimeneti reakcióval. A motorcapable image PWM-/lease-próbája
   csak leválasztott motorhíddal, az előző kapuk után, canonical final útból
   történhet. A mostani probe nem bizonyít PWM-et vagy aktív lease-lejáratot.

5. **Production bekötés, majd szenzorok.** Sikeres P2 után következhet az egyetlen
   Pico-provider tudatos configváltása és capture-je. A LiDAR marad Pi USB-n,
   a BNO055 a meglévő Pi I²C-úton; külön-külön csatlakoztatva, a meglévő
   motormentes szenzormérővel ellenőrizendők. Csak ezek után a közös MCU-feedback /
   IMU / LiDAR-idő és safety-integráció, teljes V3 capture/replay.

6. **Első motoros próba külön feladat.** Ellenőrzött DRV8871-bemenetek,
   kizárólagos Pico-wiring, biztonságos táp/STOP, stabil kétkerék-feedback és
   szenzor/readiness kapuk után, emelt állványon, véges alacsony célokkal,
   külön aktuális felhasználói mozgásengedéllyel. A korábbi RP1 speed map az
   új PWM-en még nem fizikai kalibráció. Áramtalanított szerelés és kézi
   encoderforgatás nem jogosít fel motoros mérés indítására.

### 23.15 Újraindítás utáni élő USB/CONFIG/STOP PASS — 2026-12-02

A felhasználó fizikailag újraindította a Picót és kérte a folytatást. A
working tree induláskor tiszta; a javított production `open_pico_transport`
és a már előkészített `probe_next.py` egyetlen motormentes próbája futott.
Új firmware-feltöltés, reset, reconnect, ARM, GOAL, CLEAR vagy robot-runtime
indítás nem történt. A motorok és perifériák leválasztott állapota maradt
a mérés feltétele; az aktív robotkonfiguráció továbbra is RP1.

**Eredmény: PASS, 20,311 s.** Az eredeti timestampelt wire külön offline
auditja is PASS, a meglévő `WireParser`, `ControlAck` és `ConfigTransfer`
dekódereivel/ACK-validációjával, új eszköznyitás nélkül.

| Ellenőrzés | Mért eredmény |
| --- | --- |
| HELLO | Board-ID `292e685cd76c649a`, encoder-hash egyezik, ABI 1, capability pontosan 6 |
| Teljes CONFIG | 6 kérés és 6 korrelált sikeres ACK; revision 1, CRC32 `4093327118`, 716 byte; új config-epoch 2 |
| Feedback | 1013 üzenet, az MCU capture-időből számítva 49,906 Hz; sequence/capture/receipt szigorúan növekvő |
| Health / kimenet | Mind az 1013 healthy; countok és jelentett outputok végig 0; MOTOR_ENABLED nincs |
| Legnagyobb receipt-rés / capture-rés | 21,913 ms / 21,010 ms |
| Időillesztés | 81 sync-válasz; az inicializálás utáni 1000 feedback lezárt mappinggel; intervallumszélesség 0,657–1,736 ms |
| STOP | 1 kérés, sikeres korrelált ACK; epoch 3, STOP_LATCHED / STOP_REQUESTED; a végső capture legkorábbi ideje is 4,959 ms-mal az ACK receiptje után van |
| Wire-integritás | 0 hibás / túlméretes keret; nincs részleges záró frame; 226 516 byte eredeti bináris napló |
| Kimenő forgalom | HELLO ×1, TIME_SYNC ×81, CONFIG ×6, STOP ×1; ARM/GOAL/CLEAR ×0 |

A kétirányú USB-kapcsolat, az identitás, a disarmed konfigurációátvitel, a
használható óraillesztés és a STOP utáni friss feedback ebben a mérésben
bizonyított. Az első 13 feedback az óraillesztés inicializálása alatt még
nem kapott minősített capture-intervallumot; ezek nem lettek motion-authority.
A 100 ppm drift a meglévő mapping mérnöki feltételezése marad, nem most
minősített oszcillátorkorlát. A nulla count leválasztott, belső felhúzásos
bemenetekre vonatkozik. A nulla jelentett output és a STOP-ACK nem fizikai
pin-/PWM-/watchdog-/mechanikai mérés. Teljes V3 MCAP és canonical replay nincs.

Eredeti artifactok: `tmp/pico_usb_20261202_step2/wire.bin`,
`feedback.jsonl`, `probe_report.json`; provenance: `run_manifest.json`,
`probe_executed.py`; az offline audit: `analyze_wire.py`, `wire_audit.json`,
`config_stop_acks.json`. Az előző sikertelen mérés artifactjai változatlanul
megmaradtak. A source-ban új javítás nem kellett; a korábbi sikeres Pico-pack,
natív CTest és release változatlan kódra nem ismétlődött. A normál `./r test`
ellenőrzés **18 PASS**; a friss scope-összegzés `validation_summary.json`.

**Következő fizikai lépés:** a felhasználónak csak multimétere van. USB-only,
periféria- és motormentes állapotban DC V mérés, fekete COM vezeték GND-re
(fizikai 3. vagy 8. pin), piros V/Ω vezeték az alábbi pontokra:

| Mérési pont | Fizikai header-pin | Várt statikus érték |
| --- | --- | --- |
| 3V3 referencia | 36 | kb. 3,3 V |
| GP4 | 6 | közel 0 V |
| GP5 | 7 | közel 0 V |
| GP6 | 9 | közel 0 V |
| GP7 | 10 | közel 0 V |

A felhasználó válasza: **„közel 0”**. Ezt a kért kimenetek közel nulla statikus
szintjének szóbeli visszajelzéseként rögzítettük; külön pinértékek és számszerű
3V3-referencia nem érkezett, ezeket nem találtuk ki és nem kértük újra.
Az eredeti válasz és a mérési korlátok: `operator_measurement.json`.
Multiméterrel a futás közbeni statikus feszültség látható; az aktív LOW
meghajtás impedanciája, boot/reset/BOOTSEL rövid impulzusai, PWM-jelalak
és watchdog/lease reakcióidő nem. Ezekhez külön célzott mérés kell.
A motorhíd és az encoder bekötése egyelőre nem történt meg.

A felhasználó kérése szerint a további kézi beavatkozások/mérések száma
minimális: a változatlan szoftveres vagy USB-kaput nem ismételjük csak azért,
hogy újabb lépés legyen. Következő szükséges adat az encoder konkrét típusa
vagy már ismert táp-/A/B-jelszintje; ezt a repository nem tartalmazza. Ebből
ellenőrizhető a tényleges bekötés, majd egy szerelési alkalomban és egy véges,
motormentes count-/iránypróbával folytatható. A jelenlegi motorletiltott
firmware már szolgáltat encoder-feedbacket, ezért önmagában ehhez nem kell
új firmware vagy motoros próba. A még nyitott boot/PWM/watchdog fizikai kapukat
a motoros energia bekötése előtt szükséges méréshez csoportosítjuk.

Előkészítve, hardveren még nem futott:
`tmp/pico_usb_20261202_jgszhfia/probe_encoder.py`. Ugyanazt a motorletiltott
sessiont és production TTY-openert használja; csak HELLO/TIME_SYNC/STOP mehet
ki, új CONFIG/ARM/GOAL/CLEAR nem. A két oldalon külön gyűjti a pozitív és
negatív count-változásokat, mindkét irány és 2 s nyugalom után korábban lezár,
egyébként véges timeoutja van. A minta nem minősíti a count/fordulat skálát,
a sebesség pontosságát vagy a teljes P2 HIL-t; egyetlen kézi forgatási alkalom
alatti előzetes count-/irány- és kommunikációpróba. A szintaxis/CLI előkészítés
offline történt, a hardveres indítás a valós encoderbekötéstől függ.

### 23.16 KIT0085 azonosítás és konkrét encoder-bekötés — 2026-12-02

A felhasználó azonosította a készletet: **DFRobot KIT0085**, és külön
megerősítette, hogy a tényleges encoder **tápja és A/B-kimenete is 3,3 V**.
A Pico fizikai 1–10. header-pinje lesz használva; jelenleg ezekre még semmi
nincs kötve. Ez új hardveradat, nem új élő mérés vagy firmware-váltás.

A [gyártói KIT0085-oldal](https://www.dfrobot.com/product-1203.html) a
28PA51G motort és 663 PPR gearbox-resolutiont adja meg. A
[gyártói csatlakozórajz](https://dfimg.dfrobot.com/enshop/image/data/FIT0277/FIT027712_0x0.png.webp)
sorrendje: 1 Motor−, 2 Motor+, 3 encoder Vcc, 4 encoder GND, 5 encoder A,
6 encoder B. Ez a motorcsatlakozó számozása, nem a Pico pinjeié; vezetékszínt
nem feltételezünk. A gyártó külön FIT0324 adapterének
[leírása](https://wiki.dfrobot.com/fit0324/) 5 V Hall-tápot, a
[kapcsolási rajza](https://dfimg.dfrobot.com/wiki/17146/FIT0324_encoder-adapter-module_schematics_1.0.pdf)
két, VCC-re húzó 2 kΩ-os ellenállást mutat. Nem állítjuk, hogy minden gyári
KIT0085-adapter 3,3 V-ra minősített: itt a konkrét, felhasználó által közölt
3,3 V-os táp/jel a bekötés alapja. Ezt nem kell újra megméretni.

A [Pico board-pinoutja](https://datasheets.raspberrypi.com/picow/pico-2-w-datasheet.pdf),
az `encoder_probe.c` tényleges GP0–3 acquisitionja és a `PicoDriveConfig`
fix GP0–7 kiosztása alapján:

| Pico fizikai pin | GPIO / jel | Mostani bekötés |
| --- | --- | --- |
| 1 | GP0 | Bal encoder A |
| 2 | GP1 | Bal encoder B |
| 3 | GND | Bal encoder GND / közös táp-GND |
| 4 | GP2 | Jobb encoder A |
| 5 | GP3 | Jobb encoder B |
| 6 | GP4 | Későbbi bal DRV8871 IN1; most szabad |
| 7 | GP5 | Későbbi bal DRV8871 IN2; most szabad |
| 8 | GND | Jobb encoder GND / ugyanaz a közös GND |
| 9 | GP6 | Későbbi jobb DRV8871 IN1; most szabad |
| 10 | GP7 | Későbbi jobb DRV8871 IN2; most szabad |

Az 1–10. pin között nincs pozitív tápkimenet. Mindkét encoder Vcc maradjon
a meglévő szabályozott **3,3 V-os tápágon**, annak GND-je legyen közös a
Picóéval. Nem kötünk mellé második 3,3 V-os tápkimenetet. A 36. Pico-pinből
származó új encoder-tápág nem szükséges ehhez a bekötéshez. A régi Pi
GPIO23/24/25/16 encoder-jelvezetékek kerüljenek le; nem indul Pi GPIO-probe.

Egy szerelési alkalom: Pico USB és encoder-táp lekapcsolva → GND és négy
A/B-jel bekötése → encoder-táp vissza → Pico USB vissza BOOTSEL nélkül.
Az encoder-táp a Pico PIO-indulása előtt stabil legyen; az érintett GP0–3
3,3 V-os jele a board-adatlap szerint feszültségmentes RP2350 mellett is
megengedett (3.2. pont, GPIO0–25). Így a tápfelállás nem lesz téves első
kvadratúra-mérés. Motorvezeték/motorenergia és a négy DRV-bemenet most
leválasztva marad.

Ezután egyetlen „bekötve” visszajelzés elég: indulhat az előkészített,
legfeljebb 90 s-os, csak olvasó próba. A mérés kezdetének jelzése után bal
kerék lassan előre/hátra, majd jobb kerék előre/hátra, végül elengedés;
mindkét irány és 2 s nyugalom után a script magától lezár. Új firmware,
motoros cél és kézzel leolvasott countsorozat nem szükséges. A geometriát,
polaritást, count/fordulat skálát ez még nem kalibrálja újra.

A gyártói képek és a felhasználói/specifikációs adatok szétválasztott
provenance-a: `tmp/kit0085_wiring_20261202_gffj4a93/wiring_evidence.json`.
Aktív config és production source nem változott, új hardvernyitás nem volt.

### 23.17 Bekötött robot, első bakos próba előkészítése és blokkoló — 2026-12-03

Az aktuális bekötés GP0–3 encoder és GP4–7 motor, kizárólagos Pico-provider;
a 23.16. motorleválasztott állapota történeti. A felhasználó szerint a robot
bakon van, az encoder tápja és A/B-je 3,3 V-os, a főtáp bekapcsolva marad.
A külön kézi encoderforgatást a motoros próbával vonjuk össze. Az engedély
néhány másodperces, alacsony sebességű futásra és kijavított hibák utáni
ismétlésre szól; padlón mozgásra még nem.

**Firmware-javítás:** a substep PIO C-inicializálójának korábbi nyers `0x12`
EXECCTRL-írása az RP2350-en TX-szintet és érvénytelen N=18 küszöböt állított.
A javítás a pinnelt SDK `sm_config_set_mov_status(&c, STATUS_RX_LESSTHAN, 2)`
hívása: az RX FIFO-ban a teljes két szavas mérési párnak tart helyet.
A Gray-monitor, acquisition fault, lease, watchdog és STOP változatlan.
A tényleges inicializálót a tényleges RP2350 SDK-headerrel futtató natív
ellenőrzéssel együtt 50 PIO-teszt PASS; ez nem helyettesít mozgó encoderes HIL-t.

A feltöltött motoros kép `r2b4_pico_drive`, Pico 2 W / RP2350 ARM Secure,
SDK 2.3.1; UF2 SHA256:
`540f165e9e8e60337840c132740dd4f2c3068f04a1c21744d88bb23a625e6a98`.
Board ID `292e685cd76c649a`, HELLO capability 7,
encoder identity `02f8ff49e831577da72c5757144f8b54cdf2500fdce700e97095dafb5428d345`.
Aktív CONFIG revision 2, hossz 716, CRC32 1256171877;
config snapshot `50ba762259d01ef48e989c5c85cfe73da269b147df905287cd9e67257bff72cf`.
A frissítés utáni motormentes ellenőrzésben a páros acquisition egészséges,
count 0/0, kimenet 0/0, CONFIG és STOP ACK sikeres. ARM/GOAL nem ment ki.

**Canonical bakos próbabeállítás:** meglévő `OperatorController` →
CommandGateway → V3 → L12 → integrált Pico; tervezett előremenet 0,15 m/s,
2 s parancs-watchdog, teljes 50 Hz capture és explicit STOP/lezárás.
A 3. kísérlet a pozitív parancs előtt leállt:
`BNO055 acquisition process failed during startup: OSError: BNO055 chip ID did not become available`.
A runtime nem fut tovább. A megadott szűk feladatban nem módosítottunk
IMU-, LiDAR-, SLAM-, Nav2- vagy fúziós működést, és nem kerültük meg a readiness-t.

Evidence gyökér: `tmp/pico_stand_20261203_bqbdut4y/`.

| Bizonyíték | Eredmény |
| --- | --- |
| `pico_zero_1/`, `fault_read_1/` | Korábbi acquisition fault, nulla kimenet; nem sikeres motorpróba |
| `update_bootstrap/`, `update_bootstrap_2/` | Javított kép load/verify, CONFIG, egészséges álló encoder és STOP PASS |
| `update_automatic_4/` | Teljes, kézi beavatkozás nélküli frissítés PASS; 23.18. |
| `trial_1/`, `trial_2/`, `trial_3/` | Induláskor megállt canonical kísérletek; egyik sem küldött mozgásparancsot |
| `runtime/captures/v3_20261203_211113_9592_capture.mcap` | Legutóbbi eredeti capture: COMPLETE / snapshot-verify PASS, 8 event + runtime, 0 control tick |
| `trial_3/analysis.json`, `runtime.log`, `report.json` | BNO055 startup-blokkoló, nincs motoros mérési szakasz; canonical replay nem alkalmazható tick nélkül |

A korábban készült `sensors/capture.mcap` külön C1+IMU sensor-only mérés;
nem igazol motoros integrációt. A jelenlegi szoftveres validáció: `./r test`
18 PASS, `./r test release` 28 PASS, natív firmware CTest 4/4 PASS,
updater pack 23 PASS. A teszt és a struktúrában ép capture nem fizikai
hajtás-elfogadás.

**Nem bizonyított:** motorirány/polaritás mozgásban, encoder-count és helyi
sebességhurok motorral, mozgásból automatikus STOP reakció és kifutás,
reset/BOOTSEL alatti villamos jelalak. A robot maradjon bakon. A következő
motoros kísérlet konkrét előfeltétele a BNO055 canonical startup helyreállása;
ennek hiányában nem indítunk közvetlen soros GOAL-t vagy új safety-kivételt.

### 23.18 Tiltott hajtás melletti szoftveres BOOTSEL és automatikus feltöltés — 2026-12-03

A firmware a pinnelt, hivatalos [Pico SDK `pico_usb_reset` interfészét](https://www.raspberrypi.com/documentation/pico-sdk/high_level.html#group_pico_usb_reset)
használja, szűk saját biztonsági kapuval. Csak azonnali BOOTSEL-kérés
engedett: DISARMED vagy STOP_LATCHED, nincs cél, mindkét kerék target/output
és PWM-terve nulla, friss adapter-commit, a nulla legalább az irányváltási
hold ideje óta fennáll. ARMED_ZERO is tiltott. A letiltott, latchelt hibás
állapot javítási célból frissíthető, fault-clear nélkül. Flash-reboot,
1200 baud reset, LED-pin és alternatív bootflag nem engedett.
A resetkapu és a szinkron SDK ROM-hívás ugyanazon MCU főhurkon fut;
nincs késleltetett reset közbeni újraélesítési ablak.

Az új [pico_drive_update](../../tools/pico_drive_update.py) a meglévő kizárólagos
hardware guardot az egész frissítés alatt tartja. Nem készít ARM/GOAL/CLEAR
parancsot. Alkalmazásból indulva azonosított motoros HELLO, korrelált STOP ACK,
majd az ACK utánra zárt, friss `output_applied_us` és két nulla kimenet kell.
Az óraillesztési korlát marad 2 ms; a karbantartási USB-pumpa 100 µs-onként
pollol. Legfeljebb egy kezdeti fél keret szinkronizálása megengedett a
korrelált HELLO előtt; utána hibás keret megállítja a folyamatot.

Ezután `picotool reboot -u -f --ser …`; a visszatérési kód önmagában nem
bizonyít resetet. Exact serialú RP2350 BOOTSEL-enumerációt, a CDC eltűnését,
USB-konfigurációt és udev olvasási/írási jogosultságot vár. Egyetlen `load -v`
írja és ellenőrzi az előzőleg saját artifactba rögzített UF2-t. Íráshiba
után nincs automatikus újabb írás. Visszainduláskor új bootazonosító,
elvárt board/ABI/capability/encoder identity, canonical CONFIG és friss
STOP-bizonyíték kell; a hajtás tiltva marad. Már BOOTSEL-ben lévő board első
telepítésként vagy helyreállításként kezelhető, az exact serial ilyenkor is kötelező.

Használat, leállított resident runtime mellett, egyedi output könyvtárral:

```bash
./r tool pico_drive_update \
  --firmware tmp/EGYEDI_PICO_BUILD/r2b4_pico_drive.uf2 \
  --picotool /abs/picotool \
  --output-dir tmp/EGYEDI_PICO_UPDATE
```

Az `update_automatic_1–3/` hostoldali korai hibáit a wire/log alapján
javítottuk: túl lassú pumpálás, kezdeti fél CDC-keret, udev access race.
Mindegyik letiltott hajtás mellett állt meg; megkezdett sikertelen írást
egyik sem ismételt. Az `update_automatic_4/report.json` már teljes PASS:
boot `1392902883335220339` → `1486684796833868073`, `load-verify.log` OK;
előtte csak HELLO/TIME_SYNC/STOP, utána HELLO/TIME_SYNC/CONFIG/STOP ment ki.
USB-kihúzás és gombnyomás ehhez a ciklushoz nem kellett.

Ez firmware által igazolt, végrehajtott kimeneti letiltás. A regisztercommit
telemetriája nem oszcilloszkópos bizonyíték a reset/ROM teljes villamos
átmenetére, és nem igazolja a mozgásból történő STOP-ot.

### 23.19 Pico időszinkron, kivétel utáni STOP és nulla sebességminimum — 2026-12-06

Az aktuális feladatban a korábbi bakos motorpróba folytatódik, külön kézi
encoderforgatás nélkül. Az engedély továbbra is rövid, alacsony sebességű,
bakon végzett mozgásra és kijavított hibák utáni ismétlésre szól.
A canonical OperatorController → CommandGateway → V3 → L12 → Pico út maradt;
nincs külön bakos üzemmód vagy motor/GPIO kerülőút.

**Konkrét javítások:**

- A `ClockInterval.deadline_us` a jelenlegi óraillesztést minősíti, majd a
  jövőbeli határidő konzervatív alsó korlátját propagálja. Egy hosszabb,
  korábban kb. 6,4 s-os átmeneti határidő bizonytalansága így nem dobja el
  az egyébként friss mappinget és a rövid motorlease-t. A 2 ms-os jelenlegi
  mappingkorlát, driftfeltételezés és lejárati védőtartalék megmaradt.
- A már lezárt encodermegfigyelést egy későbbi sync nem érvényteleníti
  visszamenőleg. Ha új egészséges feedback időben még nem zárható, csak
  változatlan MCU-identitás, epoch, állapot, fault, flags és CONFIG mellett
  maradhat meg az eredeti observation, eredeti időbélyeggel és legfeljebb
  az eredeti 100 ms-os frissességi kereten belül.
- Az ismételt STOP nem törli a már igazolt, egészséges STOP_LATCHED,
  fault=STOP_REQUESTED, nulla kimenetű, read-only encoderadatot. DISARMED vagy
  ARMED állapotból az első STOP továbbra is azonnal visszavonja a korábbi
  engedélyt; az álló megfigyelés nem kap CONFIG-confirmation/baseline authorityt.
- Owner/session kivételnél a korábban validált HELLO-identitással,
  óraillesztéstől független canonical STOP megy ki a transport lezárása előtt,
  korlátos várakozással. A már részben elküldött keret befejeződik, az el nem
  küldött pozitív munka eldobódik. Csak az új STOP szekvenciájához és
  identitásához illeszkedő ACK fogadható el. Az eredeti hiba és a shutdown
  STOP ACK eredménye megmarad; nincs reconnect, automatikus ARM vagy
  szekvencia-újrafelhasználás. A független MCU-lease/watchdog változatlan.
- A parent restrictive STOP-generációja processhiba vagy hibás final-context
  esetén is előrelép, mielőtt a tényleges writerhibát jelenti.

**Sebességpolicy:** az aktív kerék-, cél- és planner minimum **0 m/s**.
Ez végigmegy a Python-validátorokon, L6/L8–L11-en, a Nav2 natív wheel adapteren
és a Pico DRC1 CONFIG-on. A kalibráció mért pontjai nem változtak; kis pozitív
célra a meglévő maintenance-horgonyú extrapoláció érvényes. A 0,13–0,15 m/s
velocity-quality sáv külön megmaradt, nem permission floor. Történeti replay
hiányzó minimummezője továbbra is a történeti 0,15 m/s-ra migrál.

Az aktív CONFIG revision **3**, hossz **716**, CRC32 **1766946066**;
snapshot `603a7a41df963e0bdd858b4f5f389ff549cd91d0fa2365c30c9b9115f23d05b7`.
Az új generált bootstrap-pal készült motoros UF2 SHA256:
`76697afccb5412070486069835a6a70e66e08622021a42f75609d2fff1c3ac92`.
A saját Nav2 wheel adapter overlay újrafordítva és telepítve;
ROS/Nav2 alapcsomag-újrafordítás nem kellett.

**Offline validáció:** `./r test` **18 PASS**, `./r test release` **28 PASS**;
a Pico protocol/window ellenőrzés **78 PASS**, a határidő wire-tartomány
ellenőrzés további **4 PASS**; a STOP/exception/provider csomag a read-only
STOP-javítással **93 PASS**. A nulla minimumot valódi C motor endpointon
±0,05 és ±0,005 m/s cél, feed-forward, STOP és lease expiry is ellenőrzi;
a 2 s-os L8→L11 lassú cél és Pico L3 signed-count út külön célzott evidence.
Ezek a fizikai forgást önmagukban nem bizonyítják.

**Élő előkészítés és feltárt akadályok:** artifactgyökér
`tmp/pico_fix_20261206_0um_8tp7/`. Az `update_1/` és `update_2/` teljes
alkalmazás → szoftveres BOOTSEL → load/verify → CONFIG3 → friss STOP ciklus
PASS, kézi USB/gomb nélkül. A második ciklus előtt acquisition fault=3
volt reteszelve, utána az új boot egészséges, STOP_REQUESTED és kimenet 0/0.
Az első `zero_preflight/` MCAP 521 tickjében az ismételt STOP miatti
125 encoderkiesés vezetett a fenti szűk javításhoz. A LiDAR 114 induló
stale tick után mind a 407 további tickben OK volt; nem igényelt új drivert.
A következő indulást BNO055 chip-ID hiba blokkolta, nulla control tickkel;
ezt a felhasználó IMU-újraindítása oldotta fel.

A `trial_2/` 47 egymást követő motormentes ready megfigyelés után kiadta
a 0,08 m/s-os, 2 s watchdoggal védett előremeneti kérést. Mind a 483
control tickben volt MCU-minta, de az L12 a fal közelsége miatt tiltott:
front BODY_OUTLINE clearance 0 m a szükséges 0,1 m helyett. Sem CLEAR,
sem ARM/GOAL, sem pozitív kimenet nem jutott a Picóhoz; count és kimenet 0/0.
Az eredeti capture: `runtime/captures/v3_20261206_182817_8658_capture.mcap`.
A felhasználó visszaigazolta a közeli falat, arrébb tette a bakon maradó
robotot, és engedélyezte az ismétlést. A biztonsági küszöb nem változott.
