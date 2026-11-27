# Pi 5 és egy Pico 2 W hajtásvezérlő integrációs refaktorterve

**Státusz:** megvalósítási terv, 2026-11-25. A jelenlegi production viselkedést és a hatályos V3 contractokat nem módosítja.

A meglévő Pi 5 mellé **egyetlen Raspberry Pi Pico 2 W** kerül, amely mindkét kerék encoderét, sebességbecslését, feed-forward/PI szabályozását és PWM-kimenetét kezeli. A mérés–szabályozás–PWM belső hurok saját MCU-időalapon, Linux-szolgáltatás nélkül működik. A Pi 5 megtartja a navigációt, a mozgáskorlátokat, a lifecycle-t és a végső mozgásengedélyezést.

Az önállóság érvényes felső szintű engedélyen belüli szabályozást jelent. Hosthiba vagy kommunikációvesztés után a Pico helyben lejáratja a célt és letiltja a hajtást.

## 1 Cél és tervezési döntések

- Egy Pico kezeli együtt a két kereket; közös órából és összetartozó célpárból dolgozik.
- A firmware a hivatalos Pico C/C++ SDK-ra épül. PIO és szükség szerint DMA végzi az időzített jelmegfigyelést; RP2350 C-kód a dekódolást, becslést és szabályozást; a dedikált PWM periféria a jelgenerálást.
- Az első működő változat megtartja az X1 encoder-szemantikát és a jelenlegi szabályozó viselkedését. A gyorsabb helyi ciklus, rövidebb mérési ablak és X4 külön mérési lépcső.
- A Pi 5 és Pico közti kapcsolat vezetékes USB CDC, kis bináris keretekkel. A rádió az első változatban kikapcsolt.
- A motorhidak megmaradnak. Pico módban kizárólag a Pico hajthatja a négy motorvezérlő bemenetet; nincs párhuzamos RP1-író vagy automatikus visszaállás.
- A repository feloldott konfigurációja a paraméterek authorityja. A Pico csak disarmed állapotban kap és ellenőriz hajtásparamétereket.
- A változás nem hoz létre általános IPC-rendszert, új rétegrendet vagy több MCU-s felügyeletet.

## 2 Jelenlegi csatlakozási pontok

| Terület | Jelenlegi forrás és szerep |
| --- | --- |
| Encoder owner | [process_encoder_backend.py](../v3/adapters/process_encoder_backend.py): külön processz, lgpio callbackek, számláló és sebességbecslő |
| Encoder-szemantika | [gpio_counter.py](../v3/adapters/gpio_counter.py): X1, fizikai élidő, debounce-korrekció, B guard, irányváltás-megerősítés |
| Sebességbecslés | [counter_encoder.py](../v3/adapters/counter_encoder.py), [live_encoder.py](../v3/adapters/live_encoder.py): RAW count/távolság és külön velocity/trust |
| L11 | [l11_actuator_control.py](../v3/layers/l11_actuator_control.py): kalibrációs görbék, PI-állapot, kerékenkénti evidence és uncertainty policy |
| L12 | [l12_safety_final.py](../v3/layers/l12_safety_final.py): final safety, latch és egyetlen normál writer-hívás |
| Motor output | [motor_output.py](../v3/composition/motor_output.py), [motor_writer.py](../v3/adapters/motor_writer.py), [rp1_motor.py](../v3/adapters/rp1_motor.py): RP1 PWM0 és külön zero-only watchdog |
| Production wiring | [v3_hardware_runtime.py](../v3_hardware_runtime.py): encoder owner és fizikai input/output összekötése |
| Konfiguráció | [config.py](../v3/config.py), [CONFIGURATION.md](CONFIGURATION.md): egyszeri, szigorú feloldás a négy canonical configfájlból |

A felderített baseline: bal encoder GPIO23/24, jobb GPIO25/16; motorvezérlő GPIO12/13/18/19; X1 A-rising, bal encoder invertált, jobb motor invertált. A lépéstáv 0,000644429262323014 m, a két geometriai szorzó 1,0. A PWM 8 kHz, a PWM decay policy `brake`; a tiltott final kimenet ettől függetlenül minden bemeneten nulla. Az encoder-publikálás és a V3 tick 20 ms. Encoder-policy: 150 µs A debounce, 50 µs B guard, három ellenirányú él 250 ms ablakban; velocity-fit legalább négy impulzusnyi countkülönbséggel és 40–160 ms ablakban. A velocity bizonytalan/megbízható sávhatára 0,13/0,15 m/s.

Ezek átvételi baseline-ok a [hardver.json](../conf/hardver.json), [fizika.json](../conf/fizika.json), [speed_map.json](../conf/speed_map.json) és [vezerles.json](../conf/vezerles.json) alapján. Nem új tuningajánlások és nem friss fizikai kalibráció.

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

A jelenlegi [rétegcontract](../STRUKTURALIS_RETEGEK_V3.md) L11-hez rendeli a wheel-loopot, L12-höz a közvetlen fizikai írót; az [async contract](../ASZINKRON_RUNTIME_CONTRACT_V3.md) ezt a control island részének tekinti. Az önálló Pico-hurok ehhez célzott kivételt és új aktuátorhatárt igényel. A megvalósításkor a két contractot az érintett source-szal együtt kell módosítani.

1. **L11 Pico módban** typed keréksebességcélt, korlátokat és az eredeti mozgásengedély időbeli határát validálja. Az actuator-owned PI- és mérési állapot a Picón van.
2. **L12** továbbra is egyetlen final döntést hoz és tickenként legfeljebb egy összetartozó célpárt ad az egyetlen normál kimeneti portnak. A Pico a már engedélyezett célhoz több helyi PWM-frissítést végezhet.
3. **A writer sikeres visszatérése** Pico módban a bounded helyi parancsátvételt jelenti, nem fizikai alkalmazási visszaigazolást. Az alkalmazott parancssorszám, output és fault a későbbi typed feedback része. Remote STOP esetén a fizikai tiltásnak külön, mért határideje van.
4. **Új, konkrét `WheelServoTarget` payload** szükséges az `ActuatorRequest`/`FinalActuation` sebességcél-változatához. A régi normalized-duty változattal kölcsönösen kizáró legyen; m/s érték nem kerülhet `left_normalized` vagy `left_output` mezőbe. Az egységet és módot a típus hordozza.
5. **A motion-validity határát** a meglévő L8→L9→L10→L11→L12 úton kell megőrizni. A jelenlegi `WheelVelocitySetpoint` önmagában nem tartalmaz teljes source-validityt. A driver nem találhat ki új lejáratot egy korábban lejárt objective vagy uncertainty-átmenet helyett.
6. **L12 LiDAR mozgásvizsgálata** az új sebességcélból dolgozzon. Jelenleg `_lidar_stop()` a normalized request nullaságán is ágazik: nullával kitöltött régi mezővel nem szabad megkerülni a safety ellenőrzést.
7. **L3 és a hostoldali readiness** az eredeti MCU-mérésből, a lezárt clock-mappingből és healthből dolgozzon. A `GPIO_EDGE_HISTORY`-ra épülő jelenlegi validációhoz konkrét MCU-időalap-változat és teszt kell; egy `count + last_edge_age` pár nem teljes élhistória.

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

### 6.1 Első migráció

A PIO időzített jelmegfigyelést és időinformációt ad, a helyi C-dekóder tartja fenn az X1 A-rising, debounce, B guard és háromélű irányváltás-megerősítés szabályait. A teljes munka a Picón marad, akkor is, ha a bonyolultabb elfogadási logika C-ben fut. Ez elkerüli, hogy a Linuxról leválasztással egyidejűleg megváltozzon az odometria mértékegysége.

Az acquisition PoC-ban rögzítendő a tényleges mintaperiódus/időfelbontás, a legrövidebb megfigyelendő jelállapot és a bounded DMA-tartalék. A jel megfigyelt időpontja és debounce utáni elfogadása külön idő; `lgpio` callback-késleltetést a Pico-időből nem szabad ismét levonni. A ±50 µs guard közelében a kvantálási bizonytalanságot konzervatívan kell kezelni. A history, pending reversal és a kétkerék-snapshot közös, már feldolgozott mérési határhoz tartozzon.

Megőrzendő a négy kalibrációs görbe, geometria, polarity, integrátor/anti-windup, uncertainty és per-wheel accepted-edge liveness viselkedése. A port először a 20 ms-os helyi szabályozási periódussal hasonlítható a jelenlegi Python implementációhoz. A számlálási, irány- és állapotdöntésekre exact összevetés kell; a numerikus PI/fit eltéréshez előre megadott tolerancia. A meglévő speed map kezdőérték, fizikai érvényességét az új PWM-megvalósítással újra kell ellenőrizni.

### 6.2 Helyi szabályozás és védelem

Minden helyi ciklus: aktuális MCU-idő → teljes encoder-snapshot → health/határidő ellenőrzése → sebesség/trust → feed-forward/PI → saturation → összetartozó PWM-frissítés. A célpár csak ciklushatáron változhat. Nincs blokkoló USB, fájlírás, flashművelet, printf vagy korlátlan backlog a szabályozási úton.

A két PWM-pár azonos frekvenciával és összehangolt számlálóindítással működjön. A Pico PWM compare értékei hardveresen puffereltek; a két slice frissítésének időzítését és a kétkerék-kimenet eltérését mérni kell. [R3: PWM API](https://github.com/raspberrypi/pico-sdk/blob/079c6f39023649b154152db30f1d781e884879bc/src/rp2_common/hardware_pwm/include/hardware/pwm.h). Irányváltáskor a meglévő fizikai inaktív szakasz követelményét időzített állapotgép tartsa be; motor-driverben nincs blokkoló sleep.

STOP/FAULT, lejárt cél vagy explicit motion-revocation azonnali tiltó ágra megy, nem PI-simításra. A normál, L9 által engedélyezett lassítás külön eset. A helyi védelmi korlát nem emelhet sebességet, nem hosszabbíthat transitiont és nem gyárthat új útvonalat. Egyik kerék biztonságkritikus hibája az első verzióban mindkét kereket letiltja.

Nincs új él álló keréknél: ez önmagában nem encoderhiba. Nem nulla cél és kimenet melletti tartós accepted-edge hiány, hibás időrend, acquisition-stall vagy bizonyított integritáshiba külön helyi hiba. Új snapshot vagy a másik kerék mozgása nem frissítheti a saját kerék liveness idejét. Hiányzó visszacsatolás nem értelmezhető mért nulla sebességként.

A hardveres watchdogot csak befejezett, megfelelő healthű szabályozási ciklus után szabad etetni; a kommunikációs task nem tarthatja életben az elakadt szabályozót. Production buildben debug halt sem állíthatja meg a watchdogot (`pause_on_debug=false`). A watchdog-reset utáni LOW állapot és teljes hibareakció külön HIL-mérés. [R4: watchdog API](https://github.com/raspberrypi/pico-sdk/blob/079c6f39023649b154152db30f1d781e884879bc/src/rp2_common/hardware_watchdog/include/hardware/watchdog.h).

### 6.3 Gyorsítás és későbbi X4

A baseline offload után 1 ms-os helyi szabályozási periódus a fejlesztési cél. Ez nem hardvergarancia: worst-case ciklusidő, jitter, encoder-információkor, PI-stabilitás és leállítás alapján fogadható el. A 20 ms-os V3 célkiadás és kezdeti feedback-frekvencia ettől külön marad. A gyorsabb PI nem jelent új mérést minden ciklusban.

A jelenlegi 0,644429 mm/X1 count mellett az egyciklusos `countkülönbség / dt` sebességkvantuma 20 ms-nál körülbelül 0,0322 m/s, 1 ms-nál 0,6444 m/s. Ezek konfigurációból számolt értékek, nem új hardvermérések. Az 1 kHz-es PI ezért nem alapozható önmagában egyetlen 1 ms-os countablakra. Az élközi idő és a mérés információkora a gyorsítás fő tervezési kérdése.

A 40–160 ms velocity-ablak rövidítése és egy count/élidő alapú hibrid becslő külön algoritmusváltoztatás. A kisebb debounce és reversal-késleltetés csak mért jelminőséggel indokolható. Az X4 substep referencia jó későbbi lehetőség: kerékenként egy SM-ben countot, irányt és utolsó átmenetkort ad, közös 32 utasítással. [R2: hivatalos substep példa](https://github.com/raspberrypi/pico-examples/tree/0d62f75bafc2c8120d3276c3343d1a9195e909e9/pio/quadrature_encoder_substep). Nem helyettesíti a teljes élhistóriát vagy a jelenlegi acceptance policyt. X4 esetén külön count mode és távolságskála kell; egyszerű egész osztás néggyel nem X1-ekvivalencia. Az interpolált pozíció nem írhatja át a RAW elmozdulást.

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

A meglévő RP1 és GPIO implementáció maradhat külön providerként és régi replayhez. Pico-hiba alatt nem aktiválódhat. Fizikai rollback kizárólag disarmed, motormentes állapotban, ellenőrzött visszakötéssel és explicit provider-váltással történhet.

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

## 12 Megvalósítási sorrend és kilépési feltételek

| Lépés | Konkrét eredmény | Kilépési feltétel |
| --- | --- | --- |
| 1 Határ és kapcsolási terv | Typed cél/feedback séma, L11/L12 contractdelta, pinout, táp/reset, jelszint és STOP út | Minden pozitív writer és PI-state owner egyértelmű; a leállítási budget számszerűsíthető |
| 2 Natív C algoritmusmag | X1 dekóder, fit, négy curve és PI motormentes portja | Azonos zárt eseményeken count/irány/state egyezés; numerikus eltérés előre rögzített tolerancián belül |
| 3 Pico acquisition és PWM HIL | Ismert A/B jel, valódi Pico óra/PIO, motorokról leválasztott kimenet | Debounce/guard/reversal, wrap, zaj, stall, kétkerék-idő és LOW boot/STOP bizonyítva |
| 4 USB és helyi védelem | Framing, config, időillesztés, state machine, deadline/watchdog | Duplikáció, késés, reconnect, host kill/hang, clock-hiba, MCU reset és loop-hang motormentesen fail-closed |
| 5 V3 integráció | Pico provider, új final payload, L3/health feedback és bounded edge út | Nincs blokkoló USB/raw payload a controlban; LiDAR STOP megmarad; egy célpár/tick és egy fizikai owner |
| 6 Regresszió és replay | Célzott tesztek, release gate, V3 replay, külön firmware replay | Az új boundary determinisztikus, régi capture támogatása explicit, evidence integrity ellenőrzött |
| 7 Fizikai baseline | Canonical runtime-on végzett kétkerék-szabályozás, meglévő periódussal | Csak aktuális, kifejezett felhasználói mozgásengedéllyel; követési hiba, coast-fékút, fault és megállítás megfelel |
| 8 Gyorsítás | Rövidebb helyi periódus, külön becslő-/PI-hangolás | Mért javulás a követési hibában/késleltetésben, jitter- és leállítási regresszió nélkül |

A firmware build és feltöltés motor-output nélküli állapotban történjen. Nincs aktív menet közbeni flash vagy OTA. Váratlan safety-, health-, fault- vagy timing-eredmény után nincs automatikus ismétlés. X4 és további MCU-k nem ennek a migrációnak az elfogadási feltételei.

## 13 Tesztek és replay

A [pytest policy](PYTEST_POLICY.md) és a canonical `./r test` út érvényes. Az implementáció közös typed boundaryt, L11/L12-t, composition rootot és aktív konfigurációt érint, ezért a megvalósítás elfogadásához `./r test release` is kell. Új implementációs packteszt nem válik automatikusan permanent gate-követelménnyé.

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

Releváns capture esetén a [natív Replayer és explicit MCAP Evidence Compiler](MCAP_EVIDENCE.md) használatos. Exact V3 MATCH nem bizonyítja a fizikai fékutat vagy a firmware worst-case idejét. Hiányos debug scope-ból nem állítható teljes MCU-hurok-reprodukció.

## 14 Megvalósítás előtt lezárandó kérdések

- Tényleges encoder-kimeneti jelszint és jelalak, panellehúzások, végleges Pico pinout és táp/USB kialakítás.
- A PIO/acquisition kiválasztott időfelbontása, garantáltan felismerhető legrövidebb állapot, DMA-tartalék és az X1 policy határeseteinek eredménye.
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
- **[R2] Raspberry Pi:** [quadrature_encoder_substep](https://github.com/raspberrypi/pico-examples/tree/0d62f75bafc2c8120d3276c3343d1a9195e909e9/pio/quadrature_encoder_substep). Helyi count/irány/átmenetkor, egy SM/encoder, 32 utasítás; nem kész R2B4 X1 adapter.
- **[R3] Raspberry Pi:** [SDK hardware API](https://www.raspberrypi.com/documentation/pico-sdk/hardware.html); ellenőrzött SDK-ref `079c6f39023649b154152db30f1d781e884879bc`, [PWM](https://github.com/raspberrypi/pico-sdk/blob/079c6f39023649b154152db30f1d781e884879bc/src/rp2_common/hardware_pwm/include/hardware/pwm.h), [timer](https://github.com/raspberrypi/pico-sdk/blob/079c6f39023649b154152db30f1d781e884879bc/src/rp2_common/hardware_timer/include/hardware/timer.h).
- **[R4] Raspberry Pi:** [watchdog API](https://github.com/raspberrypi/pico-sdk/blob/079c6f39023649b154152db30f1d781e884879bc/src/rp2_common/hardware_watchdog/include/hardware/watchdog.h). Resetfelület; nem teljes motorleállítási garancia.
- **[R5] Raspberry Pi:** [SDK/TinyUSB CDC példa](https://github.com/raspberrypi/pico-examples/tree/0d62f75bafc2c8120d3276c3343d1a9195e909e9/usb/device/dev_multi_cdc). A saját bounded hajtásprotokollhoz felhasználható USB-példa.
- **[R6] Texas Instruments:** [DRV8871 aktuálisan közzétett adatlap, Rev B](https://www.ti.com/lit/ds/symlink/drv8871.pdf), különösen a H-bridge igazságtábla. A tényleges motorpanel kapcsolása külön ellenőrizendő.
- **[R7] Linorobot projekt:** [linorobot2_hardware, ellenőrzött jazzy commit](https://github.com/linorobot/linorobot2_hardware/tree/fbbbb922f4bd778e23268210b7bd7a6ac4c75d83). A 15.1 fejezet a konkrét build/encoder/PID/motor/firmware fájlokra mutat. Projektgazdai forrás, nem Raspberry Pi gyártói támogatási ígéret; buildet és hardvertesztet itt nem futtattunk.
- **[R8] University of Twente, G. Mol, 2023:** [Developing a platform for the KUKA iDo social robot](https://essay.utwente.nl/fileshare/file/97166/Mol_BA_EEMCS.pdf), különösen 6.2.1. Történeti encoder-ISR-starvation és helyi vezérlés.
- **[R9] University of Twente, J. M. Vargas Cruz, 2025. augusztus:** [Towards a modular and easily reconfigurable robotic platform](https://essay.utwente.nl/fileshare/file/108544/vargas2025msc.pdf), 4.3, 5.2.4–5.2.6 és C függelék. Pico 2 W-s low-level board, firmware-felépítés és a közölt mérések határai.
- **[R10] ROBOTIS:** [OpenCR ellenőrzött master commit](https://github.com/ROBOTIS-GIT/OpenCR/tree/68ec75d8a400949580ecf263e0105ea9743b878e), 2023-08-01; [XL430 gyártói kézikönyv](https://emanual.robotis.com/docs/en/dxl/x/xl430-w250/), 2026-11-25-én ellenőrizve. Referencia a cél–szervo–feedback határhoz, nem R2B4 motor-driver implementáció.
