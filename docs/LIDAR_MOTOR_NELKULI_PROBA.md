# C1 LiDAR és BNO055 — kézi próba hajtás nélkül

Ez a korábbi P4/P5 refaktorhoz készült kézi szenzoros eljárás; nem következő
feladat vagy automatikus [GOLDEN](AGENTIKUS_KEPESSEGEK.md) előfeltétel. A meglévő
[`v3_sensor_measurement`](../tools/v3_sensor_measurement.py) `--lidar-port` módja
ugyanazt a pinnelt SDK-t, scankonverziót, testkörvonal-geometriát és MCAP-írót
használja, mint a production adatút. Külön szenzordiagnosztika: nincs V3 control,
motor-/encoder-device, Pico, matcher, SLAM, Nav2 vagy mesterséges álló póz.
A LiDAR saját forgómechanikája működik; a robot hajtása nem kap kimenetet.
Az aktív négy configfájl nem változik. A CLI-port és SDK-provider csak erre a
mérésre vonatkozó, a capture-ben külön rögzített konfiguráció.

## 1. Leállítás és bekötés

A Pi-n, a projektből:

```bash
cd /home/alba/project_r2b4
./r shutdown
./r status
sudo poweroff
```

Várd meg a teljes leállást, majd áramtalanítva csatlakoztasd a C1-et és az
IMU-t. A hajtás motortápja a próba alatt maradjon leválasztva. A C1 legyen
stabilan rögzítve, szabad forgástérrel; ne érj a forgó fejhez. A BNO055
konfigurációja jelenleg I²C busz 1, cím `0x28`, NDOF, külső kristály nélkül
([hardver](../conf/hardver.json), [resolver](../v3/config.py)); a meglévő
bekötéshez és a modul tényleges jelszintjéhez igazodj. A szenzortartó helyzete
és előreiránya egyezzen a konfigurált extrinsiccel.

Bekapcsolás után:

```bash
cd /home/alba/project_r2b4
./r shutdown
./r status
ls -l /dev/serial/by-id/
```

Azonosítsd a **C1 saját USB-adapterét**, és annak teljes by-id útját használd.
Ne az első bejegyzést vagy egy `/dev/ttyUSB0` nevet válassz; a Pico másik eszköz.
Ha az azonosító nem egyértelmű, még ne indíts mérést. Más serial monitor se
legyen nyitva. A launcher a próba teljes idejére kizárja a resident indulását;
már futó runtime mellett a hardverdiagnosztikát elutasítja.

## 2. Álló LiDAR-próba — 60 másodperc

Az alábbi értéket cseréld a tényleges, teljes C1 by-id útra:

```bash
LIDAR_PORT='/dev/serial/by-id/A_C1_TENYLEGES_AZONOSITOJA'
./r tool v3_sensor_measurement --lidar-port "$LIDAR_PORT" --duration-s 60
```

A szükséges könyvtár: `runtime/deps/slamtec/libr2b4_slamtec.so`. Hiányzó vagy
eltérő ABI/ref/adaptáció esetén a próba leáll; nincs build/download/fallback
az eszköznyitás részeként. A jelen slice-ban ez a könyvtár offline betölthető.

A konzolon másodpercenként `sensor_progress` jelenik meg: növekvő `scans`,
irányonként `valid_samples`, `maximum_gap_deg`, `clearance_m`, `coverage_ok`.
Az irányok a robottest szerinti `front/rear/left/right`; egymást átfedő
félköröket jelentenek. A clearance a konfigurált **testkörvonaltól** mért rés,
ezért nem azonos a LiDAR optikai középpontjától mért távolsággal.

Kézi lépések ugyanazon mérésben:

1. Az első 15 másodpercben maradjon álló a robot és a környezet. Nézd meg,
   hogy a scanszám folyamatosan nő, vannak érvényes visszaverődések, és az
   álló felületek clearance-e nagyjából állandó.
2. Tegyél egy matt, függőleges kartonlapot a robot elé körülbelül 0,5–1 m-re,
   majd közelítsd és távolítsd. A front clearance-nek követnie kell a változást.
   Ismételd meg hátul és kétoldalt. A közös félkörök miatt több irány értéke
   is változhat. Ne takard le a fej egészét.
3. Vedd el a kartont. Az új scanekben a korábbi környezet jelenjen meg.
   Tartósan nulla mintaszám, nagy szögrés vagy hibás irány esetén őrizd meg
   a mérést; ez még kivizsgálandó coverage/bekötés/geometria-probléma.

## 3. IMU és óvatos kézi elfordítás — csak sikeres álló próba után

```bash
./r tool v3_sensor_measurement --lidar-port "$LIDAR_PORT" --with-imu --duration-s 60
```

Az első 15 másodperc legyen teljesen álló. Nőjön az `imu_samples`, a
`sys_status` legyen 5 (fusion running), a gyro közelítsen nullához. A
`calibration` négy értéke külön látható; az alacsony kalibráció önmagában nem
I²C-hiba, és a stream PASS nem minősíti a heading pontosságát.

Az IMU `captured_monotonic_ns`, `read_started_monotonic_ns` és
`read_completed_monotonic_ns` egész időmezői külön megőrzik az acquisition
referenciát és a tényleges register-burst intervallumát. Az esemény megfigyelési
és publikációs ideje ettől külön adat. A `sample_time_qualified=false` és
`sample_time_latest_ns=null` jelenleg várható: a burst időtartama nem a BNO055
belső sample-/fúziós késése. Ezt a PASS eredmény és a gyro kalibrációja sem
minősíti; nincs névleges 100 Hz-ből gyártott késéskorlát.

Ezután a **teljes rögzített robotot/szenzorállványt** lassan fordítsd el kézzel
nagyjából 30–90°-kal, majd vissza; ne fogd meg a forgó lidarfejet, ne csavard
meg a kábeleket. Az IMU `heading_deg` és `gyro_dps` mezői a meglévő BNO055
driver szenzorkimenetei, nem L3-póz. Elfordításkor változzanak, megálláskor a
gyro térjen vissza közel nullára. A lidar szektorképe kövesse az elfordulást.
Ez a próba nem használ enkódert, nem becsül robotpózt és nem deskewel.

Hiba, scan-stall, órahiba vagy hibás IMU-fusion esetén a program lezárja az
eszközöket és a capture-t. Nincs automatikus reconnect vagy új próba. Ilyenkor
őrizd meg az outputkönyvtárat, és a konkrét hibát vizsgáljuk meg előbb.
Kézi megszakítás: `Ctrl-C`; a rögzítés megmarad, de nem kap PASS eredményt.

## 4. Eredmény és eredeti mérés

Mindkét futás új `tmp/lidar_sensor_.../` könyvtárat készít. A végső JSON
`output_dir`/`capture_path` mezője adja a pontos helyet. A `measurement.json`
kicsi összegzés; az eredeti pontsorrend, érvénytelen returnök és IMU-minták
forrása a **capture.mcap**. Meglévő könyvtárat nem írunk felül.

```bash
./r mcap verify tmp/lidar_sensor_ID/capture.mcap
./r mcap inspect tmp/lidar_sensor_ID/capture.mcap
```

A `status=PASS` növekvő scanfolyamot, érvényes returnöket, kért IMU esetén
működő fusion streamet és veszteség nélkül lezárt megfigyelési rögzítést jelent.
A `coverage_ok` külön geometriai diagnosztika; nem pozitív safety-engedély.
Az SDK belső scanvesztése nem látható, az USB/scheduling időbizonytalanság
továbbra is ismeretlen. Ezért a `motion_qualified=false`, a raw health `ERROR`,
a `measurement_timing_valid=false` és a hiányzó sugáridők **várhatóak**.
Az MCAP integritása ellenőrizhető, de control tick hiányában
`replay_complete=false`; ebből nem készül teljes V3 replay MATCH.

Nyitott marad a fizikai időkorlát, loss-elszámolás, deskew/fúzió és a production
runtime élő elfogadása. A próba után se indíts hajtást ebből az eredményből.
