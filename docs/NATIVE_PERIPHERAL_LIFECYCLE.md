# Natív perifériák és a Motion Core határa

Az aktív Pico + `robot_localization` + full Nav2 resident bekötésben a
[natív producer](../r2b4_hardware/peripheral_owner.py) saját folyamatban birtokolja
a meglévő Pico USB-, BNO055-, LiDAR- és ROS-becslő implementációkat. A
[resident adapter](../v3_hardware_runtime.py) csak a
[klienshez](../r2b4_hardware/peripheral_client.py) csatlakozik. Nem a vezérlési
tick olvassa a fizikai eszközöket vagy táplálja a becslőt.

A producer folyamatos adatútja:

1. Az eredeti wheel/IMU mérési események egyszer jutnak a meglévő
   `robot_localization` adapterhez. Receipt és cache-olvasás nem új mérés.
2. A becslő lezárt lokális odometriája közvetlenül a LiDAR deskew/SLAM
   bemenetére kerül. Az állapot eredeti ideje és a fizikai odometria epochja
   megmarad; a Core újraindítása nem indít új odometriát.
3. A vezérlés immutable wheel/IMU/LiDAR-safety/pose snapshotokat kap. A
   pontfelhő a meglévő LiDAR → ROS/SLAM/person útvonalon marad.
4. Pozitív mozgás kizárólag az egyetlen csatlakozott motion-fogyasztó
   canonical végső `FinalActuation` döntéséből, az eredeti MCU-permittel és
   abszolút lejárattal juthat a meglévő Pico final pumpba.

A Unix-kapcsolat konkrét fogyasztói igény. A motion-fogyasztó disconnectje
vagy PID/start identity-vesztése STOP-generációt von vissza, és eldobja a
pending engedélyeit. Az USB/count mérés, az IMU, a LiDAR és az odometria
tovább fut, ha más mérési fogyasztó vagy kézi igény megmarad. Egy új Core új
tick-sorozattal csatlakozhat, régi permitet nem örököl. Az utolsó igény után
a producer rövid grace idővel lezárja a fizikai erőforrásokat.

Közvetlen, mozgási igényt nem létrehozó mérési indítás:

```bash
python -m r2b4_hardware.peripheral_owner --project-root /home/alba/project_r2b4 --manual
```

A folyamat SIGINT/SIGTERM-re szabályosan leáll. Automatikus indításkor a
kliens a natív host Pythonból, külön sessionben indítja az ownert. A launch-
és owner-lock megakadályozza a párhuzamos fizikai tulajdonost. Az aktív
konfiguráció snapshotjának eltérése nem fogadható el.

A driver- és mérési implementációk authorityja `r2b4_hardware`; a korábbi V3
importutak ugyanarra a modulra mutató átmeneti aliasok. A PID-ek leválasztása
együtt történt a wheel/IMU → EKF → deskew/SLAM adatút leválasztásával.

Bizonyítás: a célzott
[életciklus-tesztek](../tests/packs/feature/test_native_peripheral_lifecycle.py)
valódi socketen ellenőrzik a Core nélküli mérést, attach/detach-et, a halott
motion-folyamat visszavonását és a túlélő mérési fogyasztót. A
[natív Pico fixture](../tests/packs/feature/test_pico_provider_runtime.py)
ugyanazon USB/session alatt igazolja a nulla kimenetet és tovább növekvő
fizikai mérési időt a motion-visszavonás után. Ez automatizált, motor nélküli
bizonyíték; nem élő robot- vagy mozgásminőségi elfogadás.

A konfiguráció authorityja a közös, V3-import nélkül betölthető
[ConfigResolver](../r2b4_orchestration/config.py). A native producer és a
SLAM/EKF bridge ezt a lezárt konfigurációt használja; a resolver nem tölti be
a régi világmodell vagy rollout végrehajtóját. A régi konfigurációs
importhelyek azonos objektumokra mutató átmeneti kompatibilitási utak.

A következő korlátok még érvényesek: a négy producer a fizikai adatút egy
közös lifecycle-csoportja; az egyedi IMU/LiDAR recovery a meglévő saját
implementációban marad. Ez nem bizonyít négy külön service tetszőleges
újraindítását. A host runtime-burkolat és a kompatibilitási aliasok végleges
törlése még fennmaradó feladat.
