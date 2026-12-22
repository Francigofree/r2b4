# go_to_place

Korábban tanított `entity_id` cél elérése. Fizikai futtatáshoz az adott próbára
szóló kifejezett mozgásengedély szükséges.

```bash
./r skill go_to_place --parameters '{"entity_id":"room:kitchen","timeout_s":90}' --json
```

A skill előkészíti a mérő/runtime-ownereket, legfeljebb `localization_timeout_s` (alapból
90 s) ideig vár a hely aktuális minősítésére, majd a navigációt és a host `navigate_place`
behaviorét indítja. A `timeout_s` (alapból 90 s) a navigáció külön időkerete;
az előkészítés és a lokalizációs várakozás ezen felül értendő.
`max_v_mps` és `max_omega_rad_s` opcionálisan korlátozható a provider határain belül.

A host közvetlenül a SpatialService által minősített tanítást oldja fel,
az aktuális runtime- és capture-azonossággal, a canonical CommandGateway útra.
A térkép, a gráfverzió, a tanítás vagy a runtime változása FAIL + STOP.
Átmeneti lokalizációs minőségvesztésnél a natív navigáció HOLD-ja és az eredeti
határidő marad; a behavior nem indít új célt, és újraminősítés nélkül nem fogad el célba érést.
A határidő nem siker;
COMPLETED csak a hozzá tartozó navigációs mission célba érése és sikeres
canonical STOP után keletkezik. Cancel/STOP/workerhalál után nincs automatikus folytatás.

A célpont az SDK-n is elérhető:
`robot.skill.invoke("go_to_place", entity_id="room:kitchen")`.
Az új tanítások mentett yaw-ja is a canonical navigációs cél része; az eredeti
helyzet- és iránytoleranciát a natív navigáció ellenőrzi. Régi XY-rekordhoz nincs
kitalált irány. A becsült térképi hiba nem független fizikai pontosságmérés.

A `r slam load --map NEV` ismeretlen kezdőhelyről, pozitív mozgás nélkül keres
kezdőpózt. A véges natív AMCL-keresés csak hintet ad; friss SLAM-utómérés kell
a helyek újraminősítéséhez. Futás közbeni geometriai inkonzisztenciánál a host
STOP-pal visszavonja a régi feladatot és új sessionben keres. Régi feladatot nem
folytat automatikusan. Átmeneti pontatlanság vagy fel nem oldható geometriai
kétértelműség esetén a cél minősítetlen marad.
