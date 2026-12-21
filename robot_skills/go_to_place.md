# go_to_place

Korábban tanított `entity_id` cél elérése. Fizikai futtatáshoz az adott próbára
szóló kifejezett mozgásengedély szükséges.

```bash
./r skill go_to_place --parameters '{"entity_id":"room:kitchen","timeout_s":90}' --json
```

A skill előkészíti a navigációt, legfeljebb `localization_timeout_s` (alapból
20 s) ideig vár a hely aktuális minősítésére, majd a host `navigate_place`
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
Ismeretlen kezdőhely globális felismerése nincs: a meglévő SLAM betöltés
map-frame kezdőpozíciós hintet igényel. A szoftveres és szimulációs ellenőrzés
nem fizikai célbaérési bizonyíték.
