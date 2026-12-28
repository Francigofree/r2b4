# approach_object

Friss tárgyészlelésből vagy tartós objektumtudásból induló megközelítés. Egyetlen `entity_id` vagy egyértelmű
`label` választható; több azonos osztályú tárgy esetén explicit azonosító kell.

```bash
./r skill approach_object --parameters '{"label":"chair","standoff_m":1,"timeout_s":90}' --json
```

A `navigate_object` host behavior ugyanazt a canonical Nav2 NAVIGATE-missiont
használja, mint a helyhez navigálás. A cél a robot és a tárgy egyenesén,
alapból egy méterre van a tárgytól (`standoff_m`: 0,75–2 m). A célhoz végső, tárgy felé néző yaw is tartozik; túl közeli indulásból
a standoff-pont hátrébb lehet. A hely nem ígéret
szabad területre: az elérhetőséget a meglévő geometriai tervező ellenőrzi.

Friss `object_position` célnál a skill saját `objects()` igényt tart fenn és
100 ms-onként újraolvassa a közös trackerállapotot. Az eredeti kamera–LiDAR
mérés TTL-je, a tracker/vision/odometria azonossága és a friss lokális póz
érvényes maradjon; a cél a jelenlegi odometria keretében jut a canonical Nav2
útra. Ehhez nem kell tartós hely- vagy tárgyemlék. Lejárt vagy más forrásból
származó mérés, runtime-/generációváltás vagy 25 cm-nél nagyobb tárgyelmozdulás
FAIL + STOP. Ez nem mozgó tárgy követése. COMPLETED a megközelítési pont elérése;
a rá következő `observe_objects` külön igazolja az újrafelismerést.

Tartós `object_landmark` célnál újraindítás után azonos mentett gráf és friss lokalizáció kell. A megközelítés
közben a friss geometriát a Nav2 ellenőrzi. Az eközben beérkező tárgymozgás-
észlelés vagy 25 cm-nél nagyobb célváltozás FAIL + STOP. A skill a tartós tudás
használatához nem tart fenn külön kamerás megfigyelési igényt; azt például a
`remember_objects` külön szakasza szerzi meg. A tárgy látómezőből eltűnése nem
írja át a múltbeli tudást. COMPLETED az utolsó ismert stabil hely megközelítését jelenti,
nem kötelező újrafelismerést. A geometriai célba érést a natív navigáció igazolja.

A `timeout_s`, `localization_timeout_s`, `max_v_mps`, `max_omega_rad_s`
paraméterek a `go_to_place` működésével azonosak. Cancel, workerhalál és
határidő esetén ugyanaz a canonical STOP és erőforrás-release történik.

A HOME `verify_arrival=true` paraméterrel friss, az adott navigációhoz kötött
natív pózból külön ellenőrzi a kért távolságot ±0,2 m és a tárgy felé nézést ±15°
tűréssel. A `COMPLETE` navigációs státusz enélkül nem ezt a mérési állítást adja.
Az újrafelismerés és a megnevezés továbbra is külön lépés.
