# approach_object

Tartós objektumtudásból induló megközelítés. Egyetlen `entity_id` vagy egyértelmű
`label` választható; több azonos osztályú tárgy esetén explicit azonosító kell.

```bash
./r skill approach_object --parameters '{"label":"chair","standoff_m":1,"timeout_s":90}' --json
```

A `navigate_object` host behavior ugyanazt a canonical Nav2 NAVIGATE-missiont
használja, mint a helyhez navigálás. A cél a robot és a tárgy közötti szakaszon,
alapból egy méterre van a tárgytól (`standoff_m`: 0,75–2 m). A hely nem ígéret
szabad területre: az elérhetőséget a meglévő geometriai tervező ellenőrzi.

Újraindítás után azonos mentett gráf és friss lokalizáció kell. A megközelítés
közben a friss geometriát a Nav2 ellenőrzi. Az eközben beérkező tárgymozgás-
észlelés vagy 25 cm-nél nagyobb célváltozás FAIL + STOP. A skill a tartós tudás
használatához nem tart fenn külön kamerás megfigyelési igényt; azt például a
`remember_objects` külön szakasza szerzi meg. A tárgy látómezőből eltűnése nem
írja át a múltbeli tudást. COMPLETED az utolsó ismert stabil hely megközelítését jelenti,
nem kötelező újrafelismerést. A geometriai célba érést a natív navigáció igazolja.

A `timeout_s`, `localization_timeout_s`, `max_v_mps`, `max_omega_rad_s`
paraméterek a `go_to_place` működésével azonosak. Cancel, workerhalál és
határidő esetén ugyanaz a canonical STOP és erőforrás-release történik.
