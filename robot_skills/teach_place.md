# teach_place

Az aktuális pozíció elnevezése a visszatöltött, lokalizált SLAM-térképen.
Nem kér pozitív mozgást. A `motion.prepare` előkészíti a mérő/runtime-ownereket;
a skill legfeljebb `localization_timeout_s` (alapból 90 s) ideig vár a megfelelő lokalizációra.

```bash
./r skill teach_place --parameters '{"entity_id":"room:kitchen","name":"Konyha","request_id":"kitchen-1"}' --json
```

A térképet előbb `r slam save`, majd leállított stack mellett
`r slam load --map NEV` útvonalon kell kiválasztani. Ez automatikus, álló helyzetű
globális keresést indít; az opcionális `--initial-pose X Y YAW` kézi hinttel indít.
A skill csak mentett gráf lokalizációs módjában tanít, és csak `durability=SAVED`
esetén tér vissza sikeresen. Azonos `request_id` újrapróbálása nem helyezi át a célt;
szándékos újratanításhoz új azonosító kell. A hely a robotbázis teljes `x/y/yaw`+póza, nem felismert helyiséghatár. A korábbi, yaw nélküli rekordok XY-célként
maradnak használhatók; irányukhoz új tanítás szükséges.

A tanítás a meglévő `spatial.teach_place` API-t és a `public_world/state.json`
fájlt használja. Az eredeti mérési idő, map-id és gráfverzió megmarad;
újraindítás után friss lokalizáció kell az azonos mentett gráfban.
