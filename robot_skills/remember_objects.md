# remember_objects

A meglévő közös kamera–LiDAR tracker nem ember objektumait figyeli, pozitív
mozgás nélkül. `duration_s` alapból 8 s, 2–60 s között adható meg.
Hideg kameraindításkor hosszabb megfigyelési ablak lehet szükséges.

```bash
./r skill remember_objects --parameters '{"duration_s":12}' --json
```

A tárgy térképi pozíciójához friss, azonos producer-epochú odometria és azonos
mentett SLAM-gráfban minősített lokalizáció kell. Legalább egy másodpercnyi,
folyamatosan különböző scanekből származó, 25 cm-en belül maradó észlelésből
lesz `object_landmark`. Az élő észlelés rövid élettartama és a tartós utolsó
ismert hely külön tény. Az utóbbi nem bizonyítja, hogy a tárgy még mindig ott van.

A skill `REMEMBERED` eredménye ténylegesen ebben az ablakban megfigyelt,
stabil tárgyakat és sikeres tartós mentést jelent. Hiányzó észlelés vagy mentési
hiba esetén nem ad sikeres eredményt. Saját érzékelési igényét kilépéskor elengedi.
