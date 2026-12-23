# Bejárás és egy ember üdvözlése

`patrol_greet`: alapból 240 s RC-végrehajtási idő, 30 s-onként emberellenőrzéssel.
A hideg előkészítés, megközelítés és beszéd nem fogyasztja ezt az időt; az RC
elfogadott execution-kezdete utáni intervallum számít, a köztes HOLD-okkal együtt.
Az ellenőrzés az első RC-fázis execution-kezdéséhez igazodik.
Egy ellenőrzés legfeljebb 0,75 s-ot vár friss képeredményre, változatlan
forráskori küszöb mellett. Régi observer-API esetén mozgás előtt hibával leáll;
forrásfrissítés után az üres kameraowner normál újraindítása szükséges.

Friss képi jelenlét esetén saját RC-cancel és visszaigazolt nulla Core-kimenet
után elengedi a resident navigációs igényét, és előkészíti a Followingot.
Legfeljebb 3 s alatt friss térbeli személytracket választ; csak ezt követi.
Az identity a tracker-, vision- és odometriaepochhoz kötött. Nem nevez el
személyt és nem választ új célt az FP alatt.
A megközelítés legfeljebb 30 s; 3 s célkimaradás után saját cancel és bejárásfolytatás
következik. Hiányzó és friss üres mérés külön számlálódik. Runtime-/safety-hiba,
külső STOP, invokációcancel vagy beszédhiba után nincs automatikus folytatás.

Üdvözléshez az aktív FP alatt legalább 0,5 s-ot átfogó eredeti friss méréssor
kell: 0,8–1,85 m, legfeljebb 0,35 rad irányhiba. A jó mérések legfeljebb 0,6 s-ra
lehetnek egymástól; 1 s friss közelségi mérés nélkül a jelölt elvész.
A köztes predikció nem növeli a közelségi bizonyítékot és nem újít mérési időt.
Az új üres/küszöbön kívüli mérés vagy epochváltás törli a jelöltet. Az FP-cancel
utáni STOP-nál újabb személymérés is szükséges. A `greet` részskill a meglévő
közös voice service-en (`./r voice on`, `robot.hri.speak`) mondja:
„Szia! Én R2B4 vagyok. Folytatom a bejárást.” A `PLAYED`
a lejátszó sikeres visszatérése; a hallhatóság fizikai ellenőrzés.

Egy invokáció legfeljebb egy találkozást próbál, így a folytatáskor nincs újabb
azonnali üdvözlés. A hátralévő RC-idő új behavior-/missionazonosítóval indul;
nincs pontos pálya- vagy korábbi missionfolytatás. Külön FACE-fázis nem kell:
az FP irányba állít, az irányhiba a befejezés feltétele.

A paraméterek a source/skilldescriptor szerint állíthatók. Az eredmény külön
adja a fázisokat, azonosságokat, közelségi mérést, ellenőrzésszámlálókat,
aktív RC-időt és az üdvözlés deliveryjét. A `COMPLETED` azt jelenti, hogy a
bejárási idő letelt; ember hiányában az üdvözlés jogszerűen elmarad.
A saját `observer.person_state()` igény a kameraobserverhez kötött, a skill
nem nyit host-élettartamú `person.state` fogyasztót. A találkozás után külön
elengedi a trackigényt és STOP mellett a resident Following-igényét, majd újra
előkészített navigációval folytat. Más személy-/ROS-fogyasztó igénye megmarad.

Motormentes teljes próba:

```bash
./r sim simulate --scenario patrol_greet --drive-model pico --skill patrol_greet
```

Ez 15 s RC-időt, 2 s-os ellenőrzést és 4 Hz virtuális kamerát használ. Az audio explicit `SIMULATED`,
a személyforrás a virtuális Following socket, fizikai fallback nélkül.
Fizikai futtatáshoz az adott feladatra szóló külön mozgásengedély szükséges.
