# Bejárás és egy ember üdvözlése

`patrol_greet`: alapból 240 s RC-végrehajtási idő, 30 s-onként emberellenőrzéssel.
A hideg előkészítés, megközelítés és beszéd nem fogyasztja ezt az időt; az RC
elfogadott execution-kezdete utáni intervallum számít, a köztes HOLD-okkal együtt.
Az ellenőrzés az első RC-fázis execution-kezdéséhez igazodik.

Friss, megfigyelt személytrack esetén saját RC-cancel és visszaigazolt nulla
Core-kimenet után ugyanazt a tracket követi. Az identity a tracker-, vision- és
odometriaepochhoz kötött. Nem nevez el személyt és nem választ új célt az FP alatt.
A megközelítés legfeljebb 30 s; 3 s célkimaradás után saját cancel és bejárásfolytatás
következik. Hiányzó és friss üres mérés külön számlálódik. Runtime-/safety-hiba,
külső STOP, invokációcancel vagy beszédhiba után nincs automatikus folytatás.

Üdvözléshez az aktív FP alatt legalább két eredeti friss mérés és legalább 0,5 s
folyamatos közelség kell: 0,8–1,85 m, legfeljebb 0,35 rad irányhiba. Az FP-cancel
utáni STOP-nál újabb személymérés is szükséges. A `greet` részskill a meglévő
TTS/lejátszó úton mondja: „Szia! Én R2B4 vagyok. Folytatom a bejárást.” A `PLAYED`
a lejátszó sikeres visszatérése; a hallhatóság fizikai ellenőrzés.

Egy invokáció legfeljebb egy találkozást próbál, így a folytatáskor nincs újabb
azonnali üdvözlés. A hátralévő RC-idő új behavior-/missionazonosítóval indul;
nincs pontos pálya- vagy korábbi missionfolytatás. Külön FACE-fázis nem kell:
az FP irányba állít, az irányhiba a befejezés feltétele.

A paraméterek a source/skilldescriptor szerint állíthatók. Az eredmény külön
adja a fázisokat, azonosságokat, közelségi mérést, ellenőrzésszámlálókat,
aktív RC-időt és az üdvözlés deliveryjét. A `COMPLETED` azt jelenti, hogy a
bejárási idő letelt; ember hiányában az üdvözlés jogszerűen elmarad.
A saját observer lezárul, a meglévő `person.state` fogyasztó a publikus host
sessionjéhez tartozik, és az FP-motioncancel mellett fennmarad.

Motormentes teljes próba:

```bash
./r sim simulate --scenario patrol_greet --drive-model pico --skill patrol_greet
```

Ez 15 s RC-időt és 2 s-os ellenőrzést használ. Az audio explicit `SIMULATED`,
a személyforrás a virtuális Following socket, fizikai fallback nélkül.
Fizikai futtatáshoz az adott feladatra szóló külön mozgásengedély szükséges.
