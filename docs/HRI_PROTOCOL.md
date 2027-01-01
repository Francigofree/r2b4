# Robot által kezdeményezett HRI — egyszerű protokoll

2027-01-01. [HOME](HOME_KEPESSEGEK.md) · [Hang és észlelés](PERCEPTION_AND_VOICE.md).
A protokoll célja egy rövid, érthető találkozás: észlelés → köszönés és
szándékjelzés a megközelítéssel párhuzamosan → személy felé néző megállás →
bemutatkozás és névkérdés → figyelmes hallgatás → értelmezés és mentés →
udvarias lezárás. A konkrét megfigyelés és eredmény vezeti, nincs bemutatósorrend.

## Ownerek és újrafelhasználható képességek

- **LVL0:** a meglévő közös kamera/tracker, Nav2, canonical CommandGateway,
  voice `speak`/`ask`, mikrofon és STT. A SLAM továbbra is a geometriai térkép ownere.
- **LVL1 [approach_person](../robot_skills/approach_person.py):** egy konkrét,
  friss személyhez kötött nézőpont, felé fordulás és igazolt STOP.
  A megközelítés a meglévő [BehaviorSystem](../r2b4_orchestration/behavior_system.py)
  véges programja, nem második navigátor. Az általános követés beállítása megmarad.
- **LVL1 [ask_person_name](../robot_skills/ask_person_name.py):** célhoz kötött,
  legfeljebb két fordulós névkérdezés. Az atomi `hri.ask` kezeli a hangsort;
  a [PersonIdentity](../r2b4_orchestration/person_identity.py) a tartós személytudást.
- **LVL2 [meet_person](../robot_skills/meet_person.py):** a meglévő Brain
  TaskGraphban `approach_person → ask_person_name → speak`; ugyanaz a
  [közös végrehajtás](../r2b4_orchestration/life_execution.py), külön executor nélkül.
  A recept, a hangforduló részállapota és a lezárás a skill sajátja;
  önálló SDK-meghívása HOME-riport és hazatérés nélkül működik.
- **LVL3 HOME:** új látható ember elsőbbséget kap a tárgyfeladattal szemben.
  A meglévő kétfázisú yield/cancel/STOP út adja át a végrehajtást. A megszakított
  feladat csak újraminősített kontextussal folytatható. Ember hiányában az eddigi
  tárgylátogatás, helyi összegzés és hazatérés marad.
  A két felülvizsgálat közé eső friss észlelés legfeljebb 2 s-os, a Brain-goalon
  tárolt találkozási szándékot hagy. Ez csak cancel/STOP-ra vagy álló várakozásra
  használható; új megközelítéshez újra friss személyadat szükséges. A személy
  egy már futó tárgygráfot annak igazoltan álló lépéshatárán is megelőzhet.

## Találkozás és turn-taking

1. A robot egy konkrét, `OBSERVED`, legfeljebb 500 ms korú személytracket választ,
   a közös észlelő natív megfigyelési határán belül. `PREDICTED` adat nem indít
   megközelítést és nem igazol odaérést. A névtanítás szűkebb 350 ms-os kapuja megmarad.
   A tracker-, kamera- és odometriaepoch a cél része. Egyszerre egy címzett van.
2. Rövid „Szia, szeretnék bemutatkozni” jelzi a szándékot, miközben lassan
   megközelít. A névleges cél 1,15 m; ez tartalék a kért kb. 1 m-es távolsághoz.
   A távolság az odometriai robotreferenciától a kamera/LiDAR személypontjáig
   értendő, nem emberi testfelszínek független fizikai mérése.
3. Az elfogadott mérési tartomány 1,0–1,3 m, legfeljebb 0,30 rad irányhibával.
   A behavior canonical STOP-ot kér; a skill friss nulla kimenetet és újabb
   személymérést is vár. Célvesztés, forrásváltás, 0,30 m-nél nagyobb célelmozdulás
   vagy 1 m alatti mérés lezárja a megközelítést. Nincs automatikus üldözés vagy
   vak hátrálás. A mért tartomány nem fizikai túlfutási garancia.
   A már kiadott, véges Nav2-cél legfeljebb 1 s-os kamera-kimaradásnál a meglévő,
   változatlan source/track folytonosságával megmaradhat. Ez nem ad új célt,
   célelmozdulást, személyes teret vagy odaérést nem írhat felül; a kérdéshez
   új `OBSERVED` mérés kell. Forrásvesztés vagy a keret lejárta STOP-ot jelent.
4. Álló helyzetben: „R2B4 vagyok, egy otthoni robot. Hogy hívnak?” Több embernél
   a robot megnevezi a megfigyelt felsőszínt, és kéri a nevet és a felső színét
   egy válaszban. Példa: „Anna vagyok, kék felsőben.”
5. A voice megvárja a tényleges lejátszás végét, kivárja az akusztikus lecsengést,
   eldobja a régi PCM-et, majd mikrofont kapcsol. A rögzítés lezárása és a
   mikrofon kikapcsolása **megelőzi** a hálózati átírást és az értelmezést.
   A receipt külön rögzíti a lejátszás végét és a hallgatás kezdetét/végét.
6. A kérdés és legfeljebb egy pontosítás közös 30 s-os keretet használ.
   Csend vagy elutasítás után nincs második névkérdés. Bizonytalan rövid válaszra
   egyszer kérhető pontosítás. A robot a végén röviden lezár és folytatja a munkát.

## Bizonytalanság és memória

A ruhaszín kis torso-kivágás domináns színmegfigyelése, ugyanabban a meglévő
képfeldolgozó workerben; kevert/bizonytalan kivágásnál nincs színállítás.
Az implementáció az elérhető OpenCV HSV-konverzióját használja
([hivatalos leírás](https://docs.opencv.org/4.13.0/df/d9d/tutorial_py_colorspaces.html));
nincs új modell vagy tracker. A szín sem biometria, sem restart utáni azonossági kulcs.

A név rövid, explicit emberi önbemutatkozásból származik. Több embernél a helyes
ruhaszínű önleírás **emberi hozzárendelési állítás**, nem igazolt akusztikus
beszélőazonosítás. Egyező szín hiánya, kevert ruházat, félrehallás, elutasítás,
csend vagy elveszett cél esetén a név ismeretlen marad. Azonos név különböző
trackeket nem vonhat össze. Forrásváltás és restart nem éleszt régi élő kötést.

A World futásnaplója megőrzi a megközelítést, a sikertelen próbát és a végső
néveredményt; ugyanazt a tracket nem kérdezgeti minden döntésnél újra.
A dátumozott találkozási esemény és az elfogadott név tartós mentéséhez `SAVED`
kell. Az eltárolt ismeretlen találkozás nem sikeres névtanulás.
A host csak saját, az adott activityhez/jobhoz kötött voice-receiptből taníthat,
folyamatosan érvényes cél, friss megfelelő nézőpont és igazolt STOP mellett.
Késői vagy megszakított hangválasz nem állíthatja vissza a cél érvényességét.

A skill-HRI beszéd alatt a mikrofon és a konfigurálható hangalapú STOP-sáv is
ki van kapcsolva. A parancsos és hardveres canonical STOP végig él.
Cancel/hiba/timeout megszünteti a saját hang- és észlelési igényt;
más fogyasztók erőforrásait nem bontja le. STOP után nincs önálló hazatérés.
