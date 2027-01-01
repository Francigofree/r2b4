# HOME élő futás és visszatérési parancs — 2027-01-01

[HOME roadmap](../HOME_KEPESSEGEK.md) ·
[Eredeti MCAP](../../runtime/captures/v3_20270101_011146_9700_capture.mcap) ·
[Interaktív mozzanatsor](../../tmp/home_20270101_live_review/activity.html)

A 01:11-es, `256ad13682254ea3a81c54903a1cb352` HOME-futás 300 s-os
munkafázist és helyi beszámolót adott, a visszatérés indításakor FAILED lett.
A vizsgálat kezdetén a natív mozgási runtime már nem futott. Új fizikai
mozgás, deploy vagy reboot e munka során nem indult.

## Eredeti futás

Az MCAP 564823124 byte, SHA-256
`3a98815e1cf2984557f96e4046ee31e164410bc178df6bbddbb84e544e9097ef`.
Strukturális integritása COMPLETE, 1610 mintavett tick és 27111 event olvasható.
A public producer 661 elvesztett eseményt jelzett; a Brain futáskezdete és
terminális eseménye nincs benne. A skill saját terminális eseménye viszont
megvan (`msg-000000028715`), ezért a FAILED eredmény közvetlenül igazolt.
A teljes, folytonos mozzanatsor nem igazolt.

| Cél | Megközelítés saját eredménye | Újraészlelés és lezárás |
| --- | --- | --- |
| `tv`, `object_landmark:a921c89dd9b4efd4` | `OBJECT_VIEW_REACHED`, 1,580 m, 5,35° | Friss képen tévécímke volt, friss tárgyhely/range nem; `OBJECT_NOT_REOBSERVED`, UNCONFIRMED. Nem lett teljesített látogatás. |
| `toilet`, `object_landmark:9c854aaec77f8489` | `OBJECT_VIEW_REACHED`, 0,916 m, 33,34° | Új track ugyanahhoz a landmarkhoz társult; friss kép/range, teljesített látogatás, saját névközlés PLAYED. |

A végpontok az eredeti becsült pózból és minősített tárgyhelyből számolt
owner-eredmények, nem független fizikai távolságmérések. A `toilet` címke fizikai
helyességét vagy a hang hallhatóságát a capture nem igazolja. A tévénél a szigorú
újraészlelés helyesen nem állított sikert. Források: `msg-000000001950`,
`msg-000000002084`, `msg-000000007551`, `msg-000000007703`, `msg-000000007980`.

A tárgy miatti cirkálásmegszakítás és friss STOP utáni új választás működött.
Egy későbbi cirkálás `REQUESTED_EXECUTION_UNPROVEN` lett, utána új önellenőrzés
és új tevékenység következett. A mintákban voltak `NAV2_PENDING`, `NAV2_STALE`
és `NAV2_LOCALIZATION_HOLD` szakaszok, valamint rövid eszközhiányok; ezek
önmagukban nem bizonyítják a visszatérés indítási hibájának okát.
922 mintában ALLOW, 688-ban STOP látszik; ez mintaszám, nem natív idejű
mozgás-/állásarány vagy gyors dinamikai mérés.

A helyi beszámoló saját audiojobja PLAYED:
„Felkerestem és megjegyeztem: 1 vécé. 1 tárgylátogatási kísérlet kimaradt vagy
akadályba ütközött.” A számlálók 1 teljesített / 1 megnevezett látogatást adnak.
A beszámoló után, a munkaóra indulásától számított 308,64 s-nál választódott ki
a visszatérés. Behaviorje 0,83 s alatt az
`ACTION_START_FAILED:OperatorError:navigate was not acknowledged by the runtime`
hibára futott (`msg-000000028600` → `msg-000000028655`); saját navigációs
mission-azonosítója nem keletkezett.

## Konkrét ok és javítás

Production út: Brain/LifePolicy által kötött origin → `return_to_origin` →
`_OriginNavigation` → `GoalOrigin.navigation_parameters` → canonical
`v3.command.navigate` → `OperatorController.navigate` → `v3.control_cli`.
A kezdőpóz x értéke `-7.093724450164315e-05` volt. A generált argv külön
`--x-m` és negatív exponenciális érték tokent adott át. Az argparse ezt opciónak
értelmezte; a gyermekfolyamat parancspublikáció előtt, 2-es kóddal kilépett:
`argument --x-m: expected one argument`.

Az eredeti command-log másolata:
[original_return_command.log](../../tmp/home_20270101_live_review/original_return_command.log).
Az eredeti originből készült
[motormentes reprodukció](../../tmp/home_20270101_live_review/origin_command_reproduction.json)
ugyanazzal a production parserrel ugyanezt a hibát adja.

Az [OperatorController](../../v3/operator_controller.py) most a navigáció összes
float argumentumát `--név=érték` alakban adja át, beleértve a yaw-t, korlátokat
és opcionális toleranciákat. A számok pontossága, frame-je, admissionje és
érvényességi feltételei megmaradnak. A teszt a generált parancsot a valódi
CLI-n, privát resident mailboxon és L5 mission-owneren vezeti át: eredeti
kezdőpóz, negatív kis y és yaw, pontos koordináta-/frame-/tolerancia-megőrzés.
Hardver és élő runtime nem indul a tesztben.

A visszatérési határidő regressziója még a korábbi Brain-órát cserélte.
Az ownership-rendezés óta ezt a policy használja, ezért a fixture most az
aktuális `LifePolicy.clock_ns` óráján idéz elő lejáratot. A production határidő
ellenőrzése változatlan; a teszt ismét a késői mozgás elutasítását igazolja.

## Ellenőrzés és következő lépés

- **53 PASS:** véges navigáció és a javított lezárási határidő SDK/worker-próbája.
- **24 PASS:** `./r test`.
- **34 PASS:** `./r test release`.
- Eredeti MCAP + eredeti command-log + eredeti origin parser-reprodukció;
  a javított command → mailbox → mission határ motormentesen ellenőrzött.

**E teljes HOME-futás: FAIL.** Egy tárgylátogatás ownerrel igazolt, fizikai
osztályhelyessége/hallhatósága külön humán bizonyítékot kíván. A javítás utáni
fizikai visszatérés és a teljes HOME-lezárás **NOT PROVEN**.
A következő fizikai elfogadás friss, külön engedéllyel adott HOME-próbában a
kezdőpózra érkezés 0,2 m / 15° utófeltétele; H1-M teljes kikapcsolás utáni
visszakeresés, H2 találkozás és emberhez vitt beszámoló továbbra is nyitott.
A korábbi GOLDEN funkcionális elfogadás és K01–K15 NOT PROVEN nem változik.
