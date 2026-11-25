# R2B4 tesztek

[Dokumentációs térkép](../docs/README.md) ·
[pytest policy és admission](../docs/PYTEST_POLICY.md)

A canonical kiválasztást a [test_runner](../v3/test_runner.py) végzi:

| Készlet | Authority | Indítás |
| --- | --- | --- |
| Kis robot-contract gate | [gate manifest](gate/manifest.json) | `./r test` |
| Gate + felhasználói scenariók | [scenario manifest](scenarios/manifest.json) | `./r test release` (`full` alias) |
| Opcionális fejlesztői tesztek | [packs](packs/) | `./r test pack core\|feature\|deep` vagy konkrét node |
| Explicit hosszú futás | [endurance manifest](endurance/manifest.json) | `./r test endurance` |

A manifest meglévő pack node ID-kat választ ki; nincs másolt tesztfa.
A packhoz adott új teszt nem lesz automatikusan permanent regresszió.
A nyers pytest [pytest.ini](../pytest.ini) szerint a packokat választja,
endurance nélkül; nem azonos a release-készlettel.

Az adott alrendszer célzott tesztbelépői a [dokumentációs térképből](../docs/README.md)
érhetők el. A gate szintetikus szoftveres ellenőrzés; nem indít fizikai
robotmozgást, és nem helyettesít replayt, timingmérést vagy hardverelfogadást.
