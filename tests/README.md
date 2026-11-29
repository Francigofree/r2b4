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

A [független MCAP interop pack](packs/interop/test_mcap_interop.py) opcionális
tesztfüggősége a [requirements-interop.txt](../requirements-interop.txt).
Telepítsd külön fejlesztői környezetbe, majd `./r test pack interop`;
az `r` által indított `python3` ennek az environmentnek a bin könyvtárából jöjjön.
Hiányzó upstream csomagnál a pack skipel; hibás telepítés nem skip.
A saját writer→upstream reader és upstream tömörítetlen writer→saját reader
byte/topic/time/index/CRC kompatibilitását ellenőrzi. A strict reader tesztje
csak a támogatott subsetet kéri, production `mcap` pip-függőség nincs.
