# December 27-i robotélet — bizonyítékhatár és S4 recovery

Az ellenőrzött S1–S3 alapfunkciók további fejlesztéshez elfogadottak;
**GOLDEN: NOT PROVEN**. A felhasználó 5–6 javult többperces futásról,
folyamatosabb mozgásról és változatosabb életről számolt be. Az alábbi számok
egyetlen eredeti MCAP-ra vonatkoznak; nem igazolnak öt–hat külön futást.

Forrás: [eredeti MCAP](../../runtime/captures/v3_20261227_183352_2056_capture.mcap),
SHA-256 `23ef83fcb27edac23bf3025d2bb9762b21af4f8b3f94a0eb71637c5c1665b6a1`.
Run-id: `c6da535aec864302aac3457ea8b94f39`.
A mérés és az offline journal-értékelés az implementáció módosítása előtt
készült; [helyi eredmény](../../tmp/20261227_s4_evidence/capture_summary.json),
[journal-értékelés](../../tmp/20261227_s4_evidence/assessment.json),
[akkori policy-replay](../../tmp/20261227_s4_evidence/policy_replay.json).
Az akkori policy-source hash
`5a7a373837d9f8f75dd5415626c7039063d9ee9754590f6f99ad9fdd9e9caf37`;
az S4 policy már új azonosságot kapott, nem ugyanennek a régi futásnak a kódja.

| Eredeti bizonyíték | Eredmény és határ |
| --- | --- |
| Capture és életablak | 223,966 s capture; `LIFE_READY=169636975743 ns` → utolsó FAILED behavior `364086723644 ns`: **194,450 s** autonóm ablak. Startup nem autonóm idő. |
| Választás → eredmény → új választás | 450 Brain-esemény, 14 ellenőrzött lánc, 15 helyi policy-döntés MATCH. A teljes S1 offline verdict **NOT PROVEN** a journal-vesztés miatt. |
| Helymemória | Öt eredeti, célhoz kötött sikeres `go_to_place` és öt igazolt memóriafelhasználás. `place:life:340d85daac24a57f` ebben a futásban TAUGHT, majd sikeresen elért cél. A többi cél: `place:life:2f326e7d59af9f0a`, `place:m23_home`, `place:test_home`, `place:m23_pose`. Nem független centiméteres ground truth vagy restart-bizonyíték. |
| Együttműködés | 383 invocation-owned percepciós esemény a navigációs élet mellett; 2202 navigációs döntési esemény; nyolc külön audio-job PLAYED. Ez működő integráció, nem annotált felismerési recall vagy önmagában hallhatósági mérés. |
| Mozgás | 1098 mintavett tick; a lokális pózminták összegzett útja **19,175 m**. Tick-id/idők alapján átlag **49,501 Hz**; natív runtime timing: periódus p99 **30,8 ms**, maximum **114,393 ms**, 32 work-over-period. Az átlag nem jitter- vagy K03-minősítés. |
| CPU | Az önellenőrzés utáni ablak 194 teljes-host telemetry mintájának átlaga **89,27%**. Nem startup/idle átlag, és nem teljes 300 s-os K12-bizonyíték. |
| Utolsó activity | Az RC `REQUESTED_EXECUTION_UNPROVEN`, `execution_started_ns=null`, kért idő 20 s; a 30 s-os admission deadline után 5,385 ms-mal FAILED. Nincs igazolt RC-végrehajtáskezdet. Ez nem bizonyítja önmagában a tervezési várakozás gyökérokát. |
| Negatív kimenet | Az utolsó tick a FAILED után 753,875 ms-mal STOP/NOT_ACTIVE, `enabled=false`, bal/jobb kimenet 0. Ez végállapot-tanú, nem az első STOP ideje, fizikai fékút vagy teljes cleanup bizonyítása. A root lezárása nincs a capture-journalban. |
| Integritás | Container/CRC érvényes, de a végső `integrity.complete=false`: `PUBLIC_RUNTIME_EVENT_SEQUENCE_GAP`, `PUBLIC_RUNTIME_PRODUCER_LOSS`. Három loss-jelzés van; az utolsó kumulatív producer-drop 529. A FULL/5 Hz beállítás nem hiánytalan eseményrögzítés, és nem natív dinamikai stream. |

A meglévő `tools.golden_life` az eredeti MCAP-ból kivett host-journalon futott;
a pozitív láncok megőrizhetők, az eseményvesztés nem írható át PASS-ra.
Külön következtetésellenőrző agent a megküldött mérési kimeneteket ellenőrizte;
önálló MCAP-újramérést és teljes K01–K15 minősítést nem végzett.

Az S1 helyi életlánc, az S2 navigáció/megfigyelés/beszéd és az S3 helymemória
működő részei lezárt fejlesztési alapok. Személykeresés/követés, tárgyvizsgálat,
restart, ground truth, 300 s, CPU és az eseményrögzítés teljessége továbbra is
célzott bizonyítási feladat. A roadmap következő implementációs pontja S4.

## Az első S4 szelet ellenőrzési határa

A [Brain](../../r2b4_orchestration/brain_core.py) azonosított, eredeti FAILED
behaviorből és frissebb, azonos generációjú canonical STOP/zero állapotból
fogad el bounded BLOCKED eredményt. Az RC határidő-kifutása végrehajtáskezdet
nélkül is ide tartozhat; a hely-/tárgynavigáció csak név szerint engedett
hétköznapi hibákkal. A régi kísérlet sikertelen marad.

Új szenzorminta, új readiness és a meglévő epizódmemória alapján új választás
jön. Három egymást követő recovery a felső korlát, a szenzorfigyelés nem
nullázza. Fault, stale adat, generációváltás, STOP/cancel és ismeretlen hiba
nem helyreállítható. A problémaközlés és ablakvégi számszerű összegzés helyben,
LLM nélkül fut; ez nem GOLDEN-önminősítés.

Motormentes production SDK/socket/worker regresszió:
[life](../../tests/packs/feature/test_hyperactive_life.py),
[helymemória és alternatíva](../../tests/packs/feature/test_hyperactive_life_memory.py),
[párhuzamos percepció](../../tests/packs/feature/test_hyperactive_life_perception.py).
Az új esetek a nem indult RC-t, másik cél sikerét, egyszeres outcome-fogyasztást,
a recovery közbeni fault/generációváltást és a probléma-/összegző beszéd
kézbesítését is ellenőrzik. Fizikai S4 recovery-próba nem történt.
Két önálló többlépéses terv, környezeti tervrevíziók, prioritásos folytatás és
teljes OutcomeLearner-integráció még nem következik ebből a szeletből.

Eredmény: célzott life/memória/percepció **31 passed**
([JUnit](../../tmp/20261227_s4_evidence/software_junit.xml)); `./r test`
**24 passed**, `./r test release` **34 passed**. Ezek szoftveres eredmények,
nem fizikai recovery-elfogadás. Autostart/deploy és fizikai mozgás nem indult.

## Új 120 s élő próba és felhasználói értékelés

A későbbi, kifejezetten engedélyezett mérés eredeti forrása:
[MCAP](../../runtime/captures/v3_20261227_234542_13357_capture.mcap), SHA-256
`10b34ff53a8e2bb3b8e2820e3967f9f2a42a060f20e64b4a1ac47ade2f1f27d5`.
Run-id: `eafe532277094f7d8b22d1f44ff82db7`.
[Forrás-/konfigmanifest és kezdő checkpoint](../../tmp/20261227_s4_live120_2346/manifest.json),
[eredeti journalértékelés](../../tmp/20261227_s4_live120_2346/assessment.json),
[activity-idősor](../../tmp/20261227_s4_live120_2346/activity_timeline.json).

Az autonóm ablak `5393379275884` → `5513544183429` ns, **120,165 s**;
a worker `SUCCEEDED`, a saját motion session a végén `running=false`.
Két felfedező activity befejeződött, egy `REQUESTED_EXECUTION_UNPROVEN`
eredménnyel BLOCKED lett. Annál a végrehajtáskezdet `5399921948501` ns,
a határidő `5419921948501` ns, a FAILED `5419957418047` ns. Ezt canonical
STOP, új natív szenzorminta és új RC követte: a bounded recovery élő lánca
megfigyelhető. Az utolsó RC ablakvégi cancel, nem sikeres activity.

A független journalellenőrző **S1 software boundary PASS**, a futáskori
policy **9 MATCH** eredményt adott. S4 többlépéses terv, prioritásos yield és
folytatás nem volt: **NOT PROVEN**. A capture végső integritása `complete=true`,
ingress-drop és sequence-gap nélkül. A **726 FULL/5 Hz Core-minta**
[sampled replaye](../../tmp/20261227_s4_live120_2346/sampled_replay.json)
**MATCH**, ismételt trace-egyezéssel, külső I/O és eredeti output-bemenet nélkül.
Ez mintavett döntési határ, nem folytonos dinamikai vagy fizikai ground truth.
A [motion DIAG](../../tmp/20261227_s4_live120_2346/motion_diag.json) a teljes
capture minősített lokális pózmintáiból 20,788 m húrösszegzett utat számol;
ez nem kizárólag az autonóm ablak és nem külső pozíciómérés.

A 119 autonóm-ablakbeli teljes-host CPU-minta átlaga **60,926%**, maximuma
**93,627%**. Közben a percepció datagram-timeout miatt degradált lett, a
Following bridge `NAV2_LIFECYCLE_STATUS_STALE` hibával lezárt. A `perception_poll`
maximális falideje 3,058 s, a lifecycle max poll-gapje szintén 3,058 s;
ez együttjárás, nem igazolt gyökérok. A kisebb CPU nem bizonyít teljes
képesség melletti javulást vagy K12-t. Tárgy-/személyinger nem kapott lezárt
megközelítési bizonyítékot.

A felhasználó szerint a robot szépen mozgott és végigfutott; a beszédben túl
sokszor ismétlődött a felfedezési szándék, több konkrét információ kell.
Külön agent a megküldött számok következtetéseit ellenőrizte, önálló
MCAP-újramérést nem végzett. A következő beszéd- és tárgymegközelítési javítás
ennek a mérésnek **nem része**; a korábbi policy-replayt nem futtatjuk át
új forrással ugyanannak a bizonyítéknak állítva. GOLDEN: **NOT PROVEN**.
