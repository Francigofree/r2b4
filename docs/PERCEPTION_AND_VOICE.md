# Kamera, személyészlelés, média és voice

[Dokumentációs térkép](README.md) · [LCE](PUBLIC_ROBOT_SYSTEM.md) ·
[SDK observer/media](ROBOT_SDK_AND_SKILLS.md)

A [GOLDEN roadmap](AGENTIKUS_KEPESSEGEK.md) K05–K08 követelményei a meglévő
közös vision/tracker/voice és memória-ownerekre épülnek. A helyi proaktív
kommunikáció, kontrollált felismerési arány, követési pontosság és integrált
HYPERACTIVE interakció még bizonyítandó; a lenti bekötés nem GOLDEN PASS.

## Kamera és vision

A [CameraVisionOwner](../r2b4_perception/vision_owner.py) V3-tól független, igényvezérelt
fizikai owner. A kamera/rectification/detector driverek, typed geometria,
service és observer/recorder a `r2b4_perception` csomagban élnek. Az önálló
[vision config](../r2b4_perception/vision_config.py) csak a meglévő kamera-,
detektor-, freshness- és vision-affinity szakaszokat olvassa; nincs motor-,
speed-map- vagy V3-config függősége. A V3 config ugyanazt a parsert használja,
beleértve az empirical K/D, fix fókusz és photo-policy validációt.
A V3, CLI, agent, ER2 és skill fogyasztói igényt tart vagy enged el;
V3 start/stop nem kamera-életciklus. Igény nélkül a kamera zárt és inference nem
fut; utolsó igény után idle grace lehetséges. Manuális OFF csak a manuális igényt
engedi el. A maintenance raw út azonos
[ownership gate-et](../r2b4_perception/camera_ownership.py) használ.

| Terület | Production source/config |
| --- | --- |
| Kameraeszköz, kalibrált képkészítés | [picamera2_camera](../r2b4_perception/picamera2_camera.py), [live_camera](../v3/adapters/live_camera.py) |
| Intrinsic/extrinsic, rectification | [hardver config](../conf/hardver.json), [camera_geometry](../r2b4_perception/camera_geometry.py), [camera_rectification](../r2b4_perception/camera_rectification.py) |
| Megosztott objektum-inference | [általános értékek](../r2b4_perception/object_detection.py), [LiteRT](../r2b4_perception/litert_person_detector.py), [person kompatibilitási nézet](../v3/adapters/live_person_detection.py) |
| Objektumazonosság és térbeli mérés | [ObjectTracker](../r2b4_perception/object_tracking.py), [ObjectLocalizer](../r2b4_perception/object_localization.py), [ObjectPerception](../r2b4_perception/object_perception.py) |
| Kompakt control input / követési kötés | [process_vision_port](../v3/adapters/process_vision_port.py), [FollowingPerception](../r2b4_perception/following_perception.py) |
| Kép/video és direkt nagyadat-út | [vision_media_socket](../r2b4_perception/vision_media_socket.py), [camera_media](../r2b4_perception/camera_media.py) |
| Observer/recorder hostfelület | [skill_observation](../r2b4_orchestration/skill_observation.py), [SDK](../r2b4_orchestration/robot_sdk.py) |

Az aktív hardverconfig Picamera2/IMX708-at és LiteRT SSD-kompatibilis
objektumdetektort választ, `models/efficientdet_lite1.tflite` modellel. A kamera
és vele a rectification/inference 5 Hz-en fut; a szimulátor ugyanebből a
feloldott kamera-configból veszi a képi megfigyelések ütemét. A modell és a
90 osztályú szótár hash-ellenőrzött telepítője: `python deploy/fetch_vision_model.py`.
A [Google Coral CPU-modellje](https://github.com/google-coral/test_data/blob/master/efficientdet_lite1_384_ptq.tflite)
nem Edge TPU bináris, ugyanaz a LiteRT-backend futtatja, egy szállal. A vision
owner egy inference-ből legfeljebb 16, osztálycímkével ellátott detekciót ad;
a person fogyasztók csak a `person` címkét látják. A további modellosztályok
címkéjét a modellhez csatolt szótár adja (`chair`, `dining table`); hiányzó
szótári elemnél `coco-N`, ahol N az eredeti osztályindex. Az emberi címke és a
szóköz nélküli technikai track-ID külön adat. A forrásban
konfigurált modellút nem bizonyít telepített, működő modellt. A production képen
frame sequence, eredeti measurement time, calibration identity, rectified K és
owner generation szükséges; a JPEG elkészültének ideje nem a fizikai expozíció ideje.

A detektor a 640×360 RGB képet képarányt tartva, bilineárisan 384×216-ra
méretezi, a 384×384 tensor alját nullával tölti. A top-left elhelyezés és
kitöltés a [Coral referencia](https://github.com/google-coral/pycoral/blob/master/pycoral/adapters/common.py)
`set_resized_input` útját követi. A modell boxai visszaskálázódnak az eredeti
képre; csak a kitöltésbe eső box kiesik. Az aktív uint8 modell nyers RGB
bájtokat kap; a Picamera2 `BGR888`
formátumának memóriabeli RGB sorrendjét a [natív implementáció](https://github.com/raspberrypi/picamera2/blob/main/picamera2/request.py)
határozza meg. A `StatefulPartitionedCall:*` kimenetneveknél is az egyetlen
skalár Detection_PostProcess darabszám korlátozza az eredményt; nulla darab üres
észlelés. A négyzetre nyújtott előfeldolgozás kivezetve; nincs párhuzamos
előfeldolgozó út. A pontszámok helyszíni javulása és az élő követési minőség
külön mérési kérdés.

```bash
./r cam status
./r help cam
```

A photo/video művelet igényt hoz létre, az owner készíti a médiát.
Az SDK és az ER2 képkliens közvetlenül a pure VisionClientet használja;
a natív kamera-owner a ROS Python ABI-jától független interpreterben indul.
A V3-importot tiltó subprocess-próba valódi aktív vision-configgal, hiányzó
motion-configgal, fake kamerával és detektorral végigjárja a
STATUS/PERSON/IMAGE/PHOTO/SKILL utakat és a valódi ffmpeg clip-encodingot,
majd ellenőrzi a fogyasztói igények elengedését. Ez motormentes szoftverbizonyíték;
az élő képalkotás és követési mozgásminőség külön ellenőrzés.
A natív cold-owner próba (korabeli összesítő:
`tmp/decentralization_20261217/vision_native_independence_result.json`,
a 2026-12-26-i checkoutban nem elérhető)
V3-import tiltása mellett a production default socketen indította az ownert:
23 darab, 5 Hz-es minta, 20 érvényes detector-frame, 90,5 ms medián és
117,8 ms maximális észleléskor, 43 680 bájtos SDK-JPEG. A PERSON/IMAGE
kapcsolatok elengedése után kamera OFF / consumers=0 lett; az owner saját
SIGTERM/finally útja lezárta a socketet. Ez kamera/SDK lifecycle-bizonyíték,
nem fizikai FP-elfogadás vagy felismerési recall-mérés. A V3-nak
kompakt detection/health kell; a raw frame nem control input.
A detector látható személyt/tracket ad. A [tanított személynév](../r2b4_orchestration/person_identity.py)
külön hostszemantika, nem arc- vagy beszélőfelismerés.

## Megosztott objektumkövetés és Following

Az `ObjectPerception` megosztott observation-demandet, eredeti odometriai
epochot és egyetlen `ObjectLocalizer`-t birtokol a meglévő Following service
folyamatában. A képi identitás OpenCV Kalman-szűrőt és SciPy globális
hozzárendelést használ, eredeti mérési időlépéssel, yaw-val stabilizált szög–kép
koordinátákban. A LiDAR-fúzió külön ad eredeti idejű, odom-frame távolságot.
Bizonytalan vagy hiányzó range nem törli a friss képi identitást; becslés nem
újít mérési bizonyítékot. Képi appearance-alapú személy-újraazonosítás nincs.

A fúzió az eredeti kép és scan idejéhez tartozó odometriát használja. Az aktív
kalibrált képi box teljes térbeli látókúpja a LiDAR 26 cm-es mérési síkjára
vetül; a kamera 19 cm-es magassága és pitch-e része a transzformációnak.
Átfedő ROI-k közül egy scanpontnak legfeljebb egy ownere lehet. A bizonytalan
közös pontok elmaradnak, az egyértelmű saját támaszok megmaradnak. A boxba esés
nem bizonyítja önmagában, hogy a felület emberhez, nem például székhez tartozik.

A detektor külön tartja a normál, legalább 0,45 confidence-ű detekciókat és
a legalább 0,20 confidence-ű, legfeljebb 16 elemű tracking-jelöltkészletet.
Egy inference és egy geometriai projekció készül. A jelenlét/photo fogyasztók
a normál detekciókat látják. Az objektumtracker a
[BYTE kétlépcsős társítási elvét](https://arxiv.org/abs/2110.06864)
alkalmazza a meglévő OpenCV/SciPy komponensekkel: először a normál detekciók,
utána a még párosítatlan, legfeljebb a képeredmény maximális koráig (500 ms)
nem látott pályák gyenge
jelöltjei kerülnek illesztésre, legalább 0,5 IoU-val. Gyenge jelölt új ID-t
nem indít, erős jelöltek közötti bizonytalanságot nem old fel. A Following
új célt továbbra is 0,60 confidence-től köt; meglévőt 0,20-tól tarthat meg,
új kötéshez friss, ténylegesen társított LiDAR-méréssel. A snapshot eredeti
confidence-t és időbélyeget közöl; a statisztika külön számolja az erős/gyenge
illesztéseket és a párosítatlan gyenge jelölteket.

A szemantikus SDK `robot.observe(object_kind="person")` és
`robot.observe(object_kind="chair")` hívása ugyanazt az inference-t fogyasztja.
Az [ObjectClient](../r2b4_orchestration/person_client.py) közvetlen, motormentes
`OBJECT_ACQUIRE/SNAPSHOT/RELEASE` nézetet is ad a meglévő socketen. A `label`
szűrés megelőzi a négyelemű publikus limitet; a további elem explicit
`truncated`. Külön mező a képi mérési idő, az identitás lejárata, a range
eredeti mérési ideje, lejárata és FRESH/STALE/NO_DATA állapota. A `box`
vízszintesen odom-beli irányszög radiánban, függőlegesen normalizált kép-y;
nem nyers pixelbox. A motormentesség nem jelenti azt, hogy nincs
kamera-/LiDAR-/odometria-erőforrásigény.

A `FollowingPerception` személyt választ és köt a mozgásigényhez. A már kötött
cél rövid kiesését legfeljebb 2 másodperces, nulla sebességű becslés hidalja át:
az utolsó mért pozíció marad, sebesség-extrapoláció nincs. A mérés 500 ms után
`PREDICTED`, lejáratkor `DEGRADED`; a generikus range-nézet külön közli a
valódi mérés és a becslés lejáratát. Új cél nem szerezhető predikcióból. A
szemantikus személymemória/névadás legfeljebb 350 ms-os tényleges mérést fogad,
a becslés nem ír új helymegfigyelést. A natív simítás csak új, eredeti mérési
időn korrigál; azonos mérés ismételt publikálása nem módosít időt vagy lejáratot.
A pozitív parancsot a kép/scan közül a korábbi időből számított becslési
lejárat, a friss biztonsági scan/odometria, a command TTL és heartbeat korlátozza.
Visszavont mérés késői proposalja új célmérés után sem fogadható el. Hosszú
identitásvesztés explicit FAILED; másik ID-ra nincs automatikus átkötés. A
követési szabályozást, stand-offot és célsimítást a Nav2 Following Server végzi.

Az `objects.state` ugyanazon igényvezérelt ownert olvassa. A host passzívan
átveszi a már elkészült Following snapshot valódi objektumméréseit a meglévő
`PublicWorldModel` tartós memóriájába; nem indít saját szenzorfogyasztót.
Mentett SLAM-térképhez csak kvalifikált, azonos odometriai epochú transzformáció
rögzíthet objektumot. Egyébként az utolsó észlelés sessionhöz kötött odom-adat.
Újraindítás után történet marad, friss mérés nem keletkezik. A track-ID
session-azonosság; fizikai tárgy újraazonosítását vagy eltűnését nem bizonyítja.
A Following bridge dinamikus TF-fogyasztója csak a legfrissebb bejövő DDS
üzenetet tartja; a tf2-buffer interpolációs múltja és a statikus TF-fogyasztó
megmarad. Így régi, még feldolgozatlan TF-ek sora nem késlelteti a friss
robotpóz használatát. A navigációs/RC bridge QoS-a változatlan.

A ROS Python 3.12 edge külön [pinnelt numerikus függőségeket](../deploy/following-requirements.txt)
használ; a Following [buildje](../deploy/build_nav2_following.sh) telepíti őket.
Betöltésük a service readiness előtt történik. Új processz vagy második
neurális inference nincs. A történeti L4 trackerét az FP nem fogyasztja;
az aktív Following config nem veszi át annak alfa/béta gainjeit.
Mérés és elfogadási scope: [2026-12-20-i elemzés](analysis/20261220_follow_person_capture.md).
Az első visszamérő futás és a jelöltkészlet/TF-javítás:
[00:53-as fizikai próba](analysis/20261220_follow_person_005312.md).

## Voice és modellkapcsolat

A production systemd belépő a [voice_service](../r2b4_voice/voice_service.py),
a [conversation_service](../r2b4_voice/conversation_service.py) hostoldali úttal;
a külön [wake_service](../r2b4_voice/wake_service.py) önálló wake/HAL belépőként is megmaradt.
Az integrált skill-hanghoz a `voice_service` szükséges: ez az egyetlen
mikrofon-owner szolgálja ki a „Robot” ébresztést és az explicit skill-kéréseket.
Az alapmód `REQUEST_ONLY`: csak explicit speak/listen/ask működik, idle alatt
nincs mikrofonigény vagy felismerés. Ébresztős párbeszédet külön a
`R2B4_VOICE_WAKE_ENABLED=1` és a voice újraindítása, közvetlen indításnál
`--wake` engedélyez; `--no-wake` tiltja. A `--hri-only` mindig tiltja a wake-et.
Az autonóm HOME/HYPERACTIVE nem indítja a voice szolgáltatást, és hiánya vagy
hibája nem állítja le a robotikai munkát. A HOME `announce=false` minden
beszédet tilt; a meglátogatott tárgy magyar neve ettől még szemantikus tény.
STT → szöveges kérés → helyi planner/AgentCore → Brain-javaslat → canonical
végrehajtás; a hang- és modell-I/O nem a fizikai tick feladata.

| Képesség | Választás és source |
| --- | --- |
| STT / kvótakapu | [groq_stt](../r2b4_voice/groq_stt.py), [stt_admission](../r2b4_voice/stt_admission.py) |
| Lokális wake / STOP | [local_keywords](../r2b4_voice/local_keywords.py), [wake_core](../r2b4_voice/wake_core.py), [wake_service](../r2b4_voice/wake_service.py) |
| LLM | [llm_provider](../r2b4_voice/llm_provider.py): OpenAI/ChatGPT alias, Gemini, Groq; modell- és auth-választás |
| Failover / cooldown | [llm_failover](../r2b4_voice/llm_failover.py); providerhiba nem robotikai recovery |
| TTS | [tts_provider](../r2b4_voice/tts_provider.py): alap Piper, választható offline [eSpeak NG](../r2b4_voice/espeak_tts.py) vagy Gemini; Piperhez [resident TTS](../r2b4_voice/resident_tts.py), [daemon](../r2b4_voice/tts_daemon.py) |
| Prompt és kontextus | [prompting](../r2b4_voice/prompting.py), [robot_context](../r2b4_voice/robot_context.py), [system prompt](../conf/r2b4_agent_system.md) |
| Actionvalidáció / végrehajtás | [action_validation](../r2b4_voice/action_validation.py), [action_executor](../r2b4_voice/action_executor.py), [Brain HRI](../r2b4_orchestration/brain_hri.py) |
| ER2 | Külön preview/streaming és agent-specialista felület; [ER2 útmutató](ER2_NAVIGATION.md) |

A provider/model neveket a forrás és a host environment oldja fel; a kóddefault
nem azonos a tényleges session beállításával. A projekt `conf/.wake.env` fájlját
az agent/provider/voice loader csak 0600 jogosultsággal fogadja el. A stock
[systemd unit](../deploy/systemd/r2b4-wake.service) a voice_service-t indítja,
külön EnvironmentFile nélkül; [environment példa](../deploy/systemd/wake.env.example).
A credentialtartalom nem része a docs-nak.

Az alacsony erőforrásigényű, offline magyar beszédhez a rendszer `espeak-ng`
csomagja szükséges (Debian/Raspberry Pi OS: `sudo apt-get install espeak-ng`).
A `conf/.wake.env` fájlban `R2B4_TTS_PROVIDER=espeak-ng` választja ki;
`R2B4_TTS_PROVIDER=piper` visszavált a megőrzött Piperre, amely az alapérték.
Opcionális eSpeak-beállítások: `R2B4_ESPEAK_VOICE=hu` és
`R2B4_ESPEAK_SPEED_WPM=175` (szó/perc). A process environment felülírja a
projektfájlt; a voice szolgáltatás a következő indulásakor veszi át a váltást.
Az eSpeak NG nem tölt be neurális modellt, nem indít resident TTS-ownert, és
nem igényel hálózatot vagy API-kulcsot. UTF-8 stdinből WAV-ot állít elő,
amelyből a provider a közös mono, 16 bites PCM-szerződést adja vissza;
a lejátszás és a HRI-életciklus a meglévő voice ownernél marad.
A szöveglimit 2000 karakter, a szintézis subprocess időkorlátja 10 s;
hiba esetén nincs automatikus másik provider. A TTS-diagnosztika csendes helyi
szintézissel ellenőrzi a kiválasztott hangot, lejátszás nélkül.

A wake és az opcionális helyi STOP-figyelés PocketSphinx
kulcsszófelismerést használ, Groq fallback nélkül. A helyi, folyamatos
STOP-interrupt **alapértelmezésben OFF**. Bekapcsolás:
`R2B4_VOICE_STOP_INTERRUPT_ENABLED=1` a `conf/.wake.env` fájlban;
kikapcsolás: `0`. A voice owner következő indulásakor érvényesül.
Közvetlen service-indításnál `--stop-interrupt` / `--no-stop-interrupt`
felülírja az environmentet. A `hri.state` és a wake státusz
`stop_interrupt_enabled` mezője mutatja a beállítást. OFF mellett nincs
STOP-dekóder vagy interrupt-szál, a normál hangszolgáltatás működik.
A kézi canonical STOP és a robot alsó biztonsági kapui ettől függetlenek;
a szándékos párbeszéd explicit szöveges STOP-parancsa továbbra is feldolgozható.
A `pocketsphinx` a
`requirements.txt` része; hiányzó csomag vagy modell indulási hiba és a
diagnosztikában FAIL. A mikrofon natív 48 kHz mono adata marad a bemenet;
új capture-owner nincs. A csomagolt modell angol; a `stop` mellett az `állj`
és `állj meg` közelítő kiejtési alias. Az élő magyar ébresztés/STOP minősége
külön bizonyítandó. A dekóder minden új figyelési generációnál ürül; régi,
500 ms-nál idősebb PCM és lezárt generáció találata nem indít STOP-ot.
API: [PocketSphinx](https://pocketsphinx.readthedocs.io/en/latest/pocketsphinx.html).

A normál beszédértés továbbra is Groq. A tíz másodperces hallgatási ablakot
nyers hangerő nem indítja újra: egy időben kezdett mondat legfeljebb egy bounded
utterance-nyi befejezési időt kap. Elutasított felismerés a megmaradt ablakot
őrzi; két egymást követő elutasítás vagy STT-hiba lezárja a sessiont.
A `--session-max-s` alapértéke 120 s, és ezt elfogadott kör sem hosszabbítja.
Lejárat után új ébresztés kell; késői STT/LLM-válasz nem indít új robotműveletet
vagy beszédet; a már függő hálózati I/O visszatérése túlnyúlhat a határon.
Minden TTS-út közös megszakítást és fél-duplex pufferürítést
használ. Normál mikrofoncapture lejátszás előtt leáll, a következő explicit
listen/ask vagy aktív wake-ciklus indítja újra; a meglévő, bekapcsolt pontos
STOP-interrupt kivételével nincs párhuzamos felismerés. A skill-HRI ezt is
szünetelteti: a mikrofon a tényleges lejátszás és lecsengés után indul, és
utterance után, az STT előtt leáll. `hri.ask`/`listen` release-receiptje a
mikrofon elengedését is igazolja. A HOME találkozás a
[közös HRI-protokollt](HRI_PROTOCOL.md) használja. A lejátszás nem nyit
párbeszédet. A [szöveges bemeneti guard](../r2b4_voice/voice_input.py) elutasítja
az egybetűs/ismétlődő alakokat és a legutóbbi saját közléssel egyező vagy
erősen hasonló szöveget 15 s-ig. Ez heurisztikus echo-/zajvédelem, nem akusztikus
beszélőazonosítás; a STOP elsőbbséget élvez a szövegszűréssel szemben.

HTTP 429 után minden Groq STT-kérés közös kapun tiltott a szolgáltató
`Retry-After` idejéig (másodperc vagy HTTP-dátum; hiányzó/hibás érték: 60 s).
A `runtime/groq_stt_cooldown.json` megőrzi a tiltást voice-restart után is;
azonos booton a monotonic lejáratot falióra-korrekció nem kerüli meg.
Lásd [Groq rate limits](https://console.groq.com/docs/rate-limits).
A tényleges HTTP-próbák `STT_REQUEST_STARTED` és `SUCCEEDED`/`FAILED`, a helyben
tiltott kérések `STT_REQUEST_SKIPPED` eseményt kapnak a HRI-journalban, közös
request-ID-val, modell-/hanghossz-/frame-azonossággal, credential és PCM nélkül.
A [passzív STT-naplózó](../r2b4_voice/stt_observation.py) korlátozott sorból ír;
torlódáskor adatot veszít és `events_dropped` jelzi a hiányt.

```bash
./r voice status
./r help voice
./r help chatgpt
./r route "mit látsz?" --json
```

A route-inspection nem végrehajtás. A kimondott válasz, a TTS kézbesítés és a
robotfeladat befejezése külön állapot. Szintetikus teszt nem igazolja az élő
STT/TTS/LLM szolgáltatás rendelkezésre állását, felismerési minőségét vagy a
hosszú kameraüzem throughputját.

### Skillből elérhető hang

Az SDK `robot.hri.speak(text)`, `robot.hri.listen(timeout_s=10)` és
`robot.hri.ask(question, timeout_s=30)` művelete a közös voice-ownert használja.
A mentett [speak](../robot_skills/speak.py), [listen](../robot_skills/listen.py),
[ask](../robot_skills/ask.py) és [greet](../robot_skills/greet.py) ezen az úton fut.
A `listen` nem kér ébresztőszót, és a felismert szöveget kizárólag a kérőnek
adja vissza; nem hajtja végre és nem küldi második agent-fordulóba. Az `ask`
egyetlen audio-kérésben mondja ki a kérdést és várja a választ, köztes wake
fázis nélkül. A `timeout_s` a teljes kérés kerete, várakozással és I/O-val együtt.

A public host `hri.speak` / `hri.listen` / `hri.ask` rögtön `job_id`-t ad;
`hri.job` olvassa, `hri.cancel` megszakítja. Az SDK ezeket megvárja. A `PLAYED`
lejátszókilépést igazol, a `HEARD` felismert szöveget tartalmaz, a `TIMEOUT`
eredmény külön tény. A `CANCELLED` és `FAILED` SDK-hiba. A `hri.state` az élő
voice socketet, mikrofont és szolgáltatókat mutatja; hiányzó service esetén
nincs automatikus második mikrofon vagy TTS-owner.

Egy hangkérés aktív egyszerre. Az invokáció megszűnése, STOP, hosthalál és a
határidő visszavonja a saját kérést. A lejátszó megszakítható; a folyamatban
lévő TTS-/Groq-hívás késői eredménye eldobódik. Az STT-hívás visszatéréséig
a voice főciklus foglalt maradhat; a canonical STOP és a host cleanup nem vár
rá. Belépés/kilépés a mikrofonkurzort és az utterance-buildert is igazítja,
lejátszás után akusztikus várakozással. A skill-listen alatt felismert pontos
STOP továbbra is a canonical STOP-ra kerül.

```bash
./r voice on
./r read hri.state --json
./r skill speak --parameters '{"text":"Szia! Miben segíthetek?"}' --json
./r skill listen --parameters '{"timeout_s":10}' --json
./r skill ask --parameters '{"question":"Hogy szólíthatlak?","timeout_s":30}' --json
```

A konfigurációs példa OpenAI LLM-et választ, automatikus másik LLM-provider
nélkül, Groq STT-vel és helyi Piperrel. Meglévő OpenAI OAuth vagy API-kulcs
használható. A hangfeldolgozás és a robotmozgás engedélye külön kérdés;
a fenti skillek nem kérnek mozgást.

### LLM-mentes HRI tesztüzem

Első terminálban: `./r voice test`. Ez ugyanazt a voice service-t indítja
előtérben `--hri-only` módban; kilépés Ctrl+C. A futó systemd wake service-t
előbb leállítja, és kilépéskor nem indítja vissza. Kézzel, másik terminálban
indított voice folyamatot előbb ott kell Ctrl+C-vel lezárni; a közös mikrofonlock
miatt nem indul mellé második owner. Új service vagy infrastruktúra nincs.

A tesztfolyamatban `R2B4_LLM_ENABLED=0`: az LLM-kliensgyár és a conversation
composition is `LLM_DISABLED` hibával elutasított. Nem épül Agent/conversation
kliens vagy hangutasítás-végrehajtó. A wake/agent belépők külön tiltottak,
idle alatt nincs STT vagy ébresztőszó-feldolgozás. Az explicit `listen` és
`ask` továbbra a felhős Groq STT-t használja, a beszédhez helyi Piper vagy
eSpeak NG választható.
A `hri.state` ilyenkor `mode=REQUEST_ONLY`, `llm_enabled=false`,
`wake_enabled=false`, `llm_provider=null` értéket ad. Az idle állapot
`HRI_IDLE`; mikrofon csak explicit hallgatáshoz vagy az engedélyezett
STOP-interrupthoz kell. Groq-kulcs nélkül a helyi beszéd továbbra működik,
a hallgatás `HRI_STT_UNAVAILABLE`. A tiltás különbözik a
`shadow` módtól, amely továbbra enged LLM-fordulót.

Második terminálban ellenőrizd az állapotot:

```bash
./r read hri.state --json
```

A skillindítás `run_id`-t ad, a kész eredmény a `skill.status` válasz
`result` mezőjében jelenik meg. Az `ID` helyére mindig az aktuális futásazonosító
kerüljön; a következő skillt az előző befejezése után indítsd:

```bash
./r execute skill.status --parameters '{"run_id":"ID"}' --json
```

1. Beszédfelismerés: indítsd a `listen` skillt, majd mondd: „A konyhában vagyok.”
   A futás végén `state=SUCCEEDED`, `result.status=HEARD` és a felismert
   `result.text` várható.

```bash
./r skill listen --parameters '{"timeout_s":15}' --json
```

2. Hangszóró: a következő mondatot hallani kell. A `result.status=PLAYED`
   önmagában csak lejátszókilépést igazol.

```bash
./r skill speak --parameters '{"text":"Szia! Ez a hangszóró próbája."}' --json
```

3. Egyszerű párbeszéd: a hallható kérdés után rövid szünettel mondd a neved.
   Elvárt eredmény: `result.status=HEARD`, `result.text` a névvel.

```bash
./r skill ask --parameters '{"question":"Hogy szólíthatlak?","timeout_s":30}' --json
```

Nem kell „Robot”-ot mondani. A kérdés és a válasz a determinisztikus `ask`
skill hangkérése, ChatGPT-/egyéb LLM-hívás nélkül. Csendben `TIMEOUT` várható;
a pontos STOP a canonical leállításra kerül. Normál agentikus hangüzemhez a
teszt lezárása után külön `./r voice on` szükséges.

A meglévő adapterek upstream szerződései:
[Groq transcription API](https://console.groq.com/docs/speech-to-text),
[Piper Python API](https://github.com/OHF-Voice/piper1-gpl/blob/main/docs/API_PYTHON.md),
[eSpeak NG CLI](https://github.com/espeak-ng/espeak-ng/blob/master/src/espeak-ng.1.ronn),
[OpenAI eszközhívás](https://developers.openai.com/api/docs/guides/function-calling).
