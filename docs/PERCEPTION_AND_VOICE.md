# Kamera, személyészlelés, média és voice

[Dokumentációs térkép](README.md) · [LCE](PUBLIC_ROBOT_SYSTEM.md) ·
[SDK observer/media](ROBOT_SDK_AND_SKILLS.md)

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
| Person inference | [litert_person_detector](../r2b4_perception/litert_person_detector.py), [live_person_detection](../v3/adapters/live_person_detection.py) |
| Kompakt control input | [process_vision_port](../v3/adapters/process_vision_port.py), [Following perception](../r2b4_perception/following_perception.py) |
| Kép/video és direkt nagyadat-út | [vision_media_socket](../r2b4_perception/vision_media_socket.py), [camera_media](../r2b4_perception/camera_media.py) |
| Observer/recorder hostfelület | [skill_observation](../r2b4_orchestration/skill_observation.py), [SDK](../r2b4_orchestration/robot_sdk.py) |

Az aktív hardverconfig Picamera2/IMX708-at és LiteRT SSD-kompatibilis person
detektort választ, `models/efficientdet_lite0.tflite` modellel. A forrásban
konfigurált modellút nem bizonyít telepített, működő modellt. A production képen
frame sequence, eredeti measurement time, calibration identity, rectified K és
owner generation szükséges; a JPEG elkészültének ideje nem a fizikai expozíció ideje.

A detektor a 640×360 RGB képet bilineárisan méretezi a 320×320 modellinputra,
a képarány megőrzése nélkül, a [TFLite Task ObjectDetector előfeldolgozásával](https://github.com/tensorflow/tflite-support/blob/master/tensorflow_lite_support/cc/task/vision/object_detector.h)
egyezően. Az aktív uint8 modell nyers RGB bájtokat kap; a Picamera2 `BGR888`
formátumának memóriabeli RGB sorrendjét a [natív implementáció](https://github.com/raspberrypi/picamera2/blob/main/picamera2/request.py)
határozza meg. A `StatefulPartitionedCall:*` kimenetneveknél is az egyetlen
skalár Detection_PostProcess darabszám korlátozza az eredményt; nulla darab üres
észlelés. A bilineáris interpoláció a korábbi nearest-neighbor mintavételezést
váltja ki; a küszöböket és a képarány kezelését nem változtatja. Ennek élő
követési minőségre gyakorolt hatását külön mérés igazolhatja.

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
A [natív cold-owner próba](../tmp/decentralization_20261217/vision_native_independence_result.json)
V3-import tiltása mellett a production default socketen indította az ownert:
23 darab, 5 Hz-es minta, 20 érvényes detector-frame, 90,5 ms medián és
117,8 ms maximális észleléskor, 43 680 bájtos SDK-JPEG. A PERSON/IMAGE
kapcsolatok elengedése után kamera OFF / consumers=0 lett; az owner saját
SIGTERM/finally útja lezárta a socketet. Ez kamera/SDK lifecycle-bizonyíték,
nem fizikai FP-elfogadás vagy felismerési recall-mérés. A V3-nak
kompakt detection/health kell; a raw frame nem control input.
A detector látható személyt/tracket ad. A [tanított személynév](../r2b4_orchestration/person_identity.py)
külön hostszemantika, nem arc- vagy beszélőfelismerés.

## Voice és modellkapcsolat

A production systemd belépő a [voice_service](../r2b4_voice/voice_service.py),
a [conversation_service](../r2b4_voice/conversation_service.py) hostoldali úttal;
a külön [wake_service](../r2b4_voice/wake_service.py) önálló wake/HAL belépőként is megmaradt.
STT → szöveges kérés → helyi planner/AgentCore → Brain-javaslat → canonical
végrehajtás; a hang- és modell-I/O nem a fizikai tick feladata.

| Képesség | Választás és source |
| --- | --- |
| STT / wake | [groq_stt](../r2b4_voice/groq_stt.py), [wake_core](../r2b4_voice/wake_core.py), [wake_service](../r2b4_voice/wake_service.py) |
| LLM | [llm_provider](../r2b4_voice/llm_provider.py): OpenAI/ChatGPT alias, Gemini, Groq; modell- és auth-választás |
| Failover / cooldown | [llm_failover](../r2b4_voice/llm_failover.py); providerhiba nem robotikai recovery |
| TTS | [tts_provider](../r2b4_voice/tts_provider.py): alap Piper, explicit Gemini lehetőség; [resident TTS](../r2b4_voice/resident_tts.py), [daemon](../r2b4_voice/tts_daemon.py) |
| Prompt és kontextus | [prompting](../r2b4_voice/prompting.py), [robot_context](../r2b4_voice/robot_context.py), [system prompt](../conf/r2b4_agent_system.md) |
| Actionvalidáció / végrehajtás | [action_validation](../r2b4_voice/action_validation.py), [action_executor](../r2b4_voice/action_executor.py), [Brain HRI](../r2b4_orchestration/brain_hri.py) |
| ER2 | Külön preview/streaming és agent-specialista felület; [ER2 útmutató](ER2_NAVIGATION.md) |

A provider/model neveket a forrás és a host environment oldja fel; a kóddefault
nem azonos a tényleges session beállításával. A projekt `conf/.wake.env` fájlját
az agent/provider/voice loader csak 0600 jogosultsággal fogadja el. A stock
[systemd unit](../deploy/systemd/r2b4-wake.service) a voice_service-t indítja,
külön EnvironmentFile nélkül; [environment példa](../deploy/systemd/wake.env.example).
A credentialtartalom nem része a docs-nak.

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
