# Kamera, személyészlelés, média és voice

[Dokumentációs térkép](README.md) · [LCE](PUBLIC_ROBOT_SYSTEM.md) ·
[SDK observer/media](ROBOT_SDK_AND_SKILLS.md)

## Kamera és vision

A [CameraVisionOwner](../v3/adapters/vision_owner.py) V3-tól független, igényvezérelt
fizikai owner. A V3, CLI, agent, ER2 és skill fogyasztói igényt tart vagy enged el;
V3 start/stop nem kamera-életciklus. Igény nélkül a kamera zárt és inference nem
fut; utolsó igény után idle grace lehetséges. Manuális OFF csak a manuális igényt
engedi el. A maintenance raw út azonos
[ownership gate-et](../v3/adapters/camera_ownership.py) használ.

| Terület | Production source/config |
| --- | --- |
| Kameraeszköz, kalibrált képkészítés | [picamera2_camera](../v3/adapters/picamera2_camera.py), [live_camera](../v3/adapters/live_camera.py) |
| Intrinsic/extrinsic, rectification | [hardver config](../conf/hardver.json), [camera_geometry](../v3/adapters/camera_geometry.py), [camera_rectification](../v3/adapters/camera_rectification.py) |
| Person inference | [litert_person_detector](../v3/adapters/litert_person_detector.py), [live_person_detection](../v3/adapters/live_person_detection.py) |
| Kompakt control input | [process_vision_port](../v3/adapters/process_vision_port.py), [L4 tracking](../v3/layers/l4_temporal_tracking.py) |
| Kép/video és direkt nagyadat-út | [vision_media_socket](../v3/adapters/vision_media_socket.py), [camera_media](../v3/adapters/camera_media.py) |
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

A photo/video művelet igényt hoz létre, az owner készíti a médiát. A V3-nak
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
