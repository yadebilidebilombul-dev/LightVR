# LightVR

Лёгкая низколатентная VR-связка для **SteamVR (Windows)** и **Android-смартфона** в качестве VR-гарнитуры.  
Проект заменяет тяжёлые проприетарные стримеры минималистичным C++17 OpenVR-драйвером с аппаратным кодированием видео напрямую из GPU (`D3D11 -> NVENC`) и нативным Kotlin-клиентом с аппаратным декодированием (`MediaCodec`), бинарным протоколом **v2** и автоматическим арбитражом транспортов (`USB-NCM > USB-ADB > WiFi-UDP`).

---

## Содержание

- [Ключевые возможности](#ключевые-возможности)
- [Структура репозитория](#структура-репозитория)
- [Пайплайны и потоки данных](#пайплайны-и-потоки-данных)
  - [1. Видеопайплайн (ПК → Телефон)](#1-видеопайплайн-пк--телефон)
  - [2. Транспорт и автопереключение каналов](#2-транспорт-и-автопереключение-каналов)
  - [3. IMU, 3DoF-поза и Recenter (Телефон → ПК)](#3-imu-3dof-поза-и-recenter-телефон--пк)
- [Бинарный протокол v2](#бинарный-протокол-v2)
- [Конфигурация SteamVR (`default.vrsettings`)](#конфигурация-steamvr-defaultvrsettings)
- [Сборка, тесты и установка](#сборка-тесты-и-установка)
- [Запуск, управление и отладка](#запуск-управление-и-отладка)
- [Статус модулей трекинга (`LightTracker`, `LightJoy`) и `legacy/`](#статус-модулей-трекинга-lighttracker-lightjoy-и-legacy)

---

## Ключевые возможности

- **Zero-Copy GPU-захват и кодирование (`D3D11 -> NVENC`):**
  - Захват backbuffer SteamVR (`SharedTextureHandle_t`) на GPU с поддержкой `IDXGIKeyedMutex`.
  - Аппаратное масштабирование и конвертация `RGBA/BGRA -> NV12` через `ID3D11VideoProcessor` без чтения текстур на CPU.
  - Основной энкодер: **NVIDIA NVENC D3D11 (`NvEncoderD3D11`)** в режиме `P1` + `NV_ENC_TUNING_INFO_ULTRA_LOW_LATENCY`, без CUDA и с `/DELAYLOAD:nvEncodeAPI64.dll` (драйвер загружается и на системах без NVIDIA).
  - Цепочка фоллбэков: **Windows MediaFoundation H.264 MFT** → **WIC JPEG**.
- **Три транспорта в едином интерфейсе:**
  1. **`USB-NCM` (приоритет 3):** USB-модем (`CDC NCM / RNDIS`) поверх UDP — минимальная задержка без ADB.
  2. **`USB-ADB` (приоритет 2):** TCP-туннель через `adb forward tcp:4048 tcp:4048` со встроенным сторожем на ПК, `TCP_NODELAY`, отправкой целого кадра за один цикл `send()` и очередью ровно на 1 последний видеокадр (без накопления лага).
  3. **`WiFi-UDP` (приоритет 1):** беспроводной режим с автообнаружением по UDP broadcast и бесшовным фоллбэком/возвратом при переподключении кабеля.
- **Бинарный протокол v2:**
  - Единый 32-байтный заголовок (little-endian) для TCP и UDP.
  - Защита от фрагментов прошлых сессий через `sessionId`.
  - Автоматические `IDR_REQUEST` при потере UDP-фрагментов или смене транспорта.
  - IMU-пакеты фикс. размера (48 байт payload) на частоте до 500 Гц без JSON/GC на основном потоке.
- **Универсальное ландшафтное разрешение и VR UX:**
  - Телефон сообщает реальные параметры экрана в `HELLO`, ПК подбирает разрешение с учётом `render_scale` (выравнивание по 8 пикселям).
  - Раздельные слои рендера на Android (`SurfaceView` строго для `MediaCodec`, отдельный `ImageView` для JPEG-фоллбэка).
  - Иммерсивный полноэкранный ландшафт (`shortEdges`, `FLAG_KEEP_SCREEN_ON`), скрываемый по тапу HUD и перецентрирование взгляда (`Recenter`) кнопкой HUD или клавишами громкости.

---

## Структура репозитория

```text
LightVR/
├── .gitignore
├── README.md
├── setup_usb.bat                         # Ручная настройка adb forward tcp:4048 (Windows)
├── setup_usb.sh                          # Ручная настройка adb forward tcp:4048 (Linux/macOS)
│
├── steamvr_driver/                       # Нативный OpenVR/SteamVR-драйвер (C++17, x64)
│   ├── CMakeLists.txt                    # Сборка lightvr_core, driver_lightvr.dll, автодеплой и CTest
│   ├── driver_lightvr/                   # Шаблон устанавливаемого драйвера SteamVR
│   │   ├── driver.vrdrivermanifest       # alwaysActivate=true, redirectsDisplay=true
│   │   └── resources/
│   │       ├── driver.vrresources
│   │       ├── input/
│   │       │   ├── lightvr_profile.json
│   │       │   └── lightvr_controller_profile.json
│   │       └── settings/default.vrsettings
│   ├── nvenc/                            # NVIDIA Video Codec SDK (Interface + Samples/NvCodec/NvEncoder + Lib)
│   ├── src/
│   │   ├── hmd_driver_factory.cpp        # Точка входа SteamVR (HmdDriverFactory)
│   │   ├── device_provider.h/.cpp        # IServerTrackedDeviceProvider (HMD + флаг контроллеров)
│   │   ├── hmd_device_driver.h/.cpp      # ITrackedDeviceServerDriver + IVRDisplayComponent + IVRVirtualDisplay
│   │   ├── controller_device_driver.h/.cpp # Драйвер контроллера (UDP :8889, отключён по умолчанию)
│   │   ├── driverlog.h/.cpp              # Логирование в SteamVR vrserver.txt
│   │   ├── config/
│   │   │   └── driver_config.h/.cpp      # Чтение секций default.vrsettings через IVRSettings
│   │   ├── protocol/
│   │   │   ├── wire_protocol.h/.cpp      # Сериализация заголовков/сообщений v2, ComputeStreamDimensions
│   │   │   └── udp_reassembler.h/.cpp    # Нарезка/сборка UDP-фрагментов (4 слота), детектор потерь
│   │   ├── hmd/
│   │   │   └── pose_tracker.h/.cpp       # 3DoF кватернионы Android -> SteamVR, Recenter по yaw
│   │   ├── video/
│   │   │   ├── video_encoder.h           # Интерфейс IVideoEncoder и EncodedPacket
│   │   │   ├── d3d11_capture.h/.cpp      # Открытие SharedTextureHandle_t, KeyedMutex, double-buffer GPU
│   │   │   ├── d3d11_video_converter.h/.cpp # ID3D11VideoProcessor: масштаб + RGBA -> NV12/BGRA
│   │   │   ├── nvenc_d3d11_encoder.h/.cpp # Основной кодер NvEncoderD3D11 (NVENC API 13.0, CBR, FORCEIDR)
│   │   │   ├── mf_h264_encoder.h/.cpp    # Фоллбэк H.264 через Windows MediaFoundation MFT
│   │   │   ├── jpeg_encoder.h/.cpp       # Аварийный фоллбэк WIC JPEG
│   │   │   └── video_pipeline.h/.cpp     # Поток кодирования, переконфигурация, 5-сек телеметрия
│   │   └── transport/
│   │       ├── transport_manager.h/.cpp  # Арбитраж каналов, выбор битрейта, Heartbeat, эхо RTT
│   │       ├── udp_transport.h/.cpp      # Сокет :4050 + directed-broadcast маяки :4049 (GetAdaptersAddresses)
│   │       └── adb_tcp_transport.h/.cpp  # Сторож adb forward :4048 + TCP client с 1-frame очередью видео
│   └── tests/
│       ├── protocol_tests.cpp            # Тесты протокола v2, фрагментации и расчёта разрешений
│       └── pose_tracker_tests.cpp        # Тесты IMU и сброса yaw (Recenter)
│
├── LightVR_Agent/                        # Android-клиент (Kotlin, AGP 9.2.1, minSdk 26 / compileSdk 37)
│   └── app/src/
│       ├── main/
│       │   ├── AndroidManifest.xml       # landscape, configChanges, сетевые и high-rate сенсорные права
│       │   ├── res/layout/activity_main.xml # h264SurfaceView + jpegImageView + HUD + панель управления
│       │   ├── res/values/themes.xml     # NoActionBar, fullscreen, shortEdges cutout
│       │   └── java/com/iwantriker/lightvr_agent/
│       │       ├── MainActivity.kt       # Жизненный цикл VR UI, геометрия экрана, переключение кодеков/HUD
│       │       ├── protocol/
│       │       │   ├── WireProtocol.kt   # Полное зеркало C++ WireProtocol (LE)
│       │       │   └── UdpReassembler.kt # Сборщик UDP-кадров с запросом IDR при потере/смене сессии
│       │       ├── transport/
│       │       │   ├── TransportClient.kt # Оркестратор NCM/ADB/WiFi, Heartbeat/RTT, IDR cooldown
│       │       │   ├── UdpTransport.kt   # Приёмник маяков :4049, классификация NCM vs WiFi, MulticastLock
│       │       │   └── AdbTcpServer.kt   # ServerSocket 127.0.0.1:4048 под adb forward
│       │       ├── video/
│       │       │   ├── H264AnnexBParser.kt # Разбор Annex-B NAL (SPS/PPS/IDR)
│       │       │   └── H264Decoder.kt    # Потоковый MediaCodec с KEY_OPERATING_RATE и восстановлением IDR
│       │       ├── sensors/
│       │       │   └── ImuManager.kt     # 500 Hz IMU на HandlerThread + опциональное зеркало JSON :8377
│       │       ├── CameraManager.kt      # [Заготовка трекера, неактивна]
│       │       ├── VisualOdometry.kt     # [Заготовка трекера, неактивна]
│       │       ├── VisualOdometryFilter.kt # [Заготовка трекера, неактивна]
│       │       └── FeatureOverlayView.kt # [Заготовка трекера, неактивна]
│       └── test/java/com/iwantriker/lightvr_agent/
│           ├── protocol/WireProtocolTest.kt
│           └── video/H264AnnexBParserTest.kt
│
├── LightTracker/                         # Внешний Python-трекер (PS3 Eye / ArUco / VO) — этап после базы
├── LightJoy/                             # Прошивка Wi-Fi контроллера (Arduino/ESP32 + LSM6DSV, UDP :4210)
└── legacy/                               # Архив устаревших модулей (bridge, ffmpeg-пайп, camera_tracker и др.)
```

---

## Пайплайны и потоки данных

### 1. Видеопайплайн (ПК → Телефон)

```mermaid
flowchart LR
    A["SteamVR vrcompositor\nPresent(SharedTextureHandle)"] --> B["D3D11Capture\nKeyedMutex + CopySubresourceRegion\n(2 GPU-слота)"]
    B --> C["VideoPipeline::EncodeLoop\n(выделенный поток)"]
    C --> D["D3D11VideoConverter\nID3D11VideoProcessor\nмасштаб + RGBA → NV12/BGRA"]
    D --> E1["NvencD3D11Encoder\nNVENC P1 Ultra-Low-Latency"]
    D --> E2["MfH264Encoder\nMediaFoundation MFT (fallback)"]
    D --> E3["JpegEncoder\nWIC JPEG (аварийный fallback)"]
    E1 & E2 & E3 --> F["TransportManager::SendVideoPacket"]
    F -->|USB-NCM / WiFi-UDP| G1["FragmentForUdp (≤1368B)\n→ UdpReassembler (Android)"]
    F -->|USB-ADB| G2["BuildTcpFrame (1 send)\n→ AdbTcpServer (Android)"]
    G1 & G2 --> H{"codec"}
    H -->|H264| I1["H264AnnexBParser + H264Decoder\nMediaCodec → h264SurfaceView"]
    H -->|JPEG| I2["BitmapFactory\n→ jpegImageView"]
```

Ключевые инженерные решения:
- **Изоляция `Present()`:** композитор SteamVR тратит `< 1 мс` только на GPU-копию в `D3D11Capture::CaptureSharedTexture`; тяжёлое кодирование идёт асинхронно в `VideoPipeline::EncodeLoop` с пробуждением через `condition_variable` только по последнему кадру.
- **Отсутствие гонок `Surface` на Android:** `H264Decoder` привязан исключительно к `h264SurfaceView` (`SurfaceView`), а JPEG-декодер выводит `Bitmap` в отдельный `jpegImageView` (`ImageView`). Это полностью устраняет нативный краш `SIGABRT` в `RenderThread`, возникавший при смешении `MediaCodec` и `lockHardwareCanvas()` на одном `Surface`.
- **Чистый старт и восстановление H.264:** `H264Decoder` кэширует SPS/PPS (`NAL 7/8`), ждёт первый IDR (`NAL 5` или `VIDEO_FLAG_KEYFRAME`) и при переключении транспорта, изменении разрешения или сбросе очереди запрашивает у ПК `IDR_REQUEST`.
- **Сброс очереди без накопления задержки:**
  - В `AdbTcpTransport` очередь видео — ровно 1 свежий кадр (`pendingVideoFrame_`): если TCP-канал занят отправкой, старый неотправленный видеокадр затирается новым, при этом управляющие пакеты (`StreamConfig`, `Heartbeat`) идут в отдельной недропаемой `controlQueue_`.
  - В `H264Decoder` при заполнении очереди (`MAX_QUEUE_DEPTH = 4`) свежий IDR моментально очищает старые кадры; при переполнении P-кадрами очередь сбрасывается и отправляется `IDR_REQUEST`.

### 2. Транспорт и автопереключение каналов

```mermaid
flowchart TD
    B["PC UdpTransport: маяки :4049\nна все активные подсети\n(GetAdaptersAddresses)"] --> U["Android UdpTransport\nклассификация по маске подсети"]
    W["PC AdbTcpTransport Watchdog\nadb devices → adb forward :4048\nconnect 127.0.0.1:4048"] --> A["Android AdbTcpServer\nServerSocket 127.0.0.1:4048"]
    U -->|ncm / rndis / usb / eth| P3["USB-NCM (Приоритет 3, 30 Mbps)"]
    A -->|loopback TCP| P2["USB-ADB (Приоритет 2, 30 Mbps)"]
    U -->|wlan / manual IP| P1["WiFi-UDP (Приоритет 1, 15 Mbps)"]
    P3 & P2 & P1 --> TM["TransportManager / TransportClient\nтаймаут пира: 3.0–3.2 с\nавто-фоллбэк и возврат"]
```

- **Почему `adb forward` вместо `adb reverse`:** телефон всегда держит `ServerSocket` на `127.0.0.1:4048`, а ПК-драйвер сам ищет `adb.exe` (`adb_exe_path` → `PATH` → `%LOCALAPPDATA%\Android\Sdk\platform-tools\adb.exe`), поднимает `adb -s <serial> forward tcp:4048 tcp:4048` и подключается как TCP-клиент. Соединение считается установленным только после получения валидного пакета `HELLO` (устраняет ложные коннекты `adbd` при неактивном сервере и переживает перезапуски SteamVR без ручных батников).
- **Классификация `USB-NCM` vs `WiFi-UDP`:** Android проверяет префикс IPv4-адреса ПК относительно локальных интерфейсов (`NetworkInterface.getNetworkInterfaces()`); интерфейсы `ncm*`, `rndis*`, `usb*`, `eth*` маркируются как `TRANSPORT_USB_NCM`, что сразу включает профиль USB-битрейта (`30000 kbps`) и поднимает канал выше `USB-ADB`.
- **Подавление лишних IDR:** standby-пир с более низким приоритетом (например, `WiFi-UDP` при активном `USB-ADB`) отвечает `HELLO` раз в 2 секунды лишь для поддержания маршрута и получает ответный `STREAM_CONFIG` без форсирования IDR-кадров на активном кодеке.

### 3. IMU, 3DoF-поза и Recenter (Телефон → ПК)

1. **`ImuManager` (Android):** работает в выделенном `HandlerThread("LightVR-IMU")` с `THREAD_PRIORITY_URGENT_DISPLAY`. Использует `TYPE_GAME_ROTATION_VECTOR` (без магнитометра для защиты от магнитных наводок у ПК, фоллбэк — `TYPE_ROTATION_VECTOR`), `TYPE_GYROSCOPE` и `TYPE_ACCELEROMETER` на `SENSOR_DELAY_FASTEST`. Раз в `>= 2 мс` (до 500 Гц) сериализует данные в предвыделенный 80-байтный буфер (`32B PacketHeader + 48B ImuPosePayload`) без аллокаций.
2. **Опциональное зеркало для VO (`:8377`):** если в HUD включён чекбокс `VO :8377`, каждый 8-й пакет дублируется в UDP JSON (`{"acc":[...],"gyro":[...]}`) для `LightTrackerVO`.
3. **`PoseTracker` (ПК):** преобразует кватернион Android (`Q_raw`) в систему координат SteamVR для положения телефона **Landscape Left**:
   $$Q_{\text{world}} = R_x(-90^\circ), \quad Q_{\text{device}} = R_z(-90^\circ), \quad Q_{\text{steamvr}} = \text{Normalize}(Q_{\text{recenter}} \cdot Q_{\text{world}} \cdot Q_{\text{raw}} \cdot Q_{\text{device}})$$
4. **`Recenter`:** вызывается по кнопке **Recenter** в HUD, нажатием **Volume Up / Volume Down** на телефоне или событием SteamVR (`VREvent_SeatedZeroPoseReset` / `StandingZeroPoseReset`). Из текущего вектора взгляда вычисляется горизонтальный угол рыскания и сохраняется обратный кватернион `recenterYaw_` вокруг оси `+Y` SteamVR.
5. **`PoseLoop`:** публикует `DriverPose_t` в `VRServerDriverHost()->TrackedDevicePoseUpdated` каждые `4 мс` (~250 Гц), базовая высота стоячей позы по умолчанию — `(0, 1.6, 0)` м.

---

## Бинарный протокол v2

Все числа передаются в **Little-Endian**.

### Сетевые порты

| Порт | Протокол | Направление | Назначение |
|---|---|---|---|
| `4048` | TCP (loopback) | PC → Android (`adb forward`) | USB-ADB канал (видео, `HELLO`, `STREAM_CONFIG`, IMU, управление, `Heartbeat`) |
| `4049` | UDP broadcast | PC → LAN / NCM | Широковещательные маяки `DiscoveryBeacon` (раз в 1 с) |
| `4050` | UDP | Двусторонний | Основной UDP-порт ПК для `USB-NCM` и `WiFi-UDP` |
| `8377` | UDP JSON | Android → PC/Host | Опциональное зеркало IMU для `LightTrackerVO` |
| `8889` | UDP | Tracker → PC | Порт данных контроллера (при `enable_controllers: true`) |
| `4210` | UDP | LightJoy → PC | Телеметрия контроллера `LightJoy/lightJoy.ino` |

### Заголовок пакета (`PacketHeader`, 32 байта)

| Смещение | Тип | Поле | Описание |
|---|---|---|---|
| `0..1` | `uint16` | `magic` | Константа `0x4C56` (`'LV'`) |
| `2` | `uint8` | `version` | Версия протокола `2` |
| `3` | `uint8` | `type` | Тип сообщения (`MsgType`) |
| `4` | `uint8` | `subType` | Кодек (`1=H264`, `2=JPEG`), транспорт (`HELLO`), действие (`Control`) или причина (`IdrRequest`) |
| `5` | `uint8` | `flags` | Для видео: `0x01 = KEYFRAME`, `0x02 = CSD` |
| `6..7` | `uint16` | `fragIndex` | Индекс фрагмента UDP (`0` для нефрагментированных / TCP) |
| `8..9` | `uint16` | `fragCount` | Число фрагментов (`1..8192`) |
| `10..11` | `uint16` | `fragSize` | Размер полезной нагрузки **этого** пакета (`<= 1368` байт для UDP-чанков) |
| `12..15` | `uint32` | `seq` | Монотонная последовательность кадров/сообщений |
| `16..19` | `uint32` | `totalSize` | Полный размер собранного payload (`<= 8 МБ`) |
| `20..23` | `uint32` | `sessionId` | Идентификатор текущей сессии ПК (сбрасывает сборщик UDP при рестарте SteamVR) |
| `24..31` | `uint64` | `timestampUs` | Метка времени в микросекундах |

- **Обрамление TCP:** `[uint32_le bodyBytes] + [PacketHeader (32B)] + [payload]` (`bodyBytes = 32 + totalSize`).
- **Обрамление UDP:** полезная нагрузка режется на чанки по `kUdpMaxChunkSize = 1368` байт (итоговый UDP-пакет `<= 1400` байт, без IP-фрагментации).

### Типы сообщений (`MsgType`)

| Код | Имя | Payload (B) | Направление | Ключевые поля |
|---|---|---|---|---|
| `1` | `Hello` | `24` | Android → PC | `screenWidth`, `screenHeight`, `refreshRateHz`, `transportKind` (`1=UsbNcm, 2=UsbAdb, 3=WifiUdp`), `codecMask` (`0x01=H264, 0x02=JPEG`), `maxBitrateKbps`, `clientNonce` |
| `2` | `StreamConfig` | `32` | PC → Android | `streamWidth`, `streamHeight`, `targetFps`, `activeCodec`, `activeTransport`, `bitrateKbps`, `ipdMm` |
| `3` | `VideoFrame` | переменный | PC → Android | Annex-B H.264 (`SPS/PPS + IDR/P-frame`) или сырой JPEG |
| `4` | `ImuPose` | `48` | Android → PC | `qw, qx, qy, qz` (`float32[4]`), `gx, gy, gz` (`float32[3]`), `ax, ay, az` (`float32[3]`), `sensorTimestampNs` (`uint64`) |
| `5` | `Control` | `16` | Android → PC | `action` (`1=Recenter, 2=SetIpd, 3=PreferCodec, 4=Disconnect`), `f0, f1`, `u0` |
| `6` | `Heartbeat` | `24` | Двусторонний | `echoTimestampUs`, `rxFpsX100`, `decodedFpsX100`, `droppedFrames`, `kbps` |
| `7` | `IdrRequest` | `8` | Android → PC | `lastGoodSeq`, `reason` (`1=PacketLoss, 2=DecoderInit, 3=TransportSwitch`) |
| `8` | `DiscoveryBeacon` | `16` | PC → Broadcast | `pcUdpPort` (`4050`), `adbTcpPort` (`4048`), `driverVersion` (`2`), `flags` (`0x01=NVENC, 0x02=MF`), `suggestedStreamWidth`, `suggestedStreamHeight` |

### Расчёт разрешения потока (`ComputeStreamDimensions`)

1. Разрешение экрана приводится к ландшафтному виду (`landscapeW = max(w, h)`, `landscapeH = min(w, h)`).
2. Если заданы `stream_width_override > 0` и `stream_height_override > 0` — используются они.
3. Иначе применяется `render_scale` (ограничивается диапазоном `0.25 .. 1.5`).
4. Оба измерения выравниваются до кратности `8` (минимум `256` px), что сохраняет нативные пропорции (`2400x1080` при `render_scale = 1.0`) и совместимость с YUV420/NV12.

---

## Конфигурация SteamVR (`default.vrsettings`)

Файл шаблона: [steamvr_driver/driver_lightvr/resources/settings/default.vrsettings](file:///C:/Users/iwantriker/Documents/LightVR/steamvr_driver/driver_lightvr/resources/settings/default.vrsettings)

| Секция | Ключ | По умолчанию | Назначение |
|---|---|---|---|
| `driver_lightvr` | `enable` | `true` | Включение/отключение драйвера |
| `driver_lightvr` | `serial_number` | `"LightVR-0001"` | Серийный номер HMD в OpenVR |
| `driver_lightvr` | `model_number` | `"LightVR-HMD"` | Модель HMD |
| `driver_lightvr` | `enable_controllers` | `false` | Регистрация контроллера (`controller_device_driver`) |
| `driver_lightvr` | `ipd_mm` | `63.0` | Межзрачковое расстояние (`50..80` мм) |
| `lightvr_display` | `window_x` / `window_y` | `0` / `0` | Координаты виртуального дисплея |
| `lightvr_display` | `window_width` / `window_height` | `2400` / `1080` | Размер общего стереоокна SteamVR (левый глаз + правый глаз) |
| `lightvr_display` | `render_width` / `render_height` | `1200` / `1080` | Целевой рендер-таргет на **один** глаз |
| `lightvr_display` | `render_scale` | `1.0` | Множитель разрешения видеопотока относительно экрана телефона (`0.25..1.5`) |
| `lightvr_display` | `stream_width_override` / `stream_height_override` | `0` / `0` | Принудительный размер стрима (`0` = авто от телефона) |
| `lightvr_display` | `target_fps` | `90` | Целевая частота кадров (`30..144`) |
| `lightvr_stream` | `prefer_codec` | `"auto"` | `"auto"` (NVENC → MF H264 → JPEG), `"h264"`, `"jpeg"` |
| `lightvr_stream` | `usb_bitrate_kbps` | `30000` | CBR-битрейт для `USB-NCM` и `USB-ADB` (`2000..100000`) |
| `lightvr_stream` | `wifi_bitrate_kbps` | `15000` | CBR-битрейт для `WiFi-UDP` (`1000..60000`) |
| `lightvr_stream` | `jpeg_quality` | `75` | Качество WIC JPEG (`20..95`) |
| `lightvr_stream` | `discovery_port` | `4049` | UDP-порт маяков обнаружения |
| `lightvr_stream` | `udp_port` | `4050` | UDP-порт видео/IMU/управления на ПК |
| `lightvr_stream` | `adb_tcp_port` | `4048` | TCP-порт `adb forward` |
| `lightvr_stream` | `adb_exe_path` | `""` | Явный путь к `adb.exe` (`""` = автопоиск в `PATH` и `%LOCALAPPDATA%\Android\Sdk`) |
| `lightvr_stream` | `enable_adb_watchdog` | `true` | Фоновый сторож `adb forward` на ПК |

---

## Сборка, тесты и установка

### Требования

- **ПК (SteamVR-драйвер):**
  - Windows 10/11 (x64), Visual Studio / MSVC (C++17), CMake `>= 3.16`.
  - OpenVR SDK по пути `C:/openvr-2.15.6` (или передать `-DOPENVR_ROOT_DIR=...`).
  - NVIDIA Video Codec SDK уже включён в `steamvr_driver/nvenc/` (для запуска NVENC нужна видеокарта NVIDIA с драйвером под NVENC API 13.0+; на системах без NVIDIA автоматически работает фоллбэк на MediaFoundation/JPEG).
- **Android-клиент:**
  - Android SDK (`compileSdk 37`, `minSdk 26`), JDK 11+ (Gradle Wrapper 9.4.1 / AGP 9.2.1 в комплекте).

### Сборка ПК-драйвера, CTest и автодеплой в SteamVR

```powershell
cmake -S steamvr_driver -B steamvr_driver/build -A x64 -DLIGHTVR_AUTO_DEPLOY=ON
cmake --build steamvr_driver/build --config Release --parallel
ctest --test-dir steamvr_driver/build -C Release --output-on-failure
```

- Скомпилированная DLL кладётся в `steamvr_driver/driver_lightvr/bin/win64/driver_lightvr.dll`.
- При `LIGHTVR_AUTO_DEPLOY=ON` и наличии каталога `C:/Program Files (x86)/Steam/steamapps/common/SteamVR/drivers/lightvr` (можно переопределить через `-DLIGHTVR_STEAMVR_DIR=...`) пост-билд шаг автоматически копирует `driver_lightvr.dll`, `driver.vrdrivermanifest` и `resources/`.
- Повторно регистрировать путь драйвера при необходимости можно через `vrpathreg adddriver "<путь>\drivers\lightvr"`.

### Сборка Android-клиента, JUnit-тесты и установка APK

```powershell
cd LightVR_Agent
.\gradlew.bat testDebugUnitTest assembleDebug --no-daemon
adb install -r app\build\outputs\apk\debug\app-debug.apk
```

---

## Запуск, управление и отладка

### Быстрый старт

1. **По USB-модему (рекомендуется, `USB-NCM`):** подключите телефон к ПК кабелем (желательно USB 3.0) и включите на телефоне «USB-модем» (`USB Tethering`), откройте `LightVR_Agent` и запустите SteamVR.
2. **По USB через ADB (`USB-ADB`):** просто включите отладку по USB на телефоне, запустите `LightVR_Agent` и SteamVR — встроенный сторож в драйвере сам пробросит `adb forward tcp:4048 tcp:4048`. (Для ручного проброса есть `setup_usb.bat` / `setup_usb.sh`.)
3. **По Wi-Fi (`WiFi-UDP`):** убедитесь, что телефон и ПК в одной локальной сети; приложение автоматически поймает broadcast-маяк на порту `4049`. Если маршрутизатор блокирует broadcast, введите IP ПК в поле `Optional PC IP` и нажмите `Set IP`.

### Управление на телефоне

- **Тап по экрану:** показать / скрыть верхнюю строку телеметрии (`Транспорт • Кодек Разрешение • Dec/Rx fps • Mbps • RTT`) и нижнюю панель управления.
- **Клавиши громкости (`Volume Up` / `Volume Down`) или кнопка `Recenter (Vol)`:** мгновенный сброс центра взгляда (`Recenter`) без снятия шлема.
- **`Reconnect`:** принудительный перезапуск рукопожатия и запрос свежего IDR-кадра.
- **`VO :8377`:** включение JSON-зеркала IMU на порт `8377` для внешнего `LightTrackerVO`.

### Диагностика

- **Логи SteamVR:** `C:\Program Files (x86)\Steam\logs\vrserver.txt`:
  - Успешная инициализация NVENC: `NvencD3D11Encoder: Initialized 2400x1080 @ 90fps ...`
  - Телеметрия каждые 5 секунд: `VideoPipeline: 84.0 fps | enc=NVENC-D3D11 avg=3.52ms | 17.0 Mbps (2400x1080)`
  - Проверка переключения каналов: `TransportManager: Switching active transport ...`
- **Проверка туннеля ADB:** `adb forward --list` должно содержать `<serial> tcp:4048 tcp:4048`.
- **Логи Android:** `adb logcat -v time | findstr /R "LightVR- MediaCodec CCodecBufferChannel"` — проверка `c2.*.avc.decoder` и счётчиков `Render` / `Drop`.
- **Проверка зависимостей DLL:** `dumpbin /dependents steamvr_driver\driver_lightvr\bin\win64\driver_lightvr.dll` — `nvEncodeAPI64.dll` должен отображаться только в секции `delay load dependencies`.

---

## Статус модулей трекинга (`LightTracker`, `LightJoy`) и `legacy/`

- **`LightTracker/`:** Python-прототипы позиционного оптического и визуально-инерциального трекинга (`camFind.py`, `tracker_settings.json`, калибровка камеры и `LightTrackerVO/` — приём IMU JSON на UDP `:8377` и выдача позиции на SteamVR `:8888`). Оставлены без изменений до следующего этапа работ по 6DoF-трекингу.
- **`LightJoy/lightJoy.ino`:** прошивка контроллера на Arduino/ESP32 с опросом датчика IMU `LSM6DSV` по I2C (`GPIO 47/48`) и кнопки (`GPIO 9`), отправляющая данные по Wi-Fi UDP на порт `4210`. В `default.vrsettings` контроллер по умолчанию отключён (`enable_controllers: false`).
- **Камера/VO внутри `LightVR_Agent/`:** файлы `CameraManager.kt`, `VisualOdometry.kt`, `VisualOdometryFilter.kt`, `FeatureOverlayView.kt` и шпаргалка `noteAboutCamera.txt` сохранены в проекте, но в `MainActivity` сейчас не активированы.
- **`legacy/`:** архив выведенного из эксплуатации кода и черновиков ([описание архива](file:///C:/Users/iwantriker/Documents/LightVR/legacy/README.md)).
