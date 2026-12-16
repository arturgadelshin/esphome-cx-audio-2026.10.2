# esphome-cx-audio-2026.10.2

Форк [ESPHome](https://esphome.io/) **2026.10.2** с компонентами Synaptics **CX20921/CX22721**, патчами голосового ассистента и **AEC с программным референсом** (с тега `preroll-6`). Продолжение [esphome-cx-audio-2026.7.4](https://github.com/arturgadelshin/esphome-cx-audio-2026.7.4): та же база, но актуальная версия и порт пре-ролла.

## Что добавлено к стоковому ESPHome 2026.10.2

- **`esphome/components/cx_audio`** — обёртка Synaptics SDK (CX20921 DSP + CX22721 codec): предсобранные объектники `lib/sdk_objs/*.o` + `idf/cx_audio_sdk/CMakeLists.txt` (в репо с тега `preroll-4`; в `preroll-1`–`preroll-3` их не было — резались `.gitignore` стока, и сборка ec4 из git-источника падала на configure), C-glue (`va_patch.cpp`, `rb_adapter.c`) и драйвер `cx_i2s.cpp` с портом пре-ролла (тег [preroll-7](https://github.com/arturgadelshin/ES7210-TDM) репозитория ES7210-TDM): ref-counting микрофона («смена караула» потребителей), реплей пре-ролла с ограничением темпа, `run_gain`/AGC на время рана, capture-диагностика.
- **`esphome/components/cx_i2s`** — платформы microphone/speaker: опции `preroll`, `run_gain`, `run_gain_auto`.
- **`esphome/components/micro_wake_word`** — два патча к стоку: геттер `get_microphone_source()` (управление gain источника из lambda) и, с тега `preroll-3`, yield в цикле инференса раз в 250 мс непрерывной обработки (без него на классическом ESP32 инференс душит idle-задачу, task watchdog роняет плату; заодно цикл вовремя видит `stop`). Остальное — байт-в-байт сток 2026.10.2.
- **`esphome/components/i2s_audio`** — с тега `preroll-5`: пре-ролл микрофона (`preroll: 2000ms`, по умолчанию `0ms` = выключено; кольцо в PSRAM пишется всегда, взвод `id(<mic>).arm_preroll()` в `on_wake_word_detected` до старта voice_assistant; «смена караула» потребителей → сначала записанное до wake-слова, затем живой поток) для стандартного I2S-микрофона (S3-Box: ES7210 + ES8311). С тега `preroll-6`: опция микрофона `aec: <id>` подключает компенсатор эха (см. ниже), при этом задача микрофона закреплена на core 0; спикер предупреждает `Ring buffer ran dry: N ms of silence inserted` при underrun (было `ESP_LOGV`).
- **`esphome/components/aec`** — AEC с *программным* референсом: цифровая копия потока после микшера (через `speaker_tap`) → ресемплер 48/32 кГц → 16 кГц → SpeexDSP 1.2.1 MDF (вендорный, как ESP-IDF-компонент `esphome_aec_speexdsp`, `-O2`, состояние в PSRAM) → микрофон очищается сразу после чтения I2S, до пре-ролла и слушателей. Аппаратный loopback не нужен, все входы кодека остаются микрофонам. Таймлайн референса задаёт сам спикер (подтверждение «N кадров сыграно к моменту T»), поэтому кольцо спикера и DMA не попадают в моделируемую задержку. Опции и диагностика — в разделе «AEC с программным референсом».
- **`esphome/components/es7210_tdm` + `i2s_tdm_audio` + `speaker_tap`** — компоненты gg-voice (4-мик ES7210 TDM + отвод PCM): драйверы — состояние тега `preroll-7` репозитория [ES7210-TDM](https://github.com/arturgadelshin/ES7210-TDM) (порт пре-ролла/AGC; тег не влит в master того репо — там драйверы старые), `speaker_tap` — с его `master` (в теге компонента ещё нет). С тега `preroll-6` у `speaker_tap` два изменения: формат пробрасывается выходу **до** `output_speaker_->start()` (иначе источник микшера создавал кольцо по дефолту 16 кГц — см. «Исправления аудиотракта») и появились подписки `add_raw_data_callback` / `add_start_callback` / `add_stop_callback` (по ним AEC получает референс и жизненный цикл потока). Схема yaml не менялась.
- **`ec4-test-board.yaml` + `partitions.csv`** — конфиг голосового ассистента на классическом ESP32-WROVER-E (плата EC4): wake-слово, пре-ролл 2 с (аудио до wake-слова уходит в HA), LED-кольцо (Equalizer/Announce), синхронизация VAD-скипа с Home Assistant. Рабочая копия yaml ведётся в репозитории [ES7210-TDM](https://github.com/arturgadelshin/ES7210-TDM) (`master`); в корне этого репозитория — синхронизированная копия той же версии. Секреты — в `secrets.yaml` (образец: `secrets.yaml.example`).
- **Исправления стоковых компонентов аудиотракта** (`speaker_tap`, `ring_buffer`, `mixer`, `resampler`, `speaker/media_player`, `audio`, `i2s_audio`, `logger`, `wifi`) — с тега `preroll-6`; схем yaml не коснулись, перечислены в «Исправления аудиотракта». Проверено на ESP32-S3-Box на финальной сборке: два длинных TTS подряд и звук 44.1 кГц через ресемплер — без заиканий, крашей и task watchdog; wake-слово и «Stop» во время ответа (yaml-слой barge-in) подтверждены на промежуточной сборке, на финальной отдельно не повторялись.

## Сборка внешним ESPHome

`external_components` перекрывают встроенные компоненты — патчи форка применяются к любой установке ESPHome, запускать сам форк не обязательно. Один источник для обоих устройств; ec4:

```yaml
external_components:
  - source:
      type: git
      url: https://github.com/arturgadelshin/esphome-cx-audio-2026.10.2
      ref: preroll-4
    components: [cx_audio, cx_i2s, micro_wake_word, speaker_tap]
```

Для gg-voice (ES7210) — тот же источник: `components: [es7210_tdm, i2s_tdm_audio, speaker_tap]`.

S3-Box (ES7210 + ES8311, стандартный I2S) с пре-роллом и AEC:

```yaml
external_components:
  - source:
      type: git
      url: https://github.com/arturgadelshin/esphome-cx-audio-2026.10.2
      ref: preroll-6
    components: [i2s_audio, speaker_tap, aec]
```

`aec` в списке нужен, только если в yaml есть блок `aec:` — без него валидация опции микрофона `aec:` остановится с «add 'aec' to external_components». Сам AEC не принудительный: без блока `aec:` код компенсатора в прошивку не попадает вообще, а `i2s_audio`/`speaker_tap` работают как раньше. Конфиги, которые уже pins'ят `preroll-4` (ec4) или `preroll-5` (S3-Box/gg-voice), продолжают собираться как раньше; при переводе на `preroll-6` они получают исправления аудиотракта, но на ec4 и gg-voice это пока не проверялось. Новый `ref` = новая копия в кэше `/config/.esphome/external_components/<hash>/` (хэш от url+ref; по умолчанию git-источник обновляется раз в сутки, `refresh: always` — принудительно).

## AEC с программным референсом (с тега `preroll-6`)

Референс — то, что реально уходит в кодек, — снимается `speaker_tap` **после** микшера и перед физическим спикером; микрофон получает очищенный поток, поэтому плата не срабатывает на собственную речь и слышит wake-слово/«Stop» во время ответа. Минимальные добавления к конфигу:

```yaml
speaker:
  - platform: i2s_audio
    id: external_speaker
    # ...
  - platform: mixer
    id: mixing_speaker
    output_speaker: aec_ref_tap      # было: external_speaker
    source_speakers: [...]

  # Цифровой референс: всё, что микшер отдал в кодек. Формат — как у external_speaker.
  - platform: speaker_tap
    id: aec_ref_tap
    output_speaker: external_speaker
    bits_per_sample: 16
    num_channels: 1
    sample_rate: 48000

aec:
  id: aec_hub                 # id «aec» нельзя — совпадает с именем компонента
  reference_tap: aec_ref_tap
  filter_length_ms: 64

microphone:
  - platform: i2s_audio
    id: external_mic
    # ...
    aec: aec_hub              # требует sample_rate: 16000, mono, 16bit или 32bit
```

| Опция | По умолчанию | Что делает |
|---|---|---|
| `reference_tap` | — | `speaker_tap` после микшера (перед спикером) |
| `filter_length_ms` | 128 (16…512) | длина моделируемого эхотракта **после** якоря воспроизведения (кодек + акустический хвост): каждые 16 мс — ещё один блок MDF, который каждый кадр гоняется через PSRAM. 64 мс на S3-Box — `cpu` ≈ 35 % бюджета кадра, ERLE 3–14 дБ |
| `reference_delay_ms` | 0 (0…500) | сдвигает окно референса назад, чтобы не тратить отводы на чистую задержку; держать **меньше** `correlation` из диагностики, 0 всегда безопасен |
| `far_end_rms_min` | 200 | RMS референса, с которого кадр считается «спикер звучит» (только статистика ERLE/`far_end`; на подавление не влияет) |
| `correlation_ref_rms_min` / `correlation_mic_rms_min` | 200 / 15 | пороги запуска кросс-корреляции задержки эха по окну 0.5 с (только диагностика; эхо на микрофонах S3-Box — RMS 20–40) |
| `diagnostics` / `diagnostic_interval_ms` | true / 2000 | строка `AEC:` в лог (INFO); для «прод»-конфига — `diagnostics: false` |

`ERLE` — не настройка, а результат: измеренное за интервал подавление эха, в lambda доступно как `id(aec_hub).get_erle_db()`. Строка диагностики:

```
AEC: frames=… far_end=… ref_rms=… mic_rms=… ERLE=… dB | echo delay: correlation=… ms (q=…) filter=… ms | cpu=…% max=… us | ref_missed=… starved=… skipped=… passthrough=…
```

`ERLE` — измеренное подавление: в тихой комнате с громким спикером ждите 10–20 дБ; на S3-Box эхо на микрофоне всего ~10 дБ над собственным шумом, поэтому 3–14 дБ — уже почти потолок, и этого хватает (ложных срабатываний на собственную речь нет). Если при громком `ref_rms` микрофон `mic_rms` на уровне шума — микрофон спикер не слышит, и ERLE ничего не значит; `correlation` — реальная задержка эха относительно референса, главная цифра для `reference_delay_ms`; `cpu` — доля бюджета кадра 16 мс, занятая фильтром (задача микрофона prio 23: всё, что выше ~40 %, душит wake-word и `loopTask` на том же ядре — потому при AEC микрофон закреплён на core 0); `ref_missed` > 0 — референс перезаписан в FIFO, такого быть не должно; `starved` — сэмплы окна, которые спикер ещё не принял (underrun или конец потока — не ошибка); `passthrough` — кадры с нулевым референсом, фильтр не запускался.

Нужен ESP32 с PSRAM (состояние Speex живёт в PSRAM) и микрофон 16 кГц / mono / 16 или 32 bit; частота спикера любая (внутри — ресемплер 48/32 кГц → 16 кГц, прочие — линейная интерполяция). Проверено на ESP32-S3-Box (ES7210 + ES8311).

**Логгер.** Посекундная диагностика тракта (`ann reader`, `ann decoder`, `cpu:`, `mixer`, `speaker`, `resample task: … iterations`) — `DEBUG`: при `level: INFO` выпадает ещё на препроцессоре и ничего не стоит. Для любого конфига с воспроизведением аудио рекомендуется `logger: task_log_buffer_size: 4096` и `tx_buffer_size: 2048` (~5 КБ RAM): при стандартных 768/512 Б задачи с активным логом пишут в UART напрямую и блокируются там — это слышно как заикания (см. пункт про `logger` ниже).

## Исправления аудиотракта (с тега `preroll-6`)

Все найдены на S3-Box (ES7210 + ES8311, спикер 48 кГц, TTS — mp3 48 кГц, звуки — WAV 44.1 кГц через ресемплер). Схем yaml не касаются. Большая часть — в стоковых компонентах (`ring_buffer`, `mixer`, `resampler`, `speaker/media_player`, `audio`, `logger`, `wifi`), т.е. тот же код, что в официальном 2026.10.2; на ec4 и gg-voice не проверялись.

- **`speaker_tap`** — формат пробрасывается выходу до `output_speaker_->start()`. `Speaker::set_audio_stream_info` не виртуален, и раньше формат доходил до источника микшера только через первый `play()`, т.е. **после** того как тот создал кольцо: кольцо получалось по дефолту 16 кГц/mono = 3200 Б на 100 мс, а чанк ресемплера 48 кГц (50 мс) = 9600 Б не помещался в него никогда — звук через ресемплер не играл, задача ресемплера вращалась (при повышенном приоритете — task watchdog).
- **`mixer` (`SourceSpeaker::start_()`)** — страховка: кольцо пересоздаётся, если оно меньше формата потока (WARN `Source speaker ring buffer too small for the stream`).
- **`ring_buffer`** — `write_without_replacement` в частичном режиме кусок больше кольца шлёт частями (≤ capacity/4) через блокирующую отправку с общим дедлайном. IDF `xRingbufferSend` отклоняет элемент больше буфера **мгновенно**, и писатель с таймаутом (декодер: чанк 12 500 Б > входное кольцо ресемплера 8820 Б на 44.1 кГц) вращался без единой блокировки → `loopTask` не получал CPU → task watchdog (краш при первом же звуке ошибки).
- **`resampler`** — guard против вращения (`resample()` без прогресса → `vTaskDelay(10 мс)` + WARN `resample task: idle iteration`, ≤ 1/с) и INFO `resample task: stop command|finished|failed after N ms` на выходе.
- **`speaker/media_player` + `audio`** (пайплайны announce/media) — задачи чтения и декодирования prio 2 на core 1 (было 1, unpinned): на core 0 их на 5–8 мс каждого кадра вытесняла задача микрофона (prio 23), при равном приоритете с `loopTask` — клин.
- **`i2s_audio` speaker** — WARN `Ring buffer ran dry: N ms of silence inserted (K whole DMA buffers)` при underrun, не чаще 1 строки/с (было `ESP_LOGV` — на INFO невидимо).
- **`i2s_audio` microphone** — при `aec:` задача микрофона на core 0 (prio 23 на core 1 душил wake-word и `loopTask`) со стеком 8192.
- **`logger`** — бюджет 25 мс на слив очереди сообщений задач за один `loop()` (было без ограничения: пачка из 12 строк = 140+ мс в UART на 115200, и всё это время ни одна state machine не двигалась). При переполнении стандартного кольца (768 Б ≈ 5 строк) задачи пишут в UART напрямую и **блокируются** на `tx_mux`, а `loopTask`, держащий мьютекс, наследует prio 23 от задачи микрофона и вытесняет декодер — остаточные заикания были самоиндукцией диагностики.
- **`wifi`** — `Beacon timeout while connected` (WARN, с RSSI/каналом) и `Scan done while connected` (INFO) в логе: скан уводит радио с канала AP, все кадры в это время теряются.

## Контекст

- база — [esphome/esphome](https://github.com/esphome/esphome), тег `2026.10.2` (коммит `9a78022`);
- история порта пре-ролла и настройки АРУ — `PREROLL.md` в [ES7210-TDM](https://github.com/arturgadelshin/ES7210-TDM) и рабочий отчёт проекта «Ускорение ответа»;
- тег `preroll-1` — состояние, проверенное на ec4 (9/9 ранов с полным TTS-ответом, 0 крашей, 0 api-столлов); `preroll-2` — то же + компоненты ES7210-TDM: один источник для ec4 и gg-voice; `preroll-3` — + yield в цикле инференса `micro_wake_word`; `preroll-4` — + объектники SDK `cx_audio` (с этого тега сборка ec4 из git-источника действительно собирается); `preroll-5` — + пре-ролл микрофона в `i2s_audio` (стандартный I2S, S3-Box); `preroll-6` — + компонент `aec` и опция микрофона `aec:`, подписки и проброс формата в `speaker_tap`, исправления аудиотракта (проверено на S3-Box, 15 коммитов поверх `preroll-5`).

---

# ESPHome [![Discord Chat](https://img.shields.io/discord/429907082951524364.svg)](https://discord.gg/KhAMKrd) [![GitHub release](https://img.shields.io/github/release/esphome/esphome.svg)](https://GitHub.com/esphome/esphome/releases/) [![CodSpeed](https://img.shields.io/endpoint?url=https://codspeed.io/badge.json)](https://codspeed.io/esphome/esphome)

<a href="https://esphome.io/">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="https://media.esphome.io/logo/logo-text-on-dark.svg">
    <img src="https://media.esphome.io/logo/logo-text-on-light.svg" alt="ESPHome Logo">
  </picture>
</a>

---

[Documentation](https://esphome.io) -- [Issues](https://github.com/esphome/esphome/issues) -- [Feature requests](https://github.com/orgs/esphome/discussions)

---

[![ESPHome - A project from the Open Home Foundation](https://www.openhomefoundation.org/badges/esphome.png)](https://www.openhomefoundation.org/)
