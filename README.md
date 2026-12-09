# esphome-cx-audio-2026.10.2

Форк [ESPHome](https://esphome.io/) **2026.10.2** с компонентами Synaptics **CX20921/CX22721** и патчами голосового ассистента. Продолжение [esphome-cx-audio-2026.7.4](https://github.com/arturgadelshin/esphome-cx-audio-2026.7.4): та же база, но актуальная версия и порт пре-ролла.

## Что добавлено к стоковому ESPHome 2026.10.2

- **`esphome/components/cx_audio`** — обёртка Synaptics SDK (CX20921 DSP + CX22721 codec): бинарники `lib/`, C-glue (`va_patch.cpp`, `rb_adapter.c`) и драйвер `cx_i2s.cpp` с портом пре-ролла (тег [preroll-7](https://github.com/arturgadelshin/ES7210-TDM) репозитория ES7210-TDM): ref-counting микрофона («смена караула» потребителей), реплей пре-ролла с ограничением темпа, `run_gain`/AGC на время рана, capture-диагностика.
- **`esphome/components/cx_i2s`** — платформы microphone/speaker: опции `preroll`, `run_gain`, `run_gain_auto`.
- **`esphome/components/micro_wake_word`** — единственный патч к стоку: геттер `get_microphone_source()` (управление gain источника из lambda). Остальное — байт-в-байт сток 2026.10.2.
- **`esphome/components/es7210_tdm` + `i2s_tdm_audio` + `speaker_tap`** — компоненты gg-voice (4-мик ES7210 TDM + отвод PCM): драйверы — состояние тега `preroll-7` репозитория [ES7210-TDM](https://github.com/arturgadelshin/ES7210-TDM) (порт пре-ролла/AGC; тег не влит в master того репо — там драйверы старые), `speaker_tap` — с его `master` (в теге компонента ещё нет).
- **`ec4-test-board.yaml` + `partitions.csv`** — рабочий конфиг голосового ассистента на классическом ESP32-WROVER-E (плата EC4): wake-слово, пре-ролл 2 с (аудио до wake-слова уходит в HA), LED-кольцо (Equalizer/Announce), синхронизация VAD-скипа с Home Assistant. Секреты — в `secrets.yaml` (образец: `secrets.yaml.example`).

## Сборка внешним ESPHome

`external_components` перекрывают встроенные компоненты — патчи форка применяются к любой установке ESPHome, запускать сам форк не обязательно. Один источник для обоих устройств; ec4:

```yaml
external_components:
  - source:
      type: git
      url: https://github.com/arturgadelshin/esphome-cx-audio-2026.10.2
      ref: preroll-2
    components: [cx_audio, cx_i2s, micro_wake_word, speaker_tap]
```

Для gg-voice (ES7210) — тот же источник: `components: [es7210_tdm, i2s_tdm_audio, speaker_tap]`.

## Контекст

- база — [esphome/esphome](https://github.com/esphome/esphome), тег `2026.10.2` (коммит `9a78022`);
- история порта пре-ролла и настройки АРУ — `PREROLL.md` в [ES7210-TDM](https://github.com/arturgadelshin/ES7210-TDM) и рабочий отчёт проекта «Ускорение ответа»;
- тег `preroll-1` — состояние, проверенное на ec4 (9/9 ранов с полным TTS-ответом, 0 крашей, 0 api-столлов); `preroll-2` — то же + компоненты ES7210-TDM: один источник для ec4 и gg-voice.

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
