#pragma once

#include "esphome/core/component.h"
#include "esphome/components/microphone/microphone.h"
#include "esphome/components/speaker/speaker.h"
#include "cx_audio.h"
#include <vector>
#include <atomic>
#include <cstdint>
#include <mutex>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/semphr.h>

namespace esphome::cx_i2s {

class CXI2SMicrophone : public microphone::Microphone, public Component {
 public:
  void setup() override;
  void start() override;
  void stop() override;
  void loop() override {}
  void set_cx_audio(cx_audio::CXAudio *parent) { this->parent_ = parent; }
  bool is_running() const { return this->state_ == microphone::STATE_RUNNING; }
  void set_simulate_stall(bool simulate) { this->simulate_stall_ = simulate; }
  void publish_data(const std::vector<uint8_t> &data);
  bool set_mic_gain(float mic_gain);
  /// RMS последнего опубликованного чанка (после усиления рана) — питание
  /// LED-эффектов Equalizer/Idle (обновляется темпом потока, ~10-20 мс).
  float get_vu() const { return this->vu_rms_; }
  /// Задаёт адрес коллектора аудио-диагностики и выделяет PSRAM-кольцо
  /// (~8 с живого сырого потока, без усилений — «что слышит микрофон»).
  void capture_set_server(const char *ip, uint16_t port);
  /// Выгружает записанные ~8 с WAV-файлом на коллектор (POST /fp,
  /// Content-Type: audio/wav — протокол mwwcap с gg-voice).
  bool capture_trigger();
  float get_mic_gain_value() const { return mic_gain_; }
  float mic_gain() { return this->mic_gain_; }

  // === Пре-ролл (перенос из i2s_tdm_audio, адаптация под моно 16 кГц) ===
  /// Задаётся из yaml: сколько мс аудио ДО активации отправить подписчикам
  /// при следующем старте слушателя. 0 = выключено. Кольцо живёт в PSRAM.
  void set_preroll(uint32_t preroll_ms) { this->preroll_ms_ = preroll_ms; }
  /// Фиксированный коэффициент усиления потока на время рана (1.0 = выкл).
  void set_run_gain(float run_gain) { this->run_gain_ = run_gain; }
  /// АРУ вместо фиксированного коэффициента (при true run_gain игнорируется).
  void set_run_gain_auto(bool run_gain_auto) { this->run_gain_auto_ = run_gain_auto; }
  /// Взвод пре-ролла: вызывается из on_wake_word_detected ДО
  /// voice_assistant.start. Публикация замораживается до смены потребителя.
  void arm_preroll();
  /// Идёт ли сейчас реплей пре-ролла (для гейта внешних VU-обработчиков).
  bool is_replaying_preroll() const { return this->preroll_replaying_.load(); }

 protected:
  cx_audio::CXAudio *parent_;
  float mic_gain_{24.0f};

  TaskHandle_t mic_task_handle_{nullptr};
  StaticTask_t mic_tcb_;
  StackType_t *mic_stack_{nullptr};
  SemaphoreHandle_t stop_semaphore_{nullptr};
  SemaphoreHandle_t ref_mutex_{nullptr};
  std::vector<uint8_t> mono_buffer_;
  volatile bool task_running_{false};
  int ref_count_{0};

  static void mic_task(void *arg);
  size_t read_loop();
  void flush_buffers();
  void recover_dsp_();

  static const uint32_t MIC_STALL_TIMEOUT_MS = 2000;
  static const uint32_t MIC_STALL_MAX_RECOVERIES = 3;

  volatile bool simulate_stall_{false};
  bool stall_active_{false};
  uint32_t stall_since_ms_{0};
  uint32_t stall_recoveries_{0};

  // === Пре-ролл: кольцевой буфер в PSRAM ===
  // Схема та же, что в i2s_tdm_audio (тег preroll-7): кольцо пишется всегда;
  // arm_preroll() (wake word) замораживает публикацию; смена потребителя
  // (start() при живой задаче / stop() при живом слушателе) запускает
  // consume: отмотка чтения назад на preroll_ms + префикс-тишина + реплей
  // темпом 8x + включение усиления/АРУ на время рана.
  void preroll_allocate_();
  void preroll_append_(const uint8_t *data, size_t len);
  void preroll_consume_arm_();
  void preroll_task_cycle_();
  void preroll_publish_(std::vector<uint8_t> &chunk);

  uint32_t preroll_ms_{0};
  int16_t *preroll_buf_{nullptr};
  size_t preroll_capacity_{0};       // ёмкость кольца в сэмплах (моно int16)
  size_t preroll_chunk_samples_{0};  // сэмплов в одном цикле чтения (~10 мс)
  size_t preroll_head_{0};           // физический индекс записи
  uint64_t preroll_total_{0};        // всего записано сэмплов с загрузки
  size_t preroll_read_idx_{0};       // физический индекс чтения
  uint64_t preroll_read_counter_{0}; // всего отправлено сэмплов подписчикам
  uint64_t preroll_total_at_task_start_{0};
  std::atomic<bool> preroll_armed_{false};
  std::atomic<uint32_t> preroll_armed_ms_{0};
  std::atomic<bool> preroll_replaying_{false};
  bool preroll_replay_active_{false};
  uint32_t preroll_replay_started_ms_{0};
  size_t preroll_silence_left_{0};
  std::atomic<bool> preroll_take_since_arm_{false};
  std::atomic<bool> preroll_consume_request_{false};

  // === VU для LED-кольца (Equalizer/Idle) ===
  float vu_rms_{0.0f};

  // === Запись живого потока (диагностика wake-распознавания) ===
  uint8_t *cap_buf_{nullptr};
  size_t cap_capacity_{0};
  size_t cap_wpos_{0};
  size_t cap_fill_{0};
  char cap_ip_[24]{};
  uint16_t cap_port_{0};
  std::atomic<bool> cap_uploading_{false};
  std::mutex cap_mutex_;
  void capture_feed_(const uint8_t *data, size_t n);

  // === Усиление потока во время рана (для HA-контура) ===
  float run_gain_{1.0f};
  bool run_gain_auto_{false};
  std::atomic<bool> run_gain_active_{false};
  float agc_gain_{1.0f};
  float agc_energy_{0.0f};
  size_t agc_samples_{0};
};

class CXI2SSpeaker : public speaker::Speaker, public Component {
 public:
  void setup() override;
  void start() override;
  void stop() override;
  void loop() override;
  size_t play(const uint8_t *data, size_t length) override;
  bool has_buffered_data() const override;
  void set_cx_audio(cx_audio::CXAudio *parent) { this->parent_ = parent; }

 protected:
  cx_audio::CXAudio *parent_;
  std::vector<uint8_t> partial_buffer_;

  void summarize_session_();

  // Stutter diagnostics: the I2S0 DMA ring holds ~35 ms of audio at 44.1 kHz
  // stereo, so any gap between consecutive play() calls longer than the ring
  // depth means the DAC ran dry and the playback audibly stuttered.
  // Gaps > 1 s are stream boundaries (mixer idles between announcements with
  // the DAC muted), not stutters: they start a new session instead.
  static const uint32_t STUTTER_GAP_MS = 40;
  static const uint32_t STREAM_BOUNDARY_MS = 1000;
  int64_t last_play_us_{0};
  int64_t last_underrun_log_us_{0};
  int64_t session_start_us_{0};
  size_t session_bytes_{0};
  uint32_t underruns_{0};
  uint32_t max_gap_ms_{0};
  bool session_summarized_{true};
};

}  // namespace esphome::cx_i2s
