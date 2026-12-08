#include "cx_i2s.h"
#include "cx_audio.h"
#include "esphome/core/log.h"
#include "esphome/core/helpers.h"
#include "esphome/core/hal.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <driver/i2s.h>
#include <driver/gpio.h>
#include <esp_heap_caps.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <freertos/task.h>
#include <esp_task_wdt.h>
#include <esp_timer.h>
#include <esp_system.h>
#include <lwip/sockets.h>
#include <cerrno>
#include <cstring>

extern "C" {
#include <va_dsp.h>
#include <cnx20921_init.h>
int cx20921SetMicGain(int gain_db);
}

namespace esphome::cx_i2s {

static const char *const TAG = "cx_i2s";

// === Пре-ролл (перенос из i2s_tdm_audio, тег preroll-7; моно 16 кГц) ===
static const uint32_t MIC_SAMPLE_RATE = 16000;
// Темп "догона": сколько чанков пре-ролла (по 50 мс) отправлять за один
// цикл задачи, пока позади живого звука. На S3 (gg-voice) 8 чанков (~5-8х)
// уходят без потерь; классическому ESP32 столько не вытянуть: исходящее
// кольцо voice_assistant всего 512 мс, главный цикл/TCP не дренируют —
// срезы теряются МОЛЧА (wake-слово в записях HA звучало обрывочно, живой
// поток при 1х — чистый). 2 чанка ≈ 3х: буфер+реплей ~2.5 с уходят
// за ~0.9 с, кольцо не переполняется.
static const size_t PREROLL_MAX_CHUNKS_PER_CYCLE = 2;
// Если после взведения (wake word) новый слушатель не пришёл за это время —
// реплей отменяется (backlog скипается, публикация размораживается). На ec4
// больше, чем на gg-voice: между детектом и стартом voice_assistant играется
// wake-звук (~1 с) + wait + delay 300 мс.
static const uint32_t PREROLL_ARM_EXPIRE_MS = 5000;
// Тишина, отправляемая ПЕРЕД реплеем: тракт HA (SPEEX AGC + VAD) рассчитан на
// поток, начинающийся с тишины.
static const uint32_t PREROLL_SILENCE_PREFIX_MS = 500;
// АРУ: целевой RMS усиленного сигнала (из 32768), окно 256 мс, предел x20,
// мягкий лимит сэмпла ±24000. Те же значения, что проверены на gg-voice.
static const float PREROLL_AGC_TARGET_RMS = 600.0f;
static const size_t PREROLL_AGC_WINDOW_SAMPLES = 4096;
static const float PREROLL_AGC_MAX_GAIN = 20.0f;
static const int32_t PREROLL_AGC_SAMPLE_LIMIT = 24000;

extern "C" void esphome_set_dsp_fw_mode(int mode);

// The SDK calls these back through stored pointers with no NULL check (three
// sites in va_dsp_thread). All of those branches are currently unreachable, but
// va_dsp.h requires callbacks, so keep stubs instead of passing nullptr.
extern "C" {
// 0 means "activation declined": on a non-zero answer the SDK calls
// cnx20921_start_speech and begins its own capture, racing mic_task, which
// reads I2S directly. The audio path has to stay with the fork.
static int cx_dsp_recognize_stub(int ww_length, enum initiator init_type) {
  (void) ww_length;
  (void) init_type;
  return 0;
}
static int cx_dsp_record_stub(void *data, int len) {
  (void) data;
  (void) len;
  return 0;
}
static void cx_dsp_mute_notify_stub(bool mute) { (void) mute; }
}

void CXI2SMicrophone::setup() {
  ESP_LOGI(TAG, "Setting up CX I2S Microphone...");

  bool use_fw = this->parent_->is_use_firmware();
  int fw_mode = use_fw ? 1 : 0;
  ESP_LOGI(TAG, "DSP Init Config: use_firmware=%s, mode=%d", use_fw ? "YES" : "NO", fw_mode);

  esphome_set_dsp_fw_mode(fw_mode);

  this->recover_dsp_();

  this->stop_semaphore_ = xSemaphoreCreateBinary();
  this->ref_mutex_ = xSemaphoreCreateMutex();

  this->preroll_allocate_();
}

void CXI2SMicrophone::recover_dsp_() {
  ESP_LOGI(TAG, "Performing hardware reset on GPIO21...");
  gpio_num_t reset_pin = GPIO_NUM_21;
  gpio_config_t io_conf = {.pin_bit_mask = (1ULL << reset_pin),
                           .mode = GPIO_MODE_OUTPUT,
                           .pull_up_en = GPIO_PULLUP_DISABLE,
                           .pull_down_en = GPIO_PULLDOWN_DISABLE,
                           .intr_type = GPIO_INTR_DISABLE};
  gpio_config(&io_conf);
  gpio_set_level(reset_pin, 0);
  vTaskDelay(pdMS_TO_TICKS(100));
  gpio_set_level(reset_pin, 1);
  vTaskDelay(pdMS_TO_TICKS(500));

  ESP_LOGI(TAG, "Calling va_dsp_init...");
  va_dsp_init(cx_dsp_recognize_stub, cx_dsp_record_stub, cx_dsp_mute_notify_stub);
  ESP_LOGI(TAG, "va_dsp_init returned");

  if (this->mic_gain_ != 0.0f) {
    cx20921SetMicGain((int) this->mic_gain_);
  }
}

void CXI2SMicrophone::start() {
  xSemaphoreTake(this->ref_mutex_, portMAX_DELAY);
  this->ref_count_++;
  if (this->task_running_) {
    // Пре-ролл, ОСНОВНОЙ путь ec4: новый слушатель (voice_assistant)
    // подключился при живой задаче. На ec4 micro_wake_word не останавливается
    // после детекта (stop_after_detection: false) и держит микрофон, поэтому
    // именно этот start() — «смена караула»: помечаем нового слушателя и
    // сразу просим consume — драйвер сначала отправит аудио, записанное ДО
    // wake-слова (реплей), затем живой поток. Повторный wake-детект от
    // реплея у живого mww гасится yaml-гвардом «busy» (is_running/announcing).
    if (this->preroll_armed_.load()) {
      this->preroll_take_since_arm_.store(true);
      this->preroll_consume_request_.store(true);
    }
    ESP_LOGI(TAG, "Microphone task already running (ref_count=%d)", this->ref_count_);
    xSemaphoreGive(this->ref_mutex_);
    return;
  }

  // Fork parity: the reference firmware ran the mic task with an internal RAM
  // stack (xTaskCreatePinnedToCore allocates internally) pinned to core 1.
  // PSRAM task stacks on classic ESP32 were ruled out as the source of memory
  // corruption during concurrent announcement playback, so keep the stack in
  // internal RAM (32 KB; we have ~117 KB free after shrinking the I2S DMA
  // ring to 6x256).
  const uint32_t mic_stack_depth = 8192;  // words == 32 KB
  if (this->mic_stack_ == nullptr) {
    this->mic_stack_ =
        (StackType_t *) heap_caps_malloc(mic_stack_depth * sizeof(StackType_t),
                                         MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
  }
  if (this->mic_stack_ == nullptr) {
    ESP_LOGE(TAG, "Failed to allocate PSRAM stack for microphone task!");
    this->state_ = microphone::STATE_STOPPED;
    xSemaphoreGive(this->ref_mutex_);
    return;
  }

  // Drain any stale exit token left by a previous (timed-out) stop so the
  // next stop() doesn't return immediately.
  xSemaphoreTake(this->stop_semaphore_, 0);

  this->task_running_ = true;
  this->state_ = microphone::STATE_RUNNING;
  this->stall_active_ = false;
  this->stall_since_ms_ = 0;
  this->stall_recoveries_ = 0;

  this->mic_task_handle_ = xTaskCreateStaticPinnedToCore(mic_task, "cx_mic_task", mic_stack_depth, this, 5,
                                                         this->mic_stack_, &this->mic_tcb_, 1);

  if (this->mic_task_handle_ == nullptr) {
    ESP_LOGE(TAG, "Failed to create microphone task!");
    this->state_ = microphone::STATE_STOPPED;
    this->task_running_ = false;
    xSemaphoreGive(this->ref_mutex_);
    return;
  }

  ESP_LOGI(TAG, "Microphone task started on core 1");
  xSemaphoreGive(this->ref_mutex_);
}

void CXI2SMicrophone::stop() {
  // The whole stop sequence runs under the ref mutex: start()/stop() can be
  // called from different tasks (main loop vs. the mww inference task), and
  // only the mutex guarantees the static TCB/stack is never reused while the
  // old task still exists.
  xSemaphoreTake(this->ref_mutex_, portMAX_DELAY);
  if (this->ref_count_ > 0) {
    this->ref_count_--;
  }
  // Конец рана (взвода нет, реплей доставлен): отключаем усиление потока —
  // дальше микрофон снова слушает micro_wake_word, которому нужен сырой
  // уровень. НО: пока реплей не доставлен, гейн не трогаем — между consume
  // и первой публикацией может случиться лишний stop/start.
  if (!this->preroll_armed_.load() && !this->preroll_replay_active_ &&
      this->run_gain_active_.exchange(false)) {
    ESP_LOGD(TAG, "Run gain off (listener stopped)");
  }
  // Пре-ролл, порядок-независимая ветка (preroll-7): слушатель ушёл при
  // взводе, но микрофон держат другие (ref_count_ > 0) — это тоже «смена
  // караула», consume погасит взвод и включит реплей оставшемуся слушателю.
  // Ушедший источник уже выключил свой колбэк (MicrophoneSource::stop()
  // ставит enabled_=false до вызова stop()), wake-слово дважды не увидит.
  if (this->preroll_armed_.load()) {
    const bool take_since_arm = this->preroll_take_since_arm_.exchange(false);
    if (take_since_arm || this->ref_count_ > 0) {
      if (!take_since_arm) {
        ESP_LOGD(TAG, "Pre-roll: consumer swap without a fresh start (listener left)");
      }
      this->preroll_consume_request_.store(true);
    }
  }
  if (this->ref_count_ > 0) {
    ESP_LOGI(TAG, "Microphone still in use (ref_count=%d), not stopping", this->ref_count_);
    xSemaphoreGive(this->ref_mutex_);
    return;
  }

  if (!this->task_running_) {
    this->state_ = microphone::STATE_STOPPED;
    xSemaphoreGive(this->ref_mutex_);
    return;
  }

  ESP_LOGI(TAG, "Stopping microphone task...");

  this->task_running_ = false;

  if (this->stop_semaphore_ != nullptr) {
    if (xSemaphoreTake(this->stop_semaphore_, pdMS_TO_TICKS(200)) != pdTRUE) {
      ESP_LOGW(TAG, "Timeout waiting for task to stop");
    }
  }

  if (this->mic_task_handle_ != nullptr) {
    // Delete the task from this side. Unlike self-deletion (which defers TCB
    // cleanup to the idle task), deleting another task is synchronous: the
    // TCB is removed from all scheduler lists before vTaskDelete returns, so
    // the static TCB/stack can be reused safely by the next start().
    vTaskDelete(this->mic_task_handle_);
    this->mic_task_handle_ = nullptr;
  }

  this->state_ = microphone::STATE_STOPPED;
  ESP_LOGI(TAG, "Microphone stopped");
  xSemaphoreGive(this->ref_mutex_);
}

void CXI2SMicrophone::flush_buffers() {
  ESP_LOGD(TAG, "Flushing I2S DMA buffers...");

  i2s_zero_dma_buffer(I2S_NUM_1);

  uint8_t discard[640];
  size_t bytes_read;

  for (int i = 0; i < 10; i++) {
    i2s_read(I2S_NUM_1, discard, sizeof(discard), &bytes_read, pdMS_TO_TICKS(10));
  }

  ESP_LOGD(TAG, "Buffer flush complete");
}

void CXI2SMicrophone::mic_task(void *arg) {
  CXI2SMicrophone *self = static_cast<CXI2SMicrophone *>(arg);
  // Flush buffers здесь, а не в start()
  self->flush_buffers();

  ESP_LOGI(TAG, "Mic task running on core %d", xPortGetCoreID());

  // Преф-ролл: фиксируем счётчик кольца — отмотка при consume не должна
  // уходить в данные, записанные до старта задачи (хвосты прошлых ранов,
  // если задача стояла). Новый цикл wake-детекта начинается без усиления:
  // его включит только consume при взведённом пре-ролле. Если реплей в пути
  // (рестарт задачи СЕРЕДИНА рана) — гейн не трогаем.
  ESP_LOGD(TAG, "Mic task started (armed=%d replay=%d gain=%d)",
           self->preroll_armed_.load() ? 1 : 0, self->preroll_replay_active_ ? 1 : 0,
           self->run_gain_active_.load() ? 1 : 0);
  if (!self->preroll_armed_.load() && !self->preroll_replay_active_ && self->preroll_silence_left_ == 0) {
    self->run_gain_active_.store(false);
  }
  self->preroll_total_at_task_start_ = self->preroll_total_;

  // Взведённый пре-ролл (wake word), путь ПЕРЕЗАПУСКА задачи (как в
  // i2s_tdm_audio preroll-7): потребители разошлись по времени — микрофон
  // успел полностью остановиться (ref_count дошёл до нуля) до старта нового
  // слушателя. Старт задачи — сам по себе «смена караула»: отматываем чтение
  // назад ДО первой публикации. Не взведено — no-op.
  self->preroll_consume_arm_();

  while (self->task_running_) {
    self->read_loop();
    vTaskDelay(pdMS_TO_TICKS(1));
  }

  ESP_LOGI(TAG, "Mic task exiting");

  if (self->stop_semaphore_ != nullptr) {
    xSemaphoreGive(self->stop_semaphore_);
  }

  // Park until stop() deletes this task. Self-deletion (vTaskDelete(nullptr))
  // defers TCB cleanup to the idle task; a quick restart could then reuse
  // this static TCB/stack before the cleanup happens and corrupt the
  // scheduler. Parking here lets stop() delete the task synchronously.
  vTaskSuspend(nullptr);
}

size_t CXI2SMicrophone::read_loop() {
  uint8_t stereo_buffer[640];
  size_t bytes_read = 0;
  esp_err_t err = ESP_OK;

  if (!this->simulate_stall_) {
    err = i2s_read(I2S_NUM_1, stereo_buffer, sizeof(stereo_buffer), &bytes_read, pdMS_TO_TICKS(10));
  }

  if (err != ESP_OK || bytes_read == 0) {
    const uint32_t now_ms = millis();
    if (!this->stall_active_) {
      this->stall_active_ = true;
      this->stall_since_ms_ = now_ms;
      return 0;
    }
    if (now_ms - this->stall_since_ms_ >= MIC_STALL_TIMEOUT_MS) {
      this->stall_recoveries_++;
      if (this->stall_recoveries_ > MIC_STALL_MAX_RECOVERIES) {
        ESP_LOGE(TAG, "Mic stalled for %u ms after %u recovery attempts, rebooting",
                 (unsigned) (now_ms - this->stall_since_ms_), (unsigned) MIC_STALL_MAX_RECOVERIES);
        vTaskDelay(pdMS_TO_TICKS(250));
        esp_restart();
      }
      ESP_LOGE(TAG, "Mic data stalled for %u ms (err=%d), recovering DSP %u/%u",
               (unsigned) (now_ms - this->stall_since_ms_), (int) err,
               (unsigned) this->stall_recoveries_, (unsigned) MIC_STALL_MAX_RECOVERIES);
      this->stall_since_ms_ = now_ms;
      this->recover_dsp_();
      this->flush_buffers();
    }
    return 0;
  }

  this->stall_active_ = false;
  this->stall_since_ms_ = 0;
  this->stall_recoveries_ = 0;

  size_t samples = bytes_read / 4;
  // Reuse the member buffer across calls: allocating a fresh vector every
  // ~10 ms fragments the internal heap.
  this->mono_buffer_.clear();
  this->mono_buffer_.resize(samples * 2);

  for (size_t i = 0; i < samples; i++) {
    this->mono_buffer_[i * 2] = stereo_buffer[i * 4 + 0];
    this->mono_buffer_[i * 2 + 1] = stereo_buffer[i * 4 + 1];
  }

  if (!this->mono_buffer_.empty()) {
    if (this->preroll_buf_ != nullptr) {
      // Кольцо пре-ролла пишется всегда; публикация идёт через
      // пре-ролл-механику: заморозка при взводе (чтобы живой хвост
      // wake-слова не дублировался в начале реплея), реплей + backlog +
      // live с усилением/АРУ после consume.
      // Кольцо аудио-диагностики кормим СЫРЫМ чанком (до усилений):
      // реплеи туда не попадают, только живой поток.
      this->capture_feed_(this->mono_buffer_.data(), this->mono_buffer_.size());
      this->preroll_append_(this->mono_buffer_.data(), this->mono_buffer_.size());
      this->preroll_task_cycle_();
      this->preroll_publish_(this->mono_buffer_);
    } else {
      this->capture_feed_(this->mono_buffer_.data(), this->mono_buffer_.size());
      // VU для LED-кольца (путь без пре-ролла)
      float vu_sum_sq = 0.0f;
      const size_t vu_samples = this->mono_buffer_.size() / 2;
      for (size_t i = 0; i < vu_samples; i++) {
        int16_t s;
        memcpy(&s, &this->mono_buffer_[i * 2], 2);
        vu_sum_sq += (float) s * (float) s;
      }
      this->vu_rms_ = (vu_samples > 0) ? sqrtf(vu_sum_sq / (float) vu_samples) : 0.0f;
      this->data_callbacks_.call(this->mono_buffer_);
    }
  }
  return this->mono_buffer_.size();
}

// === Пре-ролл: кольцевой буфер + реплей + усиление/АРУ ===
// Механика перенесена из i2s_tdm_audio (тег preroll-7) и адаптирована под
// моно 16 кГц: кольцо в PSRAM пишется всегда; arm_preroll() (wake word)
// замораживает публикацию; consume (старт нового слушателя при живой задаче
// или уход слушателя при взводе) отматывает чтение назад на preroll_ms,
// шлёт префикс-тишину, реплей темпом 8x и включает усиление на время рана.

void CXI2SMicrophone::preroll_allocate_() {
  if (this->preroll_ms_ == 0)
    return;

  // Ёмкость = пре-ролл + запас: пока позиция чтения догоняет запись (реплей),
  // в кольце параллельно накапливается живой звук. Запас = половина
  // пре-ролла, но не меньше 500 мс.
  const uint32_t margin_ms = std::max(this->preroll_ms_ / 2, (uint32_t) 500);
  const uint32_t capacity_ms = this->preroll_ms_ + margin_ms;
  this->preroll_capacity_ = (size_t) capacity_ms * MIC_SAMPLE_RATE / 1000;
  this->preroll_chunk_samples_ = (size_t) 10 * MIC_SAMPLE_RATE / 1000;
  const size_t bytes = this->preroll_capacity_ * sizeof(int16_t);

  this->preroll_buf_ = (int16_t *) heap_caps_malloc(bytes, MALLOC_CAP_SPIRAM);
  if (this->preroll_buf_ == nullptr) {
    ESP_LOGW(TAG, "Pre-roll: PSRAM alloc of %u bytes failed, pre-roll disabled", (unsigned) bytes);
    this->preroll_ms_ = 0;
    this->preroll_capacity_ = 0;
    return;
  }
  ESP_LOGI(TAG, "Pre-roll buffer: %u ms (%u samples, %u KB in PSRAM), replay pace %u chunks/cycle",
           (unsigned) capacity_ms, (unsigned) this->preroll_capacity_, (unsigned) (bytes / 1024),
           (unsigned) PREROLL_MAX_CHUNKS_PER_CYCLE);
}

void CXI2SMicrophone::arm_preroll() {
  if (this->preroll_buf_ == nullptr)
    return;
  this->preroll_take_since_arm_.store(false);
  this->preroll_consume_request_.store(false);
  this->preroll_armed_ms_.store(millis());
  this->preroll_armed_.store(true);
  ESP_LOGD(TAG, "Pre-roll armed");
}

void CXI2SMicrophone::preroll_append_(const uint8_t *data, size_t len) {
  if (this->preroll_buf_ == nullptr)
    return;
  const size_t samples = len / 2;
  for (size_t i = 0; i < samples; i++) {
    int16_t s;
    memcpy(&s, &data[i * 2], 2);
    this->preroll_buf_[this->preroll_head_] = s;
    this->preroll_head_ = (this->preroll_head_ + 1) % this->preroll_capacity_;
    this->preroll_total_++;
  }
}

void CXI2SMicrophone::preroll_consume_arm_() {
  if (this->preroll_buf_ == nullptr)
    return;
  if (!this->preroll_armed_.exchange(false))
    return;

  this->preroll_take_since_arm_.store(false);

  const uint32_t armed_ms = this->preroll_armed_ms_.load();
  const uint32_t age = millis() - armed_ms;
  if (age > PREROLL_ARM_EXPIRE_MS) {
    ESP_LOGW(TAG, "Pre-roll armed but the consumer change happened %u ms later, replay skipped", (unsigned) age);
    // Публикация была заморожена с момента взвода — пропускаем накопленный
    // backlog, чтобы «задержанный» звук не вылился пачкой после разморозки.
    this->preroll_read_idx_ = this->preroll_head_;
    this->preroll_read_counter_ = this->preroll_total_;
    return;
  }

  const size_t preroll_samples = (size_t) this->preroll_ms_ * MIC_SAMPLE_RATE / 1000;
  const uint64_t total_now = this->preroll_total_;
  const size_t valid = (size_t) std::min<uint64_t>(total_now, this->preroll_capacity_);
  // Кламп на сэмплы, записанные с последнего старта задачи: если задача
  // стояла, в кольце за позицией записи лежат хвосты прошлых ранов.
  const uint64_t recorded_since_task_start = total_now - this->preroll_total_at_task_start_;
  const size_t avail = (size_t) std::min<uint64_t>(valid, recorded_since_task_start);
  const size_t want = std::min(avail, preroll_samples);
  if (want == 0)
    return;

  this->preroll_read_idx_ = (this->preroll_head_ + this->preroll_capacity_ - want) % this->preroll_capacity_;
  this->preroll_read_counter_ = total_now - want;
  this->preroll_silence_left_ = (size_t) PREROLL_SILENCE_PREFIX_MS * MIC_SAMPLE_RATE / 1000;
  this->preroll_replay_active_ = true;
  this->preroll_replay_started_ms_ = millis();
  // Усиление потока для HA-контура (VAD/STT): включено ровно на ран — с
  // реплея до конца рана. Выключается концом рана (stop без взвода) или
  // рестартом задачи в новом цикле wake-детекта.
  if (this->run_gain_auto_ || this->run_gain_ > 1.0f) {
    this->run_gain_active_.store(true);
    if (this->run_gain_auto_) {
      // АРУ: стартовый коэффициент — по RMS реплейных сэмплов (кольцо),
      // дальше подстраивается по live-потоку в preroll_publish_.
      float energy = 0.0f;
      for (size_t i = 0; i < want; i++) {
        int16_t s;
        memcpy(&s, &this->preroll_buf_[(this->preroll_read_idx_ + i) % this->preroll_capacity_], 2);
        energy += (float) s * (float) s;
      }
      const float rms = sqrtf(energy / (float) want);
      float gain = (rms > 1.0f) ? (PREROLL_AGC_TARGET_RMS / rms) : PREROLL_AGC_MAX_GAIN;
      if (gain < 1.0f)
        gain = 1.0f;
      if (gain > PREROLL_AGC_MAX_GAIN)
        gain = PREROLL_AGC_MAX_GAIN;
      this->agc_gain_ = gain;
      this->agc_energy_ = 0.0f;
      this->agc_samples_ = 0;
    } else {
      this->agc_gain_ = this->run_gain_;
    }
    ESP_LOGI(TAG, "Pre-roll: run gain on (%s, x%.1f)", this->run_gain_auto_ ? "auto" : "fixed", this->agc_gain_);
  }
  ESP_LOGI(TAG, "Pre-roll: replaying %u ms of audio recorded before the wake word",
           (unsigned) (want * 1000 / MIC_SAMPLE_RATE));
}

void CXI2SMicrophone::preroll_task_cycle_() {
  if (!this->preroll_armed_.load())
    return;
  if (this->preroll_consume_request_.exchange(false)) {
    this->preroll_consume_arm_();
    return;
  }
  if ((uint32_t) (millis() - this->preroll_armed_ms_.load()) > PREROLL_ARM_EXPIRE_MS) {
    this->preroll_armed_.store(false);
    this->preroll_take_since_arm_.store(false);
    if (this->run_gain_active_.exchange(false)) {
      ESP_LOGD(TAG, "Run gain off (arm expired)");
    }
    // Публикация была заморожена с момента взвода: пропускаем накопленный
    // backlog и продолжаем живым потоком.
    this->preroll_read_idx_ = this->preroll_head_;
    this->preroll_read_counter_ = this->preroll_total_;
    ESP_LOGD(TAG, "Pre-roll arm expired without a consumer change");
  }
}

void CXI2SMicrophone::preroll_publish_(std::vector<uint8_t> &chunk) {
  // Публикация из кольца: сначала реплей пре-ролла, затем накопленный живой
  // звук, затем — обычный режим (по одному свежему чанку за цикл). Чанки —
  // моно int16, формат идентичен живому потоку.
  //
  // Пока взвод не потреблён (между wake-детектом и сменой потребителя)
  // публикация ЗАМОРОЖЕНА: живой хвост wake-слова не должен уходить в HA до
  // отмотки — иначе он дублируется в начале реплея, а его громкий первый
  // чанк «встревожит» SPEEX AGC в HA.
  if (this->preroll_armed_.load() && !this->preroll_replay_active_) {
    // Поток заморожен: VU = 0, кольцо «остывает» к минимуму (это окно
    // между wake-детектом и стартом VA, когда играет wake-звук).
    this->vu_rms_ = 0.0f;
    return;
  }

  size_t published_chunks = 0;

  // Префикс-тишина перед реплеем: HA-тракт (SPEEX AGC + silero VAD) настроен
  // на поток, начинающийся с тишины.
  if (this->preroll_replay_active_ && (this->preroll_silence_left_ > 0)) {
    this->vu_rms_ = 0.0f;  // префикс-тишина перед реплеем
    while ((published_chunks < PREROLL_MAX_CHUNKS_PER_CYCLE) && (this->preroll_silence_left_ > 0)) {
      const size_t k = std::min(this->preroll_chunk_samples_, this->preroll_silence_left_);
      chunk.resize(k * 2);
      memset(chunk.data(), 0, k * 2);
      this->data_callbacks_.call(chunk);
      this->preroll_silence_left_ -= k;
      published_chunks++;
    }
    if (this->preroll_silence_left_ > 0) {
      // Тишину ещё не дослали — реплей начнётся в следующем цикле
      this->preroll_replaying_.store(true);
      return;
    }
  }

  while (published_chunks < PREROLL_MAX_CHUNKS_PER_CYCLE) {
    const size_t backlog = (size_t) (this->preroll_total_ - this->preroll_read_counter_);
    if (backlog == 0)
      break;
    const size_t k = std::min(this->preroll_chunk_samples_, backlog);
    // Если после этого чанка ещё остался запас — это реплей, а не свежий звук
    this->preroll_replaying_.store(backlog > k);
    chunk.resize(k * 2);
    // Усиление для HA-контура (включено ровно на время рана).
    const bool amplify =
        this->run_gain_active_.load() && (this->run_gain_auto_ || this->run_gain_ > 1.0f);
    // Реплей усиляем, live-чанки ещё и измеряем (для подстройки АРУ).
    const bool live_chunk = !this->preroll_replaying_.load();
    const float gain = this->agc_gain_;
    float vu_sum_sq = 0.0f;
    for (size_t i = 0; i < k; i++) {
      int16_t s;
      memcpy(&s, &this->preroll_buf_[(this->preroll_read_idx_ + i) % this->preroll_capacity_], 2);
      if (amplify) {
        const int32_t v = (int32_t) lroundf((float) s * gain);
        s = (int16_t) std::min(std::max(v, -PREROLL_AGC_SAMPLE_LIMIT), PREROLL_AGC_SAMPLE_LIMIT);
      }
      memcpy(&chunk[i * 2], &s, 2);
      vu_sum_sq += (float) s * (float) s;
      if (amplify && live_chunk) {
        this->agc_energy_ += (float) s * (float) s;
      }
    }
    // VU для LED-кольца: RMS опубликованного чанка (после усиления)
    this->vu_rms_ = sqrtf(vu_sum_sq / (float) k);
    if (amplify && live_chunk) {
      this->agc_samples_ += k;
      if (this->agc_samples_ >= PREROLL_AGC_WINDOW_SAMPLES) {  // 256 мс live
        const float rms = sqrtf(this->agc_energy_ / (float) this->agc_samples_);
        // Симметричная зона вокруг цели 600: рост до 0.7x цели, спад от 1.4x.
        if (rms > 20.0f && rms < PREROLL_AGC_TARGET_RMS * 0.7f) {
          const float ng = std::min(this->agc_gain_ * 1.4f, PREROLL_AGC_MAX_GAIN);
          ESP_LOGI(TAG, "AGC window: rms=%.0f gain %.2f -> %.2f (up)", rms, this->agc_gain_, ng);
          this->agc_gain_ = ng;
        } else if (rms > PREROLL_AGC_TARGET_RMS * 1.4f) {
          const float ng = std::max(this->agc_gain_ / 1.4f, 1.0f);
          ESP_LOGI(TAG, "AGC window: rms=%.0f gain %.2f -> %.2f (down)", rms, this->agc_gain_, ng);
          this->agc_gain_ = ng;
        }
        this->agc_energy_ = 0.0f;
        this->agc_samples_ = 0;
      }
    }
    this->data_callbacks_.call(chunk);
    this->preroll_read_idx_ = (this->preroll_read_idx_ + k) % this->preroll_capacity_;
    this->preroll_read_counter_ += k;
    published_chunks++;

    if (this->preroll_replay_active_ && (this->preroll_read_counter_ == this->preroll_total_)) {
      this->preroll_replay_active_ = false;
      ESP_LOGI(TAG, "Pre-roll replay sent in %u ms (%u chunks), live audio resumed",
               (unsigned) (millis() - this->preroll_replay_started_ms_), (unsigned) published_chunks);
    }
  }
  this->preroll_replaying_.store(false);
}

bool CXI2SMicrophone::set_mic_gain(float mic_gain) {
  this->mic_gain_ = clamp<float>(mic_gain, -50.0f, 50.0f);
  if (this->state_ == microphone::STATE_RUNNING) {
    cx20921SetMicGain((int) this->mic_gain_);
  }
  return true;
}

void CXI2SMicrophone::publish_data(const std::vector<uint8_t> &data) { this->data_callbacks_.call(data); }

// ===== Запись живого потока: диагностика wake-распознавания =====
// Последние ~8 с сырого моно-потока (до усилений) копятся в PSRAM-кольце;
// capture_trigger() собирает из него WAV и отправляет на коллектор
// (POST /fp, Content-Type: audio/wav — протокол как у mwwcap gg-voice).
static const uint32_t CAP_RING_MS = 8000;

namespace {
struct CapJob {
  uint8_t *wav;
  size_t len;
  char ip[24];
  uint16_t port;
  std::atomic<bool> *busy;
};

void cap_put16(uint8_t *p, uint16_t v) {
  p[0] = v & 0xff;
  p[1] = (v >> 8) & 0xff;
}
void cap_put32(uint8_t *p, uint32_t v) {
  p[0] = v & 0xff;
  p[1] = (v >> 8) & 0xff;
  p[2] = (v >> 16) & 0xff;
  p[3] = (v >> 24) & 0xff;
}

void cap_upload_task_fn(void *param) {
  auto *job = (CapJob *) param;
  int s = ::socket(AF_INET, SOCK_STREAM, 0);
  bool ok = (s >= 0);
  if (ok) {
    struct timeval tv;
    tv.tv_sec = 4;
    tv.tv_usec = 0;
    ::setsockopt(s, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));
    ::setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    struct sockaddr_in addr;
    memset(&addr, 0, sizeof(addr));
    addr.sin_family = AF_INET;
    addr.sin_port = htons(job->port);
    addr.sin_addr.s_addr = inet_addr(job->ip);
    ok = (::connect(s, (struct sockaddr *) &addr, sizeof(addr)) == 0);
    if (!ok)
      ESP_LOGE(TAG, "capture: connect %s:%u failed errno=%d", job->ip, (unsigned) job->port, errno);
  }
  if (ok) {
    char hdr[128];
    int hl = snprintf(hdr, sizeof(hdr),
                      "POST /fp HTTP/1.1\r\nHost: %s:%u\r\nContent-Type: audio/wav\r\n"
                      "Content-Length: %u\r\nConnection: close\r\n\r\n",
                      job->ip, (unsigned) job->port, (unsigned) job->len);
    ok = (::write(s, hdr, hl) == hl);
    const size_t CH = 8192;
    for (size_t off = 0; ok && off < job->len; off += CH) {
      const size_t n = (job->len - off < CH) ? job->len - off : CH;
      if (::write(s, job->wav + off, n) != (ssize_t) n)
        ok = false;
      // Не душим аудиотракт и API во время передачи.
      vTaskDelay(pdMS_TO_TICKS(3));
    }
    if (ok) {
      char resp[64];
      ::recv(s, resp, sizeof(resp), 0);
      ESP_LOGI(TAG, "capture: загружено %u байт на %s:%u", (unsigned) job->len, job->ip, (unsigned) job->port);
    } else {
      ESP_LOGE(TAG, "capture: отправка не удалась errno=%d", errno);
    }
  }
  if (s >= 0) {
    ::shutdown(s, SHUT_RDWR);
    ::close(s);
  }
  heap_caps_free(job->wav);
  job->busy->store(false);
  delete job;
  vTaskDelete(nullptr);
}
}  // namespace

void CXI2SMicrophone::capture_set_server(const char *ip, uint16_t port) {
  strncpy(this->cap_ip_, ip, sizeof(this->cap_ip_) - 1);
  this->cap_ip_[sizeof(this->cap_ip_) - 1] = '\0';
  this->cap_port_ = port;
  if (this->cap_buf_ == nullptr) {
    this->cap_capacity_ = (size_t) CAP_RING_MS * MIC_SAMPLE_RATE * 2 / 1000;
    this->cap_buf_ = (uint8_t *) heap_caps_malloc(this->cap_capacity_, MALLOC_CAP_SPIRAM);
    if (this->cap_buf_ != nullptr) {
      memset(this->cap_buf_, 0, this->cap_capacity_);
    } else {
      this->cap_capacity_ = 0;
      ESP_LOGE(TAG, "capture: PSRAM под кольцо записи не выделена");
    }
  }
  ESP_LOGI(TAG, "capture: коллектор %s:%u, кольцо записи %u байт", this->cap_ip_, (unsigned) port,
           (unsigned) this->cap_capacity_);
}

void CXI2SMicrophone::capture_feed_(const uint8_t *data, size_t n) {
  if (this->cap_buf_ == nullptr || n == 0)
    return;
  std::lock_guard<std::mutex> lock(this->cap_mutex_);
  const size_t n1 = (this->cap_wpos_ + n <= this->cap_capacity_) ? n : (this->cap_capacity_ - this->cap_wpos_);
  memcpy(this->cap_buf_ + this->cap_wpos_, data, n1);
  if (n1 < n)
    memcpy(this->cap_buf_, data + n1, n - n1);
  this->cap_wpos_ = (this->cap_wpos_ + n) % this->cap_capacity_;
  this->cap_fill_ = std::min(this->cap_fill_ + n, this->cap_capacity_);
}

bool CXI2SMicrophone::capture_trigger() {
  if (this->cap_port_ == 0 || this->cap_buf_ == nullptr) {
    ESP_LOGW(TAG, "capture: коллектор/кольцо не готовы (capture_set_server?)");
    return false;
  }
  if (this->cap_uploading_.exchange(true)) {
    ESP_LOGW(TAG, "capture: предыдущая выгрузка ещё идёт");
    return false;
  }
  uint8_t *wav = (uint8_t *) heap_caps_malloc(44 + this->cap_capacity_, MALLOC_CAP_SPIRAM);
  if (wav == nullptr) {
    this->cap_uploading_ = false;
    ESP_LOGE(TAG, "capture: нет PSRAM под WAV");
    return false;
  }
  size_t data_len = 0;
  {
    std::lock_guard<std::mutex> lock(this->cap_mutex_);
    data_len = this->cap_fill_ & ~((size_t) 1);
    if (data_len > 0) {
      const size_t start = (this->cap_wpos_ + this->cap_capacity_ - this->cap_fill_) % this->cap_capacity_;
      // WAV: mono, 16 кГц, 16 бит — формат публикуемого потока.
      memcpy(wav + 0, "RIFF", 4);
      cap_put32(wav + 4, 36 + (uint32_t) data_len);
      memcpy(wav + 8, "WAVE", 4);
      memcpy(wav + 12, "fmt ", 4);
      cap_put32(wav + 16, 16);
      cap_put16(wav + 20, 1);
      cap_put16(wav + 22, 1);
      cap_put32(wav + 24, MIC_SAMPLE_RATE);
      cap_put32(wav + 28, MIC_SAMPLE_RATE * 2);
      cap_put16(wav + 32, 2);
      cap_put16(wav + 34, 16);
      memcpy(wav + 36, "data", 4);
      cap_put32(wav + 40, (uint32_t) data_len);
      const size_t first = std::min(data_len, this->cap_capacity_ - start);
      memcpy(wav + 44, this->cap_buf_ + start, first);
      if (data_len > first)
        memcpy(wav + 44 + first, this->cap_buf_, data_len - first);
    }
  }
  if (data_len == 0) {
    this->cap_uploading_ = false;
    heap_caps_free(wav);
    ESP_LOGW(TAG, "capture: кольцо пусто — микрофон не писал звук");
    return false;
  }
  auto *job = new CapJob();
  job->wav = wav;
  job->len = 44 + data_len;
  strncpy(job->ip, this->cap_ip_, sizeof(job->ip) - 1);
  job->ip[sizeof(job->ip) - 1] = '\0';
  job->port = this->cap_port_;
  job->busy = &this->cap_uploading_;
  if (xTaskCreate(cap_upload_task_fn, "cap_up", 4096, job, 1, nullptr) != pdPASS) {
    heap_caps_free(wav);
    delete job;
    this->cap_uploading_ = false;
    ESP_LOGE(TAG, "capture: задача выгрузки не создана");
    return false;
  }
  ESP_LOGI(TAG, "capture: WAV %u байт (%.1f с) -> %s:%u", (unsigned) (44 + data_len),
           (float) data_len / 2.0f / (float) MIC_SAMPLE_RATE, this->cap_ip_, (unsigned) this->cap_port_);
  return true;
}

void CXI2SSpeaker::setup() {}
void CXI2SSpeaker::start() { this->state_ = speaker::STATE_RUNNING; }
void CXI2SSpeaker::stop() {
  this->summarize_session_();
  this->state_ = speaker::STATE_STOPPED;
}
void CXI2SSpeaker::loop() {
  // The mixer does not call start()/stop() per announcement; it simply stops
  // writing while no source is playing. Detect the end of a write stream from
  // loop() so each announcement gets exactly one summary line.
  if (this->state_ == speaker::STATE_RUNNING && !this->session_summarized_ && this->last_play_us_ != 0 &&
      esp_timer_get_time() - this->last_play_us_ > STREAM_BOUNDARY_MS * 1000) {
    this->summarize_session_();
  }
}
size_t CXI2SSpeaker::play(const uint8_t *data, size_t length) {
  const int64_t now_us = esp_timer_get_time();
  if (this->last_play_us_ != 0) {
    const uint32_t gap_ms = (uint32_t) ((now_us - this->last_play_us_) / 1000);
    if (gap_ms >= STREAM_BOUNDARY_MS) {
      // Stream boundary (silence between announcements, DAC muted): start a
      // fresh session instead of counting an audible stutter.
      this->summarize_session_();
    } else {
      if (gap_ms > this->max_gap_ms_) {
        this->max_gap_ms_ = gap_ms;
      }
      if (gap_ms >= STUTTER_GAP_MS) {
        // The DMA ring (~35 ms) drained before new data arrived: audible
        // stutter. Throttle the event log to at most one line per 500 ms.
        this->underruns_++;
        if (now_us - this->last_underrun_log_us_ > 500000) {
          ESP_LOGW(TAG, "[spk] stutter: %u ms gap between writes (DMA ring ~35 ms)", (unsigned) gap_ms);
          this->last_underrun_log_us_ = now_us;
        }
      }
    }
  }
  if (this->session_summarized_) {
    this->session_start_us_ = now_us;
    this->session_bytes_ = 0;
    this->underruns_ = 0;
    this->max_gap_ms_ = 0;
    this->session_summarized_ = false;
  }
  this->last_play_us_ = now_us;

  size_t written = 0;
  i2s_write(I2S_NUM_0, data, length, &written, pdMS_TO_TICKS(10));

  if (written > 0) {
    this->session_bytes_ += written;
    // Report the frames handed to the DMA/DAC. Downstream components (mixer
    // source speakers, resamplers, media player progress) rely on this
    // callback to account for pending playback frames; without it the
    // announcement pipeline never reaches the stopped state.
    const uint32_t frames = this->audio_stream_info_.bytes_to_frames(written);
    const int64_t completion_ts =
        esp_timer_get_time() + (int64_t) this->audio_stream_info_.frames_to_microseconds(frames);
    this->audio_output_callback_(frames, completion_ts);
  }
  return written;
}
void CXI2SSpeaker::summarize_session_() {
  if (this->session_summarized_ || this->session_start_us_ == 0) {
    return;
  }
  const uint32_t dur_ms = (uint32_t) ((this->last_play_us_ - this->session_start_us_) / 1000);
  ESP_LOGI(TAG, "[spk] session: %u ms, %u bytes, stutters: %u, max gap %u ms", (unsigned) dur_ms,
           (unsigned) this->session_bytes_, (unsigned) this->underruns_, (unsigned) this->max_gap_ms_);
  this->session_summarized_ = true;
}
bool CXI2SSpeaker::has_buffered_data() const { return false; }

}  // namespace esphome::cx_i2s
