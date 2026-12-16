#include "aec.h"

#ifdef USE_ESP32

#include "esphome/core/log.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <esp_heap_caps.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <new>

extern "C" {
#include "speex/speex_echo.h"
}

namespace esphome::aec {

static const char *const TAG = "aec";

/// Выделение в PSRAM с откатом во внутреннюю RAM (обнулено).
static void *psram_calloc(size_t bytes) {
  void *p = heap_caps_calloc(bytes, 1, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  if (p == nullptr) {
    p = heap_caps_calloc(bytes, 1, MALLOC_CAP_8BIT);
  }
  return p;
}

/// RAII-обёртка над portMUX: короткие межъядерные секции для 64-битных счётчиков,
/// которые на Xtensa нельзя сделать std::atomic (в тулчейне нет __atomic_*_8).
/// Внутри — только операции с памятью (без логов, аллокаций и FreeRTOS-вызовов);
/// вложенность одного и того же mux запрещена.
class MuxGuard {
 public:
  explicit MuxGuard(portMUX_TYPE &mux) : mux_(mux) { portENTER_CRITICAL(&this->mux_); }
  ~MuxGuard() { portEXIT_CRITICAL(&this->mux_); }
  MuxGuard(const MuxGuard &) = delete;
  MuxGuard &operator=(const MuxGuard &) = delete;

 private:
  portMUX_TYPE &mux_;
};

/// Гарантирует вместимость (в сэмплах) буфера, увеличивая с запасом ×2.
static bool ensure_capacity(int16_t **buffer, size_t *capacity, size_t needed) {
  if (needed <= *capacity) {
    return true;
  }
  const size_t new_capacity = std::max(needed, (*capacity > 0) ? *capacity * 2 : 1024U);
  heap_caps_free(*buffer);
  *buffer = static_cast<int16_t *>(psram_calloc(new_capacity * sizeof(int16_t)));
  if (*buffer == nullptr) {
    *capacity = 0;
    return false;
  }
  *capacity = new_capacity;
  return true;
}

// ---------------------------------------------------------------------------
// Ресемплер воспроизведения -> 16 кГц mono int16
// ---------------------------------------------------------------------------

struct ReferenceResampler {
  int in_rate{0};
  int decim{1};   // целочисленная децимация (in_rate / 16000); 0 — дробная (линейная интерполяция)
  int taps{0};    // отводов на фазу
  int proto_len{0};
  int first_output_offset{0};  // сэмплов входа: время первого отсчёта выхода относительно начала чанка
  float *coeffs{nullptr};      // прототип ФНЧ [proto_len] (unity DC gain)
  int16_t *history{nullptr};   // скользящая история [proto_len]
  uint8_t carry_n{0};
  int16_t carry[8];
  uint32_t frac_step{0};    // 16.16 сэмплов входа на отсчёт выхода (дробный путь)
  uint32_t frac_phase{0};
  int32_t last_sample{0};

  ~ReferenceResampler() { this->deinit(); }

  void deinit() {
    heap_caps_free(this->coeffs);
    heap_caps_free(this->history);
    this->coeffs = nullptr;
    this->history = nullptr;
    this->in_rate = 0;
  }

  /// Настраивает под частоту; возвращает false при нехватке памяти.
  bool init(int rate) {
    this->deinit();
    this->in_rate = rate;
    this->first_output_offset = 0;
    this->reset();
    if (rate == 16000) {
      this->decim = 1;
      return true;
    }
    if ((rate > 16000) && (rate % 16000 == 0) && (rate / 16000 <= 8)) {
      this->decim = rate / 16000;
      this->taps = (64 + this->decim - 1) / this->decim;
      this->proto_len = this->taps * this->decim;
      this->coeffs = static_cast<float *>(heap_caps_calloc(this->proto_len, sizeof(float), MALLOC_CAP_8BIT));
      this->history = static_cast<int16_t *>(psram_calloc(this->proto_len * sizeof(int16_t)));
      if ((this->coeffs == nullptr) || (this->history == nullptr)) {
        this->deinit();
        return false;
      }
      // Оконный sinc (Хэмминг), срез 7.4 кГц — чуть ниже Найквиста выхода (8 кГц).
      const double fs = rate;
      const double fc = 7400.0;
      const int length = this->proto_len;
      double sum = 0.0;
      for (int i = 0; i < length; i++) {
        const double x = i - (length - 1) / 2.0;
        const double arg = 2.0 * M_PI * fc * x / fs;
        const double sinc = (std::abs(x) < 1e-9) ? 1.0 : std::sin(arg) / arg;
        const double window = 0.54 - 0.46 * std::cos(2.0 * M_PI * i / (length - 1));
        this->coeffs[i] = static_cast<float>(sinc * window);
        sum += this->coeffs[i];
      }
      for (int i = 0; i < length; i++) {
        this->coeffs[i] = static_cast<float>(this->coeffs[i] / sum);
      }
      // y[n] ≈ x_f(выходной момент) с групповой задержкой (proto_len-1)/2 входных сэмплов
      this->first_output_offset = this->decim - 1 - (this->proto_len - 1) / 2;
      return true;
    }
    // Дробное отношение (44.1/22.05/24/8 кГц …): линейная интерполяция.
    // Шаг = входных сэмплов на отсчёт выхода (in_rate / 16000) в формате 16.16.
    this->decim = 0;
    this->frac_step = static_cast<uint32_t>((static_cast<uint64_t>(rate) << 16) / 16000);
    return (this->frac_step != 0);
  }

  void reset() {
    if (this->history != nullptr) {
      memset(this->history, 0, this->proto_len * sizeof(int16_t));
    }
    this->carry_n = 0;
    this->frac_phase = 0;
    this->last_sample = 0;
  }

  inline int16_t convolve(const int16_t *block) {
    int16_t *hist = this->history;
    const int length = this->proto_len;
    memmove(hist, hist + this->decim, (length - this->decim) * sizeof(int16_t));
    memcpy(hist + length - this->decim, block, this->decim * sizeof(int16_t));
    float acc = 0.0f;
    for (int i = 0; i < length; i++) {
      acc += this->coeffs[i] * hist[length - 1 - i];
    }
    return static_cast<int16_t>(std::clamp(acc, -32768.0f, 32767.0f));
  }

  /// Принимает mono int16, возвращает число отсчётов выхода 16 кГц.
  size_t process(const int16_t *in, size_t count, int16_t *out) {
    if (this->decim == 1) {
      memcpy(out, in, count * sizeof(int16_t));
      return count;
    }
    size_t produced = 0;
    if (this->decim == 0) {
      for (size_t i = 0; i < count; i++) {
        const int32_t s = in[i];
        while (this->frac_phase < 0x10000U) {
          const int32_t delta = s - this->last_sample;
          out[produced++] = static_cast<int16_t>(this->last_sample + ((delta * this->frac_phase) >> 16));
          this->frac_phase += this->frac_step;
        }
        this->frac_phase -= 0x10000U;
        this->last_sample = s;
      }
      return produced;
    }
    int16_t block[8];
    size_t block_n = this->carry_n;
    memcpy(block, this->carry, this->carry_n * sizeof(int16_t));
    for (size_t i = 0; i < count; i++) {
      block[block_n++] = in[i];
      if (block_n == static_cast<size_t>(this->decim)) {
        out[produced++] = this->convolve(block);
        block_n = 0;
      }
    }
    this->carry_n = static_cast<uint8_t>(block_n);
    memcpy(this->carry, block, block_n * sizeof(int16_t));
    return produced;
  }
};

// ---------------------------------------------------------------------------
// Component
// ---------------------------------------------------------------------------

void AECComponent::setup() {
  if (this->reference_tap_ == nullptr) {
    ESP_LOGE(TAG, "reference_tap is not set");
    this->mark_failed();
    return;
  }

  this->allocate_();

  // Референс приходит из задачи источника (микшера) после того, как физический
  // спикер принял данные (см. speaker_tap::play); время их ЗВУЧАНИЯ сообщает
  // сам спикер через audio_output_callback (lockstep с DMA).
  this->reference_tap_->add_raw_data_callback(
      [this](const uint8_t *data, size_t length, int64_t timestamp_us, const audio::AudioStreamInfo &stream_info) {
        this->push_reference_(data, length, timestamp_us, stream_info);
      });
  this->reference_tap_->add_audio_output_callback([this](uint32_t frames, int64_t timestamp_us) {
    this->playback_progress_(frames, timestamp_us);
  });
  this->reference_tap_->add_start_callback([this]() { this->on_output_started_(); });
  this->reference_tap_->add_stop_callback([this]() { this->on_output_stopped_(); });

  if (this->echo_state_ == nullptr) {
    ESP_LOGE(TAG, "AEC is disabled: out of memory");
    this->mark_failed();
  }
}

size_t AECComponent::speex_state_bytes_estimate_(int partitions) {
  // float, C = K = 1, TWO_PATH: на каждый блок 16 мс — X (N int16), W (N float) и
  // foreground (N int16) = 4 КБ; ещё ~32 КБ — FFT-таблицы и рабочие буферы.
  return static_cast<size_t>(partitions) * 4096 + 32768;
}

bool AECComponent::speex_memory_ok_(int partitions) {
  // Speex не проверяет результаты speex_alloc: при нехватке памяти он пишет по
  // NULL (StoreProhibited внутри speex_echo_state_init_mc). Пробуем взять оценку
  // целиком теми же heap'ами, что и speex_alloc в config.h: сначала PSRAM,
  // затем SRAM. Успешная проба одним блоком гарантирует и отдельные, меньшие.
  const size_t need = speex_state_bytes_estimate_(partitions);
  const uint32_t caps_list[] = {MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT, MALLOC_CAP_8BIT};
  for (const uint32_t caps : caps_list) {
    void *probe = heap_caps_malloc(need, caps);
    if (probe != nullptr) {
      heap_caps_free(probe);
      return true;
    }
  }
  return false;
}

void AECComponent::allocate_() {
  this->fifo_ = static_cast<int16_t *>(psram_calloc(FIFO_SIZE * sizeof(int16_t)));

  this->resampler_ = new (std::nothrow) ReferenceResampler();
  // Длина фильтра в сэмплах: мс × (RATE / 1000) — 128 мс = 2048 отводов. Speex
  // округляет её вверх до целого числа кадров (блоков MDF); те же блоки
  // использует диагностика (импульсная характеристика).
  const uint32_t filter_taps = this->filter_length_ms_ * RATE / 1000;
  this->filter_partitions_ = static_cast<int>((filter_taps + FRAME - 1) / FRAME);

  if ((this->fifo_ != nullptr) && (this->resampler_ != nullptr)) {
    if (!this->speex_memory_ok_(this->filter_partitions_)) {
      ESP_LOGE(TAG, "Not enough free memory for a %u ms filter (%d partitions, ~%u bytes) - AEC disabled",
               static_cast<unsigned>(this->filter_length_ms_), this->filter_partitions_,
               static_cast<unsigned>(speex_state_bytes_estimate_(this->filter_partitions_)));
      return;
    }
    this->echo_state_ = speex_echo_state_init(FRAME, static_cast<int>(filter_taps));
    if (this->echo_state_ != nullptr) {
      int rate = RATE;  // по умолчанию speex считает, что 8 кГц
      speex_echo_ctl(this->echo_state_, SPEEX_ECHO_SET_SAMPLING_RATE, &rate);
    }
  }

  if (this->diagnostics_ && (this->echo_state_ != nullptr)) {
    this->hist_ref_ = static_cast<int16_t *>(psram_calloc(HIST_SIZE * sizeof(int16_t)));
    this->hist_mic_ = static_cast<int16_t *>(psram_calloc(HIST_SIZE * sizeof(int16_t)));
    this->corr_ref_ = static_cast<int16_t *>(psram_calloc(CORR_WINDOW * sizeof(int16_t)));
    this->corr_mic_ = static_cast<int16_t *>(psram_calloc(CORR_WINDOW * sizeof(int16_t)));
    this->impulse_response_ =
        static_cast<int32_t *>(psram_calloc(this->filter_partitions_ * FRAME * sizeof(int32_t)));
    if ((this->hist_ref_ == nullptr) || (this->hist_mic_ == nullptr) || (this->corr_ref_ == nullptr) ||
        (this->corr_mic_ == nullptr) || (this->impulse_response_ == nullptr)) {
      ESP_LOGW(TAG, "Not enough memory for diagnostics; diagnostics disabled");
      this->diagnostics_ = false;
      heap_caps_free(this->hist_ref_);
      heap_caps_free(this->hist_mic_);
      heap_caps_free(this->corr_ref_);
      heap_caps_free(this->corr_mic_);
      heap_caps_free(this->impulse_response_);
      this->hist_ref_ = this->hist_mic_ = this->corr_ref_ = this->corr_mic_ = nullptr;
      this->impulse_response_ = nullptr;
    }
  }
}

void AECComponent::dump_config() {
  ESP_LOGCONFIG(TAG, "AEC (software reference, SpeexDSP MDF):");
  ESP_LOGCONFIG(TAG, "  Filter length: %u ms (%u taps, %d partitions)", static_cast<unsigned>(this->filter_length_ms_),
                static_cast<unsigned>(this->filter_length_ms_ * RATE / 1000), this->filter_partitions_);
  ESP_LOGCONFIG(TAG, "  Reference delay: %u ms", static_cast<unsigned>(this->reference_delay_ms_));
  ESP_LOGCONFIG(TAG, "  Far-end level: RMS >= %u (frames below it are excluded from ERLE)",
                static_cast<unsigned>(this->far_end_rms_min_));
  ESP_LOGCONFIG(TAG, "  Echo delay correlation gates: ref RMS >= %u, mic RMS >= %u",
                static_cast<unsigned>(this->correlation_ref_rms_min_),
                static_cast<unsigned>(this->correlation_mic_rms_min_));
  ESP_LOGCONFIG(TAG, "  Diagnostics: %s", YESNO(this->diagnostics_));
  if (this->echo_state_ == nullptr) {
    ESP_LOGE(TAG, "  Echo canceller state: NOT ALLOCATED (microphone passes through)");
  }
}

// ---------------------------------------------------------------------------
// Референс (задача микшера)
// ---------------------------------------------------------------------------

bool AECComponent::configure_resampler_(const audio::AudioStreamInfo &stream_info) {
  const int rate = stream_info.get_sample_rate();
  if (rate == this->resampler_->in_rate) {
    return true;
  }
  if (this->resampler_->in_rate != 0) {
    // Формат сменился — это новый поток: остаток байтов и счётчик сыгранных
    // кадров относились к старому формату.
    this->ref_pending_n_ = 0;
    this->stop_pending_.store(true, std::memory_order_release);
  }
  const bool ok = this->resampler_->init(rate);
  this->in_rate_.store(rate, std::memory_order_release);
  this->invalidate_anchor_();
  ESP_LOGI(TAG, "Reference stream: %d Hz, %u ch, %u bit -> %s", rate, stream_info.get_channels(),
           stream_info.get_bits_per_sample(), ok ? "16 kHz mono" : "UNSUPPORTED (no memory)");
  return ok;
}

void AECComponent::invalidate_anchor_() {
  portENTER_CRITICAL(&this->anchor_mux_);
  this->anchor_.valid = false;
  portEXIT_CRITICAL(&this->anchor_mux_);
}

void AECComponent::on_output_started_() {
  // Новый поток: до первого подтверждения спикера время звучания неизвестно —
  // референс считается тишиной (иначе первые ~50 мс preload ушли бы «впереди» эха).
  this->invalidate_anchor_();
}

void AECComponent::on_output_stopped_() {
  // Данные в кольце/DMA спикера отброшены и не прозвучат: всё, что источник
  // примет дальше, — новый поток (см. push_reference_).
  this->stop_pending_.store(true, std::memory_order_release);
  this->invalidate_anchor_();
}

void AECComponent::playback_progress_(uint32_t frames, int64_t time_us) {
  if ((this->echo_state_ == nullptr) || (frames == 0)) {
    return;
  }
  const int32_t in_rate = this->in_rate_.load(std::memory_order_acquire);
  if (in_rate <= 0) {
    return;
  }
  this->played_frames_total_ += frames;  // пишет только задача спикера
  portENTER_CRITICAL(&this->anchor_mux_);
  if (this->rebase_armed_.load(std::memory_order_relaxed)) {
    // Первое подтверждение нового потока: эти кадры — первые в нём.
    this->rebase_armed_.store(false, std::memory_order_relaxed);
    this->stream_frames_base_ = this->played_frames_total_ - frames;
  }
  // Позиция FIFO первого ещё не сыгранного сэмпла (счётчики накопительные,
  // деление без остатка накапливается корректно благодаря общему числителю).
  this->anchor_.pos =
      this->stream_start_pos_ + (this->played_frames_total_ - this->stream_frames_base_) * RATE / in_rate;
  this->anchor_.time_us = time_us;
  this->anchor_.valid = true;
  portEXIT_CRITICAL(&this->anchor_mux_);
}

void AECComponent::push_reference_(const uint8_t *data, size_t length, int64_t /*end_time_us*/,
                                   const audio::AudioStreamInfo &stream_info) {
  if ((this->echo_state_ == nullptr) || (this->resampler_ == nullptr) || (data == nullptr) || (length == 0)) {
    return;
  }
  const uint8_t bits = stream_info.get_bits_per_sample();
  const uint8_t channels = stream_info.get_channels();
  if (((bits != 16) && (bits != 32)) || (channels < 1) || (channels > 2)) {
    if (!this->format_error_reported_) {
      this->format_error_reported_ = true;
      ESP_LOGE(TAG, "Unsupported reference format: %u bit, %u ch", bits, channels);
    }
    return;
  }
  if (!this->configure_resampler_(stream_info)) {
    return;
  }
  const size_t bytes_per_frame = stream_info.frames_to_bytes(1);
  if (bytes_per_frame == 0) {
    return;
  }

  if (this->stop_pending_.exchange(false, std::memory_order_acq_rel)) {
    // Первый чанк после stop() выхода — начало нового потока. Не сыгранное
    // (отброшенное остановкой) в FIFO затираем тишиной: оно не звучало.
    portENTER_CRITICAL(&this->anchor_mux_);
    const int64_t played = this->anchor_.pos;
    this->stream_start_pos_ = this->fifo_write_pos_;
    portEXIT_CRITICAL(&this->anchor_mux_);
    this->rebase_armed_.store(true, std::memory_order_release);
    this->resampler_->reset();
    this->ref_pending_n_ = 0;
    const int64_t from = std::max<int64_t>(played, this->stream_start_pos_ - static_cast<int64_t>(FIFO_SIZE));
    for (int64_t p = from; p < this->stream_start_pos_; p++) {
      this->fifo_[p & FIFO_MASK] = 0;
    }
    ESP_LOGD(TAG, "Reference stream restarts at sample %lld (unplayed %lld samples discarded)",
             (long long) this->stream_start_pos_, (long long) (this->stream_start_pos_ - played));
  }

  // Выход (кольцо спикера — байтовое) мог принять лишь часть чанка, в том числе
  // нецелое число кадров. Остаток байтов переносим на следующий вызов, иначе
  // референс «уедет» на байт и станет шумом.
  size_t pending_n = this->ref_pending_n_;
  if ((pending_n + length) < bytes_per_frame) {
    memcpy(this->ref_pending_ + pending_n, data, length);
    this->ref_pending_n_ = static_cast<uint8_t>(pending_n + length);
    return;
  }
  const size_t frames = (pending_n + length) / bytes_per_frame;
  const size_t raw_bytes = frames * bytes_per_frame;
  const uint8_t *raw = data;
  if (pending_n > 0) {
    if (!ensure_capacity(&this->raw_chunk_, &this->raw_chunk_capacity_, (raw_bytes + 1) / 2)) {
      this->drop_reference_chunk_(frames);
      return;
    }
    raw = reinterpret_cast<const uint8_t *>(this->raw_chunk_);
    memcpy(this->raw_chunk_, this->ref_pending_, pending_n);
    memcpy(reinterpret_cast<uint8_t *>(this->raw_chunk_) + pending_n, data, raw_bytes - pending_n);
  }
  this->ref_pending_n_ = static_cast<uint8_t>(pending_n + length - raw_bytes);
  if (this->ref_pending_n_ > 0) {
    memcpy(this->ref_pending_, data + (raw_bytes - pending_n), this->ref_pending_n_);
  }

  // 1. mono int16
  if (!ensure_capacity(&this->mono_chunk_, &this->mono_chunk_capacity_, frames)) {
    this->drop_reference_chunk_(frames);
    return;
  }
  int16_t *mono = this->mono_chunk_;
  if (channels == 2) {
    if (bits == 16) {
      const int16_t *s = reinterpret_cast<const int16_t *>(raw);
      for (size_t i = 0; i < frames; i++) {
        mono[i] = static_cast<int16_t>((static_cast<int32_t>(s[2 * i]) + s[2 * i + 1]) / 2);
      }
    } else {
      const int32_t *s = reinterpret_cast<const int32_t *>(raw);
      for (size_t i = 0; i < frames; i++) {
        mono[i] = static_cast<int16_t>(((s[2 * i] >> 16) + (s[2 * i + 1] >> 16)) / 2);
      }
    }
  } else if (bits == 16) {
    memcpy(mono, raw, frames * sizeof(int16_t));
  } else {
    const int32_t *s = reinterpret_cast<const int32_t *>(raw);
    for (size_t i = 0; i < frames; i++) {
      mono[i] = static_cast<int16_t>(s[i] >> 16);
    }
  }

  // 2. Даунсэмплинг
  const size_t max_outputs =
      (this->resampler_->decim > 0) ? (frames / this->resampler_->decim + 2) : (frames * RATE / this->resampler_->in_rate + 2);
  if (!ensure_capacity(&this->resampled_chunk_, &this->resampled_chunk_capacity_, max_outputs)) {
    this->drop_reference_chunk_(frames);
    return;
  }
  const size_t produced = this->resampler_->process(mono, frames, this->resampled_chunk_);

  // 3. FIFO (последовательный; время звучания даёт якорь — playback_progress_)
  this->fifo_write_(this->resampled_chunk_, produced);
}

void AECComponent::fifo_write_(const int16_t *samples, size_t count) {
  int64_t write_pos;
  {
    MuxGuard lock(this->anchor_mux_);
    write_pos = this->fifo_write_pos_;
  }
  for (size_t i = 0; i < count; i++) {
    this->fifo_[(write_pos + i) & FIFO_MASK] = (samples != nullptr) ? samples[i] : 0;
  }
  MuxGuard lock(this->anchor_mux_);
  this->fifo_write_pos_ = write_pos + static_cast<int64_t>(count);  // публикуем после записи данных
}

void AECComponent::drop_reference_chunk_(size_t frames) {
  // Чанк потерян (нехватка памяти). Пропустить его нельзя: спикер эти кадры
  // сыграет, и позиции FIFO обязаны соответствовать его счётчику кадров —
  // кладём эквивалентную тишину.
  this->ref_pending_n_ = 0;
  this->fifo_write_(nullptr, frames * RATE / static_cast<size_t>(this->resampler_->in_rate));
}

// ---------------------------------------------------------------------------
// Микрофон (задача микрофона)
// ---------------------------------------------------------------------------

size_t AECComponent::copy_reference_(int64_t end_time_us, int16_t *out, size_t &starved) {
  PlayAnchor anchor;
  int64_t write_pos;
  int64_t stream_start;
  {
    MuxGuard lock(this->anchor_mux_);
    anchor = this->anchor_;
    write_pos = this->fifo_write_pos_;
    stream_start = this->stream_start_pos_;
  }

  memset(out, 0, FRAME * sizeof(int16_t));
  starved = 0;
  if (!anchor.valid) {
    // Спикер ещё не подтвердил ни одного кадра этого потока (или молчит) —
    // время звучания неизвестно, референс = тишина. Это штатное состояние, не пропуск.
    return 0;
  }

  // Позиция, играющая в момент t: anchor.pos + (t - anchor.time_us) * 16000
  const int64_t end_time = end_time_us - static_cast<int64_t>(this->reference_delay_ms_) * 1000;
  const int64_t end_pos = anchor.pos + div_floor_((end_time - anchor.time_us) * RATE, 1000000);
  const int64_t start_pos = end_pos - FRAME;
  const int64_t oldest = write_pos - static_cast<int64_t>(FIFO_SIZE);
  // Всё принятое уже сыграно, и подтверждений нет дольше кадра-другого: спикер
  // молчит (конец потока — его задача до таймаута пишет тишину, колбэков нет).
  // Экстраполяция дальше позиций played — тишина, и не «голодание».
  const bool speaker_idle = (anchor.pos >= write_pos) && ((end_time - anchor.time_us) > SPEAKER_IDLE_US);

  size_t missed = 0;
  for (int i = 0; i < FRAME; i++) {
    const int64_t p = start_pos + i;
    if (p < stream_start) {
      continue;  // до начала текущего потока (после stop() выхода) — не звучало
    }
    if (p >= write_pos) {
      // Спикер ещё не принял (кольцо/DMA не заполнены — рывок микшера или underrun):
      // он выводит тишину, и референс — правильно — тишина.
      if (!speaker_idle) {
        starved++;
      }
      continue;
    }
    if (p < oldest) {
      missed++;  // уже перезаписано — таймлайн отстал больше чем на 1 с
      continue;
    }
    out[i] = this->fifo_[p & FIFO_MASK];
  }
  return missed;
}

void AECComponent::process_microphone_data(uint8_t *data, size_t length, const audio::AudioStreamInfo &stream_info,
                                           int64_t frame_end_time_us) {
  if ((this->echo_state_ == nullptr) || (data == nullptr)) {
    return;
  }
  const uint8_t bits = stream_info.get_bits_per_sample();
  const bool is_16bit = (bits == 16);
  if ((!is_16bit && (bits != 32)) || (stream_info.get_channels() != 1) || (stream_info.get_sample_rate() != RATE)) {
    if (!this->format_error_reported_) {
      this->format_error_reported_ = true;
      ESP_LOGE(TAG, "AEC needs 16 kHz mono 16/32-bit microphone, got %u Hz %u ch %u bit; passing through",
               static_cast<unsigned>(stream_info.get_sample_rate()), static_cast<unsigned>(stream_info.get_channels()),
               static_cast<unsigned>(bits));
    }
    return;
  }
  const size_t bytes_per_sample = bits / 8;
  if (length / bytes_per_sample != FRAME) {
    // Фильтр работает целыми кадрами по 16 мс; неполные кадры (таймаут чтения) не трогаем
    MuxGuard lock(this->stats_mux_);
    this->stats_.frames_skipped++;
    return;
  }

  int16_t *mic = this->mic_frame_;
  if (is_16bit) {
    memcpy(mic, data, FRAME * sizeof(int16_t));
  } else {
    const int32_t *s = reinterpret_cast<const int32_t *>(data);
    for (int i = 0; i < FRAME; i++) {
      mic[i] = static_cast<int16_t>(s[i] >> 16);
    }
  }

  size_t starved = 0;
  const size_t missed = this->copy_reference_(frame_end_time_us, this->ref_frame_, starved);
  if ((missed > 0) || (starved > 0)) {
    MuxGuard lock(this->stats_mux_);
    this->stats_.ref_missed_samples += missed;
    this->stats_.ref_starved_samples += starved;
  }

  if (!this->process_frame_(mic, frame_end_time_us)) {
    return;  // референс нулевой — кадр не менялся
  }

  if (is_16bit) {
    memcpy(data, mic, FRAME * sizeof(int16_t));
  } else {
    int32_t *s = reinterpret_cast<int32_t *>(data);
    for (int i = 0; i < FRAME; i++) {
      s[i] = static_cast<int32_t>(mic[i]) << 16;
    }
  }
}

bool AECComponent::process_frame_(int16_t *frame, int64_t frame_end_time_us) {
  const int16_t *ref = this->ref_frame_;

  // История для кросс-корреляции (до подавления)
  if (this->hist_ref_ != nullptr) {
    const uint64_t head = this->hist_head_;  // пишет только задача микрофона
    const size_t start = static_cast<size_t>(head & (HIST_SIZE - 1));
    const size_t first = std::min(static_cast<size_t>(FRAME), HIST_SIZE - start);
    memcpy(this->hist_ref_ + start, ref, first * sizeof(int16_t));
    memcpy(this->hist_mic_ + start, frame, first * sizeof(int16_t));
    if (first < static_cast<size_t>(FRAME)) {
      memcpy(this->hist_ref_, ref + first, (FRAME - first) * sizeof(int16_t));
      memcpy(this->hist_mic_, frame + first, (FRAME - first) * sizeof(int16_t));
    }
    MuxGuard lock(this->stats_mux_);
    this->hist_head_ = head + FRAME;
  }

  uint64_t ref_energy = 0;
  uint64_t mic_energy = 0;
  for (int i = 0; i < FRAME; i++) {
    // Произведение 32-битное (int16 × int16 не переполняет int32), накопитель 64-битный:
    // (int64) × int16 — это __muldi3 (~50 тактов) на каждый сэмпл
    ref_energy += static_cast<uint64_t>(static_cast<int32_t>(ref[i]) * ref[i]);
    mic_energy += static_cast<uint64_t>(static_cast<int32_t>(frame[i]) * frame[i]);
  }
  const bool far_end_active = ref_energy >= this->far_end_frame_energy_;

  // Референс ровно нулевой третий кадр подряд (и далее): MDF не нужен — за два
  // кадра (окно N = 512) фильтр «сливает» остатки предыдущего референса, а с
  // нулевым far-end его выход совпадает со входом. Кадр остаётся нетронутым.
  // Экономит всё время фильтра (десятки процентов бюджета задачи микрофона),
  // пока спикер молчит — а это почти всё время.
  if (ref_energy == 0) {
    if (++this->silent_ref_streak_ > 2) {
      MuxGuard lock(this->stats_mux_);
      this->stats_.frames_passthrough++;
      return false;
    }
  } else {
    this->silent_ref_streak_ = 0;
  }

  const int64_t started_us = esp_timer_get_time();
  speex_echo_cancellation(this->echo_state_, frame, ref, this->out_frame_);
  memcpy(frame, this->out_frame_, FRAME * sizeof(int16_t));
  const uint32_t process_us = static_cast<uint32_t>(esp_timer_get_time() - started_us);

  uint64_t out_energy = 0;
  if (far_end_active) {
    for (int i = 0; i < FRAME; i++) {
      out_energy += static_cast<uint64_t>(static_cast<int32_t>(frame[i]) * frame[i]);
    }
  }

  {
    MuxGuard lock(this->stats_mux_);
    Stats &s = this->stats_;
    s.sum_process_us += process_us;
    if (process_us > s.max_process_us) {
      s.max_process_us = process_us;
    }
    s.sum_ref_energy += ref_energy;
    if (far_end_active) {
      s.sum_mic_far_energy += mic_energy;
      s.sum_out_far_energy += out_energy;
      s.frames_far_end++;
    }
    s.frames_processed++;
  }

  this->frame_counter_++;
  if (this->impulse_response_ != nullptr && this->frame_counter_ >= this->next_filter_probe_frame_) {
    this->next_filter_probe_frame_ = this->frame_counter_ + 125;  // ~2 с
    this->probe_filter_delay_();
  }
  return true;
}

void AECComponent::probe_filter_delay_() {
  int32_t *filt = this->impulse_response_;
  speex_echo_ctl(this->echo_state_, SPEEX_ECHO_GET_IMPULSE_RESPONSE, filt);
  const size_t count = static_cast<size_t>(this->filter_partitions_) * FRAME;
  int64_t peak = 0;
  size_t peak_index = 0;
  for (size_t i = 0; i < count; i++) {
    const int64_t v = (filt[i] < 0) ? -static_cast<int64_t>(filt[i]) : static_cast<int64_t>(filt[i]);
    if (v > peak) {
      peak = v;
      peak_index = i;
    }
  }
  // Веса нормированы на 32767: пик < 300 (~0.9 %) — фильтр ещё не адаптировался
  this->delay_filter_ms_.store((peak >= 300) ? static_cast<int32_t>(peak_index / 16) : -1);
}

// ---------------------------------------------------------------------------
// Диагностика (loop)
// ---------------------------------------------------------------------------

void AECComponent::loop() {
  if ((this->echo_state_ == nullptr) || !this->diagnostics_) {
    return;
  }
  const uint32_t now = millis();
  if ((now - this->last_diag_ms_) < 20) {
    return;
  }
  this->last_diag_ms_ = now;

  this->correlation_step_();
  if ((now - this->last_report_ms_) >= this->diagnostic_interval_ms_) {
    this->last_report_ms_ = now;
    this->report_diagnostics_(now);
  }
}

void AECComponent::report_diagnostics_(uint32_t now_ms) {
  Stats s;
  {
    MuxGuard lock(this->stats_mux_);
    s = this->stats_;
    this->stats_ = Stats{};
  }
  const uint32_t frames = s.frames_processed;
  const uint32_t passthrough = s.frames_passthrough;
  if (frames == 0) {
    ESP_LOGD(TAG, "AEC: idle (reference silent), %u frames passthrough", static_cast<unsigned>(passthrough));
    return;
  }
  const uint32_t far_frames = s.frames_far_end;
  const uint32_t missed = s.ref_missed_samples;
  const uint32_t starved = s.ref_starved_samples;
  const uint32_t skipped = s.frames_skipped;
  const uint32_t max_process_us = s.max_process_us;
  // Доля бюджета задачи микрофона (кадр = 16 мс), занятая фильтром
  const float cpu_percent = 100.0f * static_cast<float>(s.sum_process_us) /
                            (static_cast<float>(frames) * FRAME * 1000000.0f / RATE);
  const double sum_ref = static_cast<double>(s.sum_ref_energy);
  const double sum_mic_far = static_cast<double>(s.sum_mic_far_energy);
  const double sum_out_far = static_cast<double>(s.sum_out_far_energy);

  const float ref_rms = std::sqrt(sum_ref / (static_cast<double>(frames) * FRAME));
  // RMS микрофона в кадрах с активным референсом: если он на уровне шума при
  // громком ref_rms — микрофон не слышит спикер, и ERLE ничего не значит.
  float mic_rms = 0.0f;
  float erle = 0.0f;
  if (far_frames > 0) {
    mic_rms = std::sqrt(sum_mic_far / (static_cast<double>(far_frames) * FRAME));
    erle = 10.0f * log10f((sum_mic_far + 1.0) / (sum_out_far + 1.0));
    this->erle_db_x10_ = static_cast<int32_t>(lroundf(erle * 10.0f));
  }
  const int delay_corr = static_cast<int>(this->delay_corr_ms_.load());
  const int quality = static_cast<int>(this->corr_quality_x100_.load());
  const int delay_filter = static_cast<int>(this->delay_filter_ms_.load());

  if (far_frames > 0) {
    ESP_LOGI(TAG,
             "AEC: frames=%u far_end=%u ref_rms=%.0f mic_rms=%.0f ERLE=%.1f dB | echo delay: correlation=%d ms (q=%.2f)"
             " filter=%d ms | cpu=%.0f%% max=%u us | ref_missed=%u starved=%u skipped=%u passthrough=%u",
             static_cast<unsigned>(frames), static_cast<unsigned>(far_frames), ref_rms, mic_rms, erle, delay_corr,
             quality / 100.0f, delay_filter, cpu_percent, static_cast<unsigned>(max_process_us),
             static_cast<unsigned>(missed), static_cast<unsigned>(starved), static_cast<unsigned>(skipped),
             static_cast<unsigned>(passthrough));
  } else {
    ESP_LOGD(TAG, "AEC: frames=%u far_end=0 ref_rms=%.0f | cpu=%.0f%% max=%u us | ref_missed=%u starved=%u skipped=%u "
                  "passthrough=%u",
             static_cast<unsigned>(frames), ref_rms, cpu_percent, static_cast<unsigned>(max_process_us),
             static_cast<unsigned>(missed), static_cast<unsigned>(starved), static_cast<unsigned>(skipped),
             static_cast<unsigned>(passthrough));
  }
  if (missed > 0) {
    ESP_LOGW(TAG, "%u reference samples had already been overwritten in the FIFO (timeline over %u ms behind); "
                  "echo cannot be cancelled there",
             static_cast<unsigned>(missed), static_cast<unsigned>(FIFO_SIZE / (RATE / 1000)));
  }
  if (skipped > 0) {
    ESP_LOGW(TAG, "%u microphone frames had unexpected size and were not processed", static_cast<unsigned>(skipped));
  }

  // Запуск новой корреляции — только если в истории есть эхо и предыдущая не идёт
  // (иначе при медленном loop она перезапускалась бы каждые 2 с и никогда не заканчивалась)
  if ((far_frames > 0) && !this->corr_active_) {
    this->corr_lag_ = CORR_MIN_LAG - 1;
    this->corr_active_ = true;
  }
}

void AECComponent::correlation_step_() {
  if (!this->corr_active_ || (this->corr_ref_ == nullptr)) {
    return;
  }
  int16_t *ref = this->corr_ref_;
  int16_t *mic = this->corr_mic_;

  if (this->corr_lag_ < CORR_MIN_LAG) {
    // Шаг 1: копируем последние 0.5 с истории с децимацией ×4 (сумма четырёх сэмплов / 4)
    uint64_t head;
    {
      MuxGuard lock(this->stats_mux_);
      head = this->hist_head_;
    }
    if (head < 8000) {
      this->corr_active_ = false;
      return;
    }
    const size_t start = static_cast<size_t>(head - 8000);
    double ref_sq = 0.0;
    double mic_sq = 0.0;
    for (size_t n = 0; n < CORR_WINDOW; n++) {
      int32_t r = 0;
      int32_t m = 0;
      for (size_t k = 0; k < CORR_DECIM; k++) {
        const size_t idx = (start + n * CORR_DECIM + k) & (HIST_SIZE - 1);
        r += this->hist_ref_[idx];
        m += this->hist_mic_[idx];
      }
      ref[n] = static_cast<int16_t>(r >> 2);
      mic[n] = static_cast<int16_t>(m >> 2);
      ref_sq += static_cast<double>(ref[n]) * ref[n];
      mic_sq += static_cast<double>(mic[n]) * mic[n];
    }
    this->corr_ref_sq_ = ref_sq;
    this->corr_mic_sq_ = mic_sq;
    // Без заметного эха в микрофоне корреляция бессмысленна (пороги из конфига:
    // correlation_ref_rms_min / correlation_mic_rms_min)
    const float ref_rms = static_cast<float>(std::sqrt(ref_sq / CORR_WINDOW));
    const float mic_rms = static_cast<float>(std::sqrt(mic_sq / CORR_WINDOW));
    if ((ref_rms < static_cast<float>(this->correlation_ref_rms_min_)) ||
        (mic_rms < static_cast<float>(this->correlation_mic_rms_min_))) {
      ESP_LOGD(TAG, "echo delay: correlation skipped (ref rms %.0f, mic rms %.0f)", ref_rms, mic_rms);
      this->corr_active_ = false;
      return;
    }
    this->corr_lag_ = CORR_MIN_LAG;
    this->corr_best_lag_ = 0;
    this->corr_best_ = -1.0;
  }

  // Шаг 2: пачка лагов: c(lag) = Σ mic[n] · ref[n - lag]  (lag > 0 — эхо позже референса).
  // Произведение — 32-битное (одно умножение), накопитель 64-битный: int64 × int16
  // в Speex-стиле — это __muldi3 (~50 тактов на MAC), шаг стоил бы ~17 мс на loop-задаче.
  int32_t lag = this->corr_lag_;
  const int32_t lag_end = std::min(lag + CORR_LAGS_PER_STEP, CORR_MAX_LAG + 1);
  for (; lag < lag_end; lag++) {
    const int32_t n_start = std::max<int32_t>(lag, 0);
    const int32_t n_end = std::min(static_cast<int32_t>(CORR_WINDOW), static_cast<int32_t>(CORR_WINDOW) + lag);
    int64_t sum = 0;
    for (int32_t n = n_start; n < n_end; n++) {
      sum += static_cast<int64_t>(static_cast<int32_t>(mic[n]) * ref[n - lag]);
    }
    if (sum > this->corr_best_) {
      this->corr_best_ = static_cast<double>(sum);
      this->corr_best_lag_ = lag;
    }
  }
  this->corr_lag_ = lag;

  if (lag > CORR_MAX_LAG) {
    // Готово: нормируем на энергии обоих окон (Пирсон без учёта перекрытия)
    const double denom = std::sqrt(this->corr_ref_sq_ * this->corr_mic_sq_);
    const double quality = (denom > 0.0) ? this->corr_best_ / denom : 0.0;
    // Знаковое деление: CORR_DECIM — size_t, и без каста отрицательный лаг уходил в беззнаковую арифметику
    // (лаг -11 печатался как 1073739 мс — тринадцатый прогон, 2026-12-16)
    this->delay_corr_ms_.store(this->corr_best_lag_ * 1000 / static_cast<int32_t>(RATE / CORR_DECIM));
    this->corr_quality_x100_.store(static_cast<int32_t>(lround(quality * 100.0)));
    this->corr_active_ = false;
  }
}

}  // namespace esphome::aec

#endif  // USE_ESP32
