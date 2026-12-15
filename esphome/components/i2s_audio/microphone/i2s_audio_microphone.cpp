#include "i2s_audio_microphone.h"

#ifdef USE_ESP32

#include <driver/i2s_std.h>
#include <driver/i2s_pdm.h>
#include <esp_heap_caps.h>

#include <algorithm>
#include <atomic>
#include <cstring>

#include "esphome/core/hal.h"
#include "esphome/core/log.h"

#include "esphome/components/audio/audio.h"

#ifdef USE_AEC
#include "esphome/components/aec/aec.h"
#include <esp_timer.h>
#endif

namespace esphome::i2s_audio {

static const UBaseType_t MAX_LISTENERS = 16;

static const uint32_t READ_DURATION_MS = 16;

// === Pre-roll ===
// Up to this many chunks are published per mic task cycle while the recorded pre-roll is
// replayed and while catching up with the live audio recorded during the replay (8 = 8x real time).
static const size_t PREROLL_MAX_CHUNKS_PER_CYCLE = 8;
// The armed pre-roll is cancelled if the microphone's consumer does not change within this time.
static const uint32_t PREROLL_ARM_EXPIRE_MS = 5000;
// Silence sent before the replay: the audio tract expects a stream that starts with silence.
static const uint32_t PREROLL_SILENCE_PREFIX_MS = 500;

static const size_t TASK_STACK_SIZE = 4096;
// The echo canceller (SpeexDSP) runs in the microphone task: it keeps its state in
// PSRAM but still needs headroom on the stack.
static const size_t TASK_STACK_SIZE_AEC = 8192;
static const ssize_t TASK_PRIORITY = 23;
// Core for the microphone task when it runs the echo canceller (see loop()). Core 1 is
// left to loop_task, the media pipeline and the wake word inference.
static const BaseType_t AEC_TASK_CORE = 0;

static const char *const TAG = "i2s_audio.microphone";

enum MicrophoneEventGroupBits : uint32_t {
  COMMAND_STOP = (1 << 0),  // stops the microphone task, set and cleared by ``loop``

  TASK_STARTING = (1 << 10),  // set by mic task, cleared by ``loop``
  TASK_RUNNING = (1 << 11),   // set by mic task, cleared by ``loop``
  TASK_STOPPED = (1 << 13),   // set by mic task, cleared by ``loop``

  ALL_BITS = 0x00FFFFFF,  // All valid FreeRTOS event group bits
};

void I2SAudioMicrophone::setup() {
  this->active_listeners_semaphore_ = xSemaphoreCreateCounting(MAX_LISTENERS, MAX_LISTENERS);
  if (this->active_listeners_semaphore_ == nullptr) {
    ESP_LOGE(TAG, "Creating semaphore failed");
    this->mark_failed();
    return;
  }

  this->event_group_ = xEventGroupCreate();
  if (this->event_group_ == nullptr) {
    ESP_LOGE(TAG, "Creating event group failed");
    this->mark_failed();
    return;
  }

  this->configure_stream_settings_();
  this->preroll_allocate_();
}

void I2SAudioMicrophone::dump_config() {
  ESP_LOGCONFIG(TAG,
                "Microphone:\n"
                "  Pin: %d\n"
                "  PDM: %s\n"
                "  DC offset correction: %s\n"
                "  Pre-roll: %u ms",
                static_cast<int8_t>(this->din_pin_), YESNO(this->pdm_), YESNO(this->correct_dc_offset_),
                (unsigned) this->preroll_ms_);
}

void I2SAudioMicrophone::configure_stream_settings_() {
  uint8_t channel_count = 1;
  uint8_t bits_per_sample = 16;
  if (this->slot_bit_width_ != I2S_SLOT_BIT_WIDTH_AUTO) {
    bits_per_sample = this->slot_bit_width_;
  }

  if (this->slot_mode_ == I2S_SLOT_MODE_STEREO) {
    channel_count = 2;
  }

#ifdef USE_ESP32_VARIANT_ESP32
  // ESP32 reads audio aligned to a multiple of 2 bytes. For example, if configured for 24 bits per sample, then it will
  // produce 32 bits per sample, where the actual data is in the most significant bits. Other ESP32 variants produce 24
  // bits per sample in this situation.
  if (bits_per_sample < 16) {
    bits_per_sample = 16;
  } else if ((bits_per_sample > 16) && (bits_per_sample <= 32)) {
    bits_per_sample = 32;
  }
#endif

  if (this->pdm_) {
    bits_per_sample = 16;  // PDM mics are always 16 bits per sample
  }

  this->audio_stream_info_ = audio::AudioStreamInfo(bits_per_sample, channel_count, this->sample_rate_);
}

void I2SAudioMicrophone::start() {
  if (this->is_failed())
    return;

  xSemaphoreTake(this->active_listeners_semaphore_, 0);
  // Pre-roll: a new listener (voice_assistant) joined after the arm. The driver task is NOT
  // restarted here: start()/stop() only count the listeners, and when the consumer changes from
  // micro_wake_word to voice_assistant the count never drops to zero, the task keeps running.
  // The new listener is the signal of the consumer swap by itself: request the replay right
  // away, without waiting for the old listener's stop() - it is asynchronous in micro_wake_word
  // (its inference task) and may as well never come before the run ends. The replay starts
  // with the silence prefix, so the old listener still being attached for a few milliseconds
  // receives silence only.
  if (this->preroll_armed_.load()) {
    this->preroll_take_since_arm_.store(true);
    this->preroll_consume_request_.store(true);
  }
}

bool I2SAudioMicrophone::start_driver_() {
  if (!this->parent_->try_lock()) {
    return false;  // Waiting for another i2s to return lock
  }
  this->locked_driver_ = true;
  esp_err_t err;

  i2s_chan_config_t chan_cfg = {
      .id = this->parent_->get_port(),
      .role = this->i2s_role_,
      .dma_desc_num = 4,
      .dma_frame_num = 256,
      .auto_clear = false,
  };
  /* Allocate a new RX channel and get the handle of this channel */
  err = i2s_new_channel(&chan_cfg, NULL, &this->rx_handle_);
  if (err != ESP_OK) {
    ESP_LOGE(TAG, "Error creating channel: %s", esp_err_to_name(err));
    return false;
  }

  i2s_clock_src_t clk_src = I2S_CLK_SRC_DEFAULT;
#ifdef I2S_CLK_SRC_APLL
  if (this->use_apll_) {
    clk_src = I2S_CLK_SRC_APLL;
  }
#endif
  i2s_std_gpio_config_t pin_config = this->parent_->get_pin_config();
#if SOC_I2S_SUPPORTS_PDM_RX
  if (this->pdm_) {
    i2s_pdm_rx_clk_config_t clk_cfg = {
        .sample_rate_hz = this->sample_rate_,
        .clk_src = clk_src,
        .mclk_multiple = this->mclk_multiple_,
        .dn_sample_mode = this->pdm_dsr_,
    };

    i2s_pdm_rx_slot_config_t slot_cfg = I2S_PDM_RX_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, this->slot_mode_);
    switch (this->std_slot_mask_) {
      case I2S_STD_SLOT_LEFT:
        slot_cfg.slot_mask = I2S_PDM_SLOT_LEFT;
        break;
      case I2S_STD_SLOT_RIGHT:
        slot_cfg.slot_mask = I2S_PDM_SLOT_RIGHT;
        break;
      case I2S_STD_SLOT_BOTH:
        slot_cfg.slot_mask = I2S_PDM_SLOT_BOTH;
        break;
    }

    /* Init the channel into PDM RX mode */
    i2s_pdm_rx_config_t pdm_rx_cfg = {
        .clk_cfg = clk_cfg,
        .slot_cfg = slot_cfg,
        .gpio_cfg =
            {
                .clk = pin_config.ws,
                .din = this->din_pin_,
                .invert_flags =
                    {
                        .clk_inv = pin_config.invert_flags.ws_inv,
                    },
            },
    };
    err = i2s_channel_init_pdm_rx_mode(this->rx_handle_, &pdm_rx_cfg);
  } else
#endif
  {
    i2s_std_clk_config_t clk_cfg = {
        .sample_rate_hz = this->sample_rate_,
        .clk_src = clk_src,
        .mclk_multiple = this->mclk_multiple_,
    };
    i2s_std_slot_config_t std_slot_cfg =
        I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG((i2s_data_bit_width_t) this->slot_bit_width_, this->slot_mode_);
    std_slot_cfg.slot_bit_width = this->slot_bit_width_;
    std_slot_cfg.slot_mask = this->std_slot_mask_;

    pin_config.din = this->din_pin_;

    i2s_std_config_t std_cfg = {
        .clk_cfg = clk_cfg,
        .slot_cfg = std_slot_cfg,
        .gpio_cfg = pin_config,
    };
    /* Initialize the channel */
    err = i2s_channel_init_std_mode(this->rx_handle_, &std_cfg);
  }
  if (err != ESP_OK) {
    ESP_LOGE(TAG, "Error initializing channel: %s", esp_err_to_name(err));
    return false;
  }

  /* Before reading data, start the RX channel first */
  err = i2s_channel_enable(this->rx_handle_);
  if (err != ESP_OK) {
    ESP_LOGE(TAG, "Enabling failed: %s", esp_err_to_name(err));
    return false;
  }

  this->configure_stream_settings_();  // redetermine the settings in case some settings were changed after compilation

  return true;
}

void I2SAudioMicrophone::stop() {
  if (this->state_ == microphone::STATE_STOPPED || this->is_failed())
    return;

  xSemaphoreGive(this->active_listeners_semaphore_);
  // Pre-roll: the consumer swap is detected by a listener leaving while armed, independent of the
  // start()/stop() order (start() above requests the replay by itself; this covers the runs where
  // the new listener never calls start() - see below). The leaving source has already disabled
  // its callback (MicrophoneSource::stop() clears enabled_ before calling stop()), so the replay
  // only reaches the remaining listener and micro_wake_word never sees its own wake word a second
  // time. Two paths:
  //  (a) take_since_arm: the new listener has already called start() - the common case;
  //  (b) no fresh start(), but another listener holds the microphone: after a successful run
  //      voice_assistant may skip STOPPING_MICROPHONE and keep its source enabled, so its next
  //      mic_source_->start() is a no-op and start() never reaches the microphone. Then the wake
  //      listener leaving is the only signal of the swap.
  if (this->preroll_armed_.load()) {
    const bool take_since_arm = this->preroll_take_since_arm_.exchange(false);
    const bool others_listening = uxSemaphoreGetCount(this->active_listeners_semaphore_) < MAX_LISTENERS;
    if (take_since_arm || others_listening) {
      if (!take_since_arm) {
        ESP_LOGD(TAG, "Pre-roll: consumer swap without a fresh start (listener left)");
      }
      this->preroll_consume_request_.store(true);
    }
    // If that was the last listener, the mic task stops and the arm is resolved by the task
    // restart path in mic_task.
  }
}

void I2SAudioMicrophone::stop_driver_() {
  // There is no harm continuing to unload the driver if an error is ever returned by the various functions. This
  // ensures that we stop/unload the driver when it only partially starts.

  esp_err_t err;
  if (this->rx_handle_ != nullptr) {
    /* Have to stop the channel before deleting it */
    err = i2s_channel_disable(this->rx_handle_);
    if (err != ESP_OK) {
      ESP_LOGW(TAG, "Error stopping: %s", esp_err_to_name(err));
    }
    /* If the handle is not needed any more, delete it to release the channel resources */
    err = i2s_del_channel(this->rx_handle_);
    if (err != ESP_OK) {
      ESP_LOGW(TAG, "Error deleting channel: %s", esp_err_to_name(err));
    }
    this->rx_handle_ = nullptr;
  }
  if (this->locked_driver_) {
    this->parent_->unlock();
    this->locked_driver_ = false;
  }
}

void I2SAudioMicrophone::mic_task(void *params) {
  I2SAudioMicrophone *this_microphone = (I2SAudioMicrophone *) params;
  xEventGroupSetBits(this_microphone->event_group_, MicrophoneEventGroupBits::TASK_STARTING);

  {  // Ensures the samples vector is freed when the task stops

    const size_t bytes_to_read = this_microphone->audio_stream_info_.ms_to_bytes(READ_DURATION_MS);
    std::vector<uint8_t> samples;
    samples.reserve(bytes_to_read);
    std::vector<uint8_t> preroll_chunk;

    xEventGroupSetBits(this_microphone->event_group_, MicrophoneEventGroupBits::TASK_RUNNING);

    if (this_microphone->preroll_buf_ != nullptr) {
      // New mic task: the samples recorded before it started are not a continuous stream.
      this_microphone->preroll_since_task_start_ = 0;
      // A replay left over from a run that ended long ago (the microphone was off) is stale.
      if (this_microphone->preroll_replay_active_ &&
          ((uint32_t) (millis() - this_microphone->preroll_replay_started_ms_) > PREROLL_ARM_EXPIRE_MS)) {
        this_microphone->preroll_replay_active_ = false;
      }
      // Armed pre-roll, task restart path: the consumers parted in time (micro_wake_word managed
      // to stop the microphone before voice_assistant started). The arm is resolved here; the
      // replay shrinks to the samples recorded since this task start, i.e. it is skipped - the
      // stream had a gap. A replay in progress (the task restarted mid-run) continues.
      this_microphone->preroll_consume_arm_();
      if (!this_microphone->preroll_replay_active_) {
        this_microphone->preroll_read_idx_ = this_microphone->preroll_head_;
        this_microphone->preroll_backlog_ = 0;
      }
      preroll_chunk.reserve(this_microphone->preroll_chunk_samples_ * this_microphone->preroll_frame_bytes_);
    }

    while (!(xEventGroupGetBits(this_microphone->event_group_) & MicrophoneEventGroupBits::COMMAND_STOP)) {
      if (this_microphone->data_callbacks_.size() > 0) {
        // Pre-roll, the main path (the task is NOT restarted): wait for the rewind on the consumer
        // swap (the flag is set by stop() from micro_wake_word); until then the publication in
        // preroll_publish_ is frozen.
        if (this_microphone->preroll_buf_ != nullptr) {
          this_microphone->preroll_task_cycle_();
        }

        samples.resize(bytes_to_read);
        size_t bytes_read = this_microphone->read_(samples.data(), bytes_to_read, 2 * READ_DURATION_MS);
        samples.resize(bytes_read);
#ifdef USE_AEC
        if ((this_microphone->aec_ != nullptr) && (bytes_read > 0)) {
          // Echo cancellation on the raw frame. The time stamp is taken right after
          // the read returned, i.e. no later than the last sample of the frame was captured.
          this_microphone->aec_->process_microphone_data(samples.data(), bytes_read, this_microphone->audio_stream_info_,
                                                         esp_timer_get_time());
        }
#endif
        if (this_microphone->correct_dc_offset_) {
          this_microphone->fix_dc_offset_(samples);
        }
        if (this_microphone->preroll_buf_ == nullptr) {
          this_microphone->data_callbacks_.call(samples);
        } else {
          // Every processed chunk is first written to the ring and published from the read
          // position: normally that is the chunk just written, after the arm - the previously
          // recorded pre-roll first, at up to PREROLL_MAX_CHUNKS_PER_CYCLE chunks per cycle.
          this_microphone->preroll_append_(samples.data(), bytes_read);
          this_microphone->preroll_publish_(preroll_chunk);
        }
      } else {
        vTaskDelay(pdMS_TO_TICKS(READ_DURATION_MS));
      }
    }
  }

  xEventGroupSetBits(this_microphone->event_group_, MicrophoneEventGroupBits::TASK_STOPPED);
  while (true) {
    // Continuously delay until the loop method deletes the task
    vTaskDelay(pdMS_TO_TICKS(10));
  }
}

// === Pre-roll: ring buffer of the processed stream ===

void I2SAudioMicrophone::preroll_allocate_() {
  if (this->preroll_ms_ == 0)
    return;

  this->preroll_frame_bytes_ = this->audio_stream_info_.samples_to_bytes(1);
  if (this->preroll_frame_bytes_ == 0 || this->sample_rate_ == 0)
    return;

  // Capacity = pre-roll + margin: while the read position catches up with the write position
  // (replay), the ring keeps collecting the live audio, which must also reach the listeners.
  // Margin = half of the pre-roll, but at least 500 ms.
  const uint32_t margin_ms = std::max(this->preroll_ms_ / 2, (uint32_t) 500);
  const uint32_t capacity_ms = this->preroll_ms_ + margin_ms;
  this->preroll_capacity_ = (size_t) capacity_ms * this->sample_rate_ / 1000;
  this->preroll_chunk_samples_ = (size_t) READ_DURATION_MS * this->sample_rate_ / 1000;
  const size_t bytes = this->preroll_capacity_ * this->preroll_frame_bytes_;

  this->preroll_buf_ = (uint8_t *) heap_caps_malloc(bytes, MALLOC_CAP_SPIRAM);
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

void I2SAudioMicrophone::arm_preroll() {
  if (this->preroll_buf_ == nullptr)
    return;
  this->preroll_take_since_arm_.store(false);
  this->preroll_consume_request_.store(false);
  this->preroll_armed_ms_.store(millis());
  this->preroll_armed_.store(true);
  ESP_LOGD(TAG, "Pre-roll armed");
}

void I2SAudioMicrophone::preroll_append_(const uint8_t *data, size_t len) {
  const size_t frames = len / this->preroll_frame_bytes_;
  if (frames == 0)
    return;
  for (size_t f = 0; f < frames; f++) {
    memcpy(&this->preroll_buf_[this->preroll_head_ * this->preroll_frame_bytes_],
           &data[f * this->preroll_frame_bytes_], this->preroll_frame_bytes_);
    this->preroll_head_ = (this->preroll_head_ + 1) % this->preroll_capacity_;
  }
  // Saturating: the clamp keeps the rewind inside the samples recorded since the mic task started.
  this->preroll_since_task_start_ = std::min(this->preroll_since_task_start_ + frames, this->preroll_capacity_);
  this->preroll_backlog_ += frames;
}

void I2SAudioMicrophone::preroll_drop_backlog_() {
  this->preroll_read_idx_ = this->preroll_head_;
  this->preroll_backlog_ = 0;
  this->preroll_silence_left_ = 0;
  this->preroll_replay_active_ = false;
  this->preroll_replaying_.store(false);
}

void I2SAudioMicrophone::preroll_consume_arm_() {
  if (this->preroll_buf_ == nullptr)
    return;
  this->preroll_consume_request_.store(false);
  if (!this->preroll_armed_.exchange(false))
    return;

  this->preroll_take_since_arm_.store(false);

  const uint32_t age = millis() - this->preroll_armed_ms_.load();
  if (age > PREROLL_ARM_EXPIRE_MS) {
    ESP_LOGW(TAG, "Pre-roll armed but the consumer change happened %u ms later, replay skipped",
             (unsigned) age);
    // The publication was frozen since the arm - skip the accumulated backlog, so the "delayed"
    // sound is not poured out after the unfreeze.
    this->preroll_drop_backlog_();
    return;
  }

  const size_t preroll_samples = (size_t) this->preroll_ms_ * this->sample_rate_ / 1000;
  // Only the samples recorded since the mic task last started are valid: if the task was stopped,
  // the ring holds the tails of the previous runs behind the write position.
  // The rewind starts from the CURRENT write position (consume runs in the mic task - the only
  // writer): the replay = [now - preroll .. now], and the live audio follows it at once.
  const size_t want = std::min(this->preroll_since_task_start_, preroll_samples);
  if (want == 0) {
    ESP_LOGW(TAG, "Pre-roll armed, but the microphone task was restarted after the arm - replay skipped");
    this->preroll_drop_backlog_();
    return;
  }

  this->preroll_read_idx_ = (this->preroll_head_ + this->preroll_capacity_ - want) % this->preroll_capacity_;
  this->preroll_backlog_ = want;
  this->preroll_silence_left_ = (size_t) PREROLL_SILENCE_PREFIX_MS * this->sample_rate_ / 1000;
  this->preroll_replay_active_ = true;
  this->preroll_replay_started_ms_ = millis();
  ESP_LOGI(TAG, "Pre-roll: replaying %u ms of audio recorded before the wake word",
           (unsigned) (want * 1000 / this->sample_rate_));
}

void I2SAudioMicrophone::preroll_task_cycle_() {
  if (!this->preroll_armed_.load())
    return;
  if (this->preroll_consume_request_.exchange(false)) {
    this->preroll_consume_arm_();
    return;
  }
  if ((uint32_t) (millis() - this->preroll_armed_ms_.load()) > PREROLL_ARM_EXPIRE_MS) {
    this->preroll_armed_.store(false);
    this->preroll_take_since_arm_.store(false);
    // The publication was frozen since the arm: skip the accumulated backlog and continue with
    // the live audio instead of pouring the "delayed" sound.
    this->preroll_drop_backlog_();
    ESP_LOGD(TAG, "Pre-roll arm expired without a consumer change");
  }
}

void I2SAudioMicrophone::preroll_publish_(std::vector<uint8_t> &chunk) {
  // While the arm is not consumed yet (between the wake detection and the consumer swap) the
  // publication is FROZEN: the live tail of the wake word must not reach Home Assistant before
  // the rewind, otherwise it is duplicated at the start of the replay.
  if (this->preroll_armed_.load() && !this->preroll_replay_active_) {
    return;
  }

  size_t published_chunks = 0;

  // Silence prefix before the replay: the audio tract (AGC + VAD) is tuned for a stream that
  // starts with silence - that is how the system lived before the pre-roll.
  if (this->preroll_replay_active_ && (this->preroll_silence_left_ > 0)) {
    this->preroll_replaying_.store(true);
    while ((published_chunks < PREROLL_MAX_CHUNKS_PER_CYCLE) && (this->preroll_silence_left_ > 0)) {
      const size_t k = std::min(this->preroll_chunk_samples_, this->preroll_silence_left_);
      chunk.resize(k * this->preroll_frame_bytes_);
      memset(chunk.data(), 0, chunk.size());
      this->data_callbacks_.call(chunk);
      this->preroll_silence_left_ -= k;
      published_chunks++;
    }
    if (this->preroll_silence_left_ > 0) {
      // The silence is not through yet - the replay starts in the next cycle
      return;
    }
  }

  while (published_chunks < PREROLL_MAX_CHUNKS_PER_CYCLE) {
    const size_t backlog = this->preroll_backlog_;
    if (backlog == 0)
      break;
    const size_t k = std::min(this->preroll_chunk_samples_, backlog);
    // If something is still left after this chunk, this is a replay and not the fresh audio
    this->preroll_replaying_.store(backlog > k);
    chunk.resize(k * this->preroll_frame_bytes_);
    for (size_t i = 0; i < k; i++) {
      const size_t src = (this->preroll_read_idx_ + i) % this->preroll_capacity_;
      memcpy(&chunk[i * this->preroll_frame_bytes_], &this->preroll_buf_[src * this->preroll_frame_bytes_],
             this->preroll_frame_bytes_);
    }
    this->data_callbacks_.call(chunk);
    this->preroll_read_idx_ = (this->preroll_read_idx_ + k) % this->preroll_capacity_;
    this->preroll_backlog_ -= k;
    published_chunks++;

    if (this->preroll_replay_active_ && (this->preroll_backlog_ == 0)) {
      this->preroll_replay_active_ = false;
      ESP_LOGI(TAG, "Pre-roll replay sent in %u ms (%u chunks), live audio resumed",
               (unsigned) (millis() - this->preroll_replay_started_ms_), (unsigned) published_chunks);
    }
  }
  this->preroll_replaying_.store(false);
}

void I2SAudioMicrophone::fix_dc_offset_(std::vector<uint8_t> &data) {
  /**
   * From https://www.musicdsp.org/en/latest/Filters/135-dc-filter.html:
   *
   *     y(n) = x(n) - x(n-1) + R * y(n-1)
   *     R = 1 - (pi * 2 * frequency / samplerate)
   *
   * From https://en.wikipedia.org/wiki/Hearing_range:
   *     The human range is commonly given as 20Hz up.
   *
   * From https://en.wikipedia.org/wiki/High-resolution_audio:
   *     A reasonable upper bound for sample rate seems to be 96kHz.
   *
   * Calculate R value for 20Hz on a 96kHz sample rate:
   *     R = 1 - (pi * 2 * 20 / 96000)
   *     R = 0.9986910031
   *
   * Transform floating point to bit-shifting approximation:
   *     output = input - prev_input + R * prev_output
   *     output = input - prev_input + (prev_output - (prev_output >> S))
   *
   * Approximate bit-shift value S from R:
   *     R = 1 - (1 >> S)
   *     R = 1 - (1 / 2^S)
   *     R = 1 - 2^-S
   *     0.9986910031 = 1 - 2^-S
   *     S = 9.57732 ~= 10
   *
   * Actual R from S:
   *     R = 1 - 2^-10 = 0.9990234375
   *
   * Confirm this has effect outside human hearing on 96000kHz sample:
   *     0.9990234375 = 1 - (pi * 2 * f / 96000)
   *     f = 14.9208Hz
   *
   * Confirm this has effect outside human hearing on PDM 16kHz sample:
   *     0.9990234375 = 1 - (pi * 2 * f / 16000)
   *     f = 2.4868Hz
   *
   */
  const uint8_t dc_filter_shift = 10;
  const size_t bytes_per_sample = this->audio_stream_info_.samples_to_bytes(1);
  const uint32_t total_samples = this->audio_stream_info_.bytes_to_samples(data.size());
  for (uint32_t sample_index = 0; sample_index < total_samples; ++sample_index) {
    const uint32_t byte_index = sample_index * bytes_per_sample;
    int32_t input = audio::unpack_audio_sample_to_q31(&data[byte_index], bytes_per_sample);
    int32_t output = input - this->dc_offset_prev_input_ +
                     (this->dc_offset_prev_output_ - (this->dc_offset_prev_output_ >> dc_filter_shift));
    this->dc_offset_prev_input_ = input;
    this->dc_offset_prev_output_ = output;
    audio::pack_q31_as_audio_sample(output, &data[byte_index], bytes_per_sample);
  }
}

size_t I2SAudioMicrophone::read_(uint8_t *buf, size_t len, uint32_t timeout_ms) {
  size_t bytes_read = 0;
  esp_err_t err = i2s_channel_read(this->rx_handle_, buf, len, &bytes_read, timeout_ms);
  if ((err != ESP_OK) && ((err != ESP_ERR_TIMEOUT) || (timeout_ms != 0))) {
    // Ignore ESP_ERR_TIMEOUT if timeout_ms = 0, as it will read the data on the next call
    if (!this->status_has_warning()) {
      // Avoid spamming the logs with the error message if its repeated
      ESP_LOGW(TAG, "Read error: %s", esp_err_to_name(err));
    }
    this->status_set_warning();
    return 0;
  }
  if ((bytes_read == 0) && (timeout_ms > 0)) {
    this->status_set_warning();
    return 0;
  }
  this->status_clear_warning();
#ifdef USE_ESP32_VARIANT_ESP32
  // For ESP32 16-bit standard mono mode, adjacent samples need to be swapped.
  if (this->slot_mode_ == I2S_SLOT_MODE_MONO && this->slot_bit_width_ == I2S_SLOT_BIT_WIDTH_16BIT && !this->pdm_) {
    int16_t *samples = reinterpret_cast<int16_t *>(buf);
    size_t sample_count = bytes_read / sizeof(int16_t);
    for (size_t i = 0; i + 1 < sample_count; i += 2) {
      int16_t tmp = samples[i];
      samples[i] = samples[i + 1];
      samples[i + 1] = tmp;
    }
  }
#endif
  return bytes_read;
}

void I2SAudioMicrophone::loop() {
  uint32_t event_group_bits = xEventGroupGetBits(this->event_group_);

  if (event_group_bits & MicrophoneEventGroupBits::TASK_STARTING) {
    ESP_LOGV(TAG, "Task started, attempting to allocate buffer");
    xEventGroupClearBits(this->event_group_, MicrophoneEventGroupBits::TASK_STARTING);
  }

  if (event_group_bits & MicrophoneEventGroupBits::TASK_RUNNING) {
    ESP_LOGV(TAG, "Task is running and reading data");

    xEventGroupClearBits(this->event_group_, MicrophoneEventGroupBits::TASK_RUNNING);
    this->state_ = microphone::STATE_RUNNING;
  }

  if ((event_group_bits & MicrophoneEventGroupBits::TASK_STOPPED)) {
    ESP_LOGV(TAG, "Task finished, freeing resources and uninstalling driver");

    vTaskDelete(this->task_handle_);
    this->task_handle_ = nullptr;
    this->stop_driver_();
    xEventGroupClearBits(this->event_group_, ALL_BITS);
    this->status_clear_error();

    this->state_ = microphone::STATE_STOPPED;
  }

  // Start the microphone if any semaphores are taken
  if ((uxSemaphoreGetCount(this->active_listeners_semaphore_) < MAX_LISTENERS) &&
      (this->state_ == microphone::STATE_STOPPED)) {
    this->state_ = microphone::STATE_STARTING;
  }

  // Stop the microphone if all semaphores are returned
  if ((uxSemaphoreGetCount(this->active_listeners_semaphore_) == MAX_LISTENERS) &&
      (this->state_ == microphone::STATE_RUNNING)) {
    this->state_ = microphone::STATE_STOPPING;
  }

  switch (this->state_) {
    case microphone::STATE_STARTING:
      if (this->status_has_error()) {
        break;
      }

      if (!this->start_driver_()) {
        ESP_LOGE(TAG, "Driver failed to start; retrying in 1 second");
        this->status_momentary_error("driver_fail", 1000);
        this->stop_driver_();  // Stop/frees whatever possibly started
        break;
      }

      if (this->task_handle_ == nullptr) {
        const size_t stack_size = (this->aec_ != nullptr) ? TASK_STACK_SIZE_AEC : TASK_STACK_SIZE;
        if (this->aec_ != nullptr) {
          // With the echo canceller this task spends several ms of every 16 ms frame in
          // speex_echo_cancellation() at the highest application priority. An unpinned
          // task is placed by the SMP scheduler on the core running the *lowest*
          // priority task - the one with the media pipeline (decode/read, prio 1) and
          // loop_task - and starves them, which surfaces as the speaker's ring buffer
          // running dry (audible gaps in long playback) and "took a long time" warnings.
          // Keep it on core 0 next to Wi-Fi (same priority, bursty, tolerant to a few ms
          // of delay) and leave core 1 to the audio pipeline, wake word and loop.
          xTaskCreatePinnedToCore(I2SAudioMicrophone::mic_task, "mic_task", stack_size, (void *) this, TASK_PRIORITY,
                                  &this->task_handle_, AEC_TASK_CORE);
        } else {
          xTaskCreate(I2SAudioMicrophone::mic_task, "mic_task", stack_size, (void *) this, TASK_PRIORITY,
                      &this->task_handle_);
        }

        if (this->task_handle_ == nullptr) {
          ESP_LOGE(TAG, "Task failed to start, retrying in 1 second");
          this->status_momentary_error("task_fail", 1000);
          this->stop_driver_();  // Stops the driver to return the lock; will be reloaded in next attempt
        }
      }

      break;
    case microphone::STATE_RUNNING:
      break;
    case microphone::STATE_STOPPING:
      xEventGroupSetBits(this->event_group_, MicrophoneEventGroupBits::COMMAND_STOP);
      break;
    case microphone::STATE_STOPPED:
      break;
  }
}

}  // namespace esphome::i2s_audio

#endif  // USE_ESP32
