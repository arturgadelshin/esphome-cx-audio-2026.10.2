#pragma once

#ifdef USE_ESP32

#include "../i2s_audio.h"

#include "esphome/components/microphone/microphone.h"
#include "esphome/core/component.h"

#include <freertos/FreeRTOS.h>
#include <freertos/event_groups.h>
#include <freertos/semphr.h>
#include <freertos/task.h>

#include <atomic>

namespace esphome::aec {
class AECComponent;
}

namespace esphome::i2s_audio {

class I2SAudioMicrophone final : public I2SAudioIn, public microphone::Microphone, public Component {
 public:
  void setup() override;
  void dump_config() override;
  void start() override;
  void stop() override;

  void loop() override;

  void set_correct_dc_offset(bool correct_dc_offset) { this->correct_dc_offset_ = correct_dc_offset; }

  /// Acoustic echo cancellation (component ``aec``): the canceller is applied to every
  /// frame right after the I2S read, before the DC offset correction and the pre-roll.
  void set_aec(aec::AECComponent *aec) { this->aec_ = aec; }

  void set_din_pin(int8_t pin) { this->din_pin_ = (gpio_num_t) pin; }

  void set_pdm(bool pdm) { this->pdm_ = pdm; }

#if SOC_I2S_SUPPORTS_PDM_RX
  void set_pdm_dsr(i2s_pdm_dsr_t pdm_dsr) { this->pdm_dsr_ = pdm_dsr; }
#endif

  /// Pre-roll: how many milliseconds of audio recorded before the activation are sent to the
  /// listeners the next time the microphone's consumer changes. 0 = disabled.
  /// The ring buffer stores the processed stream (after the DC offset correction) in PSRAM.
  void set_preroll(uint32_t preroll_ms) { this->preroll_ms_ = preroll_ms; }
  /// Arm the pre-roll: when the microphone's consumer changes (the new listener calls start(),
  /// or micro_wake_word leaves after it), the listeners first receive preroll_ms of audio
  /// recorded before the arm, followed by the live stream.
  /// Call from the on_wake_word_detected automation, before voice_assistant.start.
  /// Without a consumer change the arm cancels itself within ~5 seconds.
  void arm_preroll();
  /// True while previously recorded (replayed) audio is sent instead of the live stream.
  /// Used in on_data, so the wake word dataset collector is not fed with duplicates.
  bool is_replaying_preroll() const { return this->preroll_replaying_.load(); }

 protected:
  /// @brief Starts the I2S driver. Updates the ``audio_stream_info_`` member variable with the current setttings.
  /// @return True if succesful, false otherwise
  bool start_driver_();

  /// @brief Stops the I2S driver.
  void stop_driver_();

  /// @brief Attempts to correct a microphone DC offset; e.g., a microphones silent level is offset from 0. Applies a
  /// correction offset that is updated using an exponential moving average for all samples away from 0.
  /// @param data
  void fix_dc_offset_(std::vector<uint8_t> &data);

  size_t read_(uint8_t *buf, size_t len, uint32_t timeout_ms);

  /// @brief Sets the Microphone ``audio_stream_info_`` member variable to the configured I2S settings.
  void configure_stream_settings_();

  static void mic_task(void *params);

  // === Pre-roll: ring buffer of the processed stream (PSRAM) ===
  void preroll_allocate_();
  void preroll_append_(const uint8_t *data, size_t len);
  /// Skips everything recorded but not published yet (the publication resumes with the live audio).
  void preroll_drop_backlog_();
  void preroll_consume_arm_();
  void preroll_publish_(std::vector<uint8_t> &chunk);
  /// Every mic task cycle: the rewind on the consumer swap, then the arm expiry.
  void preroll_task_cycle_();

  SemaphoreHandle_t active_listeners_semaphore_{nullptr};
  EventGroupHandle_t event_group_{nullptr};

  TaskHandle_t task_handle_{nullptr};

  gpio_num_t din_pin_{I2S_GPIO_UNUSED};
  i2s_chan_handle_t rx_handle_;
#if SOC_I2S_SUPPORTS_PDM_RX
  i2s_pdm_dsr_t pdm_dsr_{I2S_PDM_DSR_8S};
#endif

  bool pdm_{false};
  bool correct_dc_offset_;
  aec::AECComponent *aec_{nullptr};
  bool locked_driver_{false};
  int32_t dc_offset_prev_input_{0};
  int32_t dc_offset_prev_output_;

  // --- Pre-roll ---
  uint32_t preroll_ms_{0};
  uint8_t *preroll_buf_{nullptr};
  size_t preroll_frame_bytes_{0};       // bytes per sample (all channels)
  size_t preroll_capacity_{0};          // ring capacity in samples (pre-roll + catch-up margin)
  size_t preroll_chunk_samples_{0};     // samples in one READ_DURATION_MS chunk
  size_t preroll_head_{0};              // write index (mic task only)
  size_t preroll_since_task_start_{0};  // samples recorded since the mic task started (saturating)
  size_t preroll_read_idx_{0};          // read index (mic task only)
  size_t preroll_backlog_{0};           // samples recorded but not published yet (mic task only)
  // Silence (samples) sent before the replay: the audio tract (AGC + VAD) is tuned for a
  // stream that starts with silence.
  size_t preroll_silence_left_{0};
  bool preroll_replay_active_{false};
  uint32_t preroll_replay_started_ms_{0};
  // Consumer swap: start()/stop() only count the listeners, the mic task is not restarted when
  // micro_wake_word is replaced by voice_assistant. The arm is consumed when the old listener
  // leaves after the new one has arrived: start() sets take_since_arm, stop() (micro_wake_word)
  // sets consume_request.
  std::atomic<bool> preroll_armed_{false};
  std::atomic<uint32_t> preroll_armed_ms_{0};
  std::atomic<bool> preroll_replaying_{false};
  std::atomic<bool> preroll_take_since_arm_{false};
  std::atomic<bool> preroll_consume_request_{false};
};

}  // namespace esphome::i2s_audio

#endif  // USE_ESP32
