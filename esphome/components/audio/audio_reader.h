#pragma once

#ifdef USE_ESP32

#include "audio.h"
#include "audio_transfer_buffer.h"

#include "esphome/components/ring_buffer/ring_buffer.h"

#include "esp_err.h"

#include <esp_http_client.h>

namespace esphome::audio {

enum class AudioReaderState : uint8_t {
  READING = 0,  // More data is available to read
  FINISHED,     // All data has been read and transferred
  FAILED,       // Encountered an error
};

class AudioReader {
  /*
   * @brief Class that facilitates reading a raw audio file.
   * Files can be read from flash (stored in a AudioFile struct) or from an http source.
   * The file data is sent to a ring buffer sink.
   */
 public:
  /// @brief Constructs an AudioReader object.
  /// The transfer buffer isn't allocated here, but only if necessary (an http source) in the start function.
  /// @param buffer_size Transfer buffer size in bytes.
  AudioReader(size_t buffer_size) : buffer_size_(buffer_size) {}
  ~AudioReader();

  /// @brief Adds a sink ring buffer for audio data. Takes ownership of the ring buffer in a shared_ptr
  /// @param output_ring_buffer weak_ptr of a shared_ptr of the sink ring buffer to transfer ownership
  /// @return  ESP_OK if successful, ESP_ERR_INVALID_STATE otherwise
  esp_err_t add_sink(const std::weak_ptr<ring_buffer::RingBuffer> &output_ring_buffer);

  /// @brief Starts reading an audio file from an http source. The transfer buffer is allocated here.
  /// @param uri Web url to the http file.
  /// @param file_type AudioFileType variable passed-by-reference indicating the type of file being read.
  /// @return ESP_OK if successful, an ESP_ERR* code otherwise.
  esp_err_t start(const std::string &uri, AudioFileType &file_type);

  /// @brief Starts reading an audio file from flash. No transfer buffer is allocated.
  /// @param audio_file AudioFile struct containing the file.
  /// @param file_type AudioFileType variable passed-by-reference indicating the type of file being read.
  /// @return ESP_OK
  esp_err_t start(const AudioFile *audio_file, AudioFileType &file_type);

  /// @brief Reads new file data from the source and sends to the ring buffer sink.
  /// @return AudioReaderState
  AudioReaderState read();

  /// @brief Zeroes the throughput counters (bytes read, time spent in the http read, time waiting for the sink).
  void reset_diagnostics();
  /// @brief Bytes received from the http source since the last reset_diagnostics().
  uint32_t get_diag_bytes() const { return this->diag_bytes_; }
  /// @brief Number of esp_http_client_read() calls since the last reset_diagnostics().
  uint32_t get_diag_recv_calls() const { return this->diag_recv_calls_; }
  /// @brief Microseconds spent inside esp_http_client_read() (blocking on the socket) since the last reset.
  uint32_t get_diag_recv_us() const { return this->diag_recv_us_; }
  /// @brief Microseconds spent moving data into the sink ring buffer (blocking when it is full) since the last reset.
  uint32_t get_diag_sink_us() const { return this->diag_sink_us_; }
  /// @brief Bytes currently held in the transfer buffer (not yet moved into the sink ring buffer).
  size_t get_buffered_bytes() const { return this->output_transfer_buffer_ ? this->output_transfer_buffer_->available() : 0; }

 protected:
  /// @brief Monitors the http client events to attempt determining the file type from the Content-Type header
  static esp_err_t http_event_handler(esp_http_client_event_t *evt);

  AudioReaderState file_read_();
  AudioReaderState http_read_();

  std::shared_ptr<ring_buffer::RingBuffer> file_ring_buffer_;
  std::unique_ptr<AudioSinkTransferBuffer> output_transfer_buffer_;
  void cleanup_connection_();

  size_t buffer_size_;
  uint32_t last_data_read_ms_;

  // Throughput diagnostics for the http source (only touched by the reader task).
  uint32_t diag_bytes_{0};
  uint32_t diag_recv_calls_{0};
  uint32_t diag_recv_us_{0};
  uint32_t diag_sink_us_{0};

  esp_http_client_handle_t client_{nullptr};

  const AudioFile *current_audio_file_{nullptr};
  AudioFileType audio_file_type_{AudioFileType::NONE};
  const uint8_t *file_current_{nullptr};
};
}  // namespace esphome::audio

#endif
