#pragma once

#ifdef USE_ESP32

#include "esphome/components/audio/audio.h"
#include "esphome/components/speaker_tap/speaker/speaker_tap.h"
#include "esphome/core/component.h"
#include "esphome/core/helpers.h"

#include <atomic>
#include <cstdint>
#include <freertos/FreeRTOS.h>
#include <stddef.h>

struct SpeexEchoState_;

namespace esphome::aec {

/// Downsampler потока воспроизведения (16/32/48 кГц, 1-2 канала, 16/32 бит)
/// в программный референс AEC: 16 кГц, mono, int16. Определение в aec.cpp.
struct ReferenceResampler;

/// AEC с программным референсом (SpeexDSP MDF).
///
/// Референс берётся из speaker-цепочки (speaker_tap после микшера, перед
/// физическим спикером) и складывается в последовательный FIFO 16 кГц в порядке
/// приёма. Задача микрофона для каждого кадра 16 мс берёт из FIFO референс того
/// же временного окна и вызывает speex_echo_cancellation(). Сам компонент не
/// владеет ни микрофоном, ни спикером: драйвер микрофона вызывает
/// process_microphone_data() (i2s_audio microphone: aec: <id>).
///
/// Модель задержки: время приёма чанка спикером ≠ время его звучания (кольцо
/// спикера заполняется рывками, заполненность 0–100 мс). Поэтому таймлайн FIFO
/// задаёт сам спикер: его audio_output_callback подтверждает «N кадров сыграно
/// к моменту T» (lockstep с DMA, буферы по 10 мс) — это якорь, между якорями
/// время идёт линейно по частоте. Фильтр моделирует оставшуюся постоянную
/// задержку (DMA + тракт микрофона), reference_delay_ms лишь сдвигает окно
/// референса назад, чтобы не тратить отводы фильтра на чистую задержку.
/// Истинная задержка показывается диагностикой (кросс-корреляция и максимум
/// импульсной характеристики). До первого подтверждения нового потока
/// референс = тишина.
class AECComponent : public Component {
 public:
  void setup() override;
  void loop() override;
  void dump_config() override;

  void set_reference_tap(speaker_tap::SpeakerTap *tap) { this->reference_tap_ = tap; }
  void set_filter_length_ms(uint32_t ms) { this->filter_length_ms_ = ms; }
  void set_reference_delay_ms(uint32_t ms) { this->reference_delay_ms_ = ms; }
  /// RMS референса кадра, с которого кадр считается «спикер звучит» (статистика ERLE).
  void set_far_end_rms_min(uint32_t rms) {
    this->far_end_rms_min_ = rms;
    // энергия кадра при таком RMS: rms² × FRAME (сумма квадратов 256 сэмплов)
    this->far_end_frame_energy_ = static_cast<uint64_t>(rms) * rms * FRAME;
  }
  void set_correlation_ref_rms_min(uint32_t rms) { this->correlation_ref_rms_min_ = rms; }
  void set_correlation_mic_rms_min(uint32_t rms) { this->correlation_mic_rms_min_ = rms; }
  void set_diagnostics(bool diagnostics) { this->diagnostics_ = diagnostics; }
  void set_diagnostic_interval_ms(uint32_t ms) { this->diagnostic_interval_ms_ = ms; }

  /// Хук драйвера микрофона (из задачи микрофона сразу после чтения кадра I2S,
  /// до DC-фильтра/пре-ролла/АРУ): подавляет эхо в целых кадрах по 16 мс прямо
  /// в ``data``. ``frame_end_time_us`` — время возврата из read (последний
  /// сэмпл кадра захвачен не позже). Формат: 16 кГц, 1 канал, 16 или 32 бита
  /// на сэмпл (значащие — старшие 16). Кадры другого размера пропускаются как есть.
  void process_microphone_data(uint8_t *data, size_t length, const audio::AudioStreamInfo &stream_info,
                               int64_t frame_end_time_us);

  bool is_ready() const { return this->echo_state_ != nullptr; }

  // Диагностика (для lambda/автоматизаций)
  /// Оценка задержки эха относительно референса (кросс-корреляция), мс; -1 — нет данных.
  int get_estimated_delay_ms() const { return this->delay_corr_ms_.load(); }
  /// Позиция максимума импульсной характеристики адаптивного фильтра, мс; -1 — нет данных.
  int get_filter_delay_ms() const { return this->delay_filter_ms_.load(); }
  /// Подавление эха (ERLE) за последний диагностический интервал, дБ.
  float get_erle_db() const { return this->erle_db_x10_.load() / 10.0f; }

 protected:
  static constexpr int FRAME = 256;       // сэмплов в кадре = 16 мс @ 16 кГц
  static constexpr int RATE = 16000;

  void allocate_();
  /// Оценка размера состояния Speex MDF (байты) для заданного числа блоков.
  static size_t speex_state_bytes_estimate_(int partitions);
  /// true, если блок такого размера можно взять целиком (PSRAM, затем SRAM).
  /// Speex аллокации не проверяет, поэтому перед speex_echo_state_init убеждаемся,
  /// что память есть — иначе он пишет по NULL и устройство падает.
  bool speex_memory_ok_(int partitions);
  /// Приёмник референса: вызывается тапом из задачи источника (микшера).
  void push_reference_(const uint8_t *data, size_t length, int64_t end_time_us, const audio::AudioStreamInfo &stream_info);
  /// Настраивает ресемплер под формат потока (вызывается из задачи источника).
  bool configure_resampler_(const audio::AudioStreamInfo &stream_info);
  /// Кладёт сэмплы 16 кГц в FIFO (samples == nullptr — тишина). Задача источника.
  void fifo_write_(const int16_t *samples, size_t count);
  /// Чанк референса потерян: кладёт эквивалентную тишину, сохраняя согласование
  /// позиций FIFO со счётчиком кадров спикера. Задача источника.
  void drop_reference_chunk_(size_t frames);
  /// Подтверждение спикера (задача спикера): ``frames`` кадров выходного формата
  /// закончили звучать в момент ``time_us`` — переякоривает таймлайн FIFO.
  void playback_progress_(uint32_t frames, int64_t time_us);
  /// Тап сообщил о start()/stop() своего выхода (задача источника).
  void on_output_started_();
  void on_output_stopped_();
  /// Якорь недействителен до следующего подтверждения спикера (референс = тишина).
  void invalidate_anchor_();
  /// Копирует референс окна [end_time_us - 16 мс, end_time_us) в out (256 сэмплов);
  /// чего в FIFO нет — тишина. Возвращает число сэмплов, которых там уже нет
  /// (перезаписаны — таймлайн отстал более чем на ёмкость FIFO); в ``starved``
  /// — сколько сэмплов окна спикер ещё не принял (микшер не успел / конец потока:
  /// спикер в это время выводит тишину, так что референс — правильно — нулевой).
  size_t copy_reference_(int64_t end_time_us, int16_t *out, size_t &starved);
  /// Обрабатывает один кадр микрофона (256 сэмплов) с референсом ref_frame_.
  /// Возвращает false, если кадр оставлен нетронутым (нулевой референс).
  bool process_frame_(int16_t *frame_inout, int64_t frame_end_time_us);
  void probe_filter_delay_();
  void report_diagnostics_(uint32_t now_ms);
  /// Конечный автомат пошаговой кросс-корреляции (распределён по вызовам loop()).
  void correlation_step_();

  /// Округление вниз для отрицательных тоже (std division truncates toward zero).
  static int64_t div_floor_(int64_t a, int64_t b) {
    int64_t q = a / b;
    return ((a % b) != 0 && ((a < 0) != (b < 0))) ? q - 1 : q;
  }

  speaker_tap::SpeakerTap *reference_tap_{nullptr};

  uint32_t filter_length_ms_{128};
  uint32_t reference_delay_ms_{0};
  // Уровни (RMS int16, 0..32767) — из конфига; на подавление эха не влияют,
  // только на то, какие кадры попадают в статистику и когда считается корреляция.
  uint32_t far_end_rms_min_{200};          // «спикер звучит»: кадры для ERLE / far_end
  uint64_t far_end_frame_energy_{200ULL * 200ULL * FRAME};
  uint32_t correlation_ref_rms_min_{200};  // пороги запуска кросс-корреляции задержки
  uint32_t correlation_mic_rms_min_{15};
  bool diagnostics_{true};
  uint32_t diagnostic_interval_ms_{2000};

  SpeexEchoState_ *echo_state_{nullptr};
  int filter_partitions_{0};
  // Скретч задачи источника (микшера)
  ReferenceResampler *resampler_{nullptr};
  int16_t *mono_chunk_{nullptr};         // входные сэмплы одного чанка (mono int16)
  size_t mono_chunk_capacity_{0};
  int16_t *resampled_chunk_{nullptr};    // тот же чанк после даунсэмплинга
  size_t resampled_chunk_capacity_{0};
  // Остаток байтов (< 1 кадра) от предыдущего play() выхода — см. push_reference_
  uint8_t ref_pending_[8];
  uint8_t ref_pending_n_{0};
  int16_t *raw_chunk_{nullptr};          // [pending + data] одним куском, когда pending непуст
  size_t raw_chunk_capacity_{0};

  // FIFO референса (PSRAM): последовательный поток 16 кГц в порядке приёма спикером.
  // Позиция p = p-й по счёту сэмпл. Единственный писатель — задача источника;
  // читатель — задача микрофона. Данные кладутся по мере приёма, а их ВРЕМЯ
  // звучания даёт якорь: спикер подтверждает «N кадров сыграно к моменту T»,
  // и позиция played_pos играет в anchor_time; дальше — линейно по частоте.
  // Это точнее времени приёма: кольцо спикера принимает данные рывками, и
  // заполненность (0–100 мс) иначе попала бы в дрожание таймлайна.
  static constexpr size_t FIFO_SIZE = 16384;  // сэмплов = 1024 мс
  static constexpr size_t FIFO_MASK = FIFO_SIZE - 1;
  int16_t *fifo_{nullptr};
  // 64-битные std::atomic на Xtensa не линкуются (в тулчейне нет __atomic_*_8) —
  // позиция защищена anchor_mux_: пишёт задача источника, читает задача микрофона.
  int64_t fifo_write_pos_{0};   // всего записано сэмплов

  // Якорь воспроизведения. Пишут задача источника и задача спикера (под спин-блокировкой),
  // читает задача микрофона. valid=false — подтверждений ещё не было → референс = тишина.
  struct PlayAnchor {
    int64_t pos{0};       // FIFO-позиция первого ещё не сыгранного сэмпла
    int64_t time_us{0};   // момент, к которому всё до pos сыграно
    bool valid{false};
  };
  portMUX_TYPE anchor_mux_ = portMUX_INITIALIZER_UNLOCKED;
  PlayAnchor anchor_{};
  // Счётчики подтверждений спикера (только задача спикера): кадров выходного формата
  // сыграно всего и на момент начала текущего потока; позиция FIFO =
  // stream_start_pos_ + (played - base) * 16000 / in_rate.
  int64_t played_frames_total_{0};
  int64_t stream_frames_base_{0};
  std::atomic<int32_t> in_rate_{0};  // частота потока, установленная задачей источника
  // Остановка выхода: данные, принятые после неё, — новый поток. stop_pending_ ставит
  // on_output_stopped_(), потребляет push_reference_ (задача источника); rebase_armed_
  // затем потребляет первый подтвердившийся кадр нового потока (задача спикера).
  std::atomic<bool> stop_pending_{false};
  std::atomic<bool> rebase_armed_{false};
  int64_t stream_start_pos_{0};

  // Скретч задачи микрофона
  int16_t mic_frame_[FRAME];
  int16_t ref_frame_[FRAME];
  int16_t out_frame_[FRAME];

  // Статистика за диагностический интервал: пишет задача микрофона, читает и
  // обнуляет loop() — под stats_mux_ (64-битные счётчики, см. fifo_write_pos_).
  struct Stats {
    uint64_t sum_ref_energy{0};      // все кадры
    uint64_t sum_mic_far_energy{0};  // только кадры с активным референсом
    uint64_t sum_out_far_energy{0};
    uint64_t sum_process_us{0};  // время speex_echo_cancellation
    uint32_t frames_processed{0};
    uint32_t frames_passthrough{0};  // кадры с нулевым референсом (фильтр не запускался)
    uint32_t frames_far_end{0};
    uint32_t ref_missed_samples{0};   // перезаписано в FIFO (таймлайн отстал > 1 с)
    uint32_t ref_starved_samples{0};  // спикер ещё не принял (underrun / конец потока)
    uint32_t frames_skipped{0};
    uint32_t max_process_us{0};
  };
  portMUX_TYPE stats_mux_ = portMUX_INITIALIZER_UNLOCKED;
  Stats stats_{};
  // Результаты диагностики (32-битные атомики — читаются извне через геттеры)
  std::atomic<int32_t> delay_corr_ms_{-1};
  std::atomic<int32_t> delay_filter_ms_{-1};
  std::atomic<int32_t> erle_db_x10_{-1000};
  std::atomic<int32_t> corr_quality_x100_{-1};
  uint32_t next_filter_probe_frame_{0};
  uint32_t frame_counter_{0};
  uint32_t silent_ref_streak_{0};  // только задача микрофона

  // История референса и микрофона ДО AEC для кросс-корреляции (по ~1 с, PSRAM).
  // Пишет задача микрофона, читает loop(). Размер — степень 2 (индексация через маску).
  static constexpr size_t HIST_SIZE = 16384;
  int16_t *hist_ref_{nullptr};
  int16_t *hist_mic_{nullptr};
  uint64_t hist_head_{0};  // всего записанных сэмплов (под stats_mux_)
  int32_t *impulse_response_{nullptr};  // M * FRAME (задача микрофона)

  // Пошаговая кросс-корреляция: децимация ×4 (4 кГц, 1 сэмпл = 0.25 мс),
  // окно 0.5 с, лаги -100..800 сэмплов (-25..200 мс). Отрицательный лаг (эхо раньше
  // референса) физически невозможен — он ловит референс, поданный слишком поздно.
  static constexpr size_t CORR_DECIM = 4;
  static constexpr size_t CORR_WINDOW = 8000 / CORR_DECIM;  // 2000 сэмплов = 0.5 с
  static constexpr int32_t CORR_MIN_LAG = -100;
  static constexpr int32_t CORR_MAX_LAG = 800;
  // За один вызов loop(): 50 лагов × 2000 MAC (32-битные умножения, накопитель
  // int64) ≈ 2–4 мс на задаче loop; весь поиск — 18 шагов
  static constexpr int32_t CORR_LAGS_PER_STEP = 50;
  // Корреляция запускается только если в окне есть и референс, и эхо в микрофоне
  // (RMS после децимации) — пороги correlation_*_rms_min_ из конфига. Порог
  // микрофона по умолчанию низкий: на S3-Box эхо даёт RMS 20–40, а порог 50
  // оставлял в логе результат последнего окна, где говорил пользователь.
  // Спикер молчит (нет подтверждений кадров) дольше — конец потока или длинный
  // underrun; «не принято спикером» после этого не считаем (starved).
  static constexpr int64_t SPEAKER_IDLE_US = 100000;
  int16_t *corr_ref_{nullptr};
  int16_t *corr_mic_{nullptr};
  int32_t corr_lag_{CORR_MIN_LAG};  // текущий лаг; CORR_MIN_LAG-1 — окно ещё не скопировано
  int32_t corr_best_lag_{0};
  double corr_best_{0.0};
  double corr_ref_sq_{0.0};
  double corr_mic_sq_{0.0};
  bool corr_active_{false};
  uint32_t last_diag_ms_{0};
  uint32_t last_report_ms_{0};
  bool format_error_reported_{false};
  bool alloc_error_reported_{false};
};

}  // namespace esphome::aec

#endif  // USE_ESP32
