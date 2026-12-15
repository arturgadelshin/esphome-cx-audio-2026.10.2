/* ESPHome AEC: build configuration for the vendored SpeexDSP (Xiph, BSD).
 *
 * Included first by every speexdsp source file (force-included by the component's
 * CMakeLists; mdf.c also includes it via HAVE_CONFIG_H). Choices:
 *  - FLOATING_POINT: the ESP32-S3 has a single-precision FPU, the float build is
 *    both faster and better than the fixed-point one and does not use VLAs.
 *  - USE_KISS_FFT: the only FFT backend compiled in (kiss_fft.c / kiss_fftr.c).
 *  - EXPORT is empty, there is no symbol visibility prefix on ESP32.
 *    OUTSIDE_SPEEX is intentionally NOT defined: arch.h must pull in
 *    speex/speexdsp_types.h (the Xiph build does the same).
 *  - Allocations are routed to PSRAM: the MDF state for a 4096-tap filter is
 *    ~150 KB, far more than ESPHome can spare from internal SRAM, and the IDF
 *    heap only hands PSRAM to calloc() when CONFIG_SPIRAM_USE_MALLOC is set
 *    (ESPHome does not set it). Overriding the allocator here keeps the speex
 *    sources untouched.
 *  - Warnings/notifications are silenced: they would fprintf(stderr) from the
 *    real-time microphone task.
 */
#ifndef ESPhome_AEC_SPEEX_CONFIG_H
#define ESPhome_AEC_SPEEX_CONFIG_H

#define FLOATING_POINT
#define EXPORT
#define USE_KISS_FFT
#define VAR_ARRAYS
#define DISABLE_WARNINGS
#define DISABLE_NOTIFICATIONS
#define RELEASE

/* --- PSRAM allocator ------------------------------------------------------ */
#define OVERRIDE_SPEEX_ALLOC
#define OVERRIDE_SPEEX_ALLOC_SCRATCH
#define OVERRIDE_SPEEX_REALLOC
#define OVERRIDE_SPEEX_FREE
#define OVERRIDE_SPEEX_FREE_SCRATCH

#include <stdlib.h>
#include "esp_heap_caps.h"

/* speex_alloc must return zeroed memory (the speex contract). PSRAM first,
 * internal RAM as the fallback so a board without PSRAM still initialises. */
static inline void *speex_alloc(int size) {
  void *p = heap_caps_calloc((size_t) size, 1, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  if (p == NULL) {
    p = heap_caps_calloc((size_t) size, 1, MALLOC_CAP_8BIT);
  }
  return p;
}

/* Scratch space is only needed inside one speex call and need not be cleared. */
static inline void *speex_alloc_scratch(int size) {
  return heap_caps_malloc((size_t) size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
}

static inline void *speex_realloc(void *ptr, int size) {
  return heap_caps_realloc(ptr, (size_t) size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
}

static inline void speex_free(void *ptr) { heap_caps_free(ptr); }
static inline void speex_free_scratch(void *ptr) { heap_caps_free(ptr); }

/* --- Symbol namespace ------------------------------------------------------ *
 * micro_wake_word pulls in esphome__esp-micro-speech-features, which compiles its
 * own kiss_fft.c / kiss_fftr.c with the same global names -> "multiple definition"
 * at link time. Our copies get a speex_ prefix through macros, so the vendored
 * sources stay byte-identical to upstream. Must be in effect for every TU that
 * includes kiss_fft.h / kiss_fftr.h from this component (config.h is force-included
 * by the CMakeLists and included first by the sources themselves). */
#define kiss_fft_alloc speex_kiss_fft_alloc
#define kiss_fft_stride speex_kiss_fft_stride
#define kiss_fft speex_kiss_fft
#define kiss_fftr_alloc speex_kiss_fftr_alloc
#define kiss_fftr speex_kiss_fftr
#define kiss_fftri speex_kiss_fftri

#endif /* ESPhome_AEC_SPEEX_CONFIG_H */
