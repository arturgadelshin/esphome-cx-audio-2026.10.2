# Vendored SpeexDSP (Xiph.Org, BSD license, see COPYING) for the ESPHome `aec`
# component: only the echo canceller (MDF) and its dependencies are compiled.
#
# Shipped as an ESP-IDF component (registered from aec/__init__.py via
# add_idf_component) because ESPHome copies only the files in a component's
# root directory into the build tree.
#
# config.h (included first by every source through HAVE_CONFIG_H) selects the
# floating-point build, the KISS FFT backend and the PSRAM allocator.
idf_component_register(
    SRCS
        "mdf.c"
        "fftwrap.c"
        "kiss_fft.c"
        "kiss_fftr.c"
    INCLUDE_DIRS
        "."
        "include"
)

# config.h is force-included into every translation unit: not all upstream files
# honour HAVE_CONFIG_H (kiss_fft.c does not), but all of them need FLOATING_POINT
# (arch.h refuses to compile without it) and the PSRAM allocator overrides that
# must be visible before os_support.h.
target_compile_options(${COMPONENT_LIB} PRIVATE
    "-include" "${CMAKE_CURRENT_LIST_DIR}/config.h"
    # Upstream code, compiled as-is: keep its warnings non-fatal.
    -Wno-error
)
