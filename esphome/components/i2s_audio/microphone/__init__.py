from esphome import pins
import esphome.codegen as cg
from esphome.components import audio, esp32, microphone
from esphome.components.adc import validate_adc_pin
import esphome.config_validation as cv
from esphome.const import (
    CONF_BITS_PER_SAMPLE,
    CONF_CHANNEL,
    CONF_ID,
    CONF_NUM_CHANNELS,
    CONF_SAMPLE_RATE,
)
from esphome.types import ConfigType

from .. import (
    CONF_ADC_TYPE,
    CONF_I2S_DIN_PIN,
    CONF_LEFT,
    CONF_MONO,
    CONF_PDM,
    CONF_PDM_DSR,
    CONF_RIGHT,
    CONF_STEREO,
    I2SAudioIn,
    i2s_audio_component_schema,
    i2s_audio_ns,
    register_i2s_audio_component,
    validate_mclk_divisible_by_3,
)

CODEOWNERS = ["@jesserockz"]
DEPENDENCIES = ["i2s_audio"]

CONF_ADC_PIN = "adc_pin"
CONF_CORRECT_DC_OFFSET = "correct_dc_offset"
CONF_PREROLL = "preroll"
CONF_AEC = "aec"

I2SAudioMicrophone = i2s_audio_ns.class_(
    "I2SAudioMicrophone", I2SAudioIn, microphone.Microphone, cg.Component
)

INTERNAL_ADC_VARIANTS = [esp32.VARIANT_ESP32]
PDM_VARIANTS = [esp32.VARIANT_ESP32, esp32.VARIANT_ESP32S3, esp32.VARIANT_ESP32P4]

i2s_pdm_dsr_t = cg.global_ns.enum("i2s_pdm_dsr_t")
I2S_PDM_DSR = {
    8: i2s_pdm_dsr_t.I2S_PDM_DSR_8S,
    16: i2s_pdm_dsr_t.I2S_PDM_DSR_16S,
}


def _validate_esp32_variant(config: ConfigType) -> ConfigType:
    variant = esp32.get_esp32_variant()
    if config[CONF_ADC_TYPE] == "external":
        if config[CONF_PDM] and variant not in PDM_VARIANTS:
            raise cv.Invalid(f"{variant} does not support PDM")
        if (
            variant == esp32.VARIANT_ESP32
            and config.get(CONF_BITS_PER_SAMPLE) == 8
            and config.get(CONF_CHANNEL) in (CONF_LEFT, CONF_RIGHT)
        ):
            raise cv.Invalid("8-bit mono mode is not supported on ESP32")
        return config
    if config[CONF_ADC_TYPE] == "internal":
        if variant not in INTERNAL_ADC_VARIANTS:
            raise cv.Invalid(f"{variant} does not have an internal ADC")
        return config
    raise NotImplementedError


def _validate_channel(config: ConfigType) -> ConfigType:
    if config[CONF_CHANNEL] == CONF_MONO:
        raise cv.Invalid(f"I2S microphone does not support {CONF_MONO}.")
    return config


def _set_num_channels_from_config(config: ConfigType) -> ConfigType:
    if config[CONF_CHANNEL] in (CONF_LEFT, CONF_RIGHT):
        config[CONF_NUM_CHANNELS] = 1
    else:
        config[CONF_NUM_CHANNELS] = 2

    return config


def _set_stream_limits(config: ConfigType) -> ConfigType:
    audio.set_stream_limits(
        min_bits_per_sample=config.get(CONF_BITS_PER_SAMPLE),
        max_bits_per_sample=config.get(CONF_BITS_PER_SAMPLE),
        min_channels=config.get(CONF_NUM_CHANNELS),
        max_channels=config.get(CONF_NUM_CHANNELS),
        min_sample_rate=config.get(CONF_SAMPLE_RATE),
        max_sample_rate=config.get(CONF_SAMPLE_RATE),
    )(config)

    return config


def _validate_aec_id(value):
    # Lazy import: the `aec` component is only importable when it is among the
    # loaded (external) components, i.e. when the user actually configures it.
    try:
        from esphome.components.aec import AECComponent
    except ImportError:
        if value == cv.SCHEMA_EXTRACT:
            return cg.Component  # the UI editor only needs "some" id type
        raise cv.Invalid(
            "The 'aec' component is not available; add 'aec' to external_components"
        ) from None
    return cv.use_id(AECComponent)(value)


def _validate_aec_settings(config: ConfigType) -> ConfigType:
    if CONF_AEC not in config:
        return config
    # The canceller works on 16 kHz mono int16 frames of 256 samples (16 ms);
    # 32-bit I2S slots are accepted with the sample in the upper 16 bits.
    if config[CONF_SAMPLE_RATE] != 16000:
        raise cv.Invalid(f"{CONF_AEC} requires {CONF_SAMPLE_RATE}: 16000")
    if config[CONF_BITS_PER_SAMPLE] not in (16, 32):
        raise cv.Invalid(f"{CONF_AEC} requires bits_per_sample: 16bit or 32bit")
    if config[CONF_CHANNEL] == CONF_STEREO:
        raise cv.Invalid(f"{CONF_AEC} requires a mono channel ({CONF_LEFT} or {CONF_RIGHT})")
    return config


BASE_SCHEMA = microphone.MICROPHONE_SCHEMA.extend(
    i2s_audio_component_schema(
        I2SAudioMicrophone,
        default_sample_rate=16000,
        default_channel=CONF_RIGHT,
        default_bits_per_sample="32bit",
    ).extend(
        {
            cv.Optional(CONF_CORRECT_DC_OFFSET, default=False): cv.boolean,
            # Pre-roll: how many milliseconds of audio recorded before the activation (wake word)
            # are sent to the listeners the next time the microphone's consumer changes.
            # 0 (default) = disabled. The ring buffer lives in PSRAM.
            # Armed by calling id(<mic>).arm_preroll() from the on_wake_word_detected
            # automation before voice_assistant.start; the replay starts when the new listener
            # calls start() (or the old one leaves).
            cv.Optional(CONF_PREROLL, default="0ms"): cv.positive_time_period_milliseconds,
            # Acoustic echo cancellation with a software reference (component `aec`):
            # the echo of the device's own speech is removed from the microphone
            # right after the I2S read, before the pre-roll and the listeners.
            cv.Optional(CONF_AEC): _validate_aec_id,
        }
    )
).extend(cv.COMPONENT_SCHEMA)

CONFIG_SCHEMA = cv.All(
    cv.typed_schema(
        {
            "internal": BASE_SCHEMA.extend(
                {
                    cv.Required(CONF_ADC_PIN): validate_adc_pin,
                }
            ),
            "external": BASE_SCHEMA.extend(
                {
                    cv.Required(CONF_I2S_DIN_PIN): pins.internal_gpio_input_pin_number,
                    cv.Optional(CONF_PDM, default=False): cv.boolean,
                    cv.Optional(CONF_PDM_DSR, default=8): cv.enum(
                        I2S_PDM_DSR, int=True
                    ),
                }
            ),
        },
        key=CONF_ADC_TYPE,
    ),
    _validate_esp32_variant,
    _validate_channel,
    _set_num_channels_from_config,
    _set_stream_limits,
    _validate_aec_settings,
    validate_mclk_divisible_by_3,
)


def _final_validate(config: ConfigType) -> None:
    if config[CONF_ADC_TYPE] == "internal":
        raise cv.Invalid(
            "Internal ADC is no longer supported. Use an external I2S microphone instead."
        )


FINAL_VALIDATE_SCHEMA = _final_validate


async def to_code(config: ConfigType) -> None:
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)
    await register_i2s_audio_component(var, config)
    await microphone.register_microphone(var, config)

    cg.add(var.set_din_pin(config[CONF_I2S_DIN_PIN]))
    cg.add(var.set_pdm(config[CONF_PDM]))
    if esp32.get_esp32_variant() in PDM_VARIANTS:
        cg.add(var.set_pdm_dsr(config[CONF_PDM_DSR]))

    cg.add(var.set_correct_dc_offset(config[CONF_CORRECT_DC_OFFSET]))
    cg.add(var.set_preroll(config[CONF_PREROLL]))

    if CONF_AEC in config:
        from esphome.components.aec import AECComponent  # noqa: F401  (validated above)

        aec = await cg.get_variable(config[CONF_AEC])
        cg.add(var.set_aec(aec))
