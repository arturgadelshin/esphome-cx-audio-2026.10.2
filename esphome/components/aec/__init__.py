"""AEC (acoustic echo cancellation) with a *software* reference.

The echo canceller (SpeexDSP MDF, vendored as an ESP-IDF component) is fed with a
digital copy of the playback stream taken after the mixer by a ``speaker_tap``
and cancels that echo from the ``i2s_audio`` microphone right after the I2S read.
No hardware loopback / reference slot is needed, so all codec inputs stay free
for microphones.

yaml::

    speaker:
      - platform: speaker_tap
        id: aec_ref_tap
        output_speaker: external_speaker
        sample_rate: 48000
        bits_per_sample: 16
        num_channels: 1

    mixer_speaker:
      output_speaker: aec_ref_tap   # was: external_speaker
      ...

    aec:
      id: aec_hub
      reference_tap: aec_ref_tap
      filter_length_ms: 256
      reference_delay_ms: 0

    i2s_audio_microphone:
      aec: aec_hub
"""
from pathlib import Path

import esphome.codegen as cg
from esphome.components.esp32 import add_idf_component
import esphome.config_validation as cv
from esphome.components.speaker_tap.speaker import SpeakerTap
from esphome.const import CONF_ID
from esphome.types import ConfigType

CODEOWNERS = ["@arturgadelshin"]
# A speaker_tap platform instance must exist in the config (``reference_tap`` points to it)
DEPENDENCIES = ["speaker.speaker_tap"]

aec_ns = cg.esphome_ns.namespace("aec")
AECComponent = aec_ns.class_("AECComponent", cg.Component)

CONF_REFERENCE_TAP = "reference_tap"
CONF_FILTER_LENGTH_MS = "filter_length_ms"
CONF_REFERENCE_DELAY_MS = "reference_delay_ms"
CONF_DIAGNOSTICS = "diagnostics"
CONF_DIAGNOSTIC_INTERVAL_MS = "diagnostic_interval_ms"

CONFIG_SCHEMA = cv.All(
    cv.Schema(
        {
            cv.GenerateID(): cv.declare_id(AECComponent),
            # speaker_tap after the mixer (before the physical speaker)
            cv.Required(CONF_REFERENCE_TAP): cv.use_id(SpeakerTap),
            # Length of the modelled echo path after the playback anchor (the speaker
            # reports when each buffer actually sounds, so its ring buffer and DMA
            # latency are already excluded): codec/mic latency + acoustic tail.
            # Longer = more CPU/PSRAM (every 16 ms of filter is one more MDF
            # partition, which also streams through PSRAM every frame).
            cv.Optional(CONF_FILTER_LENGTH_MS, default=128): cv.int_range(16, 512),
            # How much *later* the reference is fed relative to the microphone
            # frame: shifts the reference window back by this many ms so the
            # filter does not spend taps on pure delay. Must stay below the
            # real echo delay (see the "echo delay" diagnostics) - 0 is always safe.
            cv.Optional(CONF_REFERENCE_DELAY_MS, default=0): cv.int_range(0, 500),
            cv.Optional(CONF_DIAGNOSTICS, default=True): cv.boolean,
            cv.Optional(CONF_DIAGNOSTIC_INTERVAL_MS, default=2000): cv.int_range(250, 60000),
        }
    ).extend(cv.COMPONENT_SCHEMA),
    cv.only_on_esp32,
)


async def to_code(config: ConfigType) -> None:
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)

    tap = await cg.get_variable(config[CONF_REFERENCE_TAP])
    cg.add(var.set_reference_tap(tap))
    cg.add(var.set_filter_length_ms(config[CONF_FILTER_LENGTH_MS]))
    cg.add(var.set_reference_delay_ms(config[CONF_REFERENCE_DELAY_MS]))
    cg.add(var.set_diagnostics(config[CONF_DIAGNOSTICS]))
    cg.add(var.set_diagnostic_interval_ms(config[CONF_DIAGNOSTIC_INTERVAL_MS]))

    # The microphone driver inserts the canceller when this is defined.
    cg.add_define("USE_AEC")

    # Vendored SpeexDSP (echo canceller only), built as an ESP-IDF component:
    # ESPHome copies only the component root into the build, so the C sources
    # live in their own directory and get their own include paths.
    # NOTE: the directory name must equal the component name — the IDF component
    # manager names local ("path:") dependencies after their directory.
    this_dir = Path(__file__).parent
    add_idf_component(name="esphome_aec_speexdsp", path=str(this_dir / "idf" / "esphome_aec_speexdsp"))
