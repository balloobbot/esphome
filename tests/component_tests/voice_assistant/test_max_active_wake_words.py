"""Test max_active_wake_words validation and C++ generation."""

from collections.abc import Callable
import json
from pathlib import Path

import pytest

from esphome.components.voice_assistant import CONFIG_SCHEMA
import esphome.config_validation as cv
from esphome.const import PlatformFramework
from tests.component_tests.types import SetCoreConfigCallable

MANIFEST = {
    "type": "micro",
    "model": "hey_jarvis.tflite",
    "author": "someone",
    "version": 2,
    "wake_word": "hey jarvis",
    "trained_languages": ["en"],
    "micro": {
        "feature_step_size": 10,
        "tensor_arena_size": 30000,
        "probability_cutoff": 0.97,
        "sliding_window_size": 5,
        "minimum_esphome_version": "2024.7.0",
    },
}

BASE_CONFIG = """esphome:
  name: test-voice-assistant
esp32:
  board: esp32dev
  framework:
    type: esp-idf
wifi:
  ssid: test-network
api:
i2s_audio:
  i2s_lrclk_pin: GPIO25
  i2s_bclk_pin: GPIO26
microphone:
  - platform: i2s_audio
    id: test_mic
    adc_type: external
    i2s_din_pin: GPIO34
"""

MICRO_WAKE_WORD_CONFIG = """micro_wake_word:
  id: test_mww
  microphone: test_mic
  models:
    - model: models/hey_jarvis.json
"""


def _write_config(tmp_path: Path, micro_wake_word: bool, limit: int | None) -> Path:
    (tmp_path / "models").mkdir()
    (tmp_path / "models" / "hey_jarvis.tflite").write_bytes(b"fake model")
    (tmp_path / "models" / "hey_jarvis.json").write_text(json.dumps(MANIFEST))
    config = tmp_path / "voice_assistant.yaml"
    config.write_text(
        BASE_CONFIG
        + (MICRO_WAKE_WORD_CONFIG if micro_wake_word else "")
        + "voice_assistant:\n  microphone: test_mic\n"
        + ("  micro_wake_word: test_mww\n" if micro_wake_word else "")
        + (f"  max_active_wake_words: {limit}\n" if limit is not None else "")
    )
    return config


@pytest.mark.parametrize("limit", [None, 1, 3])
def test_max_active_wake_words_codegen(
    limit: int | None,
    tmp_path: Path,
    generate_main: Callable[[Path], str],
) -> None:
    main = generate_main(_write_config(tmp_path, micro_wake_word=True, limit=limit))
    if limit is None:
        assert "set_max_active_wake_words(" not in main
    else:
        assert f"set_max_active_wake_words({limit});" in main


@pytest.mark.parametrize(
    "config",
    [
        {"max_active_wake_words": 2},
        {"micro_wake_word": "test_mww", "max_active_wake_words": 0},
    ],
)
def test_max_active_wake_words_invalid(
    config: dict[str, str | int], set_core_config: SetCoreConfigCallable
) -> None:
    set_core_config(PlatformFramework.ESP32_IDF)
    with pytest.raises(cv.Invalid):
        CONFIG_SCHEMA(config)
