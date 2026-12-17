"""Pulse timing, sampled definitions, and persistence through scanner preparation."""

import copy

import numpy as np
import pytest
import yaml

import _helios
from helios import (
    FullWaveformSettings,
    SampledPulse,
    Scanner,
    ScanningDevice,
    Survey,
    scanner_from_name,
)


def test_sampled_definition_units_ownership_and_immutability():
    offsets = np.array([-2e-9, 0, 3e-9])
    amplitudes = np.array([0.0, 4, 0])
    pulse = SampledPulse(offsets=offsets, amplitudes=amplitudes)
    offsets[:] = 0
    amplitudes[:] = 0
    assert pulse.offsets == pytest.approx((-2e-9, 0, 3e-9))
    assert pulse.amplitudes == (0, 1, 0)
    assert pulse.peak_offset is None
    assert pulse._cpp_object.evaluate(0) == 1
    with pytest.raises(AttributeError, match="immutable"):
        pulse.amplitudes = (0, 2, 0)
    with pytest.raises(TypeError):
        pulse.amplitudes[1] = 2
    assert copy.deepcopy(pulse) is pulse
    plateau = SampledPulse(
        offsets=["-2 ns", "0 ns", "3 ns", "7 ns"],
        amplitudes=[0, 2, 2, 0],
        peak_offset="1 ns",
    )
    assert plateau.peak_offset == pytest.approx(1e-9)
    assert plateau._cpp_object.evaluate(0) == pytest.approx(1)


@pytest.mark.parametrize(
    "kwargs",
    [
        {"offsets": [0], "amplitudes": [1]},
        {"offsets": [0, 1], "amplitudes": [1]},
        {"offsets": [0, 0], "amplitudes": [0, 1]},
        {"offsets": [1, 0], "amplitudes": [0, 1]},
        {"offsets": [0, float("inf")], "amplitudes": [0, 1]},
        {"offsets": [0, 1], "amplitudes": [float("nan"), 1]},
        {"offsets": [0, 1], "amplitudes": [-1, 1]},
        {"offsets": [0, 1], "amplitudes": [0, 0]},
        {"offsets": [0, 1], "amplitudes": [1, 1]},
        {"offsets": [0, 1, 2], "amplitudes": [1, 0, 1]},
        {"offsets": [0, 1], "amplitudes": [0, 1], "peak_offset": 0.5},
        {"offsets": [0, 1], "amplitudes": [0, 1], "peak_offset": float("inf")},
    ],
)
def test_invalid_sampled_definitions(kwargs):
    with pytest.raises(ValueError):
        SampledPulse(**kwargs)


@pytest.mark.parametrize("shallow", [False, True])
@pytest.mark.parametrize("explicit", [False, True])
def test_pulse_settings_yaml_and_cpp_roundtrip(tmp_path, shallow, explicit):
    pulse = SampledPulse(
        offsets=["-2 ns", "1 ns", "3 ns"],
        amplitudes=[0, 5, 0],
        peak_offset="1 ns" if explicit else None,
    )
    device = scanner_from_name("riegl_vz_400").device
    device.sampled_pulse = pulse
    device.pulse_shape = "sampled"
    path = device.to_yaml(tmp_path / "device.yaml", shallow=shallow)
    restored = ScanningDevice.from_yaml(path)
    for result in [
        restored,
        copy.deepcopy(device),
        ScanningDevice._from_cpp(device._cpp_object),
    ]:
        assert result.pulse_shape == "sampled"
        assert result.sampled_pulse.offsets == pytest.approx(pulse.offsets)
        assert result.sampled_pulse.amplitudes == pulse.amplitudes
        assert result.sampled_pulse.peak_offset == pulse.peak_offset
        assert result._cpp_object.sampled_pulse.evaluate(0) == pytest.approx(1)
    device.pulse_shape = "gamma"
    assert device.sampled_pulse is pulse
    device.pulse_shape = "sampled"
    with pytest.raises(ValueError, match="requires sampled_pulse"):
        device.sampled_pulse = None
    assert device.sampled_pulse is pulse


def test_peak_centered_settings_serialization_version(tmp_path):
    settings = FullWaveformSettings()
    assert not hasattr(_helios.GaussianPulse(4), "peak_offset")
    path = settings.to_yaml(tmp_path / "settings.yaml")
    data = yaml.safe_load(path.read_text())
    assert data["serialization_minor_version"] == 0
    assert "gaussian_mean" not in data["fields"]
    assert "correct_peak_offset" not in data["fields"]
    restored = FullWaveformSettings.from_yaml(path)
    assert not hasattr(restored, "pulse_shape")
    assert not hasattr(restored, "sampled_pulse")


def test_device_rejects_invalid_shape_before_mutation():
    device = scanner_from_name("riegl_vz_400").device
    for shape in ("sampled", "triangle"):
        with pytest.raises(ValueError):
            device.pulse_shape = shape
        assert device.pulse_shape == "gamma"


@pytest.mark.parametrize("shallow", [False, True])
def test_multichannel_xml_pulses_roundtrip(tmp_path, shallow):
    scanner = Scanner.from_xml("data/scanners_als.xml", "riegl_vq-1560i")
    first, second = scanner.channels
    first.sampled_pulse = SampledPulse(offsets=[0, 1e-9], amplitudes=[1, 0])
    first.pulse_shape = "sampled"
    second.pulse_shape = "gaussian"
    path = scanner.to_yaml(tmp_path / "scanner.yaml", shallow=shallow)
    restored = Scanner.from_yaml(path)
    for result in (copy.deepcopy(scanner), restored):
        assert result.channels[0].pulse_shape == "sampled"
        assert result.channels[0].sampled_pulse.amplitudes == (1, 0)
        assert result.channels[1].pulse_shape == "gaussian"
        result.channels[0].pulse_shape = "gamma"
        assert scanner.channels[0].pulse_shape == "sampled"


def test_multichannel_preparation_and_switching():
    scanner = Scanner.from_xml("data/scanners_als.xml", "riegl_vq-1560i")._cpp_object
    pulse = SampledPulse(offsets=[-2e-9, 1e-9, 4e-9], amplitudes=[0, 1, 0])
    device = scanner.channels[0]
    device.sampled_pulse = pulse._cpp_object
    device.pulse_shape = "sampled"
    settings = FullWaveformSettings()._to_cpp()
    scanner.set_fwf_settings(settings, 0)
    scanner.prepare_pulse(0)
    first = scanner.get_pulse_model(0)
    assert isinstance(first, _helios.SampledPulse)
    scanner.prepare_pulse(0)
    assert scanner.get_pulse_model(0).evaluate(0) == 1
    scanner.prepare_pulse(1)
    assert not isinstance(scanner.get_pulse_model(1), _helios.SampledPulse)
    device.pulse_shape = "gaussian"
    scanner.set_fwf_settings(settings, 0)
    scanner.prepare_pulse(0)
    assert scanner.get_pulse_model(0).evaluate(0) == pytest.approx(1)
    assert first.evaluate(0) == 1
    device.pulse_shape = "sampled"
    scanner.set_fwf_settings(settings, 0)
    scanner.prepare_pulse(0)
    assert isinstance(scanner.get_pulse_model(0), _helios.SampledPulse)


@pytest.mark.parametrize("shallow", [False, True])
def test_sampled_survey_copy_and_yaml(tmp_path, shallow):
    survey = Survey.from_xml("data/test/serialization_survey.xml")
    survey.scanner.device.sampled_pulse = SampledPulse(
        offsets=[-2e-9, 0, 4e-9], amplitudes=[0, 1, 0]
    )
    survey.scanner.device.pulse_shape = "sampled"
    copied = copy.deepcopy(survey)
    path = copied.to_yaml(tmp_path / "survey.yaml", shallow=shallow)
    restored = Survey.from_yaml(path)
    for item in [survey, copied, restored]:
        assert item.scanner.device.pulse_shape == "sampled"
        assert item.scanner.device.sampled_pulse.amplitudes == (0, 1, 0)
        assert item.scanner.device._cpp_object.sampled_pulse.evaluate(0) == 1


def test_sampled_shape_survives_survey_run(survey):
    survey.scanner.device.sampled_pulse = SampledPulse(
        offsets=[-4e-9, 1e-9, 8e-9], amplitudes=[0, 1, 0]
    )
    survey.scanner.device.pulse_shape = "sampled"
    for item in [survey, copy.deepcopy(survey)]:
        points, _ = item.run(
            num_threads=1, kdt_num_threads=1, kdt_geom_num_threads=1, progressbar="none"
        )
        assert len(points) > 0
        model = item.scanner._cpp_object.get_pulse_model()
        assert isinstance(model, _helios.SampledPulse)
        assert model.evaluate(0) == pytest.approx(1)


@pytest.mark.parametrize("selector", [None, 2])
def test_translated_definitions_have_identical_runtime(selector):
    first = _helios.SampledPulse([0, 2, 5], [0, 4, 0], selector)
    second = _helios.SampledPulse(
        [7, 9, 12], [0, 4, 0], None if selector is None else selector + 7
    )
    assert first.recording_bounds == pytest.approx(second.recording_bounds)
    for offset in np.linspace(-1, 1, 100):
        assert first.evaluate(offset) == pytest.approx(second.evaluate(offset))
    assert first.evaluate(0) == 1
    assert first.offsets_ns == [0, 2, 5]
    assert not hasattr(first, "peak_offset")


def test_tied_maxima_selection_and_unrepresentable_centering():
    for selector in [0, 2]:
        pulse = _helios.SampledPulse([0, 1, 2], [1, 0, 1], selector)
        assert pulse.evaluate(0) == 1
    with pytest.raises(ValueError):
        _helios.SampledPulse([0, 1, 2], [1, 0, 1], 1)
    with pytest.raises(ValueError):
        _helios.SampledPulse([-1e308, 0, 1], [1, 0, 0])
