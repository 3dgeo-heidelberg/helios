import copy
import pytest
import numpy as np
from dataclasses import dataclass

import helios.scanner as scanner_module
from helios.platforms import tripod, PlatformSettings, StaticPlatformSettings
from helios.scene import ScenePart, StaticScene
from helios.settings import ExecutionSettings, OutputFormat
from helios.scanner import *
from helios.survey import Survey
from helios.utils import find_file, set_rng_seed
from helios import HeliosException


def test_preinstantiated_scanners():
    for scanner_name in list_scanners():
        scanner_factory = getattr(scanner_module, scanner_name)
        assert isinstance(scanner_factory(), Scanner)


def test_list_scanners_matches_registry():
    assert list_scanners() == list(scanner_module.SCANNER_REGISTRY.keys())
    assert all(
        callable(factory) for factory in scanner_module.SCANNER_REGISTRY.values()
    )
    assert all(
        factory is getattr(scanner_module, name)
        for name, factory in scanner_module.SCANNER_REGISTRY.items()
    )


def test_scanner_from_name():
    for scanner_name in list_scanners():
        scanner = scanner_from_name(scanner_name)
        assert isinstance(scanner, Scanner)
        assert not getattr(scanner, "_is_loaded_from_xml", False)
        assert scanner._cpp_object.id == ""
        assert scanner._cpp_object.name == "Unnamed Asset"


def test_scanner_from_name_invalid():
    with pytest.raises(ValueError, match="Unknown scanner"):
        scanner_from_name("not-a-valid-scanner")


def test_scanneer_flag_from_xml_set():
    from helios.utils import is_xml_loaded

    scanner = Scanner.from_xml("data/scanners_als.xml", scanner_id="leica_als50")
    assert is_xml_loaded(scanner)


def test_scanner_xml_visibility_is_converted_to_meters(tmp_path):
    scanner_xml = find_file("data/scanners_als.xml").read_text()
    scanner_xml = scanner_xml.replace(
        '<scanner  id                  = "leica_als50"',
        '<scanner  atmosphericVisibility_km = "12.5"\n'
        '          id                  = "leica_als50"',
        1,
    )
    scanner_file = tmp_path / "scanners.xml"
    scanner_file.write_text(scanner_xml)

    scanner = Scanner.from_xml(scanner_file, scanner_id="leica_als50")
    assert scanner.device.atmospheric_visibility == 12_500.0


def test_scanner_settings_clone_and_deepcopy():
    settings = ScannerSettings(
        pulse_frequency=1200,
        scan_frequency=30,
        head_rotation="12 deg/s",
    )
    settings._is_loaded_from_xml = True
    settings.runtime_note = "temporary"

    for copied in (settings.clone(), copy.deepcopy(settings)):
        assert copied is not settings
        assert copied.pulse_frequency == 1200
        assert copied.scan_frequency == 30
        assert copied.head_rotation == settings.head_rotation
        assert not hasattr(copied, "_is_loaded_from_xml")
        assert not hasattr(copied, "runtime_note")
        assert copied._provided_fields == settings._provided_fields

        copied.pulse_frequency = 2000
        assert settings.pulse_frequency == 1200

        survey = Survey(
            scanner=riegl_vz_400(),
            platform=tripod(),
            scene=StaticScene(
                scene_parts=[ScenePart.from_obj("data/sceneparts/basic/box/box100.obj")]
            ),
        )
        survey.add_leg(
            scanner_settings=copied,
            x=0,
            y=0,
            z=0,
            rotation_start_angle="0 deg",
            rotation_stop_angle="10 deg",
        )
        points, trajectory = survey.run(
            format=OutputFormat.NPY, execution_settings=ExecutionSettings(num_threads=1)
        )
        assert points.shape[0] > 0
        assert trajectory.shape[0] > 0


def test_scanner_clone_and_deepcopy():
    for copy_fn in (lambda s: s.clone(), copy.deepcopy):
        scanner = riegl_vz_400()
        scanner.runtime_note = "temporary"
        copied = copy_fn(scanner)

        assert copied is not scanner
        assert copied._cpp_object is not scanner._cpp_object
        if scanner._cpp_object.platform is None:
            assert copied._cpp_object.platform is None
        else:
            assert copied._cpp_object.platform is not scanner._cpp_object.platform
        assert copied._cpp_object.detector is not scanner._cpp_object.detector
        assert not hasattr(copied, "runtime_note")

        def run_with(scanner_obj):
            survey = Survey(
                scanner=scanner_obj,
                platform=tripod(),
                scene=StaticScene(
                    scene_parts=[
                        ScenePart.from_obj("data/sceneparts/basic/box/box100.obj")
                    ]
                ),
            )
            survey.add_leg(
                scanner_settings=ScannerSettings(
                    pulse_frequency=2000,
                    scan_angle="20 deg",
                    head_rotation="10 deg/s",
                    rotation_start_angle="0 deg",
                    rotation_stop_angle="10 deg",
                    scan_frequency=120,
                ),
                x=0,
                y=0,
                z=0,
            )
            return survey.run(
                format=OutputFormat.NPY,
                execution_settings=ExecutionSettings(num_threads=1),
            )

        set_rng_seed(42)
        points, trajectory = run_with(scanner)
        set_rng_seed(42)
        copied_points, copied_trajectory = run_with(copied)

        np.testing.assert_array_equal(points, copied_points)
        np.testing.assert_array_equal(trajectory, copied_trajectory)


@pytest.mark.parametrize(
    "settings_cls",
    [
        RotatingOpticsScannerSettings,
        OscillatingOpticsScannerSettings,
        LineOpticsScannerSettings,
        ConicOpticsScannerSettings,
        RisleyOpticsScannerSettings,
    ],
)
def test_specialized_scanner_settings_clone_and_deepcopy(settings_cls):
    settings = settings_cls()
    settings.runtime_note = "temporary"

    for copied in (settings.clone(), copy.deepcopy(settings)):
        assert copied is not settings
        assert isinstance(copied, settings_cls)
        assert copied._cpp_object is not settings._cpp_object
        assert not hasattr(copied, "runtime_note")


def test_scanner_settings_max_duration_from_xml():
    survey = Survey.from_xml("data/surveys/demo/tls_livox.xml")
    points, _ = survey.run()
    assert points.shape[0] > 0
    leg1_duration = (
        points[points["point_source_id"] == 0][-1]["gps_time"]
        - points[points["point_source_id"] == 0][0]["gps_time"]
    )
    leg2_duration = (
        points[points["point_source_id"] == 1][-1]["gps_time"]
        - points[points["point_source_id"] == 1][0]["gps_time"]
    )
    # for leg1 maxDuration_s is set to 0.2 in the xml, so the duration should be around that
    assert 0.19 < leg1_duration < 0.201
    assert (
        leg2_duration != leg1_duration
    )  # leg2 should not be affected by leg1's maxDuration_s


def test_scanner_settings_max_duration_manual():
    box = ScenePart.from_obj("data/sceneparts/basic/box/box100.obj")
    scene = StaticScene([box])
    scanner = scanner_from_name("livox_mid40")
    platform = tripod()
    plat_set1 = PlatformSettings(x=0, y=0, z=0)
    plat_set2 = PlatformSettings(x=0, y=0, z=0)
    scan_set1 = ScannerSettings(pulse_frequency=100000, max_duration=0.04)
    scan_set2 = ScannerSettings(pulse_frequency=100000, max_duration=0.12)
    survey = Survey(scanner=scanner, platform=platform, scene=scene)
    survey.add_leg(scanner_settings=scan_set1, platform_settings=plat_set1)
    survey.add_leg(scanner_settings=scan_set2, platform_settings=plat_set2)
    points, _ = survey.run()
    assert points.shape[0] > 0
    leg1_duration = (
        points[points["point_source_id"] == 0][-1]["gps_time"]
        - points[points["point_source_id"] == 0][0]["gps_time"]
    )
    leg2_duration = (
        points[points["point_source_id"] == 1][-1]["gps_time"]
        - points[points["point_source_id"] == 1][0]["gps_time"]
    )

    assert leg1_duration == pytest.approx(0.04, abs=0.005)
    assert leg2_duration != leg1_duration
    assert leg2_duration == pytest.approx(0.12, abs=0.005)


def test_max_duration_no_infinite_run():
    box = ScenePart.from_obj("data/sceneparts/basic/box/box100.obj")
    scene = StaticScene([box])
    scanner = scanner_from_name("livox_mid70")
    platform = tripod()
    plat_set = PlatformSettings(x=0, y=0, z=10)
    scan_set = ScannerSettings(pulse_frequency=50000, trajectory_time_interval=0.1)
    survey = Survey(scanner=scanner, platform=platform, scene=scene)
    survey.add_leg(scanner_settings=scan_set, platform_settings=plat_set)
    with pytest.raises(
        HeliosException,
        match="o platform movement, scanner head rotation or maximum duration set",
    ):
        survey.run()


def test_scanner_settings_provided_fields():
    settings = ScannerSettings(
        pulse_frequency=1200,
        scan_frequency=30,
        head_rotation="12 deg/s",
    )

    assert settings._provided_fields == {
        "pulse_frequency",
        "scan_frequency",
        "head_rotation",
    }
    assert settings.pulse_frequency == 1200
    assert settings.scan_frequency == 30
    target = ScannerSettings()
    target.update_from_object(settings)
    assert target.pulse_frequency == 1200
    assert target.scan_frequency == 30


def test_scanner_settings_uses_supported_scanner_frequency():
    scanner = scanner_from_name("livox_mid40")

    settings = ScannerSettings(
        scan_frequency=20,
        head_rotation="20 deg/s",
        rotation_start_angle="0 deg",
        rotation_stop_angle="1 deg",
    )

    settings._resolve_for_scanner(scanner)

    supported = list(scanner._cpp_object.supported_pulse_freqs_hz)
    assert settings.pulse_frequency == supported[0]
    assert settings._provided_fields == {
        "scan_frequency",
        "head_rotation",
        "rotation_start_angle",
        "rotation_stop_angle",
    }


def test_scanner_settings_resolve_for_scanner_keeps_explicit_pulse_frequency():
    scanner = scanner_from_name("livox_mid40")

    settings = ScannerSettings(
        pulse_frequency=100000,
        scan_frequency=20,
        head_rotation="20 deg/s",
        rotation_start_angle="0 deg",
        rotation_stop_angle="1 deg",
    )

    original = settings.pulse_frequency
    settings._resolve_for_scanner(scanner)

    assert settings.pulse_frequency == original
    assert "pulse_frequency" in settings._provided_fields


def test_survey_add_leg_resolves_scanner_pulse_frequency_when_not_provided():
    box = ScenePart.from_obj("data/sceneparts/basic/box/box100.obj")
    scene = StaticScene([box])
    scanner = scanner_from_name("livox_mid40")
    platform = tripod()

    survey = Survey(scanner=scanner, platform=platform, scene=scene)

    settings = ScannerSettings(
        scan_frequency=20,
        head_rotation="20 deg/s",
        rotation_start_angle="0 deg",
        rotation_stop_angle="1 deg",
    )

    survey.add_leg(
        scanner_settings=settings,
        platform_settings=PlatformSettings(x=0, y=0, z=0),
    )
    survey.add_leg(scan_frequency=120)
    survey.add_leg(pulse_frequency=200000)

    assert (
        survey.legs[0].scanner_settings.pulse_frequency
        == list(scanner._cpp_object.supported_pulse_freqs_hz)[0]
    )
    assert (
        survey.legs[1].scanner_settings.pulse_frequency
        == list(scanner._cpp_object.supported_pulse_freqs_hz)[0]
    )
    assert survey.legs[2].scanner_settings.pulse_frequency == 200000


@dataclass
class WarmupTestCase:
    scanner_name: str
    settings: dict
    # Scale of the 100 m test box (walls at +-50 m * box_scale); increase it for
    # scanners whose minimum range exceeds the default distances.
    box_scale: float = 1.0


TEST_CASES = [
    pytest.param(
        WarmupTestCase(
            scanner_name="riegl_vq_880gii_green",
            settings=dict(
                pulse_frequency=100000,
                scan_angle="18 deg",
                scan_frequency=50,
                head_rotation="20 deg/s",
                rotation_start_angle="0 deg",
                rotation_stop_angle="10 deg",
            ),
        ),
        id="riegl_vq_880gii_green",
    ),
    pytest.param(
        WarmupTestCase(
            scanner_name="livox_mid70",
            settings=dict(
                pulse_frequency=100000,
                head_rotation="20 deg/s",
                rotation_start_angle="0 deg",
                rotation_stop_angle="10 deg",
            ),
        ),
        id="livox_mid70",
    ),
    pytest.param(
        WarmupTestCase(
            scanner_name="optech_3100",
            settings=dict(
                pulse_frequency=100000,
                scan_angle="15 deg",
                scan_frequency=20,
                head_rotation="20 deg/s",
                rotation_start_angle="0 deg",
                rotation_stop_angle="10 deg",
            ),
            box_scale=3.0,  # range_min is 80 m; walls/floor at ~150 m
        ),
        id="optech_3100",
    ),
    pytest.param(
        WarmupTestCase(
            scanner_name="riegl_vz_400",
            settings=dict(
                pulse_frequency=100000,
                min_vertical_angle="-40 deg",
                max_vertical_angle="60 deg",
                scan_frequency=20,
                head_rotation="20 deg/s",
                rotation_start_angle="0 deg",
                rotation_stop_angle="10 deg",
            ),
        ),
        id="riegl_vz400",
    ),
]


@pytest.mark.parametrize("case", TEST_CASES)
def test_optics_warmup_phase(case):
    box1 = ScenePart.from_obj("data/sceneparts/basic/box/box100.obj").scale(
        case.box_scale
    )
    scene1 = StaticScene([box1])
    scanner1 = scanner_from_name(case.scanner_name)
    platform1 = tripod()
    plat_set1 = StaticPlatformSettings(x=0, y=0, z=0, force_on_ground=False)
    settings = case.settings.copy()
    scan_set1 = ScannerSettings(
        **settings, optics_warmup_phase=0.002, max_duration=0.01
    )
    survey1 = Survey(
        scanner=scanner1,
        platform=platform1,
        scene=scene1,
        gps_time="2022-01-01 00:00:00",
    )
    survey1.add_leg(scanner_settings=scan_set1, platform_settings=plat_set1)

    box2 = ScenePart.from_obj("data/sceneparts/basic/box/box100.obj").scale(
        case.box_scale
    )
    scene2 = StaticScene([box2])
    scanner2 = scanner_from_name(case.scanner_name)
    platform2 = tripod()
    plat_set2 = StaticPlatformSettings(x=0, y=0, z=0, force_on_ground=False)
    scan_set2 = ScannerSettings(**settings, optics_warmup_phase=0, max_duration=0.012)
    survey2 = Survey(
        scanner=scanner2,
        platform=platform2,
        scene=scene2,
        gps_time="2022-01-01 00:00:00",
    )
    survey2.add_leg(scanner_settings=scan_set2, platform_settings=plat_set2)

    points_warmup, _ = survey1.run()
    points_no_warmup, _ = survey2.run()
    assert points_warmup.shape[0] > 0
    assert points_no_warmup.shape[0] > 0
    # Check that both runs start at the same GPS time ( with respect to warmup)
    points_no_warmup_clipped = points_no_warmup[
        points_no_warmup["gps_time"] >= points_no_warmup["gps_time"].min() + 0.002
    ]
    assert (
        abs(points_warmup[0]["gps_time"] - points_no_warmup_clipped[0]["gps_time"])
        < 1e-2
    )

    # Validate that warmup data falls within no-warmup time window
    warmup_times = points_warmup["gps_time"]
    no_warmup_times = points_no_warmup["gps_time"]

    assert warmup_times.min() >= no_warmup_times.min()
    assert warmup_times.max() <= no_warmup_times.max()

    delta_t_warmup = warmup_times.max() - warmup_times.min()
    delta_t_nowarmup = no_warmup_times.max() - no_warmup_times.min()

    assert np.isclose(delta_t_warmup, 0.01, atol=1e-4)
    assert np.isclose(delta_t_nowarmup, 0.012, atol=1e-4)

    points_nowarmup_clipped = points_no_warmup[
        no_warmup_times >= (no_warmup_times.min() + 0.002)
    ]
    # make sure points are ordered by gps_time
    points_warmup = points_warmup[np.argsort(points_warmup["gps_time"])]
    points_nowarmup_clipped = points_nowarmup_clipped[
        np.argsort(points_nowarmup_clipped["gps_time"])
    ]

    assert abs(len(points_warmup) - len(points_nowarmup_clipped)) <= 1
    # check distance between three points: index 0, 500 and 1000
    warmup = points_warmup[np.argsort(points_warmup["fullwave_index"])]
    nowarmup = points_no_warmup_clipped[
        np.argsort(points_no_warmup_clipped["fullwave_index"])
    ]

    dist = np.linalg.norm(
        warmup["position"] - nowarmup["position"],
        axis=1,
    )
    # Allow for small cross-platform differences in scanner geometry calculations.
    assert np.percentile(dist, 99.0) < 0.11


@pytest.mark.parametrize("width", [4e-9, "4 ns"])
def test_pulse_length_units_and_channel_isolation(width):
    scanner = riegl_vq_1560i()
    original = scanner.pulse_length
    scanner.set_pulse_length(width, index=1)
    assert scanner.get_pulse_length(1) == pytest.approx(4e-9)
    assert scanner._cpp_object.get_specific_pulse_length(1) == pytest.approx(4e-9)
    assert scanner.pulse_length == original
    scanner.pulse_length = "6 ns"
    assert scanner.pulse_length == pytest.approx(6e-9)
    assert scanner.get_pulse_length(1) == pytest.approx(4e-9)
    for index in (-1, scanner._cpp_object.num_devices):
        with pytest.raises(IndexError):
            scanner.get_pulse_length(index)
        with pytest.raises(IndexError):
            scanner.set_pulse_length(width, index)


@pytest.mark.parametrize("invalid", [0, -1e-9, np.inf, np.nan])
def test_pulse_length_rejects_invalid_values(invalid):
    scanner = riegl_vz_400()
    previous = scanner.pulse_length
    with pytest.raises(ValueError):
        scanner.pulse_length = invalid
    assert scanner.pulse_length == previous


@pytest.mark.parametrize("divergence", [0.0001, 0.003, "0.03 deg"])
def test_beam_divergence_survives_leg_settings(divergence):
    scanner = riegl_vz_400()
    assert scanner.beam_divergence == pytest.approx(0.0003)
    scanner.beam_divergence = divergence
    expected = np.deg2rad(0.03) if isinstance(divergence, str) else divergence
    for _ in range(2):
        scanner._cpp_object.apply_settings(
            ScannerSettings(scan_frequency=30)._cpp_object
        )
        assert scanner.beam_divergence == pytest.approx(expected)


@pytest.mark.parametrize("invalid", [0, -0.001, np.pi, np.inf, np.nan])
def test_beam_divergence_rejects_invalid_values(invalid):
    scanner = riegl_vz_400()
    with pytest.raises(ValueError):
        scanner.beam_divergence = invalid
    assert scanner.beam_divergence == pytest.approx(0.0003)


def test_multichannel_beam_divergence():
    scanner = riegl_vq_1560i()
    original = scanner.get_beam_divergence(0)
    scanner.set_beam_divergence("0.03 deg", index=1)
    assert scanner.get_beam_divergence(1) == pytest.approx(np.deg2rad(0.03))
    assert scanner.beam_divergence == original
    scanner.beam_divergence = 0.003
    scanner._cpp_object.apply_settings(ScannerSettings()._cpp_object, 0)
    assert scanner.get_beam_divergence(0) == 0.003
    assert scanner.get_beam_divergence(1) == pytest.approx(np.deg2rad(0.03))
    for invalid_index in (-1, scanner._cpp_object.num_devices):
        with pytest.raises(IndexError):
            scanner.get_beam_divergence(invalid_index)
        with pytest.raises(IndexError):
            scanner.set_beam_divergence(0.001, invalid_index)


def test_divergence_removed_from_leg_and_waveform_settings():
    import _helios

    assert not hasattr(_helios.ScannerSettings(), "beam_divergence_angle")
    assert not hasattr(_helios.FWFSettings(), "beam_divergence_angle")
    with pytest.raises(ValueError, match="Invalid fields"):
        ScannerSettings(beam_divergence_angle=0.001)


def test_channel_xml_divergence_is_independent(tmp_path):
    from pathlib import Path
    from helios.utils import get_asset_directories
    import _helios

    source = find_file("data/scanners_als.xml")
    xml = (
        source.read_text()
        .replace(
            '<channel id="0" wavelength_nm = "1064">',
            '<channel id="0" wavelength_nm = "1064" beamDivergence_rad="0.0001">',
        )
        .replace(
            '<channel id="1" wavelength_nm = "1064">',
            '<channel id="1" wavelength_nm = "1064" beamDivergence_rad="0.003">',
        )
    )
    path = tmp_path / "scanners.xml"
    path.write_text(xml)
    scanner = _helios.read_scanner_from_xml(
        str(path), [str(p) for p in get_asset_directories()], "riegl_vq-1560i"
    )
    assert scanner.get_specific_beam_divergence(0) == 0.0001
    assert scanner.get_specific_beam_divergence(1) == 0.003


@pytest.mark.parametrize("factory", [riegl_vz_400, riegl_vq_1560i])
def test_whole_beam_pulse_amplitude_access_and_clone(factory):
    scanner = factory()
    assert scanner.pulse_amplitude == pytest.approx(16 / np.exp(2))
    scanner.pulse_amplitude = 7.5
    assert scanner.get_pulse_amplitude() == 7.5
    assert scanner._cpp_object.pulse_amplitude == 7.5
    copied = scanner.clone()
    copied.pulse_amplitude = 0.0
    assert copied.pulse_amplitude == 0.0
    assert scanner.pulse_amplitude == 7.5
    assert not hasattr(scanner._cpp_object, "average_power")
    for index in (-1, scanner._cpp_object.num_devices):
        with pytest.raises(IndexError):
            scanner.get_pulse_amplitude(index)
        with pytest.raises(IndexError):
            scanner.set_pulse_amplitude(1, index)
    if scanner._cpp_object.num_devices > 1:
        scanner.set_pulse_amplitude(3.0, index=1)
        assert scanner.get_pulse_amplitude(1) == 3.0
        assert scanner.pulse_amplitude == 7.5


@pytest.mark.parametrize("invalid", [-1, np.inf, -np.inf, np.nan])
@pytest.mark.parametrize("factory", [riegl_vz_400, riegl_vq_1560i])
def test_pulse_amplitude_validation(invalid, factory):
    scanner = factory()
    previous = scanner.pulse_amplitude
    for index in range(scanner._cpp_object.num_devices):
        with pytest.raises(ValueError, match="finite and nonnegative"):
            scanner.set_pulse_amplitude(invalid, index)
        assert scanner.get_pulse_amplitude(index) == previous


def _amplitude_xml(tmp_path):
    from pathlib import Path
    from xml.etree import ElementTree

    source = find_file("data/scanners_als.xml")
    tree = ElementTree.parse(source)
    element = tree.getroot().find("scanner[@id='riegl_vq-1560i']")
    path = tmp_path / "scanners.xml"
    return tree, element, path


def test_pulse_amplitude_xml_default_and_channel_override(tmp_path):
    tree, element, path = _amplitude_xml(tmp_path)
    del element.attrib["pulseAmplitude_W"]
    element.find("channels/channel").set("pulseAmplitude_W", "3.5")
    tree.write(path, encoding="utf-8", xml_declaration=True)
    scanner = Scanner.from_xml(path, "riegl_vq-1560i")
    assert scanner.get_pulse_amplitude(0) == 3.5
    assert scanner.get_pulse_amplitude(1) == 1.0
    element.set("pulseAmplitude_W", "6.5")
    tree.write(path, encoding="utf-8", xml_declaration=True)
    scanner = Scanner.from_xml(path, "riegl_vq-1560i")
    assert scanner.get_pulse_amplitude(0) == 3.5
    assert scanner.get_pulse_amplitude(1) == 6.5


@pytest.mark.parametrize("channel", [False, True])
@pytest.mark.parametrize("both_names", [False, True])
def test_average_power_xml_rejected_with_migration_guidance(
    tmp_path, channel, both_names
):
    import _helios
    from helios.utils import get_asset_directories

    tree, element, path = _amplitude_xml(tmp_path)
    node = element.find("channels/channel") if channel else element
    node.attrib.pop("pulseAmplitude_W", None)
    node.set("averagePower_w", "4")
    if both_names:
        node.set("pulseAmplitude_W", "2")
    tree.write(path, encoding="utf-8", xml_declaration=True)
    with pytest.raises(
        ValueError, match="averagePower_w was removed; use pulseAmplitude_W"
    ):
        Scanner.from_xml(path, "riegl_vq-1560i")
    with pytest.raises(
        _helios.HeliosException,
        match="averagePower_w was removed; use pulseAmplitude_W",
    ):
        _helios.read_scanner_from_xml(
            str(path), [str(p) for p in get_asset_directories()], "riegl_vq-1560i"
        )


def test_waveform_xml_channel_settings_and_legacy_aliases(tmp_path):
    import _helios
    from xml.etree import ElementTree

    tree, element, path = _amplitude_xml(tmp_path)
    parent = element.find("FWFSettings")
    if parent is None:
        parent = ElementTree.SubElement(element, "FWFSettings")
    parent.attrib.update(
        {
            "beamSamplingMethod": "cartesian",
            "sampleSpacing_ns": "0.2",
            "peakWindow_ns": "1",
            "recordingTailTolerance": "0.00001",
            "evaluationTailTolerance": "0.000001",
        },
    )
    element.set("pulseShape", "gaussian")
    channel = element.find("channels/channel")
    channel.set("pulseShape", "gamma")
    channel.set("pulseLength_ns", "6")
    ElementTree.SubElement(
        channel,
        "FWFSettings",
        {
            "beamSamplingMethod": "polar",
            "binSize_ns": "0.25",
            "maxRecordingSpan_ns": "100",
        },
    )
    tree.write(path, encoding="utf-8", xml_declaration=True)
    scanner = Scanner.from_xml(path, "riegl_vq-1560i")._cpp_object
    first = scanner.get_fwf_settings(0)
    second = scanner.get_fwf_settings(1)
    assert first.beam_sampling_method == "polar"
    assert second.beam_sampling_method == "cartesian"
    assert scanner.channels[0].pulse_shape == "gamma"
    assert first.sample_spacing == pytest.approx(0.25e-9)
    assert first.peak_window == pytest.approx(1e-9)
    assert first.recording_tail_tolerance == 1e-5
    assert first.evaluation_tail_tolerance == 1e-6
    assert scanner.channels[1].pulse_shape == "gaussian"
    assert second.sample_spacing == pytest.approx(0.2e-9)
    saved_pulse = scanner.get_pulse_model(0)
    assert isinstance(saved_pulse, _helios.GammaPulse)
    assert saved_pulse.evaluate(0.5) == pytest.approx(
        _helios.GammaPulse(6).evaluate(0.5)
    )
    assert isinstance(scanner.get_pulse_model(1), _helios.GaussianPulse)
    assert saved_pulse.evaluate(0) == 1
    assert saved_pulse.evaluate(-0.01) > 0
    assert scanner.get_pulse_model(1).evaluate(-0.01) > 0
    scanner.channels[0].pulse_shape = "gaussian"
    scanner.set_fwf_settings(first, 0)
    scanner.prepare_pulse(0)
    assert scanner.get_pulse_model(0).evaluate(-0.01) > 0
    assert saved_pulse.evaluate(-0.01) > 0
    with pytest.raises(IndexError):
        scanner.get_pulse_model(2)
    for removed in ("gaussianMean_ns", "correctPeakOffset", "pulseShape"):
        parent.set(removed, "0")
        tree.write(path, encoding="utf-8", xml_declaration=True)
        from xmlschema.validators.exceptions import XMLSchemaValidationError

        with pytest.raises(XMLSchemaValidationError, match="attribute not allowed"):
            Scanner.from_xml(path, "riegl_vq-1560i")
        del parent.attrib[removed]
    parent.set("binSize_ns", "0.25")
    tree.write(path, encoding="utf-8", xml_declaration=True)
    with pytest.raises(
        scanner_module._helios.HeliosException, match="Specify only one"
    ):
        Scanner.from_xml(path, "riegl_vq-1560i")


@pytest.mark.parametrize("factory", [riegl_vz_400, riegl_vq_1560i])
def test_elliptical_beam_api(factory):
    scanner = factory()
    index = scanner._cpp_object.num_devices - 1
    scanner.set_beam_divergences("0.03 deg", "0.06 deg", index=index)
    assert scanner.get_beam_divergence_x(index) == pytest.approx(np.deg2rad(0.03))
    assert scanner.get_beam_divergence_y(index) == pytest.approx(np.deg2rad(0.06))
    assert scanner.get_beam_divergence(index) == scanner.get_beam_divergence_x(index)
    copy = scanner.clone()
    scanner.set_beam_divergence_x(0.001, index)
    assert scanner.get_beam_divergence_y(index) == copy.get_beam_divergence_y(index)
    scanner.set_beam_divergence_y(0.002, index)
    assert scanner.get_beam_divergence_x(index) == 0.001
    for invalid in (0, -1, np.pi, np.inf, np.nan):
        for x, y in ((invalid, 0.003), (0.003, invalid)):
            with pytest.raises(ValueError):
                scanner.set_beam_divergences(x, y, index)
            assert scanner.get_beam_divergence_x(index) == 0.001
            assert scanner.get_beam_divergence_y(index) == 0.002
    scanner._cpp_object.apply_settings(ScannerSettings()._cpp_object, index)
    assert scanner.get_beam_divergence_y(index) == 0.002
    scanner.set_beam_divergence(0.0005, index)
    assert scanner.get_beam_divergence_y(index) == 0.0005
    scanner.beam_divergence_x = "0.02 deg"
    scanner.beam_divergence_y = "0.04 deg"
    assert scanner.beam_divergence_y == pytest.approx(np.deg2rad(0.04))
    if index:
        assert scanner.get_beam_divergence_y(index) == 0.0005
    for bad_index in (-1, scanner._cpp_object.num_devices):
        with pytest.raises(IndexError):
            scanner.set_beam_divergences(0.001, 0.002, bad_index)
        for axis in ("x", "y"):
            with pytest.raises(IndexError):
                getattr(scanner, f"get_beam_divergence_{axis}")(bad_index)
            with pytest.raises(IndexError):
                getattr(scanner, f"set_beam_divergence_{axis}")(0.001, bad_index)


@pytest.mark.parametrize(
    "attributes, expected",
    [
        ({}, (0.0003, 0.0003)),
        ({"beamDivergence_rad": 0.001}, (0.001, 0.001)),
        ({"beamDivergenceX_rad": 0.001}, (0.001, 0.001)),
        ({"beamDivergenceY_rad": 0.002}, (0.002, 0.002)),
        ({"beamDivergenceX_rad": 0.001, "beamDivergenceY_rad": 0.002}, (0.001, 0.002)),
        ({"beamDivergence_rad": 0.003, "beamDivergenceX_rad": 0.001}, (0.001, 0.003)),
        ({"beamDivergence_rad": 0.003, "beamDivergenceY_rad": 0.002}, (0.003, 0.002)),
        (
            {
                "beamDivergence_rad": 0.003,
                "beamDivergenceX_rad": 0.001,
                "beamDivergenceY_rad": 0.002,
            },
            (0.001, 0.002),
        ),
    ],
)
def test_elliptical_xml_resolution(tmp_path, attributes, expected):
    from pathlib import Path
    from xml.etree import ElementTree as ET
    from helios.scanner import Scanner

    source = find_file("data/scanners_tls.xml")
    tree = ET.parse(source)
    node = tree.getroot().find("scanner[@id='riegl_vz400']")
    assert node is not None
    node.attrib.pop("beamDivergence_rad", None)
    node.attrib.update({key: str(value) for key, value in attributes.items()})
    path = tmp_path / "scanner.xml"
    tree.write(path, encoding="utf-8", xml_declaration=True)
    scanner = Scanner.from_xml(path, node.get("id"))
    assert scanner.beam_divergence_x == expected[0]
    assert scanner.beam_divergence_y == expected[1]


@pytest.mark.parametrize(
    "override, expected",
    [
        ({}, (0.001, 0.002)),
        ({"beamDivergenceX_rad": "0.003"}, (0.003, 0.003)),
        ({"beamDivergenceY_rad": "0.004"}, (0.004, 0.004)),
        ({"beamDivergence_rad": "0.005"}, (0.005, 0.005)),
        (
            {"beamDivergence_rad": "0.005", "beamDivergenceY_rad": "0.004"},
            (0.005, 0.004),
        ),
        (
            {"beamDivergenceX_rad": "0.003", "beamDivergenceY_rad": "0.004"},
            (0.003, 0.004),
        ),
    ],
)
def test_elliptical_channel_inheritance(tmp_path, override, expected):
    from pathlib import Path
    from xml.etree import ElementTree as ET
    from helios.scanner import Scanner

    source = find_file("data/scanners_als.xml")
    tree = ET.parse(source)
    node = tree.getroot().find("scanner[@id='riegl_vq-1560i']")
    node.attrib.pop("beamDivergence_rad", None)
    node.set("beamDivergenceX_rad", "0.001")
    node.set("beamDivergenceY_rad", "0.002")
    node.find("channels/channel").attrib.update(override)
    path = tmp_path / "scanner.xml"
    tree.write(path, encoding="utf-8", xml_declaration=True)
    scanner = Scanner.from_xml(path, node.get("id"))
    assert scanner.beam_divergence_x == expected[0]
    assert scanner.beam_divergence_y == expected[1]
    assert scanner.get_beam_divergence_x(1) == 0.001
    assert scanner.get_beam_divergence_y(1) == 0.002


@pytest.mark.parametrize("factory", [riegl_vz_400, riegl_vq_1560i])
@pytest.mark.parametrize(
    "value, expected",
    [
        (np.pi / 4, np.pi / 4),
        ("90 deg", np.pi / 2),
        ("-45 deg", 7 * np.pi / 4),
        ("450 deg", np.pi / 2),
        ("360 deg", 0.0),
    ],
)
def test_beam_rotation_units_channels_and_copies(factory, value, expected):
    scanner = factory()
    assert scanner.beam_rotation == 0.0
    scanner.beam_rotation = value
    assert scanner.beam_rotation == pytest.approx(expected)
    copied = scanner.clone()
    assert copied.beam_rotation == pytest.approx(expected)
    scanner._cpp_object.apply_settings(ScannerSettings()._cpp_object, 0)
    assert scanner.beam_rotation == pytest.approx(expected)
    if scanner._cpp_object.num_devices > 1:
        assert scanner.get_beam_rotation(1) == 0.0
        scanner.set_beam_rotation("135 deg", index=1)
        assert scanner.get_beam_rotation(1) == pytest.approx(3 * np.pi / 4)
        assert scanner.beam_rotation == pytest.approx(expected)
    scanner.beam_rotation = 0
    assert copied.beam_rotation == pytest.approx(expected)
    for index in (-1, scanner._cpp_object.num_devices):
        with pytest.raises(IndexError):
            scanner.get_beam_rotation(index)
        with pytest.raises(IndexError):
            scanner.set_beam_rotation(0, index)
        with pytest.raises((IndexError, TypeError)):
            scanner._cpp_object.get_beam_rotation(index)
        with pytest.raises((IndexError, TypeError)):
            scanner._cpp_object.set_beam_rotation(0, index)


@pytest.mark.parametrize("invalid", [np.inf, -np.inf, np.nan])
def test_beam_rotation_rejects_nonfinite_values(invalid):
    scanner = riegl_vz_400()
    scanner.beam_rotation = "45 deg"
    with pytest.raises(ValueError, match="finite"):
        scanner.beam_rotation = invalid
    assert scanner.beam_rotation == pytest.approx(np.pi / 4)


def test_beam_rotation_xml_inheritance_and_override(tmp_path):
    tree, element, path = _amplitude_xml(tmp_path)
    tree.write(path, encoding="utf-8", xml_declaration=True)
    scanner = Scanner.from_xml(path, "riegl_vq-1560i")
    assert scanner.get_beam_rotation(0) == scanner.get_beam_rotation(1) == 0
    element.set("beamRotation_deg", "45")
    element.find("channels/channel").set("beamRotation_deg", "135")
    tree.write(path, encoding="utf-8", xml_declaration=True)
    scanner = Scanner.from_xml(path, "riegl_vq-1560i")
    assert scanner.get_beam_rotation(0) == pytest.approx(3 * np.pi / 4)
    assert scanner.get_beam_rotation(1) == pytest.approx(np.pi / 4)


@pytest.mark.parametrize("degrees", [0.0, 45.0, 360.0, -45.0, 450.0, 1e308])
def test_single_scanner_xml_beam_rotation(tmp_path, degrees):
    from pathlib import Path
    from xml.etree import ElementTree

    source = find_file("data/scanners_tls.xml")
    tree = ElementTree.parse(source)
    element = tree.getroot().find("scanner")
    element.set("beamRotation_deg", str(degrees))
    path = tmp_path / "rotation.xml"
    tree.write(path, encoding="utf-8", xml_declaration=True)
    scanner = Scanner.from_xml(path, element.get("id"))
    assert scanner.beam_rotation == pytest.approx(np.deg2rad(degrees % 360))


@pytest.mark.parametrize("channel", [False, True])
@pytest.mark.parametrize("invalid", ["nan", "inf", "-inf"])
def test_beam_rotation_xml_rejects_nonfinite_values(tmp_path, channel, invalid):
    import _helios
    from helios.utils import get_asset_directories

    tree, element, path = _amplitude_xml(tmp_path)
    node = element.find("channels/channel") if channel else element
    node.set("beamRotation_deg", invalid)
    tree.write(path, encoding="utf-8", xml_declaration=True)
    with pytest.raises((ValueError, _helios.HeliosException), match="finite"):
        _helios.read_scanner_from_xml(
            str(path), [str(p) for p in get_asset_directories()], "riegl_vq-1560i"
        )


def test_shared_apex_channel_inheritance_and_override(tmp_path):
    import math

    tree, element, path = _amplitude_xml(tmp_path)
    element.attrib.update(
        beamOriginShiftEnabled="true", beamRadiusX_m="0.03", beamReferencePosition_m="1"
    )
    channels = element.findall("channels/channel")
    channels[0].set("beamDivergenceX_rad", "0.001")
    channels[1].set("beamRadiusY_m", "0.02")
    tree.write(path, encoding="utf-8", xml_declaration=True)
    scanner = Scanner.from_xml(path, "riegl_vq-1560i")
    for device, radius, axis in zip(scanner.channels, (0.03, 0.02), ("x", "y")):
        assert device.beam_origin_shift_enabled
        assert device.beam_reference_position_m == 1
        assert getattr(device, f"beam_radius_{axis}") == radius
        other = "y" if axis == "x" else "x"
        assert getattr(device, f"beam_radius_{other}") is None
        depth = radius / math.tan(getattr(device, f"beam_divergence_{axis}") / 2) - 1
        ray = device._cpp_object.subrays[-1]
        assert math.hypot(*ray.launch_offset_m) == pytest.approx(
            depth * math.tan(ray.angle_rad)
        )
    channels[1].set("beamOriginShiftEnabled", "false")
    channels[0].set("beamRadius_m", "0.02")
    channels[0].set("beamDivergenceY_rad", "0.002")
    tree.write(path, encoding="utf-8", xml_declaration=True)
    with pytest.raises((ValueError, HeliosException), match="channel.*apex positions"):
        Scanner.from_xml(path, "riegl_vq-1560i")
    channels[0].set("beamDivergenceY_rad", "0.001")
    tree.write(path, encoding="utf-8", xml_declaration=True)
    scanner = Scanner.from_xml(path, "riegl_vq-1560i")
    assert (
        scanner.channels[0].beam_radius_x == scanner.channels[0].beam_radius_y == 0.02
    )
    assert not scanner.channels[1].beam_origin_shift_enabled


def test_single_scanner_reference_radius_roundtrip(tmp_path):
    import math
    from xml.etree import ElementTree

    tree = ElementTree.parse(find_file("data/scanners_als.xml"))
    element = tree.getroot().find("scanner[@id='leica_als50']")
    element.set("beamOriginShiftEnabled", "true")
    element.set("beamRadius_m", "0.0015")
    path = tmp_path / "scanner.xml"
    tree.write(path, encoding="utf-8", xml_declaration=True)
    scanner = Scanner.from_xml(path, "leica_als50")
    device = scanner.device
    assert device.beam_reference_position_m == 0
    assert device.beam_radius_x == device.beam_radius_y == 0.0015
    device.set_beam_geometry(0.001, 0.002, shift_enabled=True, radius_x="3 mm")
    for result in (scanner, scanner.clone()):
        assert result.device.beam_origin_shift_enabled
        assert result.device.beam_radius_x == 0.003
        assert result.device.beam_radius_y is None
        ray = result.device._cpp_object.subrays[-1]
        assert math.hypot(*ray.launch_offset_m) == pytest.approx(
            0.003 * math.tan(ray.angle_rad) / math.tan(0.0005)
        )
