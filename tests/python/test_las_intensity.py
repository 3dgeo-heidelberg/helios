import json

import laspy
import numpy as np
import pytest

import _helios
from helios.settings import OutputFormat, OutputSettings
from helios.utils import set_rng_seed


def test_las_intensity_conversion():
    settings = _helios.LasIntensitySettings(-120, 30)
    powers = np.array([0, 1e-12, 1e-6, 1e-3, 1, 1e3, 1e6, 1e9, 1e12])
    codes = settings.encode(powers)
    assert codes.dtype == np.uint16
    np.testing.assert_array_equal(
        codes, [0, 0, 0, 13107, 26214, 39321, 52428, 65535, 65535]
    )

    codes = settings.encode(np.array([-1, np.nan, np.inf, -np.inf]))
    assert not codes.any()

    codes = _helios.LasIntensitySettings(-90, -30).encode(powers)
    assert codes[4] == 32768
    assert np.all(codes[1:] >= codes[:-1])


@pytest.mark.parametrize("bounds", [(0, 0), (1, -1), (-np.inf, 30), (0, np.nan)])
def test_invalid_intensity_bounds(bounds):
    with pytest.raises(ValueError, match="LAS intensity"):
        _helios.LasIntensitySettings(*bounds)
    with pytest.raises(ValueError):
        OutputSettings(las_intensity_min_dbm=bounds[0], las_intensity_max_dbm=bounds[1])


def test_las_intensity_settings_roundtrip(tmp_path):
    settings = OutputSettings(
        las_intensity_min_dbm=-80,
        las_intensity_max_dbm=-20,
        write_hit_object_class=True,
    )
    path = settings.to_yaml(tmp_path / "output.yaml", shallow=False)
    restored = OutputSettings.from_yaml(path)
    assert restored.las_intensity_min_dbm == -80
    assert restored.las_intensity_max_dbm == -20
    assert restored.write_hit_object_class is True


def check_encoding(las, low, high, *, hit_object_class=False):
    assert "heliosAmplitude_dBm" not in las.point_format.dimension_names
    assert las.point_format.size == (56 if hit_object_class else 54)
    (vlr,) = [v for v in las.vlrs if v.user_id == "HELIOS++" and v.record_id == 1]
    assert json.loads(vlr.record_data) == {
        "version": 1,
        "encoding": "dBm",
        "min_dbm": low,
        "max_dbm": high,
        "heliosAmplitude": "nW",
    }
    dbm = 10 * np.log10(las.heliosAmplitude / 1e6)
    expected = np.floor(np.clip((dbm - low) / (high - low), 0, 1) * 65535 + 0.5)
    np.testing.assert_array_equal(las.intensity, expected)


@pytest.mark.parametrize(
    "fmt", [OutputFormat.LAS, OutputFormat.LAZ, OutputFormat.LASPY]
)
def test_weak_las_returns(survey, tmp_path, fmt):
    survey.scanner.pulse_amplitude *= 0.001
    survey.scanner.device.received_energy_min = 0
    set_rng_seed(42)
    points, _ = survey.run(format=OutputFormat.NPY, num_threads=1)
    set_rng_seed(42)
    result = survey.run(format=fmt, output_dir=tmp_path, num_threads=1)
    if fmt == OutputFormat.LASPY:
        las, _ = result
    else:
        (path,) = result.rglob("*.la[sz]")
        las = laspy.read(path)
    check_encoding(las, -120, 30)
    assert len(las.points) == 352
    assert np.all(las.heliosAmplitude < 1e6 / 65535)
    assert np.all(las.intensity > 0)
    np.testing.assert_allclose(las.heliosAmplitude, points["intensity"])
    # Separate runs draw independent Gaussian range errors.
    tolerance = 10 * survey.scanner.device.detector.accuracy + max(las.header.scales)
    np.testing.assert_allclose(las.xyz, points["position"], atol=tolerance)
    for name in ("return_number", "number_of_returns", "classification"):
        np.testing.assert_array_equal(las[name], points[name])


@pytest.mark.parametrize("split", [False, True])
@pytest.mark.parametrize("hit_object_class", [False, True])
def test_multichannel_intensity(
    light_als_multiscanner_survey, tmp_path, split, hit_object_class
):
    path = light_als_multiscanner_survey.run(
        format=OutputFormat.LAS,
        output_dir=tmp_path,
        split_by_channel=split,
        write_hit_object_class=hit_object_class,
        las_intensity_min_dbm=-75,
        las_intensity_max_dbm=-20,
    )
    files = list(path.rglob("*.las"))
    assert files
    assert any("_dev" in f.name for f in files) == split
    for file in files:
        las = laspy.read(file)
        check_encoding(las, -75, -20, hit_object_class=hit_object_class)
        if hit_object_class:
            np.testing.assert_array_equal(las.hitObjectClass, las.classification)


def test_laspy_clipping_preserves_physical_values(survey, tmp_path):
    cloud, _ = survey.run(
        format=OutputFormat.LASPY,
        las_intensity_min_dbm=-10,
        las_intensity_max_dbm=0,
    )
    path = tmp_path / "laspy.las"
    cloud.write(path)
    restored = laspy.read(path)
    check_encoding(restored, -10, 0)
    assert np.all(restored.intensity == 0)
    assert np.all(restored.heliosAmplitude > 0)
    np.testing.assert_array_equal(restored.heliosAmplitude, cloud.heliosAmplitude)


def test_las_intensity_run_overrides_are_validated(survey):
    with pytest.raises(ValueError, match="LAS intensity"):
        survey.run(format=OutputFormat.LASPY, las_intensity_max_dbm=-130)
