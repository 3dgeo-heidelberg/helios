"""Concrete energy-model bindings and the lifetime of their borrowed inputs."""

import gc
import math
import weakref

import _helios
import pytest


def make_energy_device():
    device = _helios.ScanningDevice(
        0,
        "energy-test",
        0.0003,
        (0, 0, 0),
        _helios.Rotation(),
        [100000],
        5e-9,
        4.0,
        0.99,
        0.15,
        23000.0,
        1064e-9,
    )
    settings = _helios.FWFSettings()
    settings.beam_sample_quality = 3
    device.fwf_settings = settings
    device.prepare_simulation()
    return device


@pytest.fixture
def energy_device():
    return make_energy_device()


def test_concrete_energy_model_calculations(energy_device):
    model = _helios.EnergyModel(device=energy_device)
    area = model.compute_target_area(target_range_m=100.0, subray_index=0)
    cutoff = math.atan(1.5 * math.tan(0.0003 / 2.0))
    assert area == pytest.approx(math.pi * (100 * math.tan(cutoff / 5)) ** 2)
    assert model.compute_target_area(200.0, 0) == pytest.approx(4 * area)
    material = _helios.Material()
    material.reflectance = 0.25
    ratio = model.compute_power_ratio(
        incidence_cosine=1.0, target_range_m=100.0, material=material, subray_index=0
    )
    power = model.compute_received_power(1.0, 100.0, material, 0)
    assert power == pytest.approx(4 * ratio, rel=1e-12, abs=0)
    assert energy_device.compute_received_power(1.0, 100.0, material, 0) == power
    assert energy_device.compute_power_ratio(1.0, 100.0, material, 0) == ratio
    assert model.compute_emitted_power(subray_index=0) == pytest.approx(
        4 * energy_device.subrays[0].share
    )
    for name in (
        "ReceivedPowerArgs",
        "EmittedPowerArgs",
        "TargetAreaArgs",
        "CrossSectionArgs",
    ):
        assert not hasattr(_helios, name)
    for name in (
        "compute_intensity",
        "compute_intensity_from_cosine",
        "compute_cross_section",
        "compute_transfer_from_cosine",
    ):
        assert not hasattr(model, name)
    with pytest.raises(IndexError):
        model.compute_target_area(100.0, len(energy_device.subrays))


@pytest.mark.parametrize("source", ["constructor", "device"])
def test_energy_model_keeps_device_alive(source):
    device = make_energy_device()
    device_ref = weakref.ref(device)
    if source == "constructor":
        model = _helios.EnergyModel(device)
    else:
        device.prepare_simulation()
        model = device.energy_model
    del device
    gc.collect()
    assert device_ref() is not None
    del model
    gc.collect()
    assert device_ref() is None


def test_device_prepares_concrete_energy_model(energy_device):
    energy_device.prepare_simulation()
    assert isinstance(energy_device.energy_model, _helios.EnergyModel)
    expected = _helios.EnergyModel(energy_device).compute_target_area(100.0, 0)
    assert energy_device.energy_model.compute_target_area(100.0, 0) == expected


@pytest.mark.parametrize("quality", [1, 3, 8])
@pytest.mark.parametrize("factor", [0.5, 1.0, 1.5, 2.0])
@pytest.mark.parametrize("method", ["polar", "cartesian"])
def test_subray_table_captured_power(energy_device, quality, factor, method):
    settings = _helios.FWFSettings()
    settings.beam_sampling_method = method
    settings.beam_sample_quality = quality
    settings.beam_sampling_factor = factor
    energy_device.fwf_settings = settings
    if quality != 3 or factor != 1.5 or method != "polar":
        with pytest.raises(RuntimeError, match="prepare"):
            _ = energy_device.subrays
    energy_device.prepare_simulation()
    rays = energy_device.subrays
    captured = (
        -math.expm1(-2 * factor**2)
        if method == "polar"
        else math.erf(math.sqrt(2) * factor) ** 2
    )
    assert sum(ray.share for ray in rays) == pytest.approx(captured, rel=1e-12)
    assert sum(
        energy_device.energy_model.compute_emitted_power(i) for i in range(len(rays))
    ) == pytest.approx(4 * captured, rel=1e-12)
    with pytest.raises(AttributeError):
        rays[0].share = 1.0
    energy_device.prepare_simulation()
    assert len(energy_device.subrays) == len(rays)


@pytest.mark.parametrize("angle", [0.0, 0.2, math.pi / 4, 1.2, math.pi / 2])
def test_cosine_power_matches_phong_formula(energy_device, angle):
    model = _helios.EnergyModel(energy_device)
    material = _helios.Material()
    material.reflectance = 0.4
    material.ks = 0.25
    material.specular_exponent = 2.5
    cosine = math.cos(angle)
    response = (
        0.4
        * cosine
        * (
            0.75 / math.pi
            + 0.25 * 4.5 / (2 * math.pi) * max(0, math.cos(2 * angle)) ** 2.5
        )
    )
    # Divide out an independently evaluated direction-independent reference.
    reference = _helios.Material()
    reference.reflectance = 1.0
    reference.is_direction_independent = True
    baseline = model.compute_received_power(1.0, 100.0, reference, 0)
    assert model.compute_received_power(cosine, 100.0, material, 0) == pytest.approx(
        baseline * response, rel=1e-12, abs=0
    )


@pytest.mark.parametrize("side", [-1.0, 1.0])
def test_triangle_incidence_cosine(side):
    triangle = _helios.Triangle(
        _helios.Vertex(0, 0, 0),
        _helios.Vertex(1, 0, 0),
        _helios.Vertex(0, 1, 0),
    )
    angle = 0.4
    origin, point = (0, 0, 1), (0, 0, 0)
    direction = (math.sin(angle), 0, side * math.cos(angle))
    assert triangle.incidence_angle_cosine(origin, direction, point) == pytest.approx(
        math.cos(angle)
    )
    assert triangle.incidence_angle(origin, direction, point) == pytest.approx(angle)


def test_sampling_method_switch_and_typed_metadata(energy_device):
    polar = energy_device.subrays
    assert isinstance(polar[0].cell, _helios.PolarCell)
    assert polar[0].cell.rho == 0
    assert not hasattr(polar[0], "inner_rho")
    settings = _helios.FWFSettings(energy_device.fwf_settings)
    settings.beam_sampling_method = "cartesian"
    energy_device.fwf_settings = settings
    with pytest.raises(RuntimeError, match="prepare"):
        _ = energy_device.subrays
    energy_device.prepare_simulation()
    rays = energy_device.subrays
    assert len(rays) == 25
    assert isinstance(rays[0].cell, _helios.CartesianCell)
    assert rays[0].cell.u_min == -settings.beam_sampling_factor
    assert rays[-1].cell.v_max == settings.beam_sampling_factor
    assert rays[12].cell.u == rays[12].cell.v == rays[12].angle_rad == 0
    with pytest.raises(AttributeError):
        rays[0].cell.u_min = 0
    copied = _helios.ScanningDevice(energy_device)
    assert len(copied.subrays) == 25
    assert copied.fwf_settings.beam_sampling_method == "cartesian"
    settings.beam_sampling_method = "polar"
    energy_device.fwf_settings = settings
    energy_device.prepare_simulation()
    assert [r.share for r in energy_device.subrays] == [r.share for r in polar]
    assert len(copied.subrays) == 25


@pytest.mark.parametrize("method", ["polar", "cartesian"])
def test_device_beam_rotation_preserves_power_and_area(energy_device, method):
    settings = _helios.FWFSettings()
    settings.beam_sampling_method = method
    energy_device.fwf_settings = settings
    energy_device.set_beam_divergences(0.0003, 0.001)
    baseline = energy_device.subrays
    model = energy_device.energy_model
    power = [model.compute_emitted_power(i) for i in range(len(baseline))]
    area = [model.compute_target_area(100, i) for i in range(len(baseline))]
    energy_device.beam_rotation = math.pi / 2
    for i, (before, after) in enumerate(zip(baseline, energy_device.subrays)):
        assert after.share == before.share
        assert after.angle_rad == before.angle_rad
        assert after.area_factor == before.area_factor
        assert model.compute_emitted_power(i) == power[i]
        assert model.compute_target_area(100, i) == area[i]
    copied = _helios.ScanningDevice(energy_device)
    assert copied.beam_rotation == math.pi / 2
    energy_device.beam_rotation = 2 * math.pi
    assert energy_device.beam_rotation == 0
    assert copied.beam_rotation == math.pi / 2


@pytest.mark.parametrize("value", [-0.1, 1.1, float("inf")])
def test_fractional_reflectance_validation(value):
    material = _helios.Material()
    with pytest.raises(ValueError):
        material.reflectance = value


def test_normalized_lambert_and_clipped_phong(energy_device):
    model = _helios.EnergyModel(device=energy_device)
    material = _helios.Material()
    material.reflectance = 0.5
    material.ks = 0
    normal = model.compute_power_ratio(1.0, 100.0, material, 0)
    assert model.compute_power_ratio(-0.5, 100.0, material, 0) == pytest.approx(
        normal / 2
    )
    material.ks = 1
    material.specular_exponent = 2.5
    assert model.compute_power_ratio(0.5, 100.0, material, 0) == 0
    assert model.compute_power_ratio(0.0, 100.0, material, 0) == 0


def test_unresolved_reflectance_and_invalid_cosine(energy_device):
    model = _helios.EnergyModel(energy_device)
    material = _helios.Material()
    with pytest.raises(ValueError):
        model.compute_power_ratio(1.0, 100.0, material, 0)
    material.reflectance = 0
    assert model.compute_power_ratio(0.5, 100.0, material, 0) == 0
    for cosine in (-1.01, 1.01, float("nan")):
        with pytest.raises(ValueError):
            model.compute_power_ratio(cosine, 100.0, material, 0)


@pytest.mark.parametrize("method", ["cartesian", "polar"])
@pytest.mark.parametrize("dy", [0.2, 0.3])
def test_shifted_subrays_share_apex_and_retain_gaussian_weights(
    energy_device, method, dy
):
    device = energy_device
    settings = _helios.FWFSettings()
    settings.beam_sampling_method = method
    device.fwf_settings = settings
    device.beam_rotation = 0.67
    dx = 0.2
    device.set_beam_divergences(dx, dy)
    original = device.subrays
    depth, reference = 3.0, 2.0
    device.set_beam_geometry(
        dx,
        dy,
        shift_enabled=True,
        reference_position_m=reference,
        radius_y=(depth + reference) * math.tan(dy / 2),
    )
    copied = _helios.ScanningDevice(device)
    for i, (ray, before) in enumerate(zip(device.subrays, original)):
        assert ray.share == before.share
        assert ray.area_factor == before.area_factor
        assert ray.angle_rad == before.angle_rad
        origin = ray.launch_offset_m
        assert tuple(copied.subrays[i].launch_offset_m) == tuple(origin)
        launch_radius = math.hypot(*origin)
        assert launch_radius == pytest.approx(depth * math.tan(ray.angle_rad))
        if launch_radius:
            with pytest.raises(ValueError, match="launch point"):
                device.energy_model.compute_target_area(launch_radius / 2, i)
            # A caller's norm can round below the C++ launch radius.
            rounded_range = math.nextafter(launch_radius, 0.0)
            assert device.energy_model.compute_target_area(
                rounded_range, i
            ) == pytest.approx(ray.area_factor * depth**2, rel=1e-12)
        for z in [0, reference, 100.0]:
            r = math.hypot(z, (depth + z) * math.tan(ray.angle_rad))
            if z == 0:
                r = launch_radius
            assert device.energy_model.compute_target_area(r, i) == pytest.approx(
                ray.area_factor * (depth + z) ** 2, rel=1e-12
            )


def test_reference_radius_validation_and_atomic_updates(energy_device):
    device = energy_device
    with pytest.raises(ValueError, match="requires"):
        device.beam_origin_shift_enabled = True
    args = dict(shift_enabled=True, reference_position_m=1, radius_x=2.0)
    dx, dy = 2 * math.atan(0.25), 2 * math.atan(0.5)
    device.set_beam_geometry(dx, dy, radius_y=math.nextafter(4.0, 5), **args)
    old = tuple(device.subrays[-1].launch_offset_m)
    for field, value, message in [
        ("beam_divergence_y", dx, "apex positions"),
        ("beam_radius_y", 4.001, "apex positions"),
        ("beam_radius_x", -1, "nonnegative"),
        ("beam_reference_position_m", 10, "behind"),
        ("beam_reference_position_m", math.nan, "finite"),
    ]:
        with pytest.raises(ValueError, match=message):
            setattr(device, field, value)
        assert tuple(device.subrays[-1].launch_offset_m) == old
    device.beam_origin_shift_enabled = False
    device.beam_radius_y = 0.5
    assert tuple(device.subrays[-1].launch_offset_m) == (0, 0, 0)
    with pytest.raises(ValueError, match="apex positions"):
        device.beam_origin_shift_enabled = True
