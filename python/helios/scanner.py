from helios.utils import classonlymethod, get_asset_directories
from helios.validation import (
    Angle,
    AngleVelocity,
    AssetPath,
    Frequency,
    Length,
    Model,
    Power,
    R3Vector,
    ScanFrequency,
    units,
    UpdateableMixin,
    TimeInterval,
    validate_xml_file,
)
from helios.rotation import Rotation
from helios.settings import SampledPulse
from pydantic import Field, NonNegativeInt, PositiveFloat, PositiveInt, validate_call
from typing import Annotated, Callable, Literal, Optional

import _helios
import math
import numpy as np


class ScannerSettingsBase(Model, UpdateableMixin, cpp_class=_helios.ScannerSettings):
    def _resolve_for_scanner(self, scanner):
        provided_fields = getattr(self, "_provided_fields", set())
        supported = list(scanner._cpp_object.supported_pulse_freqs_hz)
        if "pulse_frequency" not in provided_fields:
            if supported and self.pulse_frequency not in supported:
                self.pulse_frequency = supported[
                    0
                ]  # TODO add here log message after python log module implementation


class ScannerSettings(ScannerSettingsBase):
    """
    Class representing the settings for a scanner.
    These can be set for each leg of a survey.

    :param is_active: Whether the scanner is active during the leg. If false, no points will be recorded during this leg.
    :param head_rotation: The rotation speed of the scanner head in radians per second. For scanners with rotating head.
    :param rotation_start_angle: The start angle of the scanner head rotation in radians. For scanners with rotating head.
    :param rotation_stop_angle: The stop angle of the scanner head rotation in radians. For scanners with rotating head.
    :param pulse_frequency: The pulse frequency of the scanner in Hz.
    :param scan_angle: The scan angle of the scanner in radians. May be ignored for some scanner types (e.g. optics = risley).
    :param min_vertical_angle: The minimum vertical angle of the scanner in radians. To be used to define the scan angle for TLS scanners (with non-symmetrical field of view).
    :param max_vertical_angle: The maximum vertical angle of the scanner in radians. To be used to define the scan angle for TLS scanners (with non-symmetrical field of view).
    :param scan_frequency: The scan frequency of the scanner in Hz.
    :param trajectory_time_interval: The time interval in seconds at which the trajectory points are written.
    :param vertical_resolution: The vertical resolution of the scanner in radians. To be used for TLS with rotating optics and rotating head.
    :param horizontal_resolution: The horizontal resolution of the scanner in radians. To be used for TLS with rotating optics and rotating head.
    :param max_duration: The maximum simulated duration of the leg in seconds.
    :param optics_warmup_phase: The simulated optics warmup phase in seconds before the first pulse.
    :type is_active: bool
    :type head_rotation: AngleVelocity
    :type rotation_start_angle: Angle
    :type rotation_stop_angle: Angle
    :type pulse_frequency: Frequency
    :type scan_angle: Angle
    :type min_vertical_angle: Angle
    :type max_vertical_angle: Angle
    :type scan_frequency: Frequency
    :type trajectory_time_interval: TimeInterval
    :type vertical_resolution: Angle
    :type horizontal_resolution: Angle
    :type max_duration: TimeInterval
    :type optics_warmup_phase: TimeInterval
    """

    _track_explicit_fields = True
    is_active: bool = True
    head_rotation: AngleVelocity = 0
    rotation_start_angle: Angle = 0
    rotation_stop_angle: Angle = 0
    pulse_frequency: Frequency = 300000
    scan_angle: Angle = 0
    min_vertical_angle: Angle = np.nan
    max_vertical_angle: Angle = np.nan
    scan_frequency: ScanFrequency = 200
    trajectory_time_interval: TimeInterval = 0.01
    vertical_resolution: Angle = 0
    horizontal_resolution: Angle = 0
    max_duration: TimeInterval = 0
    optics_warmup_phase: TimeInterval = 0


# TODO: Requires expert input
class RotatingOpticsScannerSettings(ScannerSettingsBase):
    is_active: bool = True
    head_rotation: AngleVelocity = 0
    rotation_start_angle: Angle = 0
    rotation_stop_angle: Angle = 0


# TODO: Requires expert input
class OscillatingOpticsScannerSettings(ScannerSettingsBase):
    pass


# TODO: Requires expert input
class LineOpticsScannerSettings(ScannerSettingsBase):
    pass


# TODO: Requires expert input
class ConicOpticsScannerSettings(ScannerSettingsBase):
    pass


# TODO: Requires expert input
class RisleyOpticsScannerSettings(ScannerSettingsBase):
    pass


class BeamDeflector(Model, cpp_class=_helios.AbstractBeamDeflector):
    scan_angle_max: Angle = 0.0
    scan_frequency_min: ScanFrequency = 0.0
    scan_frequency_max: ScanFrequency = 0.0

    @classmethod
    def _from_cpp(cls, value):
        if cls is BeamDeflector:
            if isinstance(value, _helios.PolygonMirrorBeamDeflector):
                return RotatingOptics._from_cpp(value)
            if isinstance(value, _helios.OscillatingMirrorBeamDeflector):
                return OscillatingOptics._from_cpp(value)
            if isinstance(value, _helios.ConicBeamDeflector):
                return ConicOptics._from_cpp(value)
            if isinstance(value, _helios.FiberArrayBeamDeflector):
                return LineOptics._from_cpp(value)
            if isinstance(value, _helios.RisleyBeamDeflector):
                return RisleyOptics._from_cpp(value)
        return Model._from_cpp.__func__(cls, value)


class OscillatingOptics(
    BeamDeflector, cpp_class=_helios.OscillatingMirrorBeamDeflector
):
    scan_product: PositiveInt = 1_000_000


class ConicOptics(BeamDeflector, cpp_class=_helios.ConicBeamDeflector):
    pass


class LineOptics(BeamDeflector, cpp_class=_helios.FiberArrayBeamDeflector):
    number_of_fibers: PositiveInt = 1


class RotatingOptics(BeamDeflector, cpp_class=_helios.PolygonMirrorBeamDeflector):
    scan_angle_effective_max: Angle = 0.0


class Prism(Model, cpp_class=_helios.Prism):
    angle: Angle
    inclined_on_left: bool
    refractive_index: PositiveFloat
    rotation_speed: AngleVelocity


class RisleyOptics(Model, cpp_class=_helios.RisleyBeamDeflector):
    prisms: tuple[Prism, ...]
    air_refractive_index: PositiveFloat = 1.0
    incident_beam: R3Vector = (0.0, 1.0, 0.0)


Optics = OscillatingOptics | ConicOptics | LineOptics | RotatingOptics | RisleyOptics


class Detector(Model, cpp_class=_helios.FullWaveformPulseDetector):
    accuracy: Length = 0.0
    range_min: Length = 0.0
    range_max: Length = math.inf


class ScannerHead(Model, cpp_class=_helios.ScannerHead):
    rotation_axis: R3Vector = (0.0, 0.0, 1.0)
    rotation_speed_max: AngleVelocity = 0.0


class ScanningDevice(Model, cpp_class=_helios.ScanningDevice):
    id: str
    supported_pulse_frequencies: tuple[Frequency, ...]
    optics: Optics

    beam_origin_position: R3Vector = (0.0, 0.0, 0.0)
    beam_origin_attitude: Rotation = Rotation()
    beam_divergence: Angle = 0.0003
    beam_divergence_x: Optional[Angle] = None
    beam_divergence_y: Optional[Angle] = None
    beam_rotation: Angle = 0.0
    beam_reference_position_m: float = 0.0
    beam_radius_x: Optional[Length] = None
    beam_radius_y: Optional[Length] = None
    beam_origin_shift_enabled: bool = False
    pulse_length: TimeInterval = 4.0 * units.ns
    wavelength: Length = 1064.0 * units.nm
    pulse_amplitude: Power = 1.0
    optical_efficiency: Annotated[float, Field(ge=0, le=1)] = 0.99
    receiver_diameter: Length = 0.15
    atmospheric_visibility: Length = 23_000.0
    received_energy_min: Power = 0.0001
    max_returns: NonNegativeInt = 0
    # Assign the definition before selecting a sampled shape.
    sampled_pulse: Optional[SampledPulse] = None
    pulse_shape: Literal["gamma", "gaussian", "sampled"] = "gamma"

    detector: Detector = Detector()
    head: ScannerHead = ScannerHead()

    @validate_call
    def set_beam_geometry(
        self,
        divergence_x: Angle,
        divergence_y: Angle,
        *,
        shift_enabled: bool,
        reference_position_m: float = 0.0,
        radius_x: Optional[Length] = None,
        radius_y: Optional[Length] = None,
    ) -> None:
        """Replace divergences and reference measurements together before tracing."""
        self._cpp_object.set_beam_geometry(
            divergence_x,
            divergence_y,
            shift_enabled=shift_enabled,
            reference_position_m=reference_position_m,
            radius_x=radius_x,
            radius_y=radius_y,
        )

    def _pre_set(self, field, value):
        if field == "sampled_pulse" and value is None and self.pulse_shape == "sampled":
            raise ValueError("sampled pulse shape requires sampled_pulse")
        if field in {"beam_divergence_x", "beam_divergence_y"} and value is None:
            return self.beam_divergence
        return value

    @classmethod
    def _from_cpp(cls, value):
        obj = Model._from_cpp.__func__(cls, value)
        obj._optics = BeamDeflector._from_cpp(value.optics)
        return obj


# None initializes an axis from the circular divergence; reads expose the
# resolved backend value, including changes made through Scanner setters.
ScanningDevice.beam_divergence_x = ScanningDevice.beam_divergence_x.getter(
    lambda self: self._cpp_object.beam_divergence_x
)
ScanningDevice.beam_divergence_y = ScanningDevice.beam_divergence_y.getter(
    lambda self: self._cpp_object.beam_divergence_y
)

ScanningDevice.beam_radius_x = ScanningDevice.beam_radius_x.getter(
    lambda self: self._cpp_object.beam_radius_x
)
ScanningDevice.beam_radius_y = ScanningDevice.beam_radius_y.getter(
    lambda self: self._cpp_object.beam_radius_y
)


class Scanner(Model, cpp_class=_helios.Scanner):
    @property
    def pulse_length(self) -> TimeInterval:
        """Emitted pulse FWHM of channel 0, in seconds."""
        return self.get_pulse_length()

    @pulse_length.setter
    def pulse_length(self, value: TimeInterval) -> None:
        self.set_pulse_length(value)

    @validate_call
    def get_pulse_length(self, index: int = 0) -> TimeInterval:
        """Return a channel's emitted pulse FWHM in seconds."""
        if not 0 <= index < self._cpp_object.num_devices:
            raise IndexError("Scanner channel index out of range")
        return self._cpp_object.get_specific_pulse_length(index)

    @validate_call
    def set_pulse_length(self, value: TimeInterval, index: int = 0) -> None:
        """Set emitted pulse FWHM in seconds or with units, e.g. ``"4 ns"``.

        Set before running the survey; its waveform settings rebuild the pulse model.
        """
        if not 0 <= index < self._cpp_object.num_devices:
            raise IndexError("Scanner channel index out of range")
        if not np.isfinite(value) or value <= 0 or not np.isfinite(value * 1e9):
            raise ValueError("Pulse length must be finite and positive")
        self._cpp_object.set_specific_pulse_length(value, index)

    @property
    def pulse_amplitude(self) -> float:
        """Whole-beam peak optical power before footprint truncation, in watts."""
        return self.get_pulse_amplitude()

    @pulse_amplitude.setter
    def pulse_amplitude(self, value: float) -> None:
        self.set_pulse_amplitude(value)

    @validate_call
    def get_pulse_amplitude(self, index: int = 0) -> float:
        """Return a channel's whole-beam peak optical power in watts."""
        if not 0 <= index < self._cpp_object.num_devices:
            raise IndexError("Scanner channel index out of range")
        return self._cpp_object.get_specific_pulse_amplitude(index)

    @validate_call
    def set_pulse_amplitude(self, value: float, index: int = 0) -> None:
        """Set finite, nonnegative whole-beam peak power in watts; zero disables returns."""
        if not 0 <= index < self._cpp_object.num_devices:
            raise IndexError("Scanner channel index out of range")
        self._cpp_object.set_specific_pulse_amplitude(value, index)

    @property
    def beam_rotation(self) -> Angle:
        """Channel 0 footprint rotation in radians, from local right toward up."""
        return self.get_beam_rotation()

    @beam_rotation.setter
    def beam_rotation(self, value: Angle) -> None:
        self.set_beam_rotation(value)

    @validate_call
    def get_beam_rotation(self, index: int = 0) -> Angle:
        """Return a channel's footprint rotation in [0, 2*pi) radians."""
        if not 0 <= index < self._cpp_object.num_devices:
            raise IndexError("Scanner channel index out of range")
        return self._cpp_object.get_beam_rotation(index)

    @validate_call
    def set_beam_rotation(self, value: Angle, index: int = 0) -> None:
        """Rotate the footprint before running a survey, e.g. ``"45 deg"``.

        Accepts finite radians or angles with units; wraps complete turns.
        Positive rotation moves emitter-local right toward up.
        """
        if not 0 <= index < self._cpp_object.num_devices:
            raise IndexError("Scanner channel index out of range")
        self._cpp_object.set_beam_rotation(value, index)

    @property
    def beam_divergence(self) -> Angle:
        """Legacy X-axis divergence; assigning a value sets both axes."""
        return self.get_beam_divergence()

    @beam_divergence.setter
    def beam_divergence(self, value: Angle) -> None:
        self.set_beam_divergence(value)

    @validate_call
    def get_beam_divergence(self, index: int = 0) -> Angle:
        """Return a channel's X-axis full divergence in radians."""
        if not 0 <= index < self._cpp_object.num_devices:
            raise IndexError("Scanner channel index out of range")
        return self._cpp_object.get_specific_beam_divergence(index)

    @validate_call
    def set_beam_divergence(self, value: Angle, index: int = 0) -> None:
        """Set a channel's full divergence and refresh derived beam state.

        Accepts radians or angles with units, for example ``"0.03 deg"``.
        """
        if not 0 <= index < self._cpp_object.num_devices:
            raise IndexError("Scanner channel index out of range")
        self._cpp_object.set_specific_beam_divergence(value, index)

    @property
    def beam_divergence_x(self) -> Angle:
        """Full 1/e² divergence along the beam X principal axis (right at zero rotation)."""
        return self.get_beam_divergence_x()

    @beam_divergence_x.setter
    def beam_divergence_x(self, value: Angle) -> None:
        self.set_beam_divergence_x(value)

    @validate_call
    def get_beam_divergence_x(self, index: int = 0) -> Angle:
        if not 0 <= index < self._cpp_object.num_devices:
            raise IndexError("Scanner channel index out of range")
        return self._cpp_object.get_beam_divergence_x(index)

    @validate_call
    def set_beam_divergence_x(self, value: Angle, index: int = 0) -> None:
        """Update only the X axis; accepts radians or angles with units."""
        if not 0 <= index < self._cpp_object.num_devices:
            raise IndexError("Scanner channel index out of range")
        self._cpp_object.set_beam_divergence_x(value, index)

    @property
    def beam_divergence_y(self) -> Angle:
        """Full 1/e² divergence along the beam Y principal axis (up at zero rotation)."""
        return self.get_beam_divergence_y()

    @beam_divergence_y.setter
    def beam_divergence_y(self, value: Angle) -> None:
        self.set_beam_divergence_y(value)

    @validate_call
    def get_beam_divergence_y(self, index: int = 0) -> Angle:
        if not 0 <= index < self._cpp_object.num_devices:
            raise IndexError("Scanner channel index out of range")
        return self._cpp_object.get_beam_divergence_y(index)

    @validate_call
    def set_beam_divergence_y(self, value: Angle, index: int = 0) -> None:
        """Update only the Y axis; accepts radians or angles with units."""
        if not 0 <= index < self._cpp_object.num_devices:
            raise IndexError("Scanner channel index out of range")
        self._cpp_object.set_beam_divergence_y(value, index)

    @validate_call
    def set_beam_divergences(self, x: Angle, y: Angle, index: int = 0) -> None:
        """Atomically set both full-angle divergences before running a survey."""
        if not 0 <= index < self._cpp_object.num_devices:
            raise IndexError("Scanner channel index out of range")
        self._cpp_object.set_beam_divergences(x, y, index)

    def _never_serialize_shallow(self) -> bool:
        return True

    @classmethod
    def _from_cpp(cls, value):
        if cls is Scanner:
            if isinstance(value, _helios.SingleScanner):
                return SingleScanner._from_cpp(value)
            if isinstance(value, _helios.MultiScanner):
                return MultiScanner._from_cpp(value)
        return Model._from_cpp.__func__(cls, value)

    @classonlymethod
    @validate_call
    def from_xml(cls, scanner_file: AssetPath, scanner_id: str = ""):
        """Classmethod to load a scanner from an XML file. The XML file should conform to the schema defined in "xsd/scanner.xsd". The scanner_id parameter can be used to specify which scanner to load if the XML file contains multiple scanners. The method validates the XML file against the schema before loading the scanner.

        :param scanner_file: The path to the XML file containing the scanner definition.
        :param scanner_id: The ID of the scanner to load from the XML file.
        :type scanner_file: AssetPath
        :type scanner_id: str
        """

        # Explain the removed setting before schema validation rejects it.
        from xml.etree import ElementTree

        for element in ElementTree.parse(scanner_file).iter():
            if (
                element.tag in ("scanner", "channel")
                and "averagePower_w" in element.attrib
            ):
                raise ValueError(
                    "averagePower_w was removed; use pulseAmplitude_W for whole-beam "
                    "peak power. To preserve legacy waveforms, multiply the old "
                    "coefficient by 4/exp(2); this is not an average-to-peak conversion."
                )

        # Validate the XML
        validate_xml_file(scanner_file, "xsd/scanner.xsd")

        _cpp_scanner = _helios.read_scanner_from_xml(
            str(scanner_file), [str(p) for p in get_asset_directories()], scanner_id
        )
        scanner = cls._from_cpp(_cpp_scanner)
        scanner._is_loaded_from_xml = True
        scanner._disable_yaml_serialization_for_descendants()
        scanner._set_constructor_provenance(
            "from_xml",
            "scanner_file",
            scanner_file=scanner_file,
            scanner_id=scanner_id,
        )
        return scanner


def _restore_device_pulse(device, saved):
    if not isinstance(saved, ScanningDevice):
        raise ValueError("Expected a scanning device")
    device.sampled_pulse = saved.sampled_pulse
    device.pulse_shape = saved.pulse_shape


def _restore_channel_pulses(channels, saved):
    if len(channels) != len(saved):
        raise ValueError("Serialized channel count differs from the XML scanner")
    for device, source in zip(channels, saved):
        _restore_device_pulse(device, source)


def _restore_scanner_pulses(scanner, saved):
    if type(scanner) is not type(saved):
        raise ValueError("Serialized scanner type differs from the XML survey")
    if isinstance(scanner, SingleScanner):
        _restore_device_pulse(scanner.device, saved.device)
    else:
        _restore_channel_pulses(scanner.channels, saved.channels)


class SingleScanner(Scanner, cpp_class=_helios.SingleScanner):
    _serialization_restore_fields = {"device": _restore_device_pulse}
    device: ScanningDevice


class MultiScanner(Scanner, cpp_class=_helios.MultiScanner):
    _serialization_restore_fields = {"channels": _restore_channel_pulses}
    channels: tuple[ScanningDevice, ...]


#
# Predefined scanners
#

ScannerFactory = Callable[[], Scanner]
SCANNER_REGISTRY: dict[str, ScannerFactory] = {}

# Gaussian beam: full width at 1/e² intensity = 2 / sqrt(2 ln 2) × FWHM (≈ 1.6986)
FWHM_TO_1_OVER_E2 = 2 / math.sqrt(2 * math.log(2))
# Gaussian beam: full width at 1/e intensity × √2 = full width at 1/e²
ONE_OVER_E_TO_1_OVER_E2 = math.sqrt(2)

# UAV mount convention: copter platforms (e.g. copter_linearpath) flip the
# scanner by ~180 deg about x, so UAV scanners rotate their beam origin by
# x 90 deg, z 90 deg to point the beam down (RIEGL UAV scanners, Livox/DJI ALS variants).
_UAV_BEAM_ORIGIN_ROTATIONS = (("x", 90 * units.deg), ("z", 90 * units.deg))
# Livox ALS variants: the TLS device is first rolled by 90 deg about its beam axis,
# so that multi-unit/multi-transceiver layouts end up in the ALS orientation
# (Mid-100: units fanned across-track; Avia/L1: transceiver line along-track;
# Mid-70: scan pattern and beam ellipse turned consistently with the others).
_LIVOX_ALS_ROLL = (("y", 90 * units.deg),)


def registered_scanner(name: str):
    """Register a predefined scanner factory under name."""

    def decorator(factory: ScannerFactory) -> ScannerFactory:
        if name in SCANNER_REGISTRY:
            raise ValueError(f"Scanner '{name}' is already registered")
        SCANNER_REGISTRY[name] = factory
        return factory

    return decorator


def list_scanners() -> list[str]:
    """List all predefined scanner names.

    :return: A list of all predefined scanner names that can be used to create scanners with scanner_from_name().
    :rtype: list[str]
    """
    return list(SCANNER_REGISTRY.keys())


@validate_call
def scanner_from_name(scanner_name: str) -> Scanner:
    """Create a predefined scanner by its string name."""
    try:
        factory = SCANNER_REGISTRY[scanner_name]
    except KeyError as exc:
        valid_names = ", ".join(list_scanners())
        raise ValueError(
            f"Unknown scanner '{scanner_name}'. Available scanners: {valid_names}"
        ) from exc
    return factory()


@registered_scanner("leica_als50")
def leica_als50() -> Scanner:
    # Intended platform: manned aircraft (e.g. sr22). The scanner has no beam-origin
    # rotation; the aircraft's scanner mount points the beam down.
    return SingleScanner(
        device=ScanningDevice(
            pulse_amplitude=16.0 / math.exp(2),
            id="leica_als50",
            supported_pulse_frequencies=(83000 * units.Hz,),
            optics=OscillatingOptics(
                scan_angle_max=37.5 * units.deg,
                scan_frequency_min=25 * units.Hz,
                scan_frequency_max=70 * units.Hz,
                scan_product=1000000,
            ),
            beam_divergence=0.33 * units.mrad,
            pulse_length=10 * units.ns,
            detector=Detector(
                accuracy=0.05 * units.m,
                range_min=200 * units.m,
            ),
        )
    )


@registered_scanner("leica_als50_ii")
def leica_als50_ii() -> Scanner:
    # Intended platform: manned aircraft (e.g. sr22). The scanner has no beam-origin
    # rotation; the aircraft's scanner mount points the beam down.
    return SingleScanner(
        device=ScanningDevice(
            pulse_amplitude=16.0 / math.exp(2),
            id="leica_als50-ii",
            supported_pulse_frequencies=(
                20000 * units.Hz,
                60000 * units.Hz,
                150000 * units.Hz,
            ),
            optics=OscillatingOptics(
                scan_angle_max=37.5 * units.deg,
                scan_frequency_min=0 * units.Hz,
                scan_frequency_max=90 * units.Hz,
                scan_product=1000000,
            ),
            beam_divergence=0.22 * units.mrad,
            pulse_length=10 * units.ns,
            wavelength=1064 * units.nm,
            max_returns=4,
            detector=Detector(
                accuracy=0.05 * units.m,
                range_min=200 * units.m,
            ),
        )
    )


@registered_scanner("optech_2033")
def optech_2033() -> Scanner:
    # Intended platform: manned aircraft (e.g. sr22). The scanner has no beam-origin
    # rotation; the aircraft's scanner mount points the beam down.
    return SingleScanner(
        device=ScanningDevice(
            pulse_amplitude=16.0 / math.exp(2),
            id="optech_2033",
            supported_pulse_frequencies=(33000 * units.Hz,),
            optics=OscillatingOptics(
                scan_angle_max=20 * units.deg,
                scan_frequency_min=0 * units.Hz,
                scan_frequency_max=40 * units.Hz,
                scan_product=590,
            ),
            beam_origin_position=(0, 0.085, 0.06),
            beam_divergence=0.3 * units.mrad * ONE_OVER_E_TO_1_OVER_E2,
            pulse_length=8 * units.ns,
            wavelength=1047 * units.nm,
            max_returns=2,
            detector=Detector(
                accuracy=0.01 * units.m,
                range_min=300 * units.m,
            ),
        )
    )


@registered_scanner("optech_3100")
def optech_3100() -> Scanner:
    # Intended platform: manned aircraft (e.g. sr22). The scanner has no beam-origin
    # rotation; the aircraft's scanner mount points the beam down.
    return SingleScanner(
        device=ScanningDevice(
            pulse_amplitude=16.0 / math.exp(2),
            id="optech_3100",
            supported_pulse_frequencies=(
                33 * units.kHz,
                50 * units.kHz,
                70 * units.kHz,
                100 * units.kHz,
            ),
            optics=OscillatingOptics(
                scan_angle_max=25 * units.deg,
                scan_frequency_min=0 * units.Hz,
                scan_frequency_max=70 * units.Hz,
                scan_product=1000,
            ),
            beam_divergence=0.3
            * units.mrad
            * ONE_OVER_E_TO_1_OVER_E2,  # or 0.8 mrad (dual)
            pulse_length=8 * units.ns,
            wavelength=1064 * units.nm,
            max_returns=4,
            detector=Detector(
                accuracy=0.015 * units.m,
                range_min=80 * units.m,
            ),
        )
    )


@registered_scanner("optech_galaxy")
def optech_galaxy() -> Scanner:
    # Intended platform: manned aircraft (e.g. sr22). The scanner has no beam-origin
    # rotation; the aircraft's scanner mount points the beam down.
    return SingleScanner(
        device=ScanningDevice(
            pulse_amplitude=16.0 / math.exp(2),
            id="optech_galaxy",
            supported_pulse_frequencies=(35 * units.kHz, 550 * units.kHz),
            optics=OscillatingOptics(
                scan_angle_max=30 * units.deg,
                scan_frequency_min=0 * units.Hz,
                scan_frequency_max=120 * units.Hz,
                scan_product=2000,
            ),
            beam_divergence=0.25 * units.mrad * ONE_OVER_E_TO_1_OVER_E2,
            # pulse length not known
            wavelength=1064 * units.nm,
            max_returns=8,
            detector=Detector(
                accuracy=0.03 * units.m,
                range_min=150 * units.m,
            ),
        )
    )


@registered_scanner("riegl_lms_q560")
def riegl_lms_q560() -> Scanner:
    # Intended platform: manned aircraft (e.g. sr22). The scanner has no beam-origin
    # rotation; the aircraft's scanner mount points the beam down.
    return SingleScanner(
        device=ScanningDevice(
            pulse_amplitude=16.0 / math.exp(2),
            id="riegl_lms-q560",
            supported_pulse_frequencies=(
                50 * units.kHz,
                100 * units.kHz,
                180 * units.kHz,
                200 * units.kHz,
                240 * units.kHz,
            ),
            optics=RotatingOptics(
                scan_angle_max=45 * units.deg,
                scan_frequency_min=10 * units.Hz,
                scan_frequency_max=160 * units.Hz,
                scan_angle_effective_max=30 * units.deg,
            ),
            beam_divergence=0.5 * units.mrad,
            # pulse length not known
            detector=Detector(
                accuracy=0.02 * units.m,
                range_min=30 * units.m,
            ),
        )
    )


@registered_scanner("riegl_lms_q780")
def riegl_lms_q780() -> Scanner:
    # Intended platform: manned aircraft (e.g. sr22). The scanner has no beam-origin
    # rotation; the aircraft's scanner mount points the beam down.
    return SingleScanner(
        device=ScanningDevice(
            pulse_amplitude=16.0 / math.exp(2),
            id="riegl_lms-q780",
            supported_pulse_frequencies=(
                100 * units.kHz,
                200 * units.kHz,
                300 * units.kHz,
                400 * units.kHz,
            ),
            optics=RotatingOptics(
                scan_angle_max=45 * units.deg,
                scan_frequency_min=10 * units.Hz,
                scan_frequency_max=200 * units.Hz,
                scan_angle_effective_max=30 * units.deg,
            ),
            beam_divergence=0.25 * units.mrad,
            wavelength=1064 * units.nm,
            pulse_length=3 * units.ns,
            detector=Detector(
                accuracy=0.02 * units.m,
                range_min=50 * units.m,
            ),
        )
    )


@registered_scanner("riegl_vq_780i")
def riegl_vq_780i() -> Scanner:
    # Intended platform: manned aircraft (e.g. sr22). The scanner has no beam-origin
    # rotation; the aircraft's scanner mount points the beam down.
    return SingleScanner(
        device=ScanningDevice(
            pulse_amplitude=16.0 / math.exp(2),
            id="riegl_vq_780i",
            supported_pulse_frequencies=(
                150 * units.kHz,
                250 * units.kHz,
                350 * units.kHz,
                500 * units.kHz,
                700 * units.kHz,
                1000 * units.kHz,
            ),
            optics=RotatingOptics(
                scan_angle_max=45 * units.deg,
                scan_frequency_min=20 * units.Hz,
                scan_frequency_max=300 * units.Hz,
                scan_angle_effective_max=30 * units.deg,
            ),
            beam_divergence=0.25 * units.mrad,
            pulse_length=3 * units.ns,
            wavelength=1064 * units.nm,
            detector=Detector(
                accuracy=0.02 * units.m,
                range_min=100 * units.m,
            ),
        )
    )


@registered_scanner("riegl_vux_1uav")
def riegl_vux_1uav() -> Scanner:
    # Intended platform: UAV/copter (e.g. copter_linearpath); the beam
    # origin is rotated (x 90 deg, z 90 deg) to point down on a copter mount.
    return SingleScanner(
        device=ScanningDevice(
            pulse_amplitude=16.0 / math.exp(2),
            id="riegl_vux-1uav",
            supported_pulse_frequencies=(
                50 * units.kHz,
                100 * units.kHz,
                200 * units.kHz,
                300 * units.kHz,
                380 * units.kHz,
                550 * units.kHz,
            ),
            optics=RotatingOptics(
                scan_angle_max=180 * units.deg,
                scan_frequency_min=10 * units.Hz,
                scan_frequency_max=200 * units.Hz,
                scan_angle_effective_max=165 * units.deg,
            ),
            beam_origin_position=(0, 0.085, 0.06),
            beam_origin_attitude=Rotation.from_axis_angles(
                rotations=_UAV_BEAM_ORIGIN_ROTATIONS
            ),
            beam_divergence=0.5 * units.mrad,
            # pulse length not known
            detector=Detector(
                accuracy=0.01 * units.m,
                range_min=3 * units.m,
            ),
        )
    )


@registered_scanner("riegl_vux_1uav22")
def riegl_vux_1uav22() -> Scanner:
    # Intended platform: UAV/copter (e.g. copter_linearpath); the beam
    # origin is rotated (x 90 deg, z 90 deg) to point down on a copter mount.
    return SingleScanner(
        device=ScanningDevice(
            pulse_amplitude=16.0 / math.exp(2),
            id="riegl_vux-1uav22",
            supported_pulse_frequencies=(
                50 * units.kHz,
                100 * units.kHz,
                200 * units.kHz,
                400 * units.kHz,
                600 * units.kHz,
                800 * units.kHz,
                1200 * units.kHz,
            ),
            optics=RotatingOptics(
                scan_angle_max=180 * units.deg,
                scan_frequency_min=10 * units.Hz,
                scan_frequency_max=200 * units.Hz,
                scan_angle_effective_max=180 * units.deg,
            ),
            beam_origin_position=(0, 0.085, 0.06),
            beam_origin_attitude=Rotation.from_axis_angles(
                rotations=_UAV_BEAM_ORIGIN_ROTATIONS
            ),
            beam_divergence=0.5 * units.mrad,
            # pulse length not known
            detector=Detector(
                accuracy=0.01 * units.m,
                range_min=1.5
                * units.m,  # at pulse frequency >= 1000 kHz (depends on power)
            ),
        )
    )


@registered_scanner("riegl_vux_1ha22")
def riegl_vux_1ha22() -> Scanner:
    # Intended platform: vehicle (e.g. vmq-1ha-car-0, RIEGL VMQ-1HA mobile mapping).
    # Mountable in any orientation (datasheet: land vehicles, tunnel measuring devices,
    # watercraft); the beam origin follows the UAV convention, so it also points down
    # on copter mounts (e.g. copter_linearpath).
    return SingleScanner(
        device=ScanningDevice(
            pulse_amplitude=16.0 / math.exp(2),
            id="riegl_vux-1ha22",
            supported_pulse_frequencies=(
                300 * units.kHz,
                500 * units.kHz,
                1000 * units.kHz,
                1250 * units.kHz,
                1500 * units.kHz,
                1800 * units.kHz,
            ),
            optics=RotatingOptics(
                scan_angle_max=180 * units.deg,
                scan_frequency_min=10 * units.Hz,
                scan_frequency_max=250 * units.Hz,
                scan_angle_effective_max=180 * units.deg,
            ),
            beam_origin_position=(0, 0.015, 0),
            beam_origin_attitude=Rotation.from_axis_angles(
                rotations=_UAV_BEAM_ORIGIN_ROTATIONS
            ),
            beam_divergence=0.5 * units.mrad,
            # pulse length not known
            detector=Detector(
                accuracy=0.005 * units.m,
                range_min=1 * units.m,
            ),
        )
    )


@registered_scanner("riegl_minivux_3uav")
def riegl_minivux_3uav() -> Scanner:
    # Intended platform: UAV/copter (e.g. copter_linearpath); the beam
    # origin is rotated (x 90 deg, z 90 deg) to point down on a copter mount.
    return SingleScanner(
        device=ScanningDevice(
            pulse_amplitude=16.0 / math.exp(2),
            id="riegl_minivux-3uav",
            supported_pulse_frequencies=(
                100 * units.kHz,
                200 * units.kHz,
                300 * units.kHz,
            ),
            optics=RotatingOptics(
                scan_angle_max=180 * units.deg,
                scan_frequency_min=10 * units.Hz,
                scan_frequency_max=100 * units.Hz,
                scan_angle_effective_max=180 * units.deg,
            ),
            beam_origin_position=(0, 0.085, 0.06),
            beam_origin_attitude=Rotation.from_axis_angles(
                rotations=_UAV_BEAM_ORIGIN_ROTATIONS
            ),
            # Datasheet: 0.5 × 1.6 mrad, FWHM (50 % peak intensity)
            beam_divergence_x=0.5 * units.mrad * FWHM_TO_1_OVER_E2,
            beam_divergence_y=1.6 * units.mrad * FWHM_TO_1_OVER_E2,
            # 13.5 mm @ exit aperture (based on RIEGL Laser Classification)
            pulse_length=6 * units.ns,  # technical manual, Section 2.5 Laser Safety
            wavelength=905 * units.nm,  # technical manual, Section 2.5 Laser Safety
            detector=Detector(
                accuracy=0.015 * units.m,
                range_min=2 * units.m,
            ),
        )
    )


# RIEGL VQ-880-G II: two independent channels (green and infrared) with different
# optics and pulse frequencies, defined here as two separate scanners
# (a MultiScanner shares one pulse frequency across all channels).


@registered_scanner("riegl_vq_880gii_green")
def riegl_vq_880gii_green() -> Scanner:
    # Intended platform: manned aircraft (e.g. sr22). The scanner has no beam-origin
    # rotation; the aircraft's scanner mount points the beam down.
    return SingleScanner(
        device=ScanningDevice(
            pulse_amplitude=16.0 / math.exp(2),
            id="riegl_vq-880g",
            supported_pulse_frequencies=(
                200 * units.kHz,
                400 * units.kHz,
                550 * units.kHz,
                700 * units.kHz,
            ),
            optics=ConicOptics(
                scan_angle_max=20 * units.deg,
                scan_frequency_min=30 * units.Hz,
                scan_frequency_max=80 * units.Hz,
            ),
            beam_origin_position=(0, 0, -0.286),
            beam_divergence=0.7 * units.mrad,  # selectable up to 2.0 mrad
            pulse_length=1.5 * units.ns,
            wavelength=532 * units.nm,
            max_returns=9,
            detector=Detector(
                accuracy=0.025 * units.m,
                range_min=10 * units.m,
            ),
        )
    )


@registered_scanner("riegl_vq_880gii_infrared")
def riegl_vq_880gii_infrared() -> Scanner:
    # Intended platform: manned aircraft (e.g. sr22). The scanner has no beam-origin
    # rotation; the aircraft's scanner mount points the beam down.
    # Scan pattern is specified as "curved parallel lines", which HELIOS does not
    # support; approximated with rotating optics (2025-05 HW).
    return SingleScanner(
        device=ScanningDevice(
            pulse_amplitude=16.0 / math.exp(2),
            id="riegl_vq-880g-infrared",
            supported_pulse_frequencies=(
                150 * units.kHz,
                300 * units.kHz,
                600 * units.kHz,
                900 * units.kHz,
            ),
            optics=RotatingOptics(
                scan_angle_max=64 * units.deg,
                scan_frequency_min=28 * units.Hz,
                scan_frequency_max=200 * units.Hz,
                scan_angle_effective_max=20 * units.deg,
            ),
            beam_origin_position=(0, 0.1355, -0.286),
            beam_divergence=0.3 * units.mrad,
            pulse_length=3 * units.ns,
            wavelength=1064 * units.nm,
            detector=Detector(
                accuracy=0.025 * units.m,
                range_min=10 * units.m,
            ),
        )
    )


@registered_scanner("riegl_vq_1560i")
def riegl_vq_1560i() -> Scanner:
    # Intended platform: manned aircraft (e.g. sr22). The scanner has no beam-origin
    # rotation; the aircraft's scanner mount points the beam down.
    channel_specs = (
        (
            "0",
            (("y", 14 * units.deg),),
            1064 * units.nm,
        ),
        (
            "1",
            (("y", -14 * units.deg),),
            1064 * units.nm,
        ),
    )
    return MultiScanner(
        channels=tuple(
            ScanningDevice(
                pulse_amplitude=16.0 / math.exp(2),
                id=channel_id,
                supported_pulse_frequencies=(
                    150 * units.kHz,
                    250 * units.kHz,
                    350 * units.kHz,
                    500 * units.kHz,
                    700 * units.kHz,
                    1000 * units.kHz,
                    2000 * units.kHz,
                ),
                optics=RotatingOptics(
                    scan_angle_max=45 * units.deg,
                    scan_frequency_min=40 * units.Hz,
                    scan_frequency_max=600 * units.Hz,
                    scan_angle_effective_max=30 * units.deg,
                ),
                beam_origin_attitude=Rotation.from_axis_angles(
                    rotations=beam_origin_rotations
                ),
                beam_divergence=0.25 * units.mrad,
                pulse_length=3 * units.ns,
                wavelength=wavelength,
                detector=Detector(
                    accuracy=0.02 * units.m,
                    range_min=100 * units.m,
                ),
            )
            for channel_id, beam_origin_rotations, wavelength in channel_specs
        )
    )


@registered_scanner("livox_mid70_als")
def livox_mid70_als() -> Scanner:
    # Intended platform: UAV/copter (e.g. copter_linearpath). The livox_mid70 device
    # rolled by 90 deg about its beam axis, like the other Livox ALS variants.
    return _livox_mid70(
        beam_origin_rotations=_LIVOX_ALS_ROLL + _UAV_BEAM_ORIGIN_ROTATIONS,
        head_rotation_axis=(1, 0, 0),
    )


@registered_scanner("livox_mid100_als")
def livox_mid100_als() -> Scanner:
    # Intended platform: UAV/copter (e.g. copter_linearpath). The livox_mid100 device
    # rolled by 90 deg about its beam axis: the three units fan out across-track.
    return _livox_mid100(mount_rotations=_LIVOX_ALS_ROLL + _UAV_BEAM_ORIGIN_ROTATIONS)


@registered_scanner("dji_zenmuse_l2_repetitive")
def dji_zenmuse_l2_repetitive() -> Scanner:
    # Intended platform: UAV/copter (e.g. copter_linearpath). The transceiver
    # line runs along-track, the wide field of view across-track.
    channel_specs = (
        # estimates; not confirmed
        ("0", 905 * units.nm, (-0.02687759, 0.99963873, 0)),
        ("1", 905 * units.nm, (-0.01613028, 0.9998699, 0)),
        ("2", 905 * units.nm, (-0.00537738, 0.99998554, 0)),
        ("3", 905 * units.nm, (0.00537738, 0.99998554, 0)),
        ("4", 905 * units.nm, (0.01613028, 0.9998699, 0)),
        ("5", 905 * units.nm, (0.02687759, 0.99963873, 0)),
    )
    return MultiScanner(
        channels=tuple(
            ScanningDevice(
                pulse_amplitude=16.0 / math.exp(2),
                id=channel_id,
                # 240,000 kHz divided by 6 channels
                supported_pulse_frequencies=(40000 * units.Hz,),
                optics=RisleyOptics(
                    # estimates; not confirmed
                    prisms=(
                        Prism(
                            angle=27.65251 * units.deg,
                            inclined_on_left=False,
                            refractive_index=1.51,
                            rotation_speed=50 * units.turn / units.s,
                        ),
                        Prism(
                            angle=29.64349 * units.deg,
                            inclined_on_left=True,
                            refractive_index=1.51,
                            rotation_speed=-50 * units.turn / units.s,
                        ),
                        Prism(
                            angle=2.78088 * units.deg,
                            inclined_on_left=True,
                            refractive_index=1.51,
                            rotation_speed=-150 * units.turn / units.s,
                        ),
                    ),
                    air_refractive_index=1,
                    incident_beam=incident_beam,
                ),
                beam_origin_attitude=Rotation.from_axis_angles(
                    rotations=_UAV_BEAM_ORIGIN_ROTATIONS
                ),
                beam_divergence_x=0.2 * units.mrad * FWHM_TO_1_OVER_E2,
                beam_divergence_y=0.6 * units.mrad * FWHM_TO_1_OVER_E2,
                # pulse_length not known, this is an estimate
                pulse_length=10 * units.ns,
                wavelength=wavelength,
                max_returns=5,
                detector=Detector(
                    accuracy=0.02 * units.m,
                    range_min=2 * units.m,
                ),
            )
            for channel_id, wavelength, incident_beam in channel_specs
        )
    )


@registered_scanner("dji_zenmuse_l2_non_repetitive")
def dji_zenmuse_l2_non_repetitive() -> Scanner:
    # Intended platform: UAV/copter (e.g. copter_linearpath). The transceiver
    # line runs along-track, the wide field of view across-track.
    channel_specs = (
        # estimates; not confirmed
        ("0", 9.05e-07 * units.m, (-0.02687759, 0.99963873, 0)),
        ("1", 9.05e-07 * units.m, (-0.01613028, 0.9998699, 0)),
        ("2", 9.05e-07 * units.m, (-0.00537738, 0.99998554, 0)),
        ("3", 9.05e-07 * units.m, (0.00537738, 0.99998554, 0)),
        ("4", 9.05e-07 * units.m, (0.01613028, 0.9998699, 0)),
        ("5", 9.05e-07 * units.m, (0.02687759, 0.99963873, 0)),
    )
    return MultiScanner(
        channels=tuple(
            ScanningDevice(
                pulse_amplitude=16.0 / math.exp(2),
                id=channel_id,
                # 240,000 Hz divided by six channels
                supported_pulse_frequencies=(40000 * units.Hz,),
                optics=RisleyOptics(
                    # estimates; not confirmed
                    prisms=(
                        Prism(
                            angle=27.65251 * units.deg,
                            inclined_on_left=False,
                            refractive_index=1.51,
                            rotation_speed=10.5283 * units.turn / units.s,
                        ),
                        Prism(
                            angle=29.64349 * units.deg,
                            inclined_on_left=True,
                            refractive_index=1.51,
                            rotation_speed=-51.6546 * units.turn / units.s,
                        ),
                        Prism(
                            angle=2.78088 * units.deg,
                            inclined_on_left=True,
                            refractive_index=1.51,
                            rotation_speed=10.52833 * units.turn / units.s,
                        ),
                    ),
                    air_refractive_index=1,
                    incident_beam=incident_beam,
                ),
                beam_origin_attitude=Rotation.from_axis_angles(
                    rotations=_UAV_BEAM_ORIGIN_ROTATIONS
                ),
                beam_divergence_x=0.2 * units.mrad * FWHM_TO_1_OVER_E2,
                beam_divergence_y=0.6 * units.mrad * FWHM_TO_1_OVER_E2,
                # pulse_length not known, this is an estimate
                pulse_length=10 * units.ns,
                wavelength=wavelength,
                max_returns=5,
                detector=Detector(
                    accuracy=0.02 * units.m,
                    range_min=2 * units.m,
                ),
            )
            for channel_id, wavelength, incident_beam in channel_specs
        )
    )


@registered_scanner("riegl_vz_400")
def riegl_vz_400() -> Scanner:
    # Intended platform: tripod (static TLS); also used on the tractor platform.
    return SingleScanner(
        device=ScanningDevice(
            pulse_amplitude=16.0 / math.exp(2),
            id="riegl_vz400",
            supported_pulse_frequencies=(100 * units.kHz, 300 * units.kHz),
            optics=RotatingOptics(
                scan_angle_max=120 * units.deg,
                scan_frequency_min=3 * units.Hz,
                scan_frequency_max=120 * units.Hz,
                scan_angle_effective_max=50 * units.deg,
            ),
            beam_origin_position=(0, 0, 0.2),
            beam_divergence=0.3 * units.mrad,
            pulse_length=3 * units.ns,  # technical manual, Section 2.3 Laser Safety
            wavelength=1550 * units.nm,
            detector=Detector(
                accuracy=0.005 * units.m,
                range_min=1.5 * units.m,
            ),
            head=ScannerHead(
                rotation_axis=(0, 0, 1),
                rotation_speed_max=60 * units.deg / units.s,
            ),
        )
    )


@registered_scanner("riegl_vz_1000")
def riegl_vz_1000() -> Scanner:
    # Intended platform: tripod (static TLS).
    return SingleScanner(
        device=ScanningDevice(
            pulse_amplitude=16.0 / math.exp(2),
            id="riegl_vz1000",
            supported_pulse_frequencies=(
                70 * units.kHz,
                100 * units.kHz,
                150 * units.kHz,
                300 * units.kHz,
            ),
            optics=RotatingOptics(
                scan_angle_max=120 * units.deg,
                scan_frequency_min=3 * units.Hz,
                scan_frequency_max=120 * units.Hz,
                scan_angle_effective_max=50 * units.deg,
            ),
            beam_divergence=0.3 * units.mrad,
            pulse_length=3
            * units.ns,  # not known, estimated to be the same as for riegl vz-400
            detector=Detector(
                accuracy=0.008 * units.m,
                range_min=2.5 * units.m,
            ),
            head=ScannerHead(
                rotation_axis=(0, 0, 1),
                rotation_speed_max=60 * units.deg / units.s,
            ),
        )
    )


@registered_scanner("riegl_vz_2000i")
def riegl_vz_2000i() -> Scanner:
    # Intended platform: tripod (static TLS).
    return SingleScanner(
        device=ScanningDevice(
            pulse_amplitude=16.0 / math.exp(2),
            id="riegl_vz2000i",
            supported_pulse_frequencies=(
                50 * units.kHz,
                100 * units.kHz,
                300 * units.kHz,
                600 * units.kHz,
                1200 * units.kHz,
            ),
            optics=RotatingOptics(
                scan_angle_max=120 * units.deg,
                scan_frequency_min=3 * units.Hz,
                scan_frequency_max=240 * units.Hz,
                scan_angle_effective_max=50 * units.deg,  # +60°/-40° vertical range
            ),
            beam_origin_position=(0, 0, 0.2),
            beam_divergence=0.27 * units.mrad,
            # 9mm @ exit aperture (based on RIEGL Laser Classification)
            pulse_length=3 * units.ns,
            detector=Detector(
                accuracy=0.005 * units.m,
                range_min=1.5 * units.m,
            ),
            wavelength=1550 * units.nm,
            head=ScannerHead(
                rotation_axis=(0, 0, 1),
                rotation_speed_max=150 * units.deg / units.s,
            ),
        )
    )


@registered_scanner("riegl_vz_600i")
def riegl_vz_600i() -> Scanner:
    # Intended platform: tripod (static TLS).
    return SingleScanner(
        device=ScanningDevice(
            pulse_amplitude=16.0 / math.exp(2),
            id="riegl_vz600i",
            supported_pulse_frequencies=(
                140 * units.kHz,
                600 * units.kHz,
                1200 * units.kHz,
                2200 * units.kHz,
            ),
            optics=RotatingOptics(
                scan_angle_max=52.5 * units.deg,
                scan_frequency_min=4 * units.Hz,
                scan_frequency_max=420 * units.Hz,
                scan_angle_effective_max=52.5 * units.deg,
            ),
            beam_origin_position=(0, 0, 0.2),
            # 7mm @ exit aperture (based on RIEGL Laser Classification)
            beam_divergence=0.35 * units.mrad,
            pulse_length=3 * units.ns,
            wavelength=1550 * units.nm,
            detector=Detector(
                accuracy=0.005 * units.m,
                range_min=0.5 * units.m,
            ),
            head=ScannerHead(
                rotation_axis=(0, 0, 1),
                rotation_speed_max=360 * units.deg / units.s,
            ),
        )
    )


@registered_scanner("riegl_vq_450")
def riegl_vq_450() -> Scanner:
    # Intended platform: vehicle (vmx-450-car-left/right, RIEGL VMX-450 mobile mapping).
    return SingleScanner(
        device=ScanningDevice(
            pulse_amplitude=16.0 / math.exp(2),
            id="riegl_vq-450",
            supported_pulse_frequencies=(
                150 * units.kHz,
                200 * units.kHz,
                300 * units.kHz,
                380 * units.kHz,
                550 * units.kHz,
            ),
            optics=RotatingOptics(
                scan_angle_max=180 * units.deg,
                scan_frequency_min=10 * units.Hz,
                scan_frequency_max=200 * units.Hz,
                scan_angle_effective_max=180 * units.deg,
            ),
            beam_origin_position=(0, 0.14, 0.126),
            # Orients the 360 deg scan plane together with the VMX-450 car mounts
            # (vmx-450-car-left/right); not the UAV mount convention.
            beam_origin_attitude=Rotation.from_axis_angles(
                rotations=(("x", 90 * units.deg), ("z", 90 * units.deg))
            ),
            # 7mm @ exit aperture
            beam_divergence=0.3 * units.mrad,
            # pulse length not known
            detector=Detector(
                accuracy=0.008 * units.m,
                range_min=1.5 * units.m,
            ),
        )
    )


@registered_scanner("livox_mid40")
def livox_mid40() -> Scanner:
    # Intended platform: tripod or ground vehicle, level and forward-looking.
    return SingleScanner(
        device=ScanningDevice(
            pulse_amplitude=16.0 / math.exp(2),
            id="livox_mid-40",
            supported_pulse_frequencies=(100000 * units.Hz,),
            optics=RisleyOptics(
                # Wedge angles from Meyer et al. (in prep.): -17.9630° / +17.9630°,
                # i.e. PA-AP configuration (angled faces facing each other).
                prisms=(
                    Prism(
                        angle=17.9630 * units.deg,
                        inclined_on_left=False,  # PA
                        refractive_index=1.51,
                        rotation_speed=121.5666 * units.turn / units.s,
                    ),
                    Prism(
                        angle=17.9630 * units.deg,
                        inclined_on_left=True,  # AP
                        refractive_index=1.51,
                        rotation_speed=-77.7333 * units.turn / units.s,
                    ),
                ),
                air_refractive_index=1,
                incident_beam=(0, 1, 0),
            ),
            beam_divergence_x=0.03 * units.deg * FWHM_TO_1_OVER_E2,
            beam_divergence_y=0.28 * units.deg * FWHM_TO_1_OVER_E2,
            # pulse length not known
            wavelength=905 * units.nm,
            max_returns=2,
            detector=Detector(
                accuracy=0.01 * units.m,
                range_min=1 * units.m,
            ),
        )
    )


def _livox_mid100(mount_rotations: tuple) -> Scanner:
    # Three Mid-40 units fanned out by +-30 deg about z (horizontal fan for a level,
    # forward-looking mount). mount_rotations are applied after the fan rotation.
    channel_specs = (
        ("0", (("z", -30 * units.deg),)),
        ("1", ()),
        ("2", (("z", 30 * units.deg),)),
    )
    return MultiScanner(
        channels=tuple(
            ScanningDevice(
                pulse_amplitude=16.0 / math.exp(2),
                id=channel_id,
                supported_pulse_frequencies=(100000 * units.Hz,),
                optics=RisleyOptics(
                    # Wedge angles from Meyer et al. (in prep.): -17.9630° / +17.9630°,
                    # i.e. PA-AP configuration (angled faces facing each other).
                    prisms=(
                        Prism(
                            angle=17.9630 * units.deg,
                            inclined_on_left=False,  # PA
                            refractive_index=1.51,
                            rotation_speed=121.5666 * units.turn / units.s,
                        ),
                        Prism(
                            angle=17.9630 * units.deg,
                            inclined_on_left=True,  # AP
                            refractive_index=1.51,
                            rotation_speed=-77.7333 * units.turn / units.s,
                        ),
                    ),
                    air_refractive_index=1,
                    incident_beam=(0, 1, 0),
                ),
                beam_origin_attitude=Rotation.from_axis_angles(
                    rotations=fan_rotations + mount_rotations
                ),
                beam_divergence_x=0.03 * units.deg * FWHM_TO_1_OVER_E2,
                beam_divergence_y=0.28 * units.deg * FWHM_TO_1_OVER_E2,
                # pulse length not known
                wavelength=905 * units.nm,
                max_returns=2,
                detector=Detector(
                    accuracy=0.02 * units.m,
                    range_min=1 * units.m,
                ),
            )
            for channel_id, fan_rotations in channel_specs
        )
    )


@registered_scanner("livox_mid100")
def livox_mid100() -> Scanner:
    # Intended platform: tripod or ground vehicle, level and forward-looking.
    # For UAV/copter use livox_mid100_als.
    return _livox_mid100(mount_rotations=())


def _livox_mid70(beam_origin_rotations: tuple, head_rotation_axis) -> Scanner:
    return SingleScanner(
        device=ScanningDevice(
            pulse_amplitude=16.0 / math.exp(2),
            id="livox_mid-70",
            supported_pulse_frequencies=(100 * units.kHz,),
            optics=RisleyOptics(
                # estimates; not confirmed
                prisms=(
                    Prism(
                        angle=29.7 * units.deg,
                        inclined_on_left=False,
                        refractive_index=1.5095,
                        rotation_speed=-77.733333333 * units.turn / units.s,
                    ),
                    Prism(
                        angle=29.7 * units.deg,
                        inclined_on_left=True,
                        refractive_index=1.5095,
                        rotation_speed=121.566666666 * units.turn / units.s,
                    ),
                ),
                air_refractive_index=1,
                incident_beam=(0, 1, 0),
            ),
            beam_origin_attitude=Rotation.from_axis_angles(
                rotations=beam_origin_rotations
            ),
            beam_divergence_x=0.03 * units.deg * FWHM_TO_1_OVER_E2,
            beam_divergence_y=0.28 * units.deg * FWHM_TO_1_OVER_E2,
            pulse_length=4 * units.ns,
            wavelength=905 * units.nm,
            max_returns=2,
            detector=Detector(
                accuracy=0.02 * units.m,
                range_min=2 * units.m,
            ),
            head=ScannerHead(
                rotation_axis=head_rotation_axis,
                rotation_speed_max=0 * units.rad / units.s,
            ),
        )
    )


@registered_scanner("livox_mid70")
def livox_mid70() -> Scanner:
    # Intended platform: tripod or ground vehicle, level and forward-looking.
    # For UAV/copter use livox_mid70_als.
    return _livox_mid70(beam_origin_rotations=(), head_rotation_axis=(0, 0, 1))


def _livox_avia_non_repetitive(mount_rotations: tuple) -> Scanner:
    # Six transceivers (channels) share one two-prism Risley deflector
    channel_specs = (
        ("0", (0, 0.99935358, -0.03595025)),
        ("1", (0, 0.99976695, -0.02158825)),
        ("2", (0, 0.99997410, -0.00719768)),
        ("3", (0, 0.99997406, 0.00720281)),
        ("4", (0, 0.99976681, 0.02159454)),
        ("5", (0, 0.99935326, 0.03595903)),
    )
    return MultiScanner(
        channels=tuple(
            ScanningDevice(
                pulse_amplitude=16.0 / math.exp(2),
                id=channel_id,
                # 240,000 Hz divided by six channels
                supported_pulse_frequencies=(40_000 * units.Hz,),
                optics=RisleyOptics(
                    # Wedge angles from Meyer et al. (in prep.): PA-PA configuration.
                    prisms=(
                        Prism(
                            angle=17.9727 * units.deg,
                            inclined_on_left=False,  # PA
                            refractive_index=1.7594,
                            rotation_speed=131.5497 * units.turn / units.s,
                        ),
                        Prism(
                            angle=19.1007 * units.deg,
                            inclined_on_left=False,  # PA
                            refractive_index=1.7594,
                            rotation_speed=-40.7998 * units.turn / units.s,
                        ),
                    ),
                    air_refractive_index=1,
                    incident_beam=incident_beam,
                ),
                beam_origin_attitude=Rotation.from_axis_angles(
                    rotations=mount_rotations
                ),
                beam_divergence_x=0.03 * units.deg * FWHM_TO_1_OVER_E2,
                beam_divergence_y=0.28 * units.deg * FWHM_TO_1_OVER_E2,
                # pulse_length not known, this is an estimate
                pulse_length=10 * units.ns,
                wavelength=905 * units.nm,
                max_returns=3,
                detector=Detector(
                    accuracy=0.02 * units.m,
                    range_min=1 * units.m,
                ),
            )
            for channel_id, incident_beam in channel_specs
        )
    )


@registered_scanner("livox_avia_non_repetitive")
def livox_avia_non_repetitive() -> Scanner:
    # Intended platform: tripod or ground vehicle, level and forward-looking
    # (transceivers stacked vertically). For UAV/copter use the DJI Zenmuse L1.
    return _livox_avia_non_repetitive(mount_rotations=())


@registered_scanner("dji_zenmuse_l1_non_repetitive")
def dji_zenmuse_l1_non_repetitive() -> Scanner:
    # Intended platform: UAV/copter (e.g. copter_linearpath). The DJI Zenmuse L1
    # carries a Livox Avia, rolled by 90 deg about its beam axis: the transceiver
    # line runs along-track and the wide field of view across-track.
    return _livox_avia_non_repetitive(
        mount_rotations=_LIVOX_ALS_ROLL + _UAV_BEAM_ORIGIN_ROTATIONS
    )


@registered_scanner("vlp16")
def vlp16() -> Scanner:
    # Intended platform: ground vehicle (e.g. vehicle_linearpath) or tripod, level mount.
    channel_angles = (-15, 1, -13, 3, -11, 5, -9, 7, -7, 9, -5, 11, -3, 13, -1, 15)
    channel_specs = tuple(
        (str(channel_id), (("x", angle * units.deg),), 905 * units.nm)
        for channel_id, angle in enumerate(channel_angles)
    )
    return MultiScanner(
        channels=tuple(
            ScanningDevice(
                pulse_amplitude=16.0 / math.exp(2),
                id=channel_id,
                # 300,000 pts/s divided by 16 channels
                supported_pulse_frequencies=(18750 * units.Hz,),
                optics=RotatingOptics(
                    scan_angle_max=1 * units.deg,
                    scan_frequency_min=0 * units.Hz,
                    scan_frequency_max=0 * units.Hz,
                    scan_angle_effective_max=1 * units.deg,
                ),
                beam_origin_attitude=Rotation.from_axis_angles(
                    rotations=beam_origin_rotations
                ),
                # datasheet values, assumed to be defined as full angles at FWHM
                beam_divergence_x=3.0 * units.mrad * FWHM_TO_1_OVER_E2,
                beam_divergence_y=1.5 * units.mrad * FWHM_TO_1_OVER_E2,
                # pulse length not known
                wavelength=wavelength,
                max_returns=2,
                detector=Detector(
                    accuracy=0.03 * units.m,
                    range_min=0.09144 * units.m,
                    range_max=100 * units.m,
                ),
                head=ScannerHead(
                    rotation_axis=(0, 0, 1),
                    rotation_speed_max=20 * units.turn / units.s,
                ),
            )
            for channel_id, beam_origin_rotations, wavelength in channel_specs
        )
    )


@registered_scanner("velodyne_hdl_64e")
def velodyne_hdl_64e() -> Scanner:
    # Intended platform: ground vehicle (e.g. vehicle_linearpath), level mount.
    channel_angles = (
        -24.8,
        -24.375,
        -23.949,
        -23.524,
        -23.098,
        -22.673,
        -22.248,
        -21.822,
        -21.397,
        -20.971,
        -20.546,
        -20.121,
        -19.695,
        -19.27,
        -18.844,
        -18.419,
        -17.994,
        -17.568,
        -17.143,
        -16.717,
        -16.292,
        -15.867,
        -15.441,
        -15.016,
        -14.59,
        -14.165,
        -13.74,
        -13.314,
        -12.889,
        -12.463,
        -12.038,
        -11.613,
        -11.187,
        -10.762,
        -10.337,
        -9.9111,
        -9.4857,
        -9.0603,
        -8.6349,
        -8.2095,
        -7.7841,
        -7.3587,
        -6.9333,
        -6.5079,
        -6.0825,
        -5.6571,
        -5.2317,
        -4.8063,
        -4.381,
        -3.9556,
        -3.5302,
        -3.1048,
        -2.6794,
        -2.254,
        -1.8286,
        -1.4032,
        -0.97778,
        -0.55238,
        -0.12698,
        0.29841,
        0.72381,
        1.1492,
        1.5746,
        2.0,
    )
    channel_specs = tuple(
        (
            str(channel_id),
            (("x", angle * units.deg),),
            905 * units.nm,
            (0, 1, 0),
        )
        for channel_id, angle in enumerate(channel_angles)
    )
    return MultiScanner(
        channels=tuple(
            ScanningDevice(
                pulse_amplitude=16.0 / math.exp(2),
                id=channel_id,
                supported_pulse_frequencies=(20833 * units.Hz,),
                optics=RotatingOptics(
                    scan_angle_max=1 * units.deg,
                    scan_frequency_min=0 * units.Hz,
                    scan_frequency_max=0 * units.Hz,
                    scan_angle_effective_max=1 * units.deg,
                ),
                beam_origin_attitude=Rotation.from_axis_angles(
                    rotations=beam_origin_rotations
                ),
                beam_divergence=2.09 * units.mrad * FWHM_TO_1_OVER_E2,
                pulse_length=10 * units.ns,
                wavelength=wavelength,
                max_returns=1,
                detector=Detector(
                    accuracy=0.02 * units.m,
                    range_min=0.9144 * units.m,
                    range_max=120 * units.m,
                ),
                head=ScannerHead(
                    rotation_axis=(0, 0, 1),
                    rotation_speed_max=15 * units.turn / units.s,
                ),
            )
            for channel_id, beam_origin_rotations, wavelength, incident_beam in channel_specs
        )
    )


### "Fantasy" Scanners ###


@registered_scanner("tractor_scanner")
def tractor_scanner() -> Scanner:
    # Intended platform: tractor.
    return SingleScanner(
        device=ScanningDevice(
            pulse_amplitude=16.0 / math.exp(2),
            id="tractorscanner",
            supported_pulse_frequencies=(
                1000 * units.Hz,
                50000 * units.Hz,
                100000 * units.Hz,
                200000 * units.Hz,
            ),
            optics=OscillatingOptics(
                scan_angle_max=30 * units.deg,
                scan_frequency_min=100 * units.Hz,
                scan_frequency_max=50 * units.Hz,
                scan_product=1000000,
            ),
            beam_divergence=0.35 * units.mrad,
            pulse_length=4 * units.ns,
            detector=Detector(
                accuracy=0 * units.m,
                range_min=0 * units.m,
            ),
        )
    )


@registered_scanner("pano_scanner")
def pano_scanner() -> Scanner:
    # Intended platform: tripod (static TLS).
    return SingleScanner(
        device=ScanningDevice(
            pulse_amplitude=16.0 / math.exp(2),
            id="panoscanner",
            supported_pulse_frequencies=(100 * units.kHz, 300 * units.kHz),
            optics=RotatingOptics(
                scan_angle_max=180 * units.deg,
                scan_frequency_min=0 * units.Hz,
                scan_frequency_max=12000 * units.Hz,
                scan_angle_effective_max=150 * units.deg,
            ),
            beam_origin_position=(0, 0, 0.2),
            beam_origin_attitude=Rotation.from_axis_angles(
                rotations=(("x", 90 * units.deg),)
            ),
            beam_divergence=0.3 * units.mrad,
            pulse_length=5 * units.ns,
            detector=Detector(
                accuracy=0.005 * units.m,
                range_min=0.01 * units.m,
            ),
            head=ScannerHead(
                rotation_axis=(0, 0, 1),
                rotation_speed_max=500 * units.deg / units.s,
            ),
        )
    )
