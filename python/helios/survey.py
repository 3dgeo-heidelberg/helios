from helios import live
from helios.leg import Leg
from helios.platforms import (
    Platform,
    PlatformSettings,
    traj_csv_dtype,
    TrajectorySettings,
    _specify_platform_settings_type,
)
from helios.scanner import Scanner, ScannerSettings, _restore_scanner_pulses
from helios.scene import DynamicScene, StaticScene, _Scene
from helios.callbacks import (
    CPP_HOOK_END_OF_LEG_POLICY_MAP,
    CPP_HOOK_PAYLOAD_MAP,
    CPP_HOOK_POINT_MAP,
    HookEndOfLegPolicy,
    HookPayload,
    HookPoint,
    SurveyHook,
    build_progressbar_callbacks,
)
from helios.settings import (
    ExecutionSettings,
    FullWaveformSettings,
    OutputFormat,
    OutputSettings,
    compose_execution_settings,
    compose_output_settings,
    build_logging_config,
)
from helios.utils import (
    get_asset_directories,
    meas_dtype,
    traj_dtype,
    apply_scene_shift,
    is_xml_loaded,
    check_integrate_survey_and_legs,
    classonlymethod,
)
from helios.validation import (
    AssetPath,
    Model,
    validate_xml_file,
)
from helios.live import LiveViewer
from helios.logger import configure_logging, get_logger

from datetime import datetime, timezone
from numpydantic import NDArray
from pathlib import Path
from pydantic import Field, validate_call
from typing import Annotated, Optional, Sequence, Tuple
import threading

import numpy as np
import tempfile
import laspy
import weakref

import _helios


def _start_playback_interruptible(playback, poll_interval=0.1):
    error = []

    def _run():
        try:
            playback.start()
        except BaseException as exc:
            error.append(exc)

    worker = threading.Thread(target=_run)
    worker.start()
    try:
        while worker.is_alive():
            worker.join(timeout=poll_interval)
    except KeyboardInterrupt:
        playback.stop()
        worker.join()
        raise
    if error:
        raise error[0]


def _resolve_live_session(live):
    if live is False or live is None:
        return None

    if live is True:
        return LiveViewer()

    if isinstance(live, LiveViewer):
        return live

    raise TypeError("live must be False, True, or LiveViewer instance")


class Survey(Model, cpp_class=_helios.Survey):
    """
    The main class representing the survey. It combines all the information about the survey, including the scanner, platform.
    Legs can be added using the `add_leg` method. The survey can be executed using the `run` method.

    :param scanner: The scanner to use for the survey.
    :param platform: The platform to use for the survey.
    :param scene: The scene to use for the survey.
    :param legs: The legs to use for the survey. Legs can also be added using the `add_leg` method.
    :param name: The name of the survey.
    :param gps_time: The GPS start time for the survey. If none is specified, the current time will be used.
    :param full_waveform_settings: The settings for the full waveform recording. If none is specified, the default settings will be used.
    :type scanner: Scanner
    :type platform: Platform
    :type scene: StaticScene | DynamicScene
    :type legs: Tuple[Leg, ...]
    :type name: str
    :type gps_time: datetime
    :type full_waveform_settings: FullWaveformSettings
    """

    scanner: Scanner
    platform: Platform
    scene: _Scene
    legs: Tuple[Leg, ...] = ()
    name: str = ""
    gps_time: datetime = datetime.now(timezone.utc)
    full_waveform_settings: FullWaveformSettings = FullWaveformSettings()
    # Configuration overrides survive YAML replay of an XML-loaded survey.
    _serialization_restore_fields = {"scanner": _restore_scanner_pulses}
    _serialization_replace_model_fields = frozenset({"full_waveform_settings"})

    @validate_call(config={"arbitrary_types_allowed": True})
    def run(
        self,
        execution_settings: Optional[ExecutionSettings] = None,
        output_settings: Optional[OutputSettings] = None,
        callbacks: Optional[Sequence[SurveyHook]] = None,
        live: bool | LiveViewer = False,
        **parameters,
    ):
        """
        Run the survey with the given execution and output settings.
        The settings can be provided as class instances or directly as the individual parameters of those classes.

        :param execution_settings: The execution settings to use for the survey.
        :param output_settings: The output settings to use for the survey.
        :param callbacks: The callbacks to use for the survey execution.
        :param live: Whether to use a live viewer for the survey execution. If True, a LiveViewer instance will be created and used. If False, no live viewer will be used. If a LiveViewer instance is provided, it will be used.
        :param parameters: Individual parameters to set on the execution and output settings. These will override the settings provided in the execution_settings and output_settings parameters.
        :type execution_settings: Optional[ExecutionSettings]
        :type output_settings: Optional[OutputSettings]
        :type callbacks: Optional[Sequence[SurveyHook]]
        :type live: bool | LiveViewer
        """
        scene = self.scene
        if isinstance(scene, DynamicScene):
            scene._ensure_fresh_for_playback()
            if live is True or isinstance(live, LiveViewer):
                raise NotImplementedError(
                    "Live viewing is not supported for DynamicScene because the "
                    "viewer cannot update moving geometry yet."
                )

        # TODO: Options that need to be incorporated:
        # * Logging options from execution_settings
        # Update the settings to use
        execution_settings = compose_execution_settings(execution_settings, parameters)
        output_settings = compose_output_settings(output_settings, parameters)
        las_intensity = output_settings._las_intensity_settings()
        callbacks = tuple(callbacks or ())
        progressbar_controller = None

        # Update logs settings
        configure_logging(
            build_logging_config(
                execution_settings, log_dir=Path(output_settings.output_dir) / "logs"
            ),
            force=False,
        )

        # Throw if there are still unknown parameters left
        if parameters:
            raise ValueError(f"Unknown parameters: {', '.join(parameters)}")

        # Ensure that the scene has been finalized
        if isinstance(scene, StaticScene) and not is_xml_loaded(scene):
            scene._finalize(execution_settings)

        scene._set_reflectances(self.scanner._cpp_object.wavelength)

        # we need to add serial IDs to the legs for proper process of writing into the file
        for i, leg in enumerate(self.legs):
            leg._cpp_object.serial_id = i

        # Apply shift once and only if the survey is not loaded from XML
        if not is_xml_loaded(self):
            check_integrate_survey_and_legs(self)
            apply_scene_shift(self, execution_settings)

        # Set the full waveform settings on every scanning device. The
        # non-indexed overload only updates device 0 of a multi-scanner.
        for device_index in range(self.scanner._cpp_object.num_devices):
            self.scanner._cpp_object.apply_settings_FWF(
                self.full_waveform_settings._cpp_object,
                device_index,
            )

        # also, for proper writing into the file, we need to set IDs for the scene parts
        if isinstance(scene, StaticScene):
            for i, scene_part in enumerate(scene.scene_parts):
                if scene_part.id is None:
                    scene_part.id = str(i)

        if output_settings.format in (OutputFormat.NPY, OutputFormat.LASPY):
            las_output, zip_output, export_to_file = False, False, False
            fms = None

        else:
            # Make the given output path absolute
            output = Path(output_settings.output_dir).absolute()
            export_to_file = True
            # Determine boolean flags for the output
            las_output, zip_output = {
                "laz": (True, True),
                "las": (True, False),
                "xyz": (False, False),
            }.get(output_settings.format)

            self.scanner._cpp_object.write_waveform = output_settings.write_waveform
            self.scanner._cpp_object.write_pulse = output_settings.write_pulse

            fms = _helios.FMSFacadeFactory(las_intensity).build_facade(
                str(output),
                output_settings.las_scale,
                las_output,
                False,
                zip_output,
                output_settings.split_by_channel,
                self._cpp_object,
            )
            fms.write.write_hit_object_class = output_settings.write_hit_object_class

        live_session = _resolve_live_session(live)
        if live_session is not None:
            live_session.attach_to_survey(self)
        # Set up internal data structures for the execution

        accuracy = self.scanner._cpp_object.detector.accuracy
        ptpf = _helios.PulseThreadPoolFactory(
            execution_settings.parallelization,
            execution_settings.num_threads - 1,
            accuracy,
            execution_settings.chunk_size,
            execution_settings.warehouse_factor,
        )
        pulse_thread_pool = ptpf.make_pulse_thread_pool()
        playback = _helios.SurveyPlayback(
            self._cpp_object,
            execution_settings.parallelization,
            pulse_thread_pool,
            execution_settings.chunk_size,
            str(self.gps_time.timestamp()),
            export_to_file,
            execution_settings.discard_shutdown,
            fms,
        )
        self.scanner._cpp_object.all_measurements = np.empty((0,), dtype=meas_dtype)
        self.scanner._cpp_object.all_trajectories = np.empty((0,), dtype=traj_dtype)
        self.scanner._cpp_object.all_output_paths = np.empty((0,))
        self.scanner._cpp_object.all_measurements_mutex = None
        num_source_legs = self._cpp_object.num_source_legs

        progressbar_callbacks, progressbar_controller = build_progressbar_callbacks(
            strategy=execution_settings.progressbar,
            num_legs=num_source_legs,
        )
        callbacks = callbacks + progressbar_callbacks
        if live_session is not None:
            callbacks = callbacks + live_session.callbacks()

        for hook in callbacks:
            registration = _helios.SurveyHookRegistration()
            registration.point = CPP_HOOK_POINT_MAP[hook.point]
            registration.payload = CPP_HOOK_PAYLOAD_MAP[hook.payload]
            end_of_leg_policy = hook.end_of_leg_policy or HookEndOfLegPolicy.NONE
            registration.end_of_leg_policy = CPP_HOOK_END_OF_LEG_POLICY_MAP[
                end_of_leg_policy
            ]
            registration.barrier = hook.barrier
            registration.callback = hook.callback
            registration.sim_time_s = (
                float(hook.sim_time) if hook.sim_time is not None else 0.0
            )
            registration.period_s = (
                float(hook.period) if hook.period is not None else 0.0
            )
            playback.add_hook(registration)

        # Start simulating the survey
        try:
            if live_session is not None:
                live_session.start()
            if isinstance(scene, DynamicScene):
                scene._claim_for_playback()
                try:
                    _start_playback_interruptible(playback)
                finally:
                    scene._consume_after_playback()
            else:
                _start_playback_interruptible(playback)
        finally:
            if progressbar_controller is not None:
                progressbar_controller.close()
            if live_session is not None:
                live_session.close_producer_input()

        if output_settings.format in (OutputFormat.NPY, OutputFormat.LASPY):
            # TODO: Handle situation when measurements or trajectories are empty, since they turned out to be not necessarily required
            measurements = self.scanner._cpp_object.all_measurements

            trajectories = self.scanner._cpp_object.all_trajectories
            if output_settings.format == OutputFormat.NPY:
                return measurements, trajectories

            if output_settings.format == OutputFormat.LASPY:
                # add check for classification values to be in range 0-255, otherwise set to 1 (Unclassified)
                classification = measurements["classification"]
                not_in_range = (classification < 0) | (classification > 255)
                not_in_range_hit_object_class = (classification < 0) | (
                    classification > 65535
                )
                warning_mask = (
                    not_in_range_hit_object_class
                    if output_settings.write_hit_object_class
                    else not_in_range
                )

                if warning_mask.any():
                    field = (
                        "hitObjectClass field (0-65535)"
                        if output_settings.write_hit_object_class
                        else "LAS classification field (0-255)"
                    )
                    get_logger().warning(
                        f"{int(warning_mask.sum())} measurements have a classification that does not fit the {field}. They will be set to 1 (Unclassified) in the output."
                    )

                header = laspy.LasHeader(version="1.4", point_format=6)
                header.add_extra_dims(
                    [
                        laspy.ExtraBytesParams("echo_width", "f8"),
                        laspy.ExtraBytesParams("fullwaveIndex", "i4"),
                        laspy.ExtraBytesParams("hitObjectId", "i4"),
                        laspy.ExtraBytesParams(
                            "heliosAmplitude", "f8", "Received peak power (nW)"
                        ),
                    ]
                )
                if output_settings.write_hit_object_class:
                    header.add_extra_dims(
                        [laspy.ExtraBytesParams("hitObjectClass", "u2")]
                    )
                header.generating_software = "HELIOS++"
                header.vlrs.append(
                    laspy.VLR(
                        user_id="HELIOS++",
                        record_id=1,
                        description="LAS intensity encoding",
                        record_data=las_intensity.metadata().encode("ascii"),
                    )
                )

                las = laspy.LasData(header)
                las.synthetic = np.ones_like(las.synthetic)

                las.x = measurements["position"][:, 0]
                las.y = measurements["position"][:, 1]
                las.z = measurements["position"][:, 2]
                las.heliosAmplitude = measurements["intensity"]
                las.intensity = las_intensity.encode(measurements["intensity"])
                return_number = measurements["return_number"]
                number_of_returns = measurements["number_of_returns"]
                max_return_number = 15
                return_overflow_mask = (return_number > max_return_number) | (
                    number_of_returns > max_return_number
                )
                if return_overflow_mask.any():
                    affected_pulses = len(
                        np.unique(
                            measurements[
                                ["channel_id", "fullwave_index", "point_source_id"]
                            ][return_overflow_mask]
                        )
                    )
                    pulse_word = "pulse" if affected_pulses == 1 else "pulses"
                    get_logger().warning(
                        f"{affected_pulses} {pulse_word} exceeded the maximum LAS return limit of "
                        f"{max_return_number}. Return numbers and number of returns above "
                        f"{max_return_number} were clamped to {max_return_number}. "
                        "NPY and XYZ outputs keep the original values."
                    )

                las.return_number = np.clip(return_number, 0, max_return_number).astype(
                    np.uint8
                )
                las.number_of_returns = np.clip(
                    number_of_returns, 0, max_return_number
                ).astype(np.uint8)
                las.gps_time = measurements["gps_time"]
                las.classification = np.where(
                    not_in_range, 1, measurements["classification"]
                ).astype(np.uint8)
                if output_settings.write_hit_object_class:
                    las.hitObjectClass = np.where(
                        not_in_range_hit_object_class, 1, classification
                    ).astype(np.uint16)
                las.echo_width = measurements["echo_width"]
                las.fullwaveIndex = measurements["fullwave_index"]
                las.hitObjectId = measurements["hit_object_id"]

                return las, trajectories

        # Return path to the created output directory
        return Path(playback.fms.write.get_measurement_writer_output_path()).parent

    def add_leg(
        self,
        leg: Optional[Leg] = None,
        platform_settings: Optional[PlatformSettings] = None,
        scanner_settings: Optional[ScannerSettings] = None,
        trajectory_settings: Optional[TrajectorySettings] = None,
        **parameters,
    ):
        """Add a new leg to the survey.

        It can either be already constructed or it will be constructed
        from the provided settings.

        The settings can be provided as class instances or directly as the individual parameters of those classes.

        :param leg: The leg to add. If none is specified, a leg will be constructed from the provided settings.
        :param platform_settings: The settings for the platform for this leg.
        :param scanner_settings: The settings for the scanner for this leg.
        :param trajectory_settings: The settings for the trajectory for this leg.
        :type leg: Optional[Leg]
        :type platform_settings: Optional[PlatformSettings]
        :type scanner_settings: Optional[ScannerSettings]
        :type trajectory_settings: Optional[TrajectorySettings]
        """

        copy_platform_settings = (
            platform_settings.__class__()
            if platform_settings is not None
            else PlatformSettings()
        )
        copy_scanner_settings = (
            scanner_settings.__class__()
            if scanner_settings is not None
            else ScannerSettings()
        )
        # Set the parameters given as scanner + platform settings
        if platform_settings is not None:
            copy_platform_settings.update_from_object(platform_settings)
        else:
            copy_platform_settings = _specify_platform_settings_type(parameters)

        if scanner_settings is not None:
            copy_scanner_settings.update_from_object(scanner_settings)

        if trajectory_settings is not None:
            copy_trajectory_settings = TrajectorySettings()
            copy_trajectory_settings.update_from_object(trajectory_settings)
        else:
            copy_trajectory_settings = None

        # We construct a leg if none was provided
        if leg is None:
            leg = Leg(
                platform_settings=copy_platform_settings,
                scanner_settings=copy_scanner_settings,
                trajectory_settings=copy_trajectory_settings,
            )
        else:
            if platform_settings is not None:
                leg.platform_settings.update_from_object(copy_platform_settings)
            if scanner_settings is not None:
                leg.scanner_settings.update_from_object(copy_scanner_settings)
            if trajectory_settings is not None:
                leg.trajectory_settings.update_from_object(copy_trajectory_settings)

        # Update with the rest of the given parameters
        leg.platform_settings.update_from_dict(parameters, skip_exceptions=True)
        leg.scanner_settings.update_from_dict(parameters, skip_exceptions=True)
        leg.scanner_settings._resolve_for_scanner(self.scanner)
        # If there are parameters left, we raise an error
        if parameters:
            raise ValueError(f"Unknown parameters: {', '.join(parameters)}")

        # By using assignment instead of append,
        # we ensure that the property is validated
        self.legs = self.legs + (leg,)

    @classonlymethod
    @validate_call
    def from_xml(
        cls,
        survey_file: AssetPath,
    ):
        """Construct the survey object from an XML file.

        :param survey_file: The path to the XML file containing the survey definition. The XML file should conform to the schema defined in "xsd/survey.xsd".
        :type survey_file: AssetPath
        """

        # Validate the XML
        validate_xml_file(survey_file, "xsd/survey.xsd")

        _cpp_survey = _helios.read_survey_from_xml(
            str(survey_file),
            [str(p) for p in get_asset_directories()],
            True,
        )

        survey = cls._from_cpp(_cpp_survey)
        # Full-waveform settings belong to the survey in the Python API. The
        # native survey loader stores them on the scanner, so copy them into
        # the survey-owned settings before returning the model.
        survey.full_waveform_settings = FullWaveformSettings._from_cpp(
            _cpp_survey.scanner.FWF_settings
        )
        survey._is_loaded_from_xml = True
        survey.scene._is_loaded_from_xml = True
        survey._disable_yaml_serialization_for_descendants()
        survey._set_constructor_provenance(
            "from_xml", "survey_file", survey_file=survey_file
        )

        return survey

    def _pre_set(self, field, value):
        if field == "scanner":
            owner_ref = getattr(value, "_survey_owner_ref", None)
            owner = owner_ref() if owner_ref is not None else None
            if owner is not None and owner is not self:
                raise ValueError(f"Value {value} is already used by another instance")

            old_scanner = getattr(self, "_scanner", None)
            value._survey_owner_ref = weakref.ref(self)
            if old_scanner is not None and old_scanner is not value:
                old_owner_ref = getattr(old_scanner, "_survey_owner_ref", None)
                if old_owner_ref is not None and old_owner_ref() is self:
                    del old_scanner._survey_owner_ref

        if field == "scene":
            old_scene = getattr(self, "_scene", None)
            if isinstance(value, DynamicScene):
                value._claim_owner(self)
            if isinstance(old_scene, DynamicScene) and old_scene is not value:
                old_scene._release_owner(self)

    def _ensure_clone_supported(self):
        if isinstance(self.scene, DynamicScene):
            raise NotImplementedError(
                "Cloning a Survey with a DynamicScene is not supported; load a "
                "fresh survey or scene from XML instead."
            )

    def clone(self):
        """Create an independent copy when the survey has a static scene."""

        self._ensure_clone_supported()
        return super().clone()

    def __deepcopy__(self, memo):
        """Deep-copy a survey when its scene supports independent copying."""

        self._ensure_clone_supported()
        return super().__deepcopy__(memo)
