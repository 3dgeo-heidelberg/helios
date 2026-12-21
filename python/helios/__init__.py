# Export the version given in project metadata
from importlib import metadata

__version__ = metadata.version("heliospp")
del metadata

from helios.logger import (
    configure_logging,
    get_logger,
    shutdown_logging,
    LoggingConfig,
    LogFormat,
    LoggingService,
)

from helios.leg import Leg
from helios.licensing import licensing_report
from helios.platforms import (
    GroundVehiclePlatform,
    LinearPathPlatform,
    Platform,
    PlatformSettings,
    DynamicPlatformSettings,
    load_traj_csv,
    TrajectorySettings,
    StaticPlatformSettings,
    StaticPlatform,
    list_platforms,
    platform_from_name,
)
from helios.rotation import Rotation
from helios.scanner import (
    BeamDeflector,
    ConicOptics,
    Detector,
    LineOptics,
    MultiScanner,
    OscillatingOptics,
    Prism,
    RisleyOptics,
    RotatingOptics,
    Scanner,
    ScannerHead,
    ScannerSettings,
    ScanningDevice,
    SingleScanner,
    list_scanners,
    scanner_from_name,
    FWHM_TO_1_OVER_E2,
    ONE_OVER_E_TO_1_OVER_E2,
)
from helios.scene import DynamicScene, StaticScene, ScenePart, BoundingBox
from helios.settings import (
    ExecutionSettings,
    ForceOnGroundStrategy,
    FullWaveformSettings,
    SampledPulse,
    KDTreeFactoryType,
    LogVerbosity,
    OutputFormat,
    OutputSettings,
    ParallelizationStrategy,
    ProgressBarStrategy,
    set_execution_settings,
    set_output_settings,
    build_logging_config,
)
from helios.callbacks import (
    HookEndOfLegPolicy,
    HookPayload,
    HookPoint,
    SurveyHook,
)
from helios.survey import Survey
from helios.utils import add_asset_directory, combine_parameters
from helios.validation import units
from _helios import HeliosException, HookContext
