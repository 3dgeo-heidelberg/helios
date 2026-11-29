from collections.abc import Iterable
from datetime import datetime, timezone
from pathlib import Path
from pydantic import validate_call
from typing import Union, Sequence, TypeVar, List, TYPE_CHECKING, Optional, Tuple
from numpydantic import NDArray, Shape
from numpy.lib import recfunctions as rfn
import functools
import xml.etree.ElementTree as ET

import importlib_resources as resources
import numpy as np
import os
import colorsys

if TYPE_CHECKING:
    # only for static type checkers, never at runtime
    from helios.survey import Survey
    from helios.scene import StaticScene
    from helios.settings import ExecutionSettings

import _helios

# The list of user provided directories that will be searched for assets.
_custom_asset_directories = []

# The list of built-in directories that will be searched for assets.
_builtin_asset_directories = [
    Path(os.getcwd()),
    resources.files("helios"),
    resources.files("helios") / "data",
]


class classonlymethod:
    def __init__(self, func):
        self._cm = classmethod(func)
        functools.update_wrapper(self, func)

    def __get__(self, obj, owner=None):
        if obj is not None:
            raise TypeError(
                f"{self.__name__}() may only be called on the class, not an instance"
            )
        return self._cm.__get__(None, owner)


class _AssetDirectoryRegistration:
    """Handle returned by add_asset_directory, usable as a context manager."""

    def __init__(self, directory: Path, inserted: bool):
        """Store directory registration state for optional later cleanup."""

        self.directory = directory
        self._inserted = inserted
        self._closed = False

    def __enter__(self):
        """Return the registered directory path when entering a context block."""

        return self.directory

    def __exit__(self, exc_type, exc, tb):
        """Remove the temporary registration when leaving a context block."""

        self.close()
        return False

    def close(self) -> None:
        """Remove this directory from the custom search path if still registered."""

        if self._closed:
            return
        if self._inserted and self.directory in _custom_asset_directories:
            _custom_asset_directories.remove(self.directory)
        self._closed = True

    def __repr__(self) -> str:
        """Render as an empty string to keep REPL output quiet."""

        # Keep add_asset_directory(...) silent when used as a plain function in REPLs.
        return ""

    def _repr_pretty_(self, p, cycle) -> None:
        """Suppress pretty-printer output for this registration handle."""

        # IPython pretty-printer hook: intentionally render nothing.
        return None

    def _ipython_display_(self) -> None:
        """Suppress rich display output for this registration handle."""

        # IPython rich-display hook: intentionally render nothing.
        return None


def add_asset_directory(directory: Path) -> _AssetDirectoryRegistration:
    """
    Add a directory to the list of directories that will be searched for assets.

    :param directory: The directory to add.
    :type directory: Path
    """

    directory = Path(directory)

    inserted = False
    if directory not in _custom_asset_directories:
        _custom_asset_directories.append(directory)
        inserted = True

    return _AssetDirectoryRegistration(directory, inserted)


def get_asset_directories() -> list[Path]:
    """
    Get the list of directories that will be searched for assets.

    :return: The list of directories.
    :rtype: list[Path]
    """

    return _custom_asset_directories + _builtin_asset_directories


def find_file(filename: Union[Path, str], fatal: bool = True) -> Union[Path, None]:
    """
    Find a file in the list of directories that have been added as asset directories
    or in some default search locations.

    :param filename: The name of the file to find.
    :type filename: Union[Path, str]
    :param fatal: Whether to raise an exception if the file is not found.
    :type fatal: bool
    :return: The path to the file, or None if the file was not found.
    :rtype: Path
    """

    # Convert the filename to a Path object if it is a string.
    filename = Path(filename).expanduser()

    # Check if the given filename is an absolute path.
    if filename.is_absolute():
        # If it exists, return it.
        if filename.exists():
            return filename

    # Iterate all the given asset directories
    for directory in get_asset_directories():
        file_path = directory / filename

        if file_path.exists():
            return file_path

    if fatal:
        m = f"Could not find file '{filename}' in any of the given asset directories."
        if "*" in str(filename):
            m += " For resolving wildcards, use 'find_files' instead of 'find_file'!"
        raise FileNotFoundError(m)

    return None


def find_files(filename: Union[Path, str], fatal: bool = True) -> list[Path]:
    """
    Find files in the list of directories that have been added as asset directories
    or in some default search locations. Supports wildcards in the search pattern.

    :param filename: The name of the file to find.
    :type filename: Union[Path, str]
    :param fatal: Whether to raise an exception if no file is found.
    :type fatal: bool
    :return: A list of found filepaths.
    :rtype: list[Path]
    """

    filename = Path(filename).expanduser()
    assets = get_asset_directories()
    files = []

    if filename.is_absolute():
        if filename.exists():
            return [filename]
        else:
            # resolve wildcards in absolute paths
            parts = filename.parts
            assets = [Path(parts[0])]
            filename = Path().joinpath(*parts[1:])

    for asset in assets:
        files.extend(asset.glob(str(filename)))

    if len(files) == 0 and fatal:
        raise FileNotFoundError(
            f"Could not find file '{filename}' in any of the given asset directories."
        )
    return files


@validate_call
def set_rng_seed(seed: Union[int, datetime] = datetime.now(timezone.utc)) -> None:
    """Set the seed of the random number generator.

    :param seed: The seed to set.
        Can be an integer or a datetime object.
    :type seed: Union[int, datetime]
    """

    # The backend takes the seed as a string. We keep this for compatibility
    # of our regression tests, but ask the user to provide an integer. Only
    # integers are allowed in those strings anyway.
    _helios.default_rand_generator_seed(str(seed))


def is_real_iterable(value):
    return isinstance(value, Iterable) and not isinstance(value, str)


@validate_call
def combine_parameters(groups: Union[None, list[list[str]]] = None, **parameters):
    """Combine parameter spaces for parameter studies.

    This function allows to define lists of possible values for different parameters
    and to combine them in complex ways to generate a list of parameter dicionaries.
    Arbitrary parameters can be passed as keyword arguments. Parameter values may be
    lists to define a set of possible values for that parameter, but they don't have
    to.

    There is two ways of combining two parameter ranges: Either the cartesian product
    of possibilities can be generated or the two ranges can be zipped. The function
    allows both methods and arbirtrary combinations there of. The combination behaviour
    is controlled by the groups parameter, which accepts a list of lists that define
    groups that should be zipped together.

    Parameter values of type string may contain Python string formatting syntax. This
    way, they can reference other parameters in the resulting parameter dictionary
    and interpolate their values.

    :param groups:
        The list of groups that should be zipped instead of generating the cartesian
        product. Each group is a list of parameter names. Passing None will result in
        each parameter forming its own group and cartesian products being generated.
        This is the default behaviour.
    :type groups: Union[None, list[list[str]]]
    :param parameters:
        The actual parameters given as keyword arguments. Values can either be single
        values or lists of possible values.
    :type parameters: dict
    :return:
        A list of dictionaries where each dictionary represents a unique combination
        of the parameters.
    :rtype: list[dict]
    :raises ValueError:
        If any parameter within a group is not iterable or if the lengths of the
        iterables within a group varies.
    """

    # Define default for groups: Each parameter that was passed an iterable
    # of possible values forms its own group.
    if groups is None:
        groups = [[key] for key, value in parameters.items() if is_real_iterable(value)]

    # Ensure that all parameters within a group are lists of the same length
    for group in groups:
        for key in group:
            if not is_real_iterable(parameters[key]):
                raise ValueError("All parameters within a group must be iterable.")
        if len(set(len(parameters[key]) for key in group)) > 1:
            raise ValueError("All parameters within a group must have the same length.")

    # Isolate the parameters that are not part of any group
    ungrouped = {
        key: value for key, value in parameters.items() if key not in sum(groups, [])
    }

    # Incrementally build the result dictionary
    result = [ungrouped]

    # Iterate over all groups to add their respective parameters
    for group in groups:
        # Build a dictionary of all parameters within this group
        group_result = []

        # We zip across the list of values of the contained parameters
        for values in zip(*[parameters[key] for key in group]):
            group_result.append({key: value for key, value in zip(group, values)})

        # Update the result by building the cartesian product with the
        # result for the current group
        result = [{**a, **b} for a in result for b in group_result]

    # Use Python string formatting on any string values, allowing complex
    # replacement syntax at very low implementaion cost
    for entry in result:
        for key, value in entry.items():
            if isinstance(value, str):
                entry[key] = value.format(**entry)

    return result


def display_xml(path, item=None):
    """
    Utility function to display the content of an XML file or a specific item within it.
    Useful for looking at XML scanner and platform definitions.
    """
    parser = ET.XMLParser(target=ET.TreeBuilder(insert_comments=True))
    root = ET.parse(path, parser=parser)
    tree = root.getroot()
    if item is None:
        return ET.tostring(tree, encoding="unicode")
    for e in tree:
        if "id" in e.attrib and e.attrib["id"] == item:
            return ET.tostring(e, encoding="unicode")


@validate_call
def detect_separator(file_path: Path) -> str:
    """Detect the separator used in an XYZ file."""
    possible_separators = [" ", ",", "\t", ";"]
    if not file_path.exists() or not file_path.is_file():
        raise ValueError(f"File not found: {file_path}")

    separator_counts = {sep: 0 for sep in possible_separators}
    with file_path.open("r", encoding="utf-8") as f:
        for line in f:
            stripped_line = line.strip()

            if (
                stripped_line
                and not stripped_line.startswith("//")
                and not stripped_line.startswith("#")
            ):
                return next(
                    (sep for sep in possible_separators if sep in stripped_line), " "
                )

    raise ValueError(f"Could not detect separator in file: {file_path}")


def _validate_trajectory_array(trajectory: np.ndarray) -> None:
    """Validate that the trajectory array has the correct dtype and shape."""
    if not isinstance(trajectory, np.ndarray):
        raise TypeError(
            f"Trajectory must be a NumPy ndarray. Got {type(trajectory)!r}."
        )

    if trajectory.ndim != 1:
        raise ValueError(
            f"Trajectory array must be 1-dimensional np.ndarray. Got {trajectory.ndim} dimensions."
        )

    if trajectory.dtype.names is None:
        raise ValueError(
            "Trajectory must be a structured NumPy array with named fields."
        )


def _is_buffer_exportable(trajectory: np.ndarray) -> bool:
    """Check if the trajectory array is buffer-exportable."""
    try:
        memoryview(trajectory)
        return True
    except (TypeError, ValueError):
        return False


def _prepare_trajectory_array(trajectory: np.ndarray) -> np.ndarray:
    """
    Prepare the trajectory array for passing to the C++ backend. This includes:
      - 1-D structured ndarray
      - exactly fields in order: t, roll, pitch, yaw, x, y, z
      - float64 for all fields
      - buffer-exportable packed layout
    """
    _validate_trajectory_array(trajectory)
    required_fields = ("t", "roll", "pitch", "yaw", "x", "y", "z")
    names = trajectory.dtype.names
    req_set = set(required_fields)
    names_set = set(names)

    if names_set != req_set:
        missing = [f for f in required_fields if f not in names_set]
        extra = [f for f in names if f not in req_set]
        parts = []
        if missing:
            parts.append(f"missing={missing}")
        if extra:
            parts.append(f"extra={extra}")
        raise ValueError(
            f"Trajectory array must have exactly the following fields: {required_fields}. "
            f"Got {names}. ({', '.join(parts)})"
        )

    if names != required_fields:
        trajectory = trajectory[list(required_fields)]

    need_cast = False
    for field in required_fields:
        if trajectory.dtype[field] != np.dtype("f8"):
            need_cast = True
            break

    if need_cast:
        canon_dtype = np.dtype([(field, "f8") for field in required_fields])
        copy_trajectory = np.empty(trajectory.shape, dtype=canon_dtype)
        for field in required_fields:
            copy_trajectory[field] = trajectory[field].astype("f8")
        trajectory = copy_trajectory

    if not _is_buffer_exportable(trajectory):
        trajectory = rfn.repack_fields(trajectory)
        if not _is_buffer_exportable(trajectory):
            raise ValueError(
                "Trajectory array could not be converted to a buffer-exportable format."
                "(likely overlapping/out-of-order field offsets). "
                "Please rebuild/repack the structured array."
            )

    return trajectory


def _parse_triplet(
    name: str, ncols: int, cols: Optional[Sequence[int]]
) -> Tuple[int, int, int]:
    if cols is None:
        return (-1, -1, -1)
    if len(cols) != 3:
        raise ValueError(f"`{name}` must be 3 indices or None. Got: {cols}")
    t = (int(cols[0]), int(cols[1]), int(cols[2]))
    if any(i < 0 for i in t):
        raise ValueError(f"`{name}` indices must be >= 0. Got: {t}")
    if any(i >= ncols for i in t):
        raise ValueError(f"`{name}` indices out of bounds for C={ncols}. Got: {t}")
    if len(set(t)) != 3:
        raise ValueError(f"`{name}` indices must be distinct. Got: {t}")
    if set(t) & {0, 1, 2}:
        raise ValueError(f"`{name}` must not overlap xyz columns 0,1,2. Got: {t}")
    return t


def _validate_points_array_and_get_indices(
    points: np.ndarray,
    *,
    normals_file_columns: Optional[Sequence[int]],
    rgb_file_columns: Optional[Sequence[int]],
) -> tuple[tuple[int, int, int], tuple[int, int, int]]:
    """Validate the points array and extract the indices for position, normals, and RGB columns."""
    if not isinstance(points, np.ndarray):
        raise TypeError(f"Points must be a NumPy ndarray. Got {type(points)!r}.")
    if points.ndim != 2:
        raise ValueError(
            f"Points array must be 2-dimensional. Got {points.ndim} dimensions."
        )
    if points.shape[1] < 3:
        raise ValueError(
            f"Points array must have at least 3 columns for x, y, z coordinates. Got {points.shape[1]} columns."
        )

    _, ncols = points.shape
    normals_indices = _parse_triplet(
        "normals_file_columns", ncols, normals_file_columns
    )
    rgb_indices = _parse_triplet("rgb_file_columns", ncols, rgb_file_columns)

    if (
        normals_indices != (-1, -1, -1)
        and rgb_indices != (-1, -1, -1)
        and (set(normals_indices) & set(rgb_indices))
    ):
        raise ValueError(
            f"Normals and RGB columns must not overlap. normals={normals_indices}, rgb={rgb_indices}"
        )

    return normals_indices, rgb_indices


def _as_array(value, *, dtype, shape_second_dim: int = 3, name: str) -> np.ndarray:
    try:
        arr = np.asarray(value)
    except ValueError as e:
        raise ValueError(f"{name} could not be converted to a NumPy array.") from e

    if arr.ndim != 2 or arr.shape[1] != shape_second_dim:
        raise ValueError(
            f"{name} must have shape (N, {shape_second_dim}). Got {arr.shape}."
        )
    if arr.shape[0] == 0:
        raise ValueError(f"{name} must contain at least one row.")

    return np.ascontiguousarray(arr, dtype=dtype)


def _validate_same_shape(
    arr: np.ndarray, ref_name: str, ref: np.ndarray, name: str
) -> np.ndarray:
    if arr.shape != ref.shape:
        raise ValueError(
            f"{name} must have the same shape as {ref_name}. "
            f"Got {name}={arr.shape}, {ref_name}={ref.shape}."
        )
    return np.ascontiguousarray(arr, dtype=arr.dtype)


def _validate_triangle_uvs(
    triangle_uvs: np.ndarray, triangles: np.ndarray, name: str
) -> np.ndarray:
    if triangle_uvs.shape[0] != 3 * triangles.shape[0]:
        raise ValueError(
            f"{name} must have shape (3 * n_triangles, 2). "
            f"Got {triangle_uvs.shape}, triangles={triangles.shape}."
        )
    return np.ascontiguousarray(triangle_uvs, dtype=triangle_uvs.dtype)


def is_finalized(obj) -> bool:
    """Return True if the Scene was finalized."""
    return getattr(obj, "_is_finalized", False)


def is_xml_loaded(obj) -> bool:
    """Return True if the object was constructed via from_xml or _from_cpp."""
    return getattr(obj, "_is_loaded_from_xml", False)


def check_integrate_survey_and_legs(survey: "Survey") -> None:
    """
    Integrate all legs with the survey if needed(i.e., Update the settings to fit the specified resolution.)
    Validate results after integration.
    """

    if not getattr(survey, "_is_survey_and_legs_integrated", False):
        _helios.check_integrate_survey_and_legs(survey._cpp_object)
        setattr(survey, "_is_survey_and_legs_integrated", True)


def apply_scene_shift(
    survey: "Survey", execution_settings: "ExecutionSettings"
) -> None:
    """
    If this survey was not loaded from XML, apply `make_scene_shift` once.
    Subsequent calls are no-ops.
    """

    if getattr(survey, "_scene_shift_done", False):
        return

    _helios.make_scene_shift(
        survey._cpp_object,
    )
    setattr(survey, "_scene_shift_done", True)


def extract_position(arr: Optional[np.ndarray]) -> Optional[np.ndarray]:
    if arr is None or len(arr) == 0:
        return None
    return arr["position"]


def _is_in_jupyter() -> bool:
    try:
        from IPython import get_ipython

        ip = get_ipython()
        return ip is not None and ip.__class__.__name__ == "ZMQInteractiveShell"
    except Exception:
        return False


def _color_from_int(i: int) -> tuple[float, float, float]:
    hue = (0.618033988749895 * i) % 1.0
    return colorsys.hsv_to_rgb(hue, 0.65, 0.90)


meas_dtype = np.dtype(
    [
        ("channel_id", "u8"),
        ("hit_object_id", "i4"),
        ("position", "3f8"),
        ("beam_direction", "3f8"),
        ("beam_origin", "3f8"),
        ("distance", "f8"),
        ("incidence_angle", "f8"),
        ("intensity", "f8"),
        ("helios_amplitude", "f8"),
        ("echo_width", "f8"),
        ("return_number", "i4"),
        ("number_of_returns", "i4"),
        ("fullwave_index", "i4"),
        ("classification", "i4"),
        ("gps_time", "f8"),
        ("point_source_id", "u2"),
    ]
)

traj_dtype = np.dtype(
    [
        ("gps_time", "f8"),
        ("position", "3f8"),
        ("roll", "f8"),
        ("pitch", "f8"),
        ("yaw", "f8"),
    ]
)
