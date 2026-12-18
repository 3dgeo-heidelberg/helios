
Surveys and legs
================

A survey combines a scanner, a platform and a scene, and consists of one or more *legs*.
Each leg has its own scanner settings (``ScannerSettings`` in the Python API, ``<scannerSettings>`` in survey XMLs)
and platform settings (e.g., ``StaticPlatformSettings`` or ``DynamicPlatformSettings``, ``<platformSettings>`` in survey XMLs).
For a static platform, each leg is a single scan position; for a moving platform, a leg is the path to the next waypoint or a time span of a trajectory (see below).
See :doc:`survey` for how to set up and run a survey in Python, and :doc:`scanners_platforms` for the scanners and platforms themselves.

Platform movement: waypoints and trajectories
---------------------------------------------

A dynamic platform can be moved in two ways.

**Waypoints:** The platform settings of each leg (``x``, ``y``, ``z``) define a waypoint.
During a leg, a ``LinearPathPlatform`` (e.g., ``sr22`` or ``copter_linearpath``) moves on a straight line from the waypoint of this leg to the waypoint of the next leg,
with the constant speed ``speed_m_s`` (XML: ``movePerSec_m``).
This is sufficient for simple flight lines or drive paths.

**Interpolated trajectories:** A trajectory gives the time, position and attitude (roll, pitch, yaw) of the platform at discrete points in time.
HELIOS++ interpolates the platform position and attitude between these points.
In Python, the trajectory can be loaded from a file with ``load_traj_csv`` or created as a NumPy array,
and is then attached to a platform with ``Platform.load_interpolate_platform``.
Each leg selects a time span of the trajectory with ``TrajectorySettings`` (``start_time``, ``end_time``, ``teleport_to_start``; XML: ``tStart``, ``tEnd``, ``teleportToStart``).
With ``sync_gps_time=True``, the GPS time of the output is synchronized with the time of the trajectory.

Trajectories can describe any movement, e.g., recorded trajectories of real acquisitions, or trajectories generated in Python, such as a flight at constant height above ground.
For anything beyond straight lines between waypoints, we therefore recommend generating a trajectory instead of relying on platform physics, such as the simulated ground vehicle.
Examples:

* :doc:`13-interpolated_trajectory`: loading a trajectory from a file
* :doc:`06-als_hd_height_above_ground`: generating a trajectory at constant height above ground in Python

How the end of a leg is determined for waypoints and trajectories is described in `Scan duration`_.

Scan duration
-------------

The duration of a scan is either directly specified by the user (``maxDuration_s`` in XMLs, ``max_duration`` in the Python API)
or determined based on the platform or scanner behavior.
The ``max_duration`` per-leg scanner setting is particularly useful for systems with no other
stopping mechanism, such as scans with a static Livox Avia (no platform movement nor head rotation). It also supersedes the other stopping criteria mentioned below.

Without ``max_duration``:

* **Static platform** (e.g., a tripod) with a rotating-head scanner: the scan ends once the scanner finishes the specified head rotation.
* **Moving platform** (e.g., a UAV): the scan ends once the platform reaches the next waypoint or -- in trajectory mode -- once it has finished the trajectory.
  Completion of the head rotation does not end the scan on a moving platform.


Scan pattern time offset
------------------------

By default, HELIOS++ starts every scan from the same initial state of the beam deflector (e.g., mirror angle or prism orientation),
i.e., the first point lies at a fixed position within the scan pattern.
This agrees with real-world scanners whose rotating mirrors are reset to a default position between scans.
In other systems, the first point of a scan can lie anywhere within the pattern.
This is for instance the case with Risley prism Livox scanners, where the prisms continuously rotate even when no points are being recorded.

To replicate such a start more accurately, the parameter ``opticsWarmupPhase_s`` (XMLs) / ``optics_warmup_phase`` (Python API)
specifies a time offset in seconds (default: 0) from the default initial state.
Before the first pulse is emitted, HELIOS++ advances the beam deflector and the scanner head by this time without emitting pulses.
The offset is rounded to a whole number of pulse periods.
The warmup phase is a phase offset within the scan pattern, not a simulated physical warmup of the instrument.
Note that it is not part of the simulated scan: simulated GPS time starts with the first emitted pulse and the warmup time does not count toward ``max_duration``.


Placing the platform on the ground
----------------------------------

For static surveys, the ``force_on_ground`` platform setting (``onGround`` in the survey XML) comes in handy.
It forces the platform to be placed at ground level, where the ground is defined via the material properties.
