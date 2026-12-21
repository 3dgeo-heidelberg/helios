
Scanners and platforms
======================

HELIOS comes with a list of pre-defined scanners and platforms that are configured in `python/helios/scanner.py` and `python/helios/platforms.py`.
Users can also create their own scanners and platforms by defining them within their Python scripts.
Predefined scanners and platforms are selected by name with ``scanner_from_name()`` / ``platform_from_name()``.
All available names can be listed with ``list_scanners()`` / ``list_platforms()``.

Scanner system definitions
--------------------------

There are two general classes of scanners: 

- a ``SingleScanner`` is composed of a single ``device`` (class ``ScanningDevice``)
- a ``MultiScanner`` is composed of a tuple of multiple ``channels`` (instances of ``ScanningDevice``)

Here is an example definition for the RIEGL VZ-600i:

.. code-block:: python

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

A ``ScanningDevice`` has an ``id`` and parameters according to real scanner specifications.
We list them below, split by emitter, deflector, detector, and scanner head.
In Python, parameters can be provided in different units via ``helios.units`` (e.g., ``beam_divergence`` in either degrees or milliradians).
A bare number without a unit is interpreted in SI/internal units (rad, m, s, Hz).
Rotation speeds (cf. ``ScannerHead``, ``RisleyOptics``) should be written as ``units.deg / units.s`` or ``units.turn / units.s``, not as ``units.Hz``.

Parameter names used in the XML definitions are included in parentheses.

**Emitter**:

* ``beam_divergence_x`` / ``beam_divergence_y`` (XML: ``beamDivergenceX_rad`` / ``beamDivergenceY_rad``): Full-angle divergences at the :math:`1/e^2` intensity boundary along the beam principal axes (emitter-local right/up at zero beam rotation). A lone axis value sets both axes. If neither is given, the values are inherited from the parent; the root default is 0.0003 rad on both axes. Existing emitter orientation rotates the ellipse. See :doc:`intensity_fwf` for sampling and channel examples.
* ``beamOriginShiftEnabled`` enables a finite launch footprint (default false). Specify the measured radius in metres using ``beamRadius_m`` or the principal-axis attributes ``beamRadiusX_m`` and ``beamRadiusY_m``. ``beamReferencePosition_m`` locates the measurement plane along the beam axis (default 0 m). See :doc:`intensity_fwf` for the shared-apex condition and examples.
* ``beam_rotation`` (XML: ``beamRotation_deg``): Optional footprint rotation about local forward, default 0 degrees. Positive angles rotate local right toward up. Channels inherit the scanner value unless overridden. Finite angles wrap modulo 360 degrees.
* ``beam_divergence`` (XML: ``beamDivergence_rad``): Circular shorthand. When combined with explicit axes, the scalar sets both defaults and explicit axes override them.

  If a technical specification provides the beam divergence at the :math:`1/e` power points or at 50% peak intensity (i.e., Full Width at Half Maximum, FWHM), it must be converted to the :math:`1/e^2` reference using the following relationships:

  .. math::
     \theta_{1/e^2} = \sqrt{2} \cdot \theta_{1/e}

  .. math::
     \theta_{1/e^2} = \frac{2 \cdot \text{FWHM}}{\sqrt{2 \ln 2}}

  These conversions are based on the Gaussian beam profile assumption, where the intensity follows a Gaussian distribution.
  HELIOS directly provides the two necessary conversion factors in the variables ``FWHM_TO_1_OVER_E2`` and ``ONE_OVER_E_TO_1_OVER_E2``.
  
  .. code-block:: python

    from helios import FWHM_TO_1_OVER_E2
    beam_divergence=0.5 * units.mrad * FWHM_TO_1_OVER_E2


* ``supported_pulse_frequencies`` (XML: ``pulseFreqs_Hz``): List of supported pulse frequencies.
* ``pulse_length`` (XML: ``pulseLength_ns``): Full width at half maximum of the analytic pulse (default 4 ns).
* ``pulse_shape`` (XML ``pulseShape``) selects ``"gamma"`` (default) or ``"gaussian"``. Each XML channel inherits the scanner's shape unless it supplies its own. Python and YAML also support ``"sampled"``.
* ``sampled_pulse`` supplies a :class:`helios.SampledPulse` for the sampled shape. Its time coordinates determine the duration independently of ``pulse_length``.
* ``wavelength`` (XML: ``wavelength_nm``): Wavelength (default: 1064 nm).
* ``pulse_amplitude`` (XML: ``pulseAmplitude_W``): Effective peak optical power of the entire emitted beam before footprint truncation (default: 1.0 W, a reference amplitude). Supply or calibrate this value for the operating conditions. It is not inferred from average power or pulse frequency. See :ref:`pulse_amplitude` for migration.

**Deflector**:

The beam deflector is set with ``optics``, which takes an instance of one of the optics classes below (XML: the ``optics`` attribute selects the type; the parameters are attributes of the ``<scanner>`` or ``<channel>`` tag).
All deflectors except Risley prisms share the following parameters:

* ``scan_angle_max`` (XML: ``scanAngleMax_deg``): Maximum possible scan angle, defined as half-angle. For conic ("Palmer") scanners, this is the half-opening angle of the scan cone.
* ``scan_frequency_min`` and ``scan_frequency_max`` (XML: ``scanFreqMin_Hz`` and ``scanFreqMax_Hz``): Range of possible scan frequencies (scan lines per second).

Supported deflectors and their specific parameters:

* **(a)** rotating polygon mirror, ``RotatingOptics`` (XML: ``rotating``)

  * ``scan_angle_effective_max`` (XML: ``scanAngleEffectiveMax_deg``): Effective maximum scan angle. If a data sheet provides an "effective measurement rate" lower than the pulse repetition rate (PRR), multiply the maximum scan angle of the data sheet by the ratio PRR / effective measurement rate and use the result as ``scan_angle_max``. The maximum scan angle of the data sheet becomes ``scan_angle_effective_max``.
    Background: for rotating mirrors, the usable output window is smaller than the full sweep of a mirror facet. The beam has a finite size, so pulses emitted while the spot crosses from one facet to the next would be scattered in poorly defined directions. The usable angular range may be further limited by occlusions, e.g., by the casing or mounting of the scanner.
    Example: the RIEGL VZ-400 has a vertical field of view of 100° (+60° to -40°), i.e., a half-angle of 50°, which becomes ``scan_angle_effective_max``. According to its data sheet, the PRR is 2.4 times the effective measurement rate, so ``scan_angle_max`` is 2.4 × 50° = 120°.

* **(b)** fiber array, ``LineOptics`` (XML: ``line``)

  * ``number_of_fibers`` (XML: ``numFibers``): Number of fibers in the array.

* **(c)** oscillating mirror, ``OscillatingOptics`` (XML: ``oscillating``)

  * ``scan_product`` (XML: ``scanProduct``): The maximum scan product determines the maximum scanner velocity. It is the product of the maximum scan rate and maximum scan angle, which are inversely proportional to each other :cite:p:`Ussyshkin.2008`.

* **(d)** conic mirror, ``ConicOptics`` (XML: ``conic``)

  * No specific parameters. The scan angle of the leg settings (``scan_angle`` / ``scanAngle_deg``) is not used, because this deflector has no selectable scan angle. ``scan_angle_max`` is used as half-opening angle of the cone.

* **(e)** Risley prisms, ``RisleyOptics`` (XML: ``risley``)

  * ``prisms``: Tuple of ``Prism`` instances, traversed by the beam in the given order (XML: up to three prisms, numbered 1 to 3). Each ``Prism`` has:

    * ``angle`` (XML: ``angle1_deg``, ...): Prism apex (wedge) angle.
    * ``inclined_on_left``: Orientation of the inclined prism face. In XML, it is given by the sign of the angle: positive angles mean ``inclined_on_left=True``, negative angles ``inclined_on_left=False``.
    * ``refractive_index`` (XML: ``refrIndex1``, ...): Refractive index of the prism.
    * ``rotation_speed`` (XML: ``rotorFreq1_Hz``, ...): Signed rotation speed; the sign gives the direction of rotation. In Python, give it in revolutions per second as ``units.turn / units.s`` (not ``units.Hz``, which is interpreted as rad/s).

  * ``air_refractive_index`` (XML: ``refrIndex_air``): Refractive index of air (default: 1.0).
  * ``incident_beam`` (XML: ``<incidentBeam x="..." y="..." z="..."/>``): Direction of the beam entering the first prism (default: ``(0, 1, 0)``). Multi-channel Risley scanners such as the Livox Avia use it to offset the channels.
  * The leg settings ``scan_frequency`` and ``scan_angle`` (XML: ``scanFreq_Hz`` and ``scanAngle_deg``) are not used for this deflector.


.. figure:: img/deflectors.png
    :align: center
    :alt: Deflector types

.. figure:: img/deflector_risley.png
    :align: center
    :alt: Risley prism deflector

    Figure: Different scan patterns supported by HELIOS++.


**Detector** (``detector``, class ``Detector``):

* ``range_min`` (XML: ``rangeMin_m``): Minimum range.
* ``range_max`` (XML: ``rangeMax_m``): Maximum range (default: unlimited).
* ``accuracy`` (XML: ``accuracy_m``): Ranging accuracy.

Two related settings are parameters of the ``ScanningDevice`` itself:

* ``max_returns`` (XML: ``maxNOR``): Maximum number of returns per pulse, e.g., with 1 only the first return of each pulse is recorded. With 0 (default), the number of returns per pulse is not limited.
* ``received_energy_min`` (XML: ``receivedEnergyMin_W``): Detection threshold (default: 0.0001). Despite its name, it is compared directly with the intensity samples; see :doc:`intensity_fwf`.

**Head** (``head``, class ``ScannerHead``):

* ``rotation_speed_max`` (XML: ``headRotatePerSecMax_deg``): Maximum rotation speed of the scanner head, e.g., ``360 * units.deg / units.s``.
* ``rotation_axis`` (XML: ``<headRotateAxis x="..." y="..." z="..."/>``): Axis around which the scanner head is rotated.

**Beam origin**:

* ``beam_origin_position`` (XML: ``<beamOrigin x="..." y="..." z="...">``): Position of the origin of the laser beam relative to the scanner.
* ``beam_origin_attitude`` (XML: ``<rot>`` elements within ``<beamOrigin>``): Orientation of the beam origin, e.g., ``Rotation.from_axis_angles(rotations=(("x", 90 * units.deg), ("z", 90 * units.deg)))``.

By default, the beam origin is assumed to be in the center of the scanner, and the axes of the beam to be aligned with the axes of the scanner.
The beam origin rotation is applied before the scanner mount rotation of the platform (see :ref:`scanner-mount`).
If no rotation is provided, the scanner looks to the front of the platform and scans up-down:

.. figure:: img/default_orientation.png
    :align: center
    :alt: Default scanner orientation

The rotations are applied in the given order. By default, each rotation is about the fixed global axes. With ``frame="local"`` (XML: ``<beamOrigin [...] rotations="local">``), each rotation is about the axes as rotated by the preceding rotations.

The x, y, z coordinates of the position of the origin of the laser beam are set in the following coordinate system:

.. figure:: img/beam_origin.png
    :align: center
    :alt: Beam origin

Airborne scanners intended for crewed aircraft (e.g., RIEGL LMS/VQ, Leica, Optech) have no beam origin rotation; the scanner mount of the ``sr22`` platform points them downwards.
Scanners intended for UAVs (RIEGL VUX/miniVUX, the airborne Livox and DJI variants) rotate their beam origin by 90 deg about x and 90 deg about z, which matches the scanner mount of the copter platforms (``copter_linearpath``; in XML also ``quadcopter``).
The intended platform of each predefined scanner is noted in a comment in ``python/helios/scanner.py``.

**Full waveform settings** (``full_waveform``, class ``FullWaveformSettings``; XML: ``<FWFSettings>`` tag), see :doc:`Full waveform and intensity modelling <intensity_fwf>`.
In Python, the settings of the survey (``Survey(full_waveform_settings=...)``) are applied to all channels when the survey is run and replace the scanner's own settings:

These are usually set at the survey level (overwriting whatever is defined in the scanner), but can also be part of a scanner definition.

* ``beam_sampling_method`` (XML: ``beamSamplingMethod``): ``"polar"`` (default) or ``"cartesian"``.
* ``beam_sample_quality`` (XML: ``beamSampleQuality``)
* ``beam_sampling_factor`` (XML: ``beamSamplingFactor``)
* ``sample_spacing`` (XML: ``sampleSpacing_ns``)
* ``max_recording_span`` (XML: ``maxRecordingSpan_ns``)
* ``peak_window`` (XML: ``peakWindow_ns``)

**Other parameters**:

* ``optical_efficiency`` (XML: ``opticalEfficiency``): Efficiency of the scanner, i.e. :math:`\eta_{\text{Sys}}` in the LiDAR equation :cite:p:`HoeflePfeifer.2007` (default: 0.99).
* ``atmospheric_visibility`` (XML: ``atmosphericVisibility_km``): Used to calculate atmospheric attenuation, i.e. :math:`\eta_{\text{Atm}}`, following :cite:t:`Carlsson.2001`. The calculation depends on the scanner's wavelength (default: 23 km).
* ``receiver_diameter`` (XML: ``receiverDiameter_m``): Diameter of the receiver aperture, used in the LiDAR equation (default: 0.15 m).

With these parameters, custom scanners can be defined from scanner data sheets, and predefined scanners can be modified, e.g., to change the beam divergence.
See :doc:`scanners_and_platforms` for examples in Python.

Multi-channel scanner
^^^^^^^^^^^^^^^^^^^^^

A ``MultiScanner`` is composed of several channels, each a full ``ScanningDevice`` as for a ``SingleScanner``.
In Python, collect the parameters that differ between channels in a tuple and create the channels with a generator expression.
Parameters shared by all channels are then written only once.
The following example is shortened from the Livox Mid-100 definition: three Livox Mid-40 units, fanned out by ±30 deg about the z axis.

.. code-block:: python

    @registered_scanner("livox_mid100")
    def livox_mid100() -> Scanner:
        # Intended platform: tripod or ground vehicle, level and forward-looking.
        channel_specs = (  # (channel id, beam origin rotations)
            ("0", (("z", -30 * units.deg),)),
            ("1", ()),
            ("2", (("z", 30 * units.deg),)),
        )
        return MultiScanner(
            channels=tuple(
                ScanningDevice(
                    id=channel_id,
                    beam_origin_attitude=Rotation.from_axis_angles(rotations=rotations),
                    # identical for all channels:
                    supported_pulse_frequencies=(100 * units.kHz,),
                    optics=RisleyOptics(
                        prisms=(
                            Prism(
                                angle=17.9630 * units.deg,
                                inclined_on_left=False,
                                refractive_index=1.51,
                                rotation_speed=121.5666 * units.turn / units.s,
                            ),
                            Prism(
                                angle=17.9630 * units.deg,
                                inclined_on_left=True,
                                refractive_index=1.51,
                                rotation_speed=-77.7333 * units.turn / units.s,
                            ),
                        ),
                    ),
                    beam_divergence_x=0.03 * units.deg * FWHM_TO_1_OVER_E2,
                    beam_divergence_y=0.28 * units.deg * FWHM_TO_1_OVER_E2,
                    wavelength=905 * units.nm,
                    max_returns=2,
                    detector=Detector(accuracy=0.02 * units.m, range_min=1 * units.m),
                )
                for channel_id, rotations in channel_specs
            )
        )

In XML, a multi-channel scanner is defined like a single scanner: the attributes of the ``<scanner>`` tag are the defaults for all channels.
The channels are added as ``<channel>`` elements inside a ``<channels>`` element.
Each ``<channel>`` contains only what differs from the defaults, and it can override almost all scanner attributes, including the optics.
The following excerpt corresponds to the beam origin rotations of the Python example above:

.. code-block:: xml

    <scanner id="livox_mid-100">  <!-- further scanner attributes omitted -->
        <channels>
            <channel id="0">
                <beamOrigin x="0" y="0" z="0">
                    <rot axis="z" angle_deg="-30"/>
                </beamOrigin>
            </channel>
            <channel id="1">
                <beamOrigin x="0" y="0" z="0"/>
            </channel>
            <channel id="2">
                <beamOrigin x="0" y="0" z="0">
                    <rot axis="z" angle_deg="30"/>
                </beamOrigin>
            </channel>
        </channels>
    </scanner>

Channels can thus differ in almost every parameter, even in the type of beam deflector.
The only exception are the supported pulse frequencies, which must be the same for all channels:
HELIOS++ uses the pulse frequency as the simulation frequency and therefore does not support channels with different pulse frequencies.

The output setting ``split_by_channel`` (``--splitByChannel`` CLI argument) can be used to make multi-channel scanners write their output point clouds to a different file per channel.


Platform definition
--------------------

HELIOS++ supports static and dynamic, and terrestrial and airborne platforms.

Static platforms
^^^^^^^^^^^^^^^^

Terrestrial laser scanning (TLS) simulations are conducted from static platforms, e.g., the ``tripod``. Per default, the ``tripod`` is mounted at a height of 1.5 m.
Each leg is considered a single scan position.

Dynamic platforms
^^^^^^^^^^^^^^^^^

Dynamic platforms carry the scanner along a path, e.g., the ``sr22`` aircraft, the ``copter_linearpath`` UAV or the vehicle platforms.
The platform definition only describes how the scanner is mounted (see :ref:`scanner-mount`).
The movement path itself is defined per survey, either by waypoints or by a trajectory, see :doc:`surveys`.

.. _scanner-mount:

Scanner mount
^^^^^^^^^^^^^^

The way in which the scanner is mounted on the platform can be defined in the ``scanner_mount`` (XML: ``scannerMount``).
The position (x,y,z coordinates) and the attitude (rotations about X,Y,Z) can be provided.
The offset and rotations are defined in the same manner as for the ``beam_origin`` (XML: ``beamOrigin``) of a scanner.

For instance, to specify a scanner that is facing down and scanning orthogonally to the platform orientation (as is the case for ALS), use:

.. code-block:: python

    @registered_platform("sr22")
    def sr22() -> Platform:
        return LinearPathPlatform(
            scanner_mount_position=np.array((0, 0, 0.7)) * units.m,
            scanner_mount_attitude=Rotation.from_axis_angles(
                rotations=(
                    ("x", -90 * units.deg),  # main direction: downwards
                    ("z", 90 * units.deg)    # scan plane: left-to-right
                    )
            ),
        )

The scanner's coordinate system is defined as R-F-U, i.e. the first axis (X) is pointing to the right wingtip, the second axis (Y) is pointing towards the front of the platform and the third axis (Z) is pointing upwards, i.e. to zenith.
For rotating mirror, fiber array and oscillating scanners, the scan plane is spanned by the second and the third axis, and the main scan direction is the Y axis (forward).
Conic and Risley scanners create their patterns around the Y axis.
Without rotation, this results in a scan pattern normal to the horizon:

.. figure:: img/default_orientation.png
     :align: center
     :alt: Default scanner orientation


Rotations can be given in two modes: in the ``global`` mode (default), the axes of rotation are kept fixed in space; in the ``local`` mode, the axes are rotated with the scanner.
In Python, the mode is set with the ``frame`` argument of ``Rotation.from_axis_angles`` (XML: the ``rotations`` attribute of the ``<scannerMount>`` or ``<beamOrigin>`` tag).
The difference becomes apparent when combining rotations about multiple axes, as shown in the following example.

The task here is to create a scanner that looks backwards, 20° off-nadir.

.. list-table:: Rotation Effects in Global vs. Local Mode
   :widths: 20 40 40
   :header-rows: 1

   * - **Rotations**
     - **Global Mode**
     - **Local Mode**

   * - None
     - .. figure:: /img/default_orientation.png
          :alt: Global mode - No rotation
          :width: 100%
          :align: center
     - .. figure:: /img/default_orientation.png
          :alt: Local mode - No rotation
          :width: 100%
          :align: center

   * - Y-axis: 90°
     - .. figure:: /img/global_y_90.png
          :alt: Global mode - Y-axis rotation 90°
          :width: 100%
          :align: center
     - .. figure:: /img/local_y_90.png
          :alt: Local mode - Y-axis rotation 90°
          :width: 100%
          :align: center

   * - Y-axis: 90°, X-axis: -110°
     - .. figure:: /img/global_y_90_x_neg110.png
          :alt: Global mode - Y=90°, X=-110°
          :width: 100%
          :align: center
     - .. figure:: /img/local_y_90_x_neg110.png
          :alt: Local mode - Y=90°, X=-110°
          :width: 100%
          :align: center

   * - Y-axis: 90°, Z-axis: -110°
     - .. figure:: /img/global_y_90_z_neg110.png
          :alt: Global mode - Y=90°, Z=-110°
          :width: 100%
          :align: center
     - .. figure:: /img/local_y_90_z_neg110.png
          :alt: Local mode - Y=90°, Z=-110°
          :width: 100%
          :align: center

The orange triangle shows the scan plane. Note how the axes in the local mode change their direction with respect to the platform after every rotation.
In the global mode, the following definition gives the desired result:

.. code-block:: python

    scanner_mount_attitude = Rotation.from_axis_angles(
        rotations=(("y", 90 * units.deg), ("x", -110 * units.deg)),
    )

.. code-block:: xml

    <scannerMount x="0.0" y="0.0" z="0.0" rotations="global">
        <rot axis="y" angle_deg="90" />
        <rot axis="x" angle_deg="-110" />
    </scannerMount>

In the local mode, this definition gives the same orientation:

.. code-block:: python

    scanner_mount_attitude = Rotation.from_axis_angles(
        rotations=(("y", 90 * units.deg), ("z", -110 * units.deg)),
        frame="local",
    )

.. code-block:: xml

    <scannerMount x="0.0" y="0.0" z="0.0" rotations="local">
        <rot axis="y" angle_deg="90" />
        <rot axis="z" angle_deg="-110" />
    </scannerMount>


Note that the scanner's ``beam_origin_attitude`` (XML: ``<beamOrigin>``) is an **additional rotation**, which is applied before the scanner mount rotation.
Both rotations together determine where the scanner looks, so a scanner has to fit the conventions of the platform it is mounted on.
The predefined scanners and platforms follow two conventions (see the beam origin description in `Scanner system definitions`_):

* **Crewed aircraft:** the scanner has no beam origin rotation, and the scanner mount of the platform (``sr22``, see above) points it downwards and makes it scan left-to-right.
* **UAVs:** the scanner rotates its beam origin by 90° about x and 90° about z, and the scanner mount of the copter platform (``copter_linearpath``) rotates it by 175° about x.

Static platforms such as the ``tripod`` have no mount rotation; the orientation of terrestrial scanners is defined by their own beam origin and head rotation axis.
When defining a custom scanner for a predefined platform, follow the convention of that platform.
The scanner mount can then be used for specialized mounts, e.g., the 20° off-nadir example above or 23° off-nadir for airborne bathymetry (although this is usually solved by a conic scanner with a half-opening angle of 23°).

References
----------

.. bibliography:: refs.bib
   :style: apa_recent
   :filter: docname in docnames
