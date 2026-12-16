
Full waveform and intensity modelling
=====================================


Radiometry calculation API
--------------------------

``EnergyModel`` and scanner calculation methods use incidence cosine and ranges in metres. ``computeReceivedPower`` and ``computeEmittedPower`` return watts. ``computePowerRatio`` returns received power divided by whole-beam emitted peak power, including the absolute subray share. ``computeTargetArea`` returns the transverse subray patch area in square metres. Python exposes the corresponding snake_case names and keyword arguments::

   power_W = model.compute_received_power(
       incidence_cosine=math.cos(angle_rad), target_range_m=100.0,
       material=material, subray_index=0)
   area_m2 = model.compute_target_area(target_range_m=100.0, subray_index=0)

Migration from the previous API requires replacing argument objects with direct arguments, passing cosine instead of incidence angle, and using ordinary range instead of squared range for target area. The old intensity/transfer names and ``compute_cross_section`` are removed. Received-power values are now watts, so their numerical values are the former values divided by ``1e9``.

Waveform and linear point amplitudes remain in nW. Conversion to the existing nanowatt scale occurs at waveform and intersection-handling boundaries. Analytics records retain their schema and watt-valued power columns. The BRDF column contains the angular reflectance response, including incidence cosine where applicable.


.. _las-intensity:

LAS intensity and received power
--------------------------------

HELIOS++ encodes standard LAS intensity logarithmically. The previous linear mapping truncated weak signals to zero. This change affects LAS, LAZ and in-memory LASPY output. Waveforms, XYZ and NumPy measurements keep their existing units. Received peak power depends on range and geometry as well as material properties, so it cannot directly measure reflectance.

* ``intensity`` (uint16) is a dimensionless code between 0 and 65535.
* ``heliosAmplitude`` (float64) stores received peak power in nanowatts.

The LAS Extra Bytes field ``heliosAmplitude`` preserves the original power. For a positive power :math:`P` expressed in nW, 1 mW equals :math:`10^6` nW, so the power level is

.. math::

   A = 10\log_{10}(P / 10^6) = 10\log_{10}(P) - 60.

For example, 1 nW corresponds to -60 dBm and 1 mW to 0 dBm. The factor of 10 applies because the measurement is a power. Given lower and upper bounds :math:`L` and :math:`H` in dBm, HELIOS++ computes

.. math::

   I = \operatorname{round}\left(65535\,\operatorname{clamp}
       \left(\frac{A-L}{H-L}, 0, 1\right)\right).

Ties round up. The defaults of -120 and +30 dBm cover 1 fW through 1 W. For example, 1 nW maps to 26214. Only the integer code saturates at the bounds. Non-positive or non-finite power maps to intensity zero. The original value remains in ``heliosAmplitude``.

To recover power in dBm for positive returns, use the stored nanowatt values directly, even when the intensity code is clipped::

   import numpy as np

   power_dbm = 10 * np.log10(cloud.heliosAmplitude) - 60

Use the same bounds across surveys for comparable intensity codes. Use the defaults, set finite, strictly increasing bounds in ``OutputSettings`` or pass them to ``Survey.run()``. To emphasize a narrower range in a viewer, use

.. code-block:: python

   from helios.settings import OutputFormat

   folder = survey.run(
       format=OutputFormat.LAZ,
       las_intensity_min_dbm=-90.0,
       las_intensity_max_dbm=0.0,
   )

Fullwave processing
-------------------

HELIOS++ supports simulation of full waveform data by simulating a laser beam cone of finite divergence via sampled subrays.

Beam divergence
^^^^^^^^^^^^^^^

The scanner parameters ``beam_divergence_x`` and ``beam_divergence_y`` (XML: ``beamDivergenceX_rad`` and ``beamDivergenceY_rad``) define full-angle divergences at the Gaussian 1/e² intensity boundary. At zero beam rotation, the axes are emitter-local right and up. HELIOS uses local forward as the propagation axis. Emitter orientation rotates the ellipse with the beam.

``beam_divergence`` (XML: ``beamDivergence_rad``) remains circular shorthand. At each scanner or channel:

* No divergence given: in XML, inherit the parent pair; otherwise use the default of 0.0003 rad on both axes.
* One axis alone: use that value for both axes.
* Two axes: use the explicit pair.
* Scalar plus axes: use the scalar for both, then override the explicitly supplied axes.

For example, in XML::

   <scanner ... beamDivergenceX_rad="0.0003" beamDivergenceY_rad="0.0006">
     <channels>
       <channel id="0" /> <!-- inherits the ellipse -->
       <channel id="1" beamDivergence_rad="0.0004" /> <!-- circular -->
     </channels>
   </scanner>

In Python, the divergences of an existing ``Scanner`` instance can be changed before running a simulation::

   scanner.set_beam_divergences("0.03 deg", "0.06 deg", index=1)
   scanner.beam_divergence_x = 0.0003  # changes only X, channel 0
   scanner.beam_divergence_y = 0.0006  # changes only Y, channel 0
   y = scanner.get_beam_divergence_y(index=1)
   scanner.beam_divergence = 0.0003  # sets BOTH axes to a circular beam
   x = scanner.get_beam_divergence(index=1)  # legacy getter returns X

Both divergences must be finite and strictly between zero and pi radians. Setters refresh the sampling geometry. Invalid updates preserve the previous beam. Each channel owns its own pair and sampling table.

.. figure:: img/beam_shape.svg
   :align: center
   :alt: Helios beam approximation
   :width: 100%

Helios considers a cone model, i.e., the far-field form of a non-astigmatic Gaussian beam with elliptical cross section. The beam radius at the :math:`1/e^2` intensity boundary follows :math:`w(z) \sim z\tan\theta`, where :math:`\theta` is the divergence half-angle along the :math:`z`-axis. The default cone starts at a point at the emitter, which can limit near-field sampling for beams with a finite waist. When beam origin shifting is enabled, Helios places a virtual cone apex so the cone matches the specified beam radius :math:`w(z_0)` at axial distance :math:`z_0`. Each subray then starts where its line from the virtual apex :math:`z'_0` crosses the emitter plane. See `Finite launch footprint`_ for configuration examples.

Beam footprint rotation
^^^^^^^^^^^^^^^^^^^^^^^

Set ``beam_rotation`` (XML: ``beamRotation_deg``) on a scanner or channel to rotate the footprint and its Gaussian power distribution around local forward. The default is zero. In XML, channels inherit the scanner value unless they override it::

   <scanner ... beamDivergenceX_rad="0.0003" beamDivergenceY_rad="0.0006"
                beamRotation_deg="45">
     <channels>
       <channel id="0" /> <!-- inherits 45 degrees -->
       <channel id="1" beamRotation_deg="135" />
     </channels>
   </scanner>

Positive rotation moves emitter-local right toward up: at 90 degrees the beam's X principal axis points up and its Y principal axis points left. Divergences always describe the principal axes. The rotation applies before the existing emitter-to-world transformation, for both sampling methods.

In Python, bare numbers are radians and unit strings are also accepted::

   scanner.beam_rotation = "45 deg"  # channel 0
   scanner.set_beam_rotation("135 deg", index=1)
   angle_rad = scanner.get_beam_rotation(index=1)

C++ and low-level Python use radians. All interfaces accept finite angles, wrap complete turns, and return an angle in :math:`[0,2\pi)` radians. Thus 360 degrees becomes zero and -45 degrees becomes 315 degrees. NaN and infinity are rejected. Configure rotation before running a survey. Setters refresh the sampling table and preserve the previous state on failure.

Each ray carries its existing cell power share and area to the rotated position. Ray ordering, polar angles, and total captured power are preserved. ``ray.cell`` coordinates stay in the unrotated principal-axis frame. For a Cartesian cell, map its normalized coordinates to physical slopes using :math:`s_x=\tan(\beta_x/2)u` and :math:`s_y=\tan(\beta_y/2)v`, then apply

.. math::
   s_x'=s_x\cos\alpha-s_y\sin\alpha,\qquad
   s_y'=s_x\sin\alpha+s_y\cos\alpha.

A circular Gaussian has the same continuous power distribution under rotation, but its discrete rays can move. Some polar rings have odd ray counts, so a half turn does not necessarily reproduce the same ray positions. Rotation therefore retains the full 360-degree range.

Finite launch footprint
^^^^^^^^^^^^^^^^^^^^^^^

Set ``beamOriginShiftEnabled="true"`` on a scanner or channel to match a measured beam radius at a reference plane. This can improve near-field sampling, at the expense of asymptotic correctness for large distances. Radii are measured in metres at the Gaussian :math:`1/e^2` intensity boundary. For example, a circular beam with a 3 mm diameter at the emitter uses these attributes::

   beamOriginShiftEnabled="true" beamDivergence_rad="0.0003" beamRadius_m="0.0015"

For an elliptical beam with a known X radius 2 m forward of the emitter::

   beamOriginShiftEnabled="true" beamReferencePosition_m="2"
   beamDivergenceX_rad="0.0003" beamDivergenceY_rad="0.0006" beamRadiusX_m="0.0018"

For full-angle divergences :math:`\beta_i`, the shared virtual apex is at :math:`z'_0=z_0-w_{0,i}/\tan(\beta_i/2)` and the radius at axial position :math:`z` is :math:`(z-z'_0)\tan(\beta_i/2)`. The reference plane defaults to the emitter (:math:`z_0=0`). Supply either axis radius to infer the other. If both radii are specified, their inferred apex distances from the reference plane must agree within floating-point roundoff. The apex must lie at or behind the emitter. This linear approximation preserves the divergence slope.

Channels inherit the enable flag, reference position, and radius specification. Any channel radius starts a new radius specification. Within one specification, ``beamRadius_m`` supplies both radii and explicit X/Y values override it. With the flag off (default), measurements can be stored for later use.

The tracer starts each ray where it crosses the emitter plane. Return ranges and waveform times are referenced to the physical emitter center. The Python device method ``set_beam_geometry`` updates the full geometry together, e.g.::

   scanner.device.set_beam_geometry(0.0003, 0.0006, shift_enabled=True,
                                    reference_position_m=2, radius_x=0.0018)

Subray quantification
^^^^^^^^^^^^^^^^^^^^^

The quality of the simulation can be adjusted by the full waveform settings, in particular ``beam_sample_quality`` (XML: ``beamSampleQuality``). In Python, they are given as ``FullWaveformSettings`` to the survey (``Survey(full_waveform_settings=...)``) and applied to all channels of the scanner. In XML, they are given in the ``<FWFSettings [...]/>`` tag of the survey XML. If no information is given there, default values are used, as shown in the following table:

.. list-table:: HELIOS++ Pulse Sampling and Timing Parameters
   :widths: 25 20 55
   :header-rows: 1

   * - **Python (XML)**
     - **Default Value**
     - **Comment**

   * - ``beam_sampling_method`` (``beamSamplingMethod``)
     - polar
     - Sampling geometry: ``polar`` or ``cartesian``.

   * - ``beam_sample_quality`` (``beamSampleQuality``)
     - 3
     - Polar: 3 rings, 19 rays. Cartesian: 5 by 5 cells, 25 rays.

   * - ``beam_sampling_factor`` (``beamSamplingFactor``)
     - 1.5
     - Normalized radial cutoff (polar) or per-axis cutoff (Cartesian).

   * - ``sample_spacing`` (``sampleSpacing_ns``)
     - 0.25 ns
     - Fixed temporal sample spacing.

   * - ``max_recording_span`` (``maxRecordingSpan_ns``)
     - 0 ns
     - Maximum recording duration from its first sample; zero means unlimited.

   * - ``peak_window`` (``peakWindow_ns``)
     - 1 ns
     - Peak validation neighborhood; at least twice the sample spacing.

   * - ``pulse_shape`` (``pulseShape``)
     - gamma
     - Unit-peak shape: ``gamma`` or ``gaussian`` in XML; Python/YAML also support ``sampled``.

   * - ``recording_tail_tolerance`` (``recordingTailTolerance``)
     - 0.0001
     - Relative unit-peak amplitude for automatic recording bounds only.


Polar sampling
~~~~~~~~~~~~~~

``beamSampleQuality`` (:math:`Q`) generates one central ray plus :math:`Q-1` surrounding rings, with :math:`\lfloor 2\pi i\rfloor` rays on ring :math:`i`. The total number of subrays per pulse is :math:`1 + \sum_{i=1}^{Q-1}\lfloor 2\pi i\rfloor`.

.. list-table:: Polar subray counts
   :header-rows: 1

   * - Quality :math:`Q`
     - Surrounding rings
     - Total subrays
   * - 1
     - 0
     - 1
   * - 2
     - 1
     - 7
   * - 3
     - 2
     - 19
   * - 4
     - 3
     - 37
   * - 5
     - 4
     - 62

For the default ``polar`` method, the quality :math:`Q` is the number of rings, including the central ray. Set :math:`\rho_{\max}=\text{beamSamplingFactor}`. For ring :math:`i`,

.. math::
   \rho_i=\frac{\rho_{\max}i}{Q-1/2},\qquad
   \rho_{i,\mathrm{in}}=\frac{\rho_{\max}\max(0,i-1/2)}{Q-1/2},\qquad
   \rho_{i,\mathrm{out}}=\frac{\rho_{\max}(i+1/2)}{Q-1/2}.

The final boundary is exactly :math:`\rho_{\max}`. A single central ray represents the whole sampled ellipse for :math:`Q=1`. Ring populations are :math:`N_0=1` and :math:`N_i=\lfloor2\pi i\rfloor` for :math:`i>0`.

Samples are uniform in scaled azimuth :math:`\phi`, starting at local up and progressing toward local right. With :math:`a_x=\tan(\beta_x/2)` and :math:`a_y=\tan(\beta_y/2)`, transverse slopes are

.. math::
   u=\rho_i a_x\sin(\phi),\qquad v=\rho_i a_y\cos(\phi),\qquad
   \mathbf d=\frac{\mathbf{forward}+u \mathbf{right}+v \mathbf{up}}
                     {\sqrt{1+u^2+v^2}}.

The physical polar angle is :math:`\theta=\arctan\sqrt{u^2+v^2}` and varies around an elliptical ring. Scaled azimuth is generally different from physical azimuth. The directional boundary angle is

.. math::
   \theta_{\mathrm{out}}(\phi)=\arctan\left(
   \rho_{\mathrm{out}}\sqrt{a_x^2\sin^2(\phi)+a_y^2\cos^2(\phi)}\right).

Equal divergences recover a circular Gaussian.

Subray metadata is available through ``ray.cell`` in Python. Polar samples have a ``PolarCell`` with ``rho``, ``inner_rho``, and ``outer_rho`` in normalized Gaussian coordinates. Migrate previous accesses such as ``ray.inner_rho`` to ``ray.cell.inner_rho``. The old top-level metadata attributes have been removed. ``ray.angle_rad`` remains the physical polar angle for either method.

Cartesian sampling
~~~~~~~~~~~~~~~~~~

``beamSampleQuality`` (:math:`Q`) generates an :math:`N \times N` grid
with :math:`N = 2Q-1`, for a total of :math:`(2Q-1)^2` subrays per pulse.
The odd number of rays along each axis keeps a ray at the beam centre.

.. list-table:: Cartesian subray counts
   :header-rows: 1

   * - Quality :math:`Q`
     - Grid
     - Total subrays
   * - 1
     - 1 x 1
     - 1
   * - 2
     - 3 x 3
     - 9
   * - 3
     - 5 x 5
     - 25
   * - 4
     - 7 x 7
     - 49
   * - 5
     - 9 x 9
     - 81

Select the optional rectangular grid in XML::

   <FWFSettings beamSamplingMethod="cartesian"
                beamSampleQuality="3" beamSamplingFactor="2.0"/>

Or in Python::

   FullWaveformSettings(beam_sampling_method="cartesian",
                        beam_sample_quality=3, beam_sampling_factor=2.0)

YAML uses the same snake_case settings names. Omitting the method preserves polar sampling, including inherited scanner/channel settings.

Define normalized slopes :math:`u=\tan(\theta_x)/a_x` and :math:`v=\tan(\theta_y)/a_y`. The grid partitions :math:`[-c,c]^2`, where :math:`c=\text{beamSamplingFactor}`, into :math:`(2Q-1)^2` equal cells. Thus spacing is uniform in normalized slopes, not in angles. Each ray passes through a cell midpoint with direction proportional to :math:`\mathbf{forward}+a_xu\mathbf{right}+a_yv\mathbf{up}`. Equal divergences recover a circular Gaussian without changing the algorithm.

For cell bounds :math:`[u_0,u_1]\times[v_0,v_1]`, the power share and transverse area coefficient are

.. math::
   s=\frac14[\operatorname{erf}(\sqrt2u_1)-\operatorname{erf}(\sqrt2u_0)]
             [\operatorname{erf}(\sqrt2v_1)-\operatorname{erf}(\sqrt2v_0)],
   \qquad A/z^2=a_xa_y(u_1-u_0)(v_1-v_0).

``CartesianCell`` metadata exposes ``u``, ``v``, ``u_min``, ``u_max``, ``v_min``, and ``v_max`` through ``ray.cell``. Cells are ordered by increasing ``v``, then increasing ``u``. The central ray is at index ``(len(subrays)-1)//2``. Quality 1 gives a single central ray representing the whole rectangle.

The Cartesian cutoff is rectangular, while the polar cutoff is elliptical. Their captured power fractions are respectively
:math:`\operatorname{erf}(\sqrt2c)^2` and :math:`1-\exp(-2c^2)`. Shares are fractions of the whole Gaussian and are never renormalized to sum to one. Equal quality settings imply different ray counts and computational costs.

.. figure:: img/sampling_methods.svg
   :align: center
   :alt: Polar and Cartesian sampling methods in different configurations
   :width: 100%

.. figure:: img/sampling_factor.svg
   :align: center
   :alt: Sampled power share s vs. beamSamplingFactor k
   :width: 100%


Strongly elliptical footprints
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

Both sampling methods space the subrays uniformly in normalized coordinates.
For a strongly elliptical footprint, the subrays are therefore spaced much further apart along the major axis of the ellipse than along the minor axis.
An example is the Livox Avia (also used for the DJI Zenmuse L1), whose beam divergences differ by a factor of about 9.
If such a footprint hits a slanted surface and is elongated along its major axis, neighboring subrays may return at clearly different ranges.
The summed waveform then breaks up into several peaks instead of a single broadened peak, and a single surface may produce several returns.

The following full waveform settings of the survey can help to avoid this:

* A higher ``beam_sample_quality``, which places the subrays more densely, at a higher computational cost.
* A lower ``beam_sampling_factor`` (e.g., 1.0), which restricts the subrays to the inner part of the footprint. The subrays then carry a smaller fraction of the emitted power (see above).
* The ``gaussian`` pulse shape (``pulse_shape="gaussian"``), whose returns from neighboring subrays merge more easily into a single peak.
* A larger ``peak_window``, which merges nearby maxima into one return. This also reduces the ability to separate nearby targets.

.. _pulse_amplitude:

Pulse amplitude
---------------

``pulse_amplitude`` (XML: ``pulseAmplitude_W``) is the effective peak optical power of the **entire emitted beam** before footprint truncation.
The default of 1 W is a reference amplitude, not a scanner specification.
Supply or calibrate the value for the operating conditions; HELIOS++ does not infer it from the average power, pulse frequency or pulse length given in data sheets.

Each subray receives a fixed fraction of this power (see :ref:`amplitude_evaluation`).
The sum of these fractions depends only on ``beam_sampling_factor``, not on the number of subrays, so changing ``beam_sample_quality`` does not change the total emitted power.

In XML, the channels of a multi-channel scanner inherit the scanner value unless they override it; in Python, each channel sets its own value.
Values must be finite and nonnegative; with zero, no returns are detected.

**Migration:** earlier versions used ``averagePower_w`` (Python: ``average_power``), which has been removed; scanner XMLs that still contain it are rejected with an error.
To reproduce a legacy waveform, set ``pulse_amplitude`` to the old value multiplied by :math:`4/e^2`.
The predefined scanners are already converted; e.g., a former value of 4 W becomes ``16.0 / math.exp(2)``, as in the RIEGL VZ-600i example in :doc:`scanners_platforms`.

.. _amplitude_evaluation:

Amplitude evaluation
--------------------

For each subray, the returned waveform is computed by intersecting the ray with the scene. If a hit occurs, the ray does not propagate further.

The received amplitude is derived from the LiDAR equation, considering the following components:

1. **Transmitted power**
   With the default point emitter, geometry and weights use an elliptical far-field Gaussian with radii :math:`w_x=za_x` and :math:`w_y=za_y` at axial distance :math:`z`. The fraction of total emitted power assigned to each subray on ring :math:`i` is

   .. math::
      s_i=\frac{e^{-2\rho_{i,\mathrm{in}}^2}-e^{-2\rho_{i,\mathrm{out}}^2}}{N_i}.

   Shares are equal within a ring and independent of both divergences. They sum to :math:`1-e^{-2\rho_{\max}^2}`, independently of range and sample quality. The transverse patch area is

   .. math::
      A_i=\frac{\pi a_xa_y}{N_i}
          (\rho_{i,\mathrm{out}}^2-\rho_{i,\mathrm{in}}^2)z^2,
      \qquad z=R\cos\theta.

   For the default point emitter, :math:`R` is the slant range from the emitter center. With the finite launch footprint, the squared axial factor becomes :math:`(z-z'_0)^2`. The public area calculation accepts the same emitter-centered range and requires it to reach the subray launch point.

2. **Material reflectance**  
   The surface reflectance is modeled using Phong's Bidirectional Reflectance Distribution Function (BRDF) :cite:p:`Phong.1975` in its modified form :cite:p:`Lafortune.1994` (see :ref:`heliospp_intensity_model`).

3. **Target cross section**  
   The effective cross section is computed based on the area illuminated by the subray and the local incidence angle.

4. **Atmospheric and system efficiency**  
   Includes atmospheric attenuation and system transmission losses.

See also: :ref:`intensity-modelling`.

Incidence evaluation uses the cosine directly during ray tracing. For normalized ray direction and surface normal, the smaller incidence angle has cosine :math:`c = |\mathbf{n}\cdot\mathbf{d}|`. The Phong angular reflectance response is computed without recovering the angle:

.. math::
   f = \rho c\left[\frac{1-K_s}{\pi} + K_s\frac{N_s+2}{2\pi}\max(0,2c^2-1)^{N_s}\right].

Angle-based APIs remain available. The cosine path also supports normal-based voxels and their closest-face fallback. Detailed analytics convert the cosine back to radians only when recording the incidence angle.

Pulse shapes in range coordinates
---------------------------------

The implementation uses the abstract ``PulseShape`` interface with ``GammaPulse``, ``GaussianPulse``, and ``SampledPulse`` implementations. Each scanning device holds an immutable prepared pulse selected by the factory. Waveform assembly uses the same interface for all shapes.

Reconstruction and peak extraction use metres. The scanner's ``pulse_length`` (XML: ``pulseLength_ns``) remains a temporal FWHM specification and is converted once using :math:`x=ct/2`. Subray returns retain their exact geometric ranges :math:`r_i` and dimensionless received/whole-beam peak-power ratios :math:`A_i`.

The default gamma pulse is

.. math::
   g(u)=\begin{cases}
   \frac{e^2}{4}(u/\rho+2)^2\exp(-(u/\rho+2)), & u\geq-2\rho,\\
   0, & u<-2\rho,
   \end{cases}
   \qquad \rho=\frac{cT_\mathrm{FWHM}}{2\times3.394680670846504}.

Its reference is the peak at zero and its onset is at :math:`-2\rho`. The alternative Gaussian is

.. math::
   g(u)=\exp\left[-\frac{u^2}{2\sigma_r^2}\right],
   \qquad \sigma_r=\frac{cT_\mathrm{FWHM}}{4\sqrt{2\ln2}}.

The Gaussian is centered at zero and retains its negative-offset tail. Both shapes have an analytic peak of 1.

.. figure:: img/pulse_shapes.svg
   :align: center
   :alt: Time-domain pulse shapes
   :width: 100%

Calculating the detector signal
-------------------------------

At each range sample :math:`x_k`, HELIOS++ directly evaluates

.. math::
   S(x_k)=P_0\sum_i A_i g(x_k-r_i).

For gamma, automatic bounds extend from the nearest return minus :math:`2\rho` to the furthest return plus the falling-flank tolerance crossing minus :math:`2\rho`. For Gaussian, the pulse-relative bounds are :math:`\pm\sigma_r\sqrt{-2\ln\epsilon}`, where :math:`\epsilon` is ``recording_tail_tolerance`` (XML: ``recordingTailTolerance``, default ``1e-4``), the pulse amplitude relative to its peak at the recording bounds. These bounds are combined with the nearest and furthest return. The tolerance controls the recording interval, not an absolute error bound for the summed signal.

The grid starts at the nearest return plus the pulse's lower recording bound, without rounding this origin to a multiple of the sample spacing. For gamma pulses this is exactly the nearest return; Gaussian and sampled pulses retain any leading flank before their reference. The upper bound rounds outwards to a grid point relative to this origin. Translating all returns translates the grid by the same amount. ``max_recording_span`` (XML: ``maxRecordingSpan_ns``), if positive, caps the interval from its first sample without including a sample beyond the cap. Distant returns increase sample count and memory, never the sample spacing. Allocation/index overflow raises an error rather than silently reducing resolution.


.. figure:: img/waveform.svg
   :align: center
   :alt: Full waveform example with one peak
   :width: 100%

Peak extraction and timing reference
------------------------------------

The existing neighborhood and amplitude-threshold checks operate on the summed samples. A detected peak at range x produces range x before measurement-error processing. All pulse models are peak-centered; no subsequent offset correction is applied.

Waveform export retains its existing layout. Endpoint metadata is physical round-trip time in nanoseconds, calculated from the recorded range coordinates using :math:`t=2x/c`. It is unaffected by range correction. As before, export requires an accepted return, and optional waveform noise is added after point extraction.


Configuration migration
-----------------------

Python uses ``sample_spacing``, ``peak_window``, ``max_recording_span``,
``pulse_shape`` and ``recording_tail_tolerance``. Numeric durations are seconds; explicit time units are also accepted. Internally durations convert to ranges using ``range = time * c / 2``::

   settings = helios.FullWaveformSettings(
       sample_spacing="0.25 ns", peak_window="1 ns",
       pulse_shape="gaussian",
       recording_tail_tolerance=1e-4,
   )

The old ``prepare_discretization``, template-array, sample-count, peak-index, and ``calc_time_propagation`` APIs are removed. Use ``prepare_pulse``, ``get_pulse_model`` (evaluation and recording bounds), and ``recording_grid`` instead. The historical ``received_energy_min`` (XML: ``receivedEnergyMin_W``) setting still compares directly with legacy intensity samples. Its unit naming is not changed in this refactor.


Sampled pulse shapes in Python and YAML
---------------------------------------

Custom pulses are supplied as relative time coordinates and nonnegative amplitudes::

   pulse = helios.SampledPulse(
       offsets=["-2 ns", "0 ns", "3 ns"],
       amplitudes=[0, 1, 0],
   )
   survey.full_waveform_settings = helios.FullWaveformSettings(
       pulse_shape="sampled", sampled_pulse=pulse,
   )
   survey.to_yaml("survey.yaml", shallow=True)

Bare numeric offsets and ``peak_offset`` use seconds in the high-level Python API. Coordinates must be finite and strictly increasing. Nonuniform spacing is supported. At least two samples are required. Amplitudes must be finite, nonnegative, and have a positive maximum. They are normalized to unit peak, leaving absolute peak power under the scanner's amplitude setting.

Evaluation uses linear interpolation between supplied samples and zero outside the supplied interval, retaining the endpoint values themselves. The full interval sets the recording bounds. ``recording_tail_tolerance`` and scanner pulse length do not truncate or stretch sampled shapes. Internal ``sample_spacing`` remains independent of the supplied sampling density, but interpolation cannot recover features absent from the input samples.

The reference peak is inferred for a unique maximum. Tied maxima or a maximum plateau require an explicit ``peak_offset`` located at a maximum of the interpolated shape. That reference is subtracted from the input coordinates before runtime evaluation. Original coordinates and the optional selector are preserved for inspection and serialization.

Settings retain custom definitions through preparation, copying, and both inline and referenced YAML round trips. Configure pulses before running the simulation. Concurrent reconfiguration is unsupported. Custom pulse input is not supported in XML. Changing ``pulse_shape`` to an analytic shape retains but ignores ``sampled_pulse``.

Low-level ``SampledPulse`` constructor coordinates are explicitly named ``offsets_ns`` and ``peak_offset_ns`` and use nanoseconds. All runtime models evaluate offsets and expose ``recording_bounds`` in range-equivalent metres.


Echo width determination
------------------------

If the command line parameter ``--calcEchoWidth`` was provided (CLI only; not yet available in the high-level Python API), a Gaussian curve is fitted to the waveform. This is an optional Gaussian-fit estimate, which may not describe asymmetric or custom pulse shapes accurately. The existing fitter reports the width parameter of ``exp(-((x-centre)/width)^2)``, equal to sqrt(2) times the Gaussian standard deviation. As shown in the following figure, the maximum of the Gaussian does not align with the maximum of the pulse shape. The detected sample maximum,  determines range. The fitted Gaussian centre does not replace it. For an isolated ideal return, sampling uncertainty is bounded by one sample spacing (about 3.75 cm at the default). The fitted sample-index width is converted to metres. The reported ``echo_width`` retains nanoseconds through conversion with :math:`2/c`.

.. figure:: img/echo_width.png
    :alt: 


.. _intensity-modelling:

Intensity modelling
-------------------

The laser return intensity values are calculated using the laser radar equation.

Currently, for its calculation HELIOS++ takes the following factors into account (wide table, use the scroll bar):

.. list-table:: Factors used for intensity modelling
   :widths: 20 35 20 25
   :header-rows: 1

   * - **Factor**
     - **Description**
     - **Provided by**
     - **Default Value**

   * - Pulse amplitude
     - Whole-beam peak optical power before footprint truncation (watts)
     - Scanner: ``pulse_amplitude`` (XML: ``pulseAmplitude_W``)
     - 1.0 W (reference amplitude)

   * - Aperture size
     - Receiver aperture diameter (meters)
     - Scanner: ``receiver_diameter`` (XML: ``receiverDiameter_m``)
     - 0.15 m

   * - Atmosphere transmission
     - Visibility (km)
     - Scanner: ``atmospheric_visibility`` (XML: ``atmosphericVisibility_km``)
     - 23.0 km

   * - System transmission
     - Energy passed after system inefficiency (dimensionless)
     - Scanner: ``optical_efficiency`` (XML: ``opticalEfficiency``)
     - 0.99

   * - Beam divergence
     - Increase of the beam diameter with increasing range (radians)
     - Scanner: ``beam_divergence_x`` / ``beam_divergence_y`` or circular ``beam_divergence`` (XML: ``beamDivergenceX_rad`` / ``beamDivergenceY_rad`` or ``beamDivergence_rad``)
     - 0.0003 rad

   * - Range
     - Distance to the target (meters)
     - ``HELIOS++``
     - —

   * - Angle of incidence
     - Angle of incidence to the target (radians)
     - ``HELIOS++``
     - —

   * - Area
     - Area of the target illuminated by the beam (square meters)
     - ``HELIOS++``
     - —

   * - Reflectance
     - Reflectance of the target surface (dimensionless)
     - User: ``helios_reflectance`` in material file (`.mtl`) or ASTER
     - 50% (dimensionless)

   * - Specular weight
     - Specular weight of the target surface.
       Explicit mixture weight :math:`k_s` with :math:`k_d=1-k_s`.
     - Material file (``.mtl``): ``helios_ks``, ``helios_kd`` or Wavefront fallback
     - —

   * - Specular exponent
     - Controls sharpness of specular highlights (material property)
     - User: ``Ns`` in material file (`.mtl`)
     - —

Material files
--------------

HELIOS++ supports two ways of defining materials:

1. Reading material properties from `MTL material library files`_. Following the standard, these files and their materials are linked to mesh faces using the ``mtllib`` and ``usemtl`` statements in the .OBJ file.
2. Modifying materials using the ``Material`` interface of the Python API.

Further explanations can be found here:

- Python API: :ref:`Scene - Material properties </scene.ipynb#Material-properties>`
- Legacy XML definitions: :ref:`materials_cli`

The default material, in case no material file is provided, looks like this:

.. code-block::

    newmtl default  
    helios_ks 0
    helios_is_direction_independent false
    Ns 10  
    helios_classification 0  
    helios_reflectance 0.5
    helios_isGround true

.. _mtl-scattering:

Scattering weights in MTL files
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

HELIOS++ uses the specular weight ``ks`` and the diffuse weight ``kd = 1 - ks``. The reflectance at the laser wavelength scales both contributions. Spectral-library loading only changes reflectance.

For reproducible results, specify one weight explicitly. For example, the following material assigns 25% of its scattering mixture to the specular component and 75% to the diffuse component::

   newmtl Concrete
   Kd 0.6 0.6 0.6
   Ks 0.2 0.2 0.2
   Ns 10
   helios_reflectance 0.60
   helios_ks 0.25

``helios_kd 0.75`` gives the same result. Each explicit weight must be finite and in [0, 1]. If both are present, their sum must equal one within an absolute tolerance of 0.000001. HELIOS++ retains ``helios_ks`` and derives the diffuse weight. Either explicit property takes precedence over both Wavefront colours, regardless of their order in the material definition.

Without explicit weights, HELIOS++ uses the following rules. The suffix ``.R`` denotes the red component of an RGB triple or the single value of a greyscale definition.

.. list-table::
   :header-rows: 1

   * - Wavefront properties
     - Specular weight
     - Warning
   * - Neither, or only ``Kd``
     - 0 (Lambertian)
     - No
   * - Only ``Ks``
     - ``Ks.R``
     - Yes
   * - Both ``Kd`` and ``Ks``
     - ``Ks.R / (Kd.R + Ks.R)``
     - Yes
   * - Both red values zero, or a required colour is unusable
     - 0 (Lambertian)
     - Yes

The ratio preserves relative contributions even when the red values sum to more or less than one. Red values must be finite and in [0, 1]. Malformed colours and the Wavefront ``xyz`` and ``spectral`` forms are unsupported for this inference. Diffuse colour alone gives no indication of surface shininess. ``Ka`` is ignored.

.. warning::

   Visible-light colours may misrepresent scattering at the laser wavelength. HELIOS++ logs one warning per material definition on each load whenever it uses a red value, including zero and greyscale values, or cannot infer a valid weight. Set ``helios_ks`` or ``helios_kd`` explicitly to avoid this inference. ``helios_is_direction_independent true`` bypasses RGB inference and angular modulation. Explicit weights still undergo validation.

.. _MTL material library files: http://paulbourke.net/dataformats/mtl/


HELIOS-specific parameters
^^^^^^^^^^^^^^^^^^^^^^^^^^

The following HELIOS-specific parameters that can be added to material files by inserting respective lines in the material definitions.

* ``helios_reflectance``: This parameter specifies the reflectance of the target surface, e.g. ``helios_reflectance 0.708``. (default: 0.5)
* ``helios_spectra``: Instead of setting reflectance values of the materials by hand, they can be retrieved from the ECOSTRESS spectral library (formally ASTER spectral library). For each material, this library provides a file specifying its reflectance for different wavelengths in range [0, 100]. HELIOS includes a small set of these spectra in the ``python/helios/data/spectra`` folder, such as asphalt, grass, wood or gray and red shingles. More spectra can be downloaded from NASA's JPL or users can add their own spectra (resulting from spectrometer measurements). The spectra files contained in any asset directory can be referenced by their name, e.g. ``helios_spectra grass``. Now HELIOS++ will select the appropriate reflectance for the material given the wavelength of the laser. If the selected wavelength is not specified in the library (as they are discrete values) the reflectance will be interpolated. If no spectra or reflectance is specified in the .mtl, the reflectance will be set to the default and a warning will be displayed.
* ``helios_classification``: This parameter can be used to assign a classification to different sceneparts, e.g., according the ASPRS Standard (see LAS Specification p. 11), e.g. ``helios_classification 2`` for the ground. This classification will appear as an attribute of the respective simulated point reflected from that scenepart. (default: 0)
* ``helios_isGround``: Boolean parameter, which can have either values "false"/"0" or "true"/"1". If set to "true", geometries with this material are considered ground. This information is used for the ``force_on_ground`` / ``onGround`` parameters, which can be used to translate sceneparts and platforms. (default: "true")

.. _heliospp_intensity_model:

Intensity calculation from material properties
----------------------------------------------

HELIOS++ intensity is based on Phong's Bidirectional Reflectance Distribution Function (BRDF) reflectance model coupled with the lidar-radar equation. The recorded intensity (signal amplitude) is calculated in three main steps:

1. **BRDF Calculation**

   The BRDF :math:`f_r(\omega_i,\omega_o)` is computed from fractional material reflectance :math:`\rho`, specular mixture weight :math:`k_s` (see :ref:`mtl-scattering`), and exponent :math:`N_s`. The incidence angle :math:`\varphi` is determined from the ray-object intersection. For DetailedVoxels in transmittive mode, :math:`\varphi` is the incidence angle on the leaf that is hit, sampled from the leaf angle distribution (see `Scene - VOX files <scene.ipynb#4)-VOX-files>`_).

   .. math::
      f_r(\omega_i,\omega_o) = \rho\left[\frac{1-k_s}{\pi}+k_s\frac{N_s+2}{2\pi}\max(0,\cos\alpha)^{N_s}\right]

   This follows the modified Phong formulation by :cite:p:`Lafortune.1994`. Here :math:`\alpha` is the angle between the perfect mirror-reflection direction and :math:`\omega_o`. For monostatic lidar, :math:`\alpha=2\varphi`. The angular return response used by the lidar equation is :math:`F_H=f_r(\omega_i,\omega_o)\cos\varphi`, including the projected-area cosine.

   Specular weight is supplied explicitly, with default zero. At zero, the response is Lambertian. With ``helios_is_direction_independent true``, the response equals reflectance regardless of incidence angle or ks.


2. **Lidar Cross Section Calculation**

   The lidar cross section :math:`\sigma` is calculated using the illuminated target area :math:`A`, following :cite:p:`Wagner.2010`, Eq. 14. It is assumed that each sub-ray either fully hits the target or does not hit at all. Partial hits are treated as full hits in intensity simulation.

   .. math::
      \sigma_i = 4\pi F_H A_i

3. **Received Intensity via Lidar-Radar Equation**

   For a subray with absolute power fraction :math:`s_i`, the dimensionless
   received/whole-beam peak-power transfer is:

   .. math::
      H_i = \frac{\pi s_i D_r^2 \eta_{\mathrm{sys}}F_H
                  e^{-2Ra_e}}{4R^2}, \qquad I_i = P_0 H_i.

   Here :math:`P_0` is whole-beam peak optical power, :math:`A_i` is the subray's transverse target area, :math:`D_r` is receiver diameter, :math:`R` is target range, and :math:`\eta_{\mathrm{sys}}` is system efficiency. The atmospheric extinction coefficient :math:`a_e` in inverse metres uses the Kruse relation:

   .. math::
      a_e = \frac{3.91}{1000 V_M} \left( \frac{\lambda_{\mu\mathrm{m}}}{0.55} \right)^{-q}

   with the exponent :math:`q` defined piecewise:

   .. math::
      q = 
      \begin{cases}
        1.6, & \text{if } V_M > 50\ \text{km} \\
        1.3, & \text{if } 6\ \text{km} < V_M \le 50\ \text{km} \\
        0.585 \cdot V_M^{0.33}, & \text{otherwise}
      \end{cases}

   Here :math:`V_M` is the numerical visibility in kilometres and :math:`\lambda_{\mu\mathrm{m}}` is the numerical wavelength in micrometres. The scanner stores wavelength in metres and converts it to micrometres for this relation. The factor of 1000 converts extinction per kilometre to extinction per metre, matching the range :math:`R` in metres in the two-way atmospheric transmission :math:`\exp(-2 R a_e)`.

   The approximation is applied for wavelengths from 0.5 to 2.0 micrometres, including both endpoints. Outside this range, HELIOS logs a warning and assumes zero extinction (unit atmospheric transmission).


Explicit lidar material properties
----------------------------------

Material scattering uses ``ks`` (finite, between 0 and 1; default 0) and ``specular_exponent`` (finite and nonnegative; default 10). The default response is Lambertian. Set ``is_direction_independent=True`` to use reflectance without angular modulation; this overrides ks.

See :ref:`mtl-scattering` for material examples and precedence.
The direction-independent flag accepts true/false (case-insensitive) or
1/0. ``Ns`` supplies the specular exponent.

Python ``ambient_components``, ``diffuse_components``, and ``specular_components`` have been removed, together with XML ``randomMaterials``/``randomRange``. Spectral-library loading preserves the resolved scattering weight.

Python document format is now 2.0. Old documents and binary scene files must be regenerated from source assets. Old binary layouts are rejected before decoding.

Modified Phong migration
------------------------

Surface scattering uses Lafortune and Willems (1994), *Using the Modified Phong BRDF for Physically Based Rendering*. ``ks`` is a mixture weight. ``kd = 1-ks``. The absolute coefficients are reflectance times these weights. Reflectance is fractional [0,1] in MTL and Python. Only spectral library input
uses percentages. Defaults are 0.5 reflectance, zero ks, and exponent 10. Regenerate old serialized documents and binary scenes (version 2).

Per-return evaluation cutoff
----------------------------

``evaluationTailTolerance`` (Python: ``evaluation_tail_tolerance``) defaults to ``1e-4`` and accepts finite values in [0, 1). Each analytic return is evaluated only within its peak-relative tolerance bounds. Zero restores untruncated analytic evaluation. Sampled pulses always use their exact finite support. This setting does not change the recording grid or ``recordingTailTolerance``.
Fractional-bin alignment and analytic values inside the interval are preserved. For nonnegative return weights, omitted waveform amplitude is bounded by the tolerance times the sum of weights, including the final amplitude scale. This is not a relative-error bound on the combined waveform. Weak returns near strong ones or detection thresholds may change. Dense waveform allocation is
unchanged.


References
----------

.. bibliography:: refs.bib
   :style: apa_recent
   :filter: docname in docnames
