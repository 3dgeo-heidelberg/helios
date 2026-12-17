#pragma once

#include <assetloading/Asset.h>
#include <maths/Directions.h>
#include <maths/EnergyModel.h>
#include <maths/PulseShape.h>
#include <maths/Rotation.h>
#include <maths/WaveMaths.h>
#include <scanner/FWFSettings.h>
#include <scanner/ScannerHead.h>
#include <scanner/SimulatedPulse.h>
#include <scanner/beamDeflector/AbstractBeamDeflector.h>
#include <scene/Scene.h>
class AbstractDetector;
#include <adt/exprtree/UnivarExprTreeNode.h>
#include <noise/NoiseSource.h>
#include <scene/RaySceneIntersection.h>
#if DATA_ANALYTICS >= 2
#include <dataanalytics/HDA_PulseRecorder.h>
using helios::analytics::HDA_PulseRecorder;
#endif

#include <glm/glm.hpp>

#include <list>
#include <map>
#include <optional>
#include <string>
#include <unordered_map>
#include <utility>

class Scanner;
class SingleScanner;
class MultiScanner;
namespace HeliosTests {
class EnergyModelsTest;
}

/**
 * @author Alberto M. Esmoris Pena
 * @version 1.0
 * @brief Class representing a scanning device. Any scanner needs to be
 *  composed of at least one scanning device to be computable.
 */
class ScanningDevice : public Asset
{
protected:
  // ***  F R I E N D S  *** //
  // *********************** //
  friend class Scanner;
  friend class SingleScanner;
  friend class MultiScanner;
  friend class EnergyModel;
  friend class HeliosTests::EnergyModelsTest;

  // ***  DEVICE ATTRIBUTES  *** //
  // *************************** //
  /**
   * @brief The index of the scanning device in the MultiScanner context
   */
  size_t devIdx;
  /**
   * @brief Device identifier
   */
  std::string id = "";
  /**
   * @brief Head relative emitter position
   */
  glm::dvec3 headRelativeEmitterPosition = glm::dvec3(0, 0, 0);
  /**
   * @brief Head relative emitter attitude
   */
  Rotation headRelativeEmitterAttitude = Rotation(Directions::right, 0);
  /**
   * @brief Full 1/e^2 divergences along the beam principal axes (X and Y).
   */
  double beamDivergenceX_rad = 0;
  double beamDivergenceY_rad = 0;
  /**
   * @brief Pulse length (seconds)
   */
  double pulseLength_s = 0;
  std::string pulseShape = "gamma";
  std::shared_ptr<SampledPulse> sampledPulse;
  /**
   * @brief Whole-beam peak optical power before footprint truncation (watts)
   */
  double pulseAmplitude_W = 1.0;
  /**
   * @brief Device efficiency
   */
  double efficiency;
  /**
   * @brief Receiver diameter (meters)
   */
  double receiverDiameter_m;
  /**
   * @brief Visibility (meters)
   */
  double visibility_m;
  /**
   * @brief Wave length (meters)
   */
  double wavelength_m;
  /**
   * @brief Atmospheric extinction coefficient (per metre)
   */
  double atmosphericExtinction;
  /**
   * @brief Scanner head composing the scanning device
   * @see ScannerHead
   */
  std::shared_ptr<ScannerHead> scannerHead;
  /**
   * @brief Beam deflector composing the scanner
   * @see AbstractBeamDeflector
   */

  std::shared_ptr<AbstractBeamDeflector> beamDeflector;
  /**
   * @brief Detector composing the scanner
   * @see AbstractDetector
   */
  std::shared_ptr<AbstractDetector> detector;
  /**
   * @brief Full wave form settings for the scanner
   * @see FWFSettings
   */
  FWFSettings FWF_settings;
  /**
   * @brief Number of rays computed by the calcRaysNumber function
   * @see ScanningDevice::calcRaysNumber
   */
  std::size_t numRays = 0;
  /**
   * @brief Pulse frequencies (hertz) supoported by the scanner
   */
  std::list<int> supportedPulseFreqs_Hz;
  /**
   * @brief Maximum number of returns per pulse. When 0, it means there is
   *  not maximum at all
   * @see Scanner::checkMaxNOR
   */
  int maxNOR = 0;
  std::shared_ptr<const PulseShape> pulseModel;

  /**
   * @brief The expression tree to compute range errors as a function of
   *  vertical angle \f$\thneta\f$
   *
   * \f[
   *  \Delta r(\theta)
   * \f]
   *
   * @see UnivarExprTreeNode
   */
  std::shared_ptr<UnivarExprTreeNode<double>> rangeErrExpr = nullptr;

  /**
   * @brief The energy model to compute the intensity for any pulse
   *  emitted by the scanning device.
   * @see EnergyModel
   */
  std::shared_ptr<EnergyModel> energyModel = nullptr;
  /**
   * @brief The minimum energy threshold (in Watts) to filter received energy
   *  values during fullwave analysis in
   *  FullWaveformPulseRunnable::handleFullWaveformBin and
   *  FullWaveformPulseRunnable::detectPeak methods.
   * @see FullWaveformPulseRunnable::handleFullWaveformBin
   * @see FullWaveformPulseRunnable::detectPeak
   */
  double receivedEnergyMin_W = 0.0001;

  // ***  STATE ATTRIBUTES  *** //
  // ************************** //
  /**
   * @brief Current pulse number
   */
  int state_currentPulseNumber = 0;

  /**
   * @brief Flag specifying if last pulse was hit (true) or not (false)
   */
  bool state_lastPulseWasHit = false;
  /**
   * @brief Warmup phase (seconds) configured from scanner settings
   */
  double cfg_setting_opticsWarmupPhase_s = 0.0;
  /**
   * @brief Whether warmup has already been applied for current settings
   */
  bool state_opticsWarmupApplied = false;

public:
  // ***  CACHED ATTRIBUTES  *** //
  // *************************** //
  /**
   * @brief \f$D_{r2}\f$ understood as the square of receiver diameter
   *
   * \f[
   *  D_{r2} = \textrm{receiverDiamater}^{2}
   * \f]
   *
   * @see ScanningDevice::receiverDiameter_m
   */
  double cached_Dr2;
  using Subray = ::Subray;

private:
  BeamOriginShift beamOriginShift;
  double apexDepth_m = 0;
  double beamRotation_rad = 0.0;
  std::vector<Subray> subrays;
  std::optional<BeamSamplingKey> sampledKey;
  BeamSamplingKey samplingKey() const
  {
    return { { beamDivergenceX_rad,
               beamDivergenceY_rad,
               beamRotation_rad,
               apexDepth_m },
             { FWF_settings.beamSamplingMethod,
               FWF_settings.beamSampleQuality,
               FWF_settings.beamSamplingFactor } };
  }

public:
  /** Build only between pulse batches, before worker threads read the table. */
  void buildSubrayPattern();
  bool isSubrayPatternCurrent() const;
  /** Read-only sampling geometry and power fractions. Requires preparation. */
  std::vector<Subray> const& getSubrays() const;

  // ***  CONSTRUCTION / DESTRUCTION  *** //
  // ************************************ //
  /**
   * @brief ScanningDevice constructor from given values
   */
  ScanningDevice(
    size_t devIdx,
    std::string id,
    double beamDiv_rad,
    glm::dvec3 beamOrigin,
    Rotation beamOrientation,
    std::list<int> const& pulseFreqs,
    double pulseLength_s,
    double pulseAmplitude,
    double efficiency,
    double receiverDiameter_m,
    double atmosphericVisibility_m,
    double wavelength_m,
    std::shared_ptr<UnivarExprTreeNode<double>> rangeErrExpr = nullptr);
  /**
   * @brief Copy constructor for the ScanningDevice
   * @param scdev The scanning device to be copied
   */
  ScanningDevice(ScanningDevice const& scdev);
  ~ScanningDevice() override = default;

  // ***  M E T H O D S  *** //
  // *********************** //
  /**
   * @brief Prepare the scanning device to deal with the simulation.
   *
   * For example, data related to the subray generation process will be
   *  cached to avoid redundant operations.
   */
  void prepareSimulation();

  /** Set whole-beam peak power; requires a finite, nonnegative value. */
  void setPulseAmplitude(double amplitude);

  /**
   * @brief Set the full divergence in radians and refresh derived beam state.
   * @throws std::invalid_argument If the beam or sampling cone is invalid.
   */
  void setBeamDivergence(double divergence_rad);
  /** Beam rotation in [0, 2*pi), positive from local right toward up. */
  double getBeamRotation() const { return beamRotation_rad; }
  /** Set before tracing; refresh the table atomically, accepting finite
   * radians. */
  void setBeamRotation(double radians);

  /** Full 1/e^2 divergences along the beam principal axes. */
  double getBeamDivergenceX() const { return beamDivergenceX_rad; }
  double getBeamDivergenceY() const { return beamDivergenceY_rad; }
  void setBeamDivergenceX(double value)
  {
    setBeamDivergences(value, beamDivergenceY_rad);
  }
  void setBeamDivergenceY(double value)
  {
    setBeamDivergences(beamDivergenceX_rad, value);
  }
  /** Atomically update both axes and the prepared sampling geometry. */
  void setBeamDivergences(double x_rad, double y_rad);
  void setBeamGeometry(double x_rad, double y_rad, BeamOriginShift shift);
  BeamOriginShift getBeamOriginShift() const { return beamOriginShift; }
  double getApexDepth() const { return apexDepth_m; }
  void setBeamOriginShift(BeamOriginShift shift)
  {
    setBeamGeometry(beamDivergenceX_rad, beamDivergenceY_rad, shift);
  }

  /**
   * @brief Compute the Kruse atmospheric extinction coefficient (per metre).
   * Uses wavelength in micrometres and visibility in kilometres. Outside
   * 0.5-2.0 micrometres, warns and returns zero (no attenuation).
   * @return Atmospheric extinction coefficient (per metre)
   * @see ScanningDevice::atmosphericExtinction
   */
  double calcAtmosphericAttenuation() const;
  /**
   * @brief Compute the number of rays depending on beam sample quality
   */
  void calcRaysNumber();
  /**
   * @brief Do the simulation steps of the scanning device
   * @param legIndex Current simulation leg index
   * @param currentGpsTime Current simulated GPS time
   * @param simFreq_Hz The simulation frequency in Hertz
   * @param isActive True if the scanner is active, False otherwise
   * @param platformPosition The absolute mount position of the
   *  platform
   */
  void doSimStep(
    unsigned int legIndex,
    double currentGpsTime,
    int simFreq_Hz,
    bool isActive,
    glm::dvec3 const& platformPosition,
    Rotation const& platformAttitude,
    std::function<void(glm::dvec3&, Rotation&)> handleSimStepNoise,
    std::function<void(SimulatedPulse const& sp)> handlePulseComputation);
  /**
   * @brief Advance head/deflector without emitting pulses to apply warmup.
   */
  void applyWarmupPhase(int simFreq_Hz);
  /**
   * @brief Compute the absolute beam attitude of the scanning device
   *  with respect to given absolute platform attitude
   * @þaram platformAttitude The absolute mount attitude of the platform
   *  where the scanning device is placed
   * @return The absolute beam attitude of the scanning device with respect
   *  to given absolute platform attitude
   */
  Rotation calcAbsoluteBeamAttitude(Rotation const& platformAttitude);
  /**
   * @brief Compute the exact absolute beam attitude (which means ignoring
   *  the mechanical errors).
   * @return The exact absolute beam attitude (no mechanical errors) of the
   *  scanning device with respect to given absolute platform attitude.
   * @see ScanningDevice::calcAbsoluteBeamAttitude
   */
  Rotation calcExactAbsoluteBeamAttitude(Rotation const& platformAttitude);

  /**
   * @see Scanner::computeSubrays
   */
  void computeSubrays(
    std::function<void(Rotation const& subrayRotation,
                       std::size_t subrayIndex,
                       NoiseSource<double>& intersectionHandlingNoiseSource,
                       std::map<double, double>& reflections,
                       vector<RaySceneIntersection>& intersects
#if DATA_ANALYTICS >= 2
                       ,
                       bool& subrayHit,
                       std::vector<double>& subraySimRecord
#endif
                       )> handleSubray,
    NoiseSource<double>& intersectionHandlingNoiseSource,
    std::map<double, double>& reflections,
    std::vector<RaySceneIntersection>& intersects
#if DATA_ANALYTICS >= 2
    ,
    std::shared_ptr<HDA_PulseRecorder> pulseRecorder
#endif
  );
  /**
   * @see Scanner::initializeFullWaveform
   */
  void preparePulse();
  std::string const& getPulseShape() const { return pulseShape; }
  void setPulseShape(std::string const& shape);
  std::shared_ptr<SampledPulse> getSampledPulse() const { return sampledPulse; }
  void setSampledPulse(std::shared_ptr<SampledPulse> pulse);
  std::pair<double, double> evaluationBounds;
  PulseShape const& getPulseModel() const { return *pulseModel; }
  std::shared_ptr<const PulseShape> getPulseModelShared() const
  {
    return pulseModel;
  }
  bool initializeFullWaveform(double minHitDist_m,
                              double maxHitDist_m,
                              WaveformGrid& grid);

  /**
   * @brief Received peak power in watts.
   * The energy model multiplies whole-beam pulseAmplitude_W by a transfer
   * coefficient containing the absolute subray share, geometry, material
   * response, efficiency, and atmospheric transmission.
   * @see EnergyModel::computePowerRatio
   *
   * Received peak power in watts; range in metres, incidence cosine in [-1, 1].
   */
  double computeReceivedPower(
    double incidenceCosine,
    double targetRange,
    Material const& mat,
    std::size_t subrayIndex
#if DATA_ANALYTICS >= 2
    ,
    std::vector<std::vector<double>>& radiometryRecords
#endif
  ) const;
  /** Dimensionless received/whole-beam peak-power ratio, including subray
   * share. */
  double computePowerRatio(double incidenceCosine,
                           double targetRange,
                           Material const& mat,
                           std::size_t subrayIndex
#if DATA_ANALYTICS >= 2
                           ,
                           std::vector<std::vector<double>>& radiometryRecords
#endif
  ) const;

  /**
   * @brief Evaluate the expression tree modeling the mechanical range error
   * @return Mechanical range error term
   * @see ScanningDevice::rangeErrExpr
   */
  inline double evalRangeErrorExpression()
  {
    return rangeErrExpr->eval(beamDeflector->getCurrentExactBeamAngle());
  }

  // ***  GETTERs and SETTERs  *** //
  // ***************************** //
  /**
   * @brief Check if last pulse was hit (true) or not (false) for the
   *  scanning device.
   * @param idx The index of the scanning device which last pulse must be
   *  checked.
   * @return True if the last pulse of the scanning device was hit, false
   *  otherwise.
   * @see ScanningDevice::state_lastPulseWasHit
   * @see Scanner::lastPulseWasHit(size_t const)
   */
  inline bool lastPulseWasHit() const { return state_lastPulseWasHit; }
  /**
   * @brief Specify if last pulse was hit (true) or not (false)
   * @param lastPulseWasHit New last pulse hit specification
   * @see Scanner::state_lastPulseWasHit
   */
  void setLastPulseWasHit(bool const value);
  inline std::string const& getId() const { return id; }
  inline void setId(std::string const& value) { id = value; }
  inline std::list<int> const& getSupportedPulseFrequencies() const
  {
    return supportedPulseFreqs_Hz;
  }
  inline void setSupportedPulseFrequencies(std::list<int> const& value)
  {
    supportedPulseFreqs_Hz = value;
  }
  inline glm::dvec3 const& getHeadRelativeEmitterPosition() const
  {
    return headRelativeEmitterPosition;
  }
  inline Rotation const& getHeadRelativeEmitterAttitude() const
  {
    return headRelativeEmitterAttitude;
  }
  inline double getBeamDivergence() const { return beamDivergenceX_rad; }

  inline double getPulseLength() const { return pulseLength_s; }
  inline void setPulseLength(double const value)
  {
    if (!std::isfinite(value) || value <= 0 || !std::isfinite(value * 1e9))
      throw std::invalid_argument("Pulse length must be finite and positive");
    pulseLength_s = value;
  }
  inline double getWavelength() const { return wavelength_m; }
  inline void setWavelength(double const value)
  {
    wavelength_m = value;
    atmosphericExtinction = calcAtmosphericAttenuation();
  }
  inline double getPulseAmplitude() const { return pulseAmplitude_W; }
  inline double getOpticalEfficiency() const { return efficiency; }
  inline void setOpticalEfficiency(double const value) { efficiency = value; }
  inline double getReceiverDiameter() const { return receiverDiameter_m; }
  inline void setReceiverDiameter(double const value)
  {
    receiverDiameter_m = value;
    cached_Dr2 = value * value;
  }
  inline double getAtmosphericVisibility() const { return visibility_m; }
  inline void setAtmosphericVisibility(double const value)
  {
    visibility_m = value;
    atmosphericExtinction = calcAtmosphericAttenuation();
  }
  inline int getMaxReturns() const { return maxNOR; }
  inline void setMaxReturns(int const value) { maxNOR = value; }
  inline std::shared_ptr<ScannerHead> getHead() const { return scannerHead; }
  inline void setHead(std::shared_ptr<ScannerHead> value)
  {
    scannerHead = std::move(value);
  }
  inline std::shared_ptr<AbstractBeamDeflector> getOptics() const
  {
    return beamDeflector;
  }
  inline void setOptics(std::shared_ptr<AbstractBeamDeflector> value)
  {
    beamDeflector = std::move(value);
  }
  inline std::shared_ptr<AbstractDetector> getDetector() const
  {
    return detector;
  }
  inline void setDetector(std::shared_ptr<AbstractDetector> value)
  {
    detector = std::move(value);
  }
  /**
   * @brief Set the relative emitter position
   * @see ScanningDevice::headRelativeEmitterPosition
   */
  inline void setHeadRelativeEmitterPosition(
    glm::dvec3 const& headRelativeEmitterPosition)
  {
    this->headRelativeEmitterPosition = headRelativeEmitterPosition;
  }
  /**
   * @brief Set the relative emitter attitude
   * @see ScanningDevice::headRelativeEmitterAttitude
   */
  inline void setHeadRelativeEmitterAttitude(
    Rotation const& headRelativeEmitterAttitude)
  {
    this->headRelativeEmitterAttitude = headRelativeEmitterAttitude;
  }
  /**
   * @brief Obtain the Full Waveform settings of the scanning device
   * @see ScanningDevice::FWF_settings
   */
  inline FWFSettings const& getFWFSettings() { return FWF_settings; }
  /**
   * @brief Set the Full Waveform settings of the scanning device
   * @see ScanningDevice::FWF_settings
   */
  inline void setFWFSettings(std::shared_ptr<FWFSettings> FWF_settings)
  {
    this->FWF_settings = *FWF_settings;
  }
  /**
   * @brief Check whether the scanning device simulates mechanical errors
   *  (true) or not (false).
   *
   * A scanning device is said to simulate mechanical errors if at least
   *  one of its components (e.g., head or deflector) simulates mechanical
   *  errors. This includes the mechanical range error expression tree
   *  handled directly by the scanning device.
   *
   * @return True if the scanning device simulates mechanical errors,
   *  false otherwise.
   *
   * @see ScannerHead::hasMechanicalError
   * @see AbstractBeamDeflector::hasMechanicalError
   * @see SimulatedPulse::mechanicalError
   * @see ScanningDevice::hasMechanicalRangeError
   */
  inline bool hasMechanicalError()
  {
    return scannerHead->hasMechanicalError() ||
           beamDeflector->hasMechanicalError() ||
           hasMechanicalRangeErrorExpression();
  }
  /**
   * @brief Check whether the scanning device models mechanical range errors
   *  with an expression tree (true) or not (false).
   *
   * A scanning device is said to model mechanical range errors with an
   *  expression tree if it has an associated expression tree for range
   *  errors (i.e., non-null pointer).
   *
   * NOTE the expression tree for mechanical range errors is enough to
   *  consider that the scanning device has mechanical errors.
   *
   * @return True if the scanning device models mechanical range errors with
   *  an expression tree, False otherwise.
   *
   * @see ScanningDevice::hasMechanicalError
   * @see ScanningDevice::rangeErrExpr
   */
  inline bool hasMechanicalRangeErrorExpression()
  {
    return rangeErrExpr != nullptr;
  }
  /**
   * @brief Set the energy model for the scanning device.
   * @param energyModel The new energy model for the scanning device.
   */
  inline void setEnergyModel(std::shared_ptr<EnergyModel> energyModel)
  {
    this->energyModel = energyModel;
  }
  /**
   * @brief Get the energy model of the scanning device.
   * @return The energy model of the scanning device.
   */
  inline std::shared_ptr<EnergyModel> getEnergyModel() const
  {
    return energyModel;
  }

  /**
   * @brief Get the minimum received energy threshold of the scanning device.
   * @return The minimum received energy threshold of the scanning device.
   * @see ScanningDevice::receivedEnergyMin_W
   */
  inline double getReceivedEnergyMin() const { return receivedEnergyMin_W; }

  /**
   * @brief Set the minimum received energy threshold for the scanning
   *  device.
   * @param receivedEnergyMin_W The new minimum received energy threshold
   *  for the scanning device.
   */
  inline void setReceivedEnergyMin(double receivedEnergyMin_W)
  {
    this->receivedEnergyMin_W = receivedEnergyMin_W;
  }
  /**
   * @brief Set warmup phase and mark it for application in next active step.
   */
  inline void setOpticsWarmupPhase_s(double opticsWarmupPhase_s)
  {
    cfg_setting_opticsWarmupPhase_s = opticsWarmupPhase_s;
    state_opticsWarmupApplied = false;
  }
};
