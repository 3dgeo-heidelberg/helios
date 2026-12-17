#include <assetloading/MaterialsFileReader.h>
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>
#include <filesystem>
#include <fstream>
#undef WARN
#undef INFO
#include <HeliosException.h>
#include <logger_core.hpp>

#include <FastSAHKDTreeFactory.h>
#include <KDGroveFactory.h>
#include <MultiThreadKDTreeFactory.h>
#include <SimpleKDTreeFactory.h>
#include <WavefrontObjFileLoader.h>
#include <assetloading/XmlAssetsLoader.h>
#include <assetloading/XmlSceneLoader.h>
#include <assetloading/XmlSurveyLoader.h>
#include <assetloading/XmlUtils.h>
#include <noise/NoiseSource.h>
#include <noise/NormalNoiseSource.h>
#include <noise/UniformNoiseSource.h>
#include <platform/GroundVehiclePlatform.h>
#include <platform/HelicopterPlatform.h>
#include <platform/LinearPathPlatform.h>
#include <platform/Platform.h>
#include <scanner/MultiScanner.h>
#include <scanner/SingleScanner.h>
#include <scanner/beamDeflector/ConicBeamDeflector.h>
#include <scanner/beamDeflector/OscillatingMirrorBeamDeflector.h>
#include <scanner/beamDeflector/PolygonMirrorBeamDeflector.h>
#include <scanner/beamDeflector/RisleyBeamDeflector.h>

TEST_CASE("XML attributes retain their types and defaults", "[assetloading]")
{
  tinyxml2::XMLDocument doc;
  REQUIRE(doc.Parse(R"(<asset enabled="true" count="12" scale="1.5"
                             name="scanner" invalid="invalid"/>)") ==
          tinyxml2::XML_SUCCESS);
  auto* element = doc.RootElement();

  REQUIRE(XmlUtils::getAttributeCast<bool>(element, "enabled", false));
  REQUIRE(XmlUtils::getAttributeCast<int>(element, "count", 0) == 12);
  REQUIRE(XmlUtils::getAttributeCast<float>(element, "scale", 0.0f) == 1.5f);
  REQUIRE(XmlUtils::getAttributeCast<double>(element, "scale", 0.0) == 1.5);
  REQUIRE(XmlUtils::getAttributeCast<std::string>(element, "name", "") ==
          "scanner");

  REQUIRE_FALSE(XmlUtils::getAttributeCast<bool>(element, "missing", false));
  REQUIRE(XmlUtils::getAttributeCast<int>(element, "missing", 0) == 0);
  REQUIRE(XmlUtils::getAttributeCast<float>(element, "missing", 2.5f) == 2.5f);
  REQUIRE(XmlUtils::getAttributeCast<double>(element, "missing", 3.5) == 3.5);
  REQUIRE(XmlUtils::getAttributeCast<std::string>(element, "missing", "") ==
          "");
  REQUIRE(XmlUtils::getAttributeCast<std::string>(element, "missing", "z") ==
          "z");

  // Invalid attributes are user errors: they must throw
  REQUIRE_THROWS_AS(XmlUtils::getAttributeCast<bool>(element, "invalid", false),
                    HeliosException);
  REQUIRE_THROWS_AS(XmlUtils::getAttributeCast<int>(element, "invalid", 0),
                    HeliosException);
  REQUIRE_THROWS_AS(XmlUtils::getAttributeCast<float>(element, "invalid", 2.5f),
                    HeliosException);
  REQUIRE_THROWS_WITH(
    XmlUtils::getAttributeCast<double>(element, "invalid", 3.5),
    Catch::Matchers::ContainsSubstring(
      "Invalid value 'invalid' for attribute 'invalid' of <asset> at line 1"));
  REQUIRE_THROWS_AS(XmlUtils::getAttributeCast<int>(element, "scale", 0),
                    HeliosException);
}

TEST_CASE("XML filter parameters retain their variant alternatives",
          "[assetloading]")
{
  tinyxml2::XMLDocument doc;
  REQUIRE(doc.Parse(R"(
    <filter>
      <param type="string" key="filepath" value="model.obj"/>
      <param type="string" key="empty" value=""/>
      <param type="bool" key="enabled" value="true"/>
      <param type="boolean" key="disabled" value="false"/>
      <param type="int" key="count" value="12"/>
      <param type="integer" key="index" value="3"/>
      <param type="double" key="scale" value="1.5"/>
      <param type="vec3" key="offset" value="1;2;3"/>
      <param type="rotation" key="rotation">
        <rot axis="z" angle_deg="90"/>
      </param>
      <param type="string" key="filepath" value="ignored.obj"/>
    </filter>)") == tinyxml2::XML_SUCCESS);
  auto params = XmlUtils::createParamsFromXml(doc.RootElement());

  REQUIRE(params.size() == 9);
  REQUIRE(std::get<std::string>(params.at("filepath")) == "model.obj");
  REQUIRE(std::get<std::string>(params.at("empty")).empty());
  REQUIRE(std::get<bool>(params.at("enabled")));
  REQUIRE_FALSE(std::get<bool>(params.at("disabled")));
  REQUIRE(std::get<int>(params.at("count")) == 12);
  REQUIRE(std::get<int>(params.at("index")) == 3);
  REQUIRE(std::get<double>(params.at("scale")) == 1.5);
  REQUIRE(std::get<glm::dvec3>(params.at("offset")) == glm::dvec3(1, 2, 3));
  REQUIRE(std::get<Rotation>(params.at("rotation")).getQ0() ==
          Catch::Approx(std::sqrt(0.5)));
  REQUIRE(std::visit(stringVisitor{}, params.at("filepath")) == "model.obj");
  REQUIRE(std::visit(stringVisitor{}, params.at("disabled")) == "0");
  REQUIRE(std::visit(stringVisitor{}, params.at("count")) == "12");
  REQUIRE(std::visit(stringVisitor{}, params.at("scale")) == "1.5");

  // Missing boolean options historically default to false via map insertion.
  REQUIRE_FALSE(std::get<bool>(params["recomputeVertexNormals"]));
}

TEST_CASE("Asset Loading Tests")
{
  double const eps = 0.00001;

  SECTION("Beam sampling coverage defaults, inheritance and validation")
  {
    std::string path = "data/scanners_tls.xml";
    std::vector<std::string> assets{ "." };
    XmlAssetsLoader loader(path, assets);
    REQUIRE(loader.createFWFSettingsFromXml(nullptr)->beamSamplingFactor ==
            1.5);
    tinyxml2::XMLDocument document;
    REQUIRE(
      document.Parse("<FWFSettings beamSamplingMethod='cartesian' "
                     "beamSamplingFactor='2.0' beamSampleQuality='8'/>") ==
      tinyxml2::XML_SUCCESS);
    auto node = document.RootElement();
    auto settings = loader.createFWFSettingsFromXml(node);
    REQUIRE(settings->beamSamplingFactor == 2.0);
    REQUIRE(settings->beamSampleQuality == 8);
    REQUIRE(settings->beamSamplingMethod == BeamSamplingMethod::Cartesian);
    REQUIRE(loader.createFWFSettingsFromXml(nullptr)->beamSamplingMethod ==
            BeamSamplingMethod::Polar);
    node->DeleteAttribute("beamSamplingMethod");
    REQUIRE(
      loader.createFWFSettingsFromXml(node, settings)->beamSamplingMethod ==
      BeamSamplingMethod::Cartesian);
    node->SetAttribute("beamSamplingMethod", "invalid");
    REQUIRE_THROWS_AS(loader.createFWFSettingsFromXml(node),
                      std::invalid_argument);
    node->SetAttribute("beamSamplingMethod", "polar");
    REQUIRE(loader.createFWFSettingsFromXml(node)->beamSamplingMethod ==
            BeamSamplingMethod::Polar);
    node->DeleteAttribute("beamSamplingFactor");
    REQUIRE(
      loader.createFWFSettingsFromXml(node, settings)->beamSamplingFactor ==
      2.0);
    node->SetAttribute("beamSamplingFactor", 0.0);
    REQUIRE_THROWS_AS(loader.createFWFSettingsFromXml(node),
                      std::invalid_argument);
  }

  SECTION("Dynamic scenes default to a sequential Simple KD-tree")
  {
    std::filesystem::path const scenePath = "data/test/dynamic_scene.xml";
    tinyxml2::XMLDocument doc;
    REQUIRE(doc.LoadFile(scenePath.string().c_str()) == tinyxml2::XML_SUCCESS);

    tinyxml2::XMLElement* sceneNode =
      doc.FirstChildElement("document")->FirstChildElement("scene");
    REQUIRE(sceneNode != nullptr);

    XmlSceneLoader loader({ std::filesystem::current_path().string() });
    loader.kdtFactoryType = 4;
    loader.kdtNumJobs = 2;
    loader.kdtGeomJobs = 1;
    loader.kdtSAHLossNodes = 32;

    std::shared_ptr<Scene> scene =
      loader.createSceneFromXml(sceneNode, scenePath.string());
    REQUIRE(std::dynamic_pointer_cast<DynScene>(scene) != nullptr);

    std::shared_ptr<KDTreeFactory> factory =
      scene->getKDGroveFactory()->getKdtf();
    REQUIRE(dynamic_cast<SimpleKDTreeFactory*>(factory.get()) != nullptr);
    REQUIRE(dynamic_cast<FastSAHKDTreeFactory*>(factory.get()) == nullptr);
    REQUIRE(dynamic_cast<MultiThreadKDTreeFactory*>(factory.get()) == nullptr);
  }

  SECTION("Test Scanner Loading")
  {
    std::string testScannersPath = "data/test/test_scanners.xml";
    std::vector<std::string> assetsPath = { "assets/" };
    XmlAssetsLoader loader(testScannersPath, assetsPath);

    // Leica ALS50
    std::shared_ptr<Scanner> scanner = std::static_pointer_cast<Scanner>(
      loader.getAssetById("scanner", "leica_als50", nullptr));
    REQUIRE(std::dynamic_pointer_cast<SingleScanner>(scanner));
    REQUIRE_FALSE(std::dynamic_pointer_cast<MultiScanner>(scanner));
    REQUIRE(scanner->getScannerId() == "leica_als50");
    REQUIRE(scanner->getDetector()->cfg_device_accuracy_m == 0.05);
    REQUIRE(scanner->getBeamDivergence() == 0.00033);
    REQUIRE(scanner->name == "Leica ALS50");
    REQUIRE(std::dynamic_pointer_cast<OscillatingMirrorBeamDeflector>(
      scanner->getBeamDeflector()));
    auto pfs = scanner->getSupportedPulseFreqs_Hz();
    REQUIRE(pfs.size() == 1);
    REQUIRE(pfs.front() == 83000);
    REQUIRE(scanner->getPulseFreq_Hz() == 83000);
    REQUIRE(scanner->getPulseLength() == 10e-9);
    REQUIRE(scanner->getDetector()->cfg_device_rangeMin_m == 200);
    REQUIRE(std::fabs(scanner->getBeamDeflector()->cfg_device_scanAngleMax_rad -
                      0.6544985) <= eps);
    REQUIRE(scanner->getBeamDeflector()->cfg_device_scanFreqMin_Hz == 25);
    REQUIRE(scanner->getBeamDeflector()->cfg_device_scanFreqMax_Hz == 70);

    // Leica ALS50-II
    scanner = std::static_pointer_cast<Scanner>(
      loader.getAssetById("scanner", "leica_als50-ii", nullptr));
    REQUIRE(std::dynamic_pointer_cast<SingleScanner>(scanner));
    REQUIRE_FALSE(std::dynamic_pointer_cast<MultiScanner>(scanner));
    REQUIRE(scanner->getScannerId() == "leica_als50-ii");
    REQUIRE(scanner->getDetector()->cfg_device_accuracy_m == 0.05);
    REQUIRE(scanner->getBeamDivergence() == 0.00022);
    REQUIRE(scanner->name == "Leica ALS50-II");
    REQUIRE(std::dynamic_pointer_cast<OscillatingMirrorBeamDeflector>(
      scanner->getBeamDeflector()));
    pfs = scanner->getSupportedPulseFreqs_Hz();
    REQUIRE(pfs.size() == 3);
    std::list<int>::iterator pfsit = pfs.begin();
    REQUIRE(*pfsit++ == 20000);
    REQUIRE(*pfsit++ == 60000);
    REQUIRE(*pfsit++ == 150000);
    REQUIRE(scanner->getPulseFreq_Hz() == 20000);
    REQUIRE(scanner->getPulseLength() == 10e-9);
    REQUIRE(scanner->getDetector()->cfg_device_rangeMin_m == 200);
    REQUIRE(std::fabs(scanner->getBeamDeflector()->cfg_device_scanAngleMax_rad -
                      0.6544985) <= eps);
    REQUIRE(scanner->getBeamDeflector()->cfg_device_scanFreqMin_Hz == 0);
    REQUIRE(scanner->getBeamDeflector()->cfg_device_scanFreqMax_Hz == 90);
    REQUIRE(scanner->getMaxNOR() == 4);

    // Optech 2033
    scanner = std::static_pointer_cast<Scanner>(
      loader.getAssetById("scanner", "optech_2033", nullptr));
    REQUIRE(std::dynamic_pointer_cast<SingleScanner>(scanner));
    REQUIRE_FALSE(std::dynamic_pointer_cast<MultiScanner>(scanner));
    REQUIRE(scanner->getScannerId() == "optech_2033");
    REQUIRE(scanner->getDetector()->cfg_device_accuracy_m == 0.01);
    REQUIRE(scanner->getBeamDivergence() == 0.000424);
    REQUIRE(scanner->name == "Optech ALTM 2033");
    REQUIRE(std::dynamic_pointer_cast<OscillatingMirrorBeamDeflector>(
      scanner->getBeamDeflector()));
    pfs = scanner->getSupportedPulseFreqs_Hz();
    REQUIRE(pfs.size() == 1);
    REQUIRE(pfs.front() == 33000);
    REQUIRE(scanner->getPulseLength() == 8e-9);
    REQUIRE(scanner->getDetector()->cfg_device_rangeMin_m == 1);
    REQUIRE(std::fabs(scanner->getBeamDeflector()->cfg_device_scanAngleMax_rad -
                      0.3490659) <= eps);
    REQUIRE(scanner->getBeamDeflector()->cfg_device_scanFreqMin_Hz == 0);
    REQUIRE(scanner->getBeamDeflector()->cfg_device_scanFreqMax_Hz == 30);
    REQUIRE(std::dynamic_pointer_cast<OscillatingMirrorBeamDeflector>(
              scanner->getBeamDeflector())
              ->cfg_device_scanProduct == 590);
    REQUIRE(scanner->getWavelength() == 1047e-9);
    glm::dvec3 epdiff =
      scanner->getHeadRelativeEmitterPosition() - glm::dvec3(0, 0.085, 0.06);
    REQUIRE(std::fabs(epdiff[0]) <= eps);
    REQUIRE(std::fabs(epdiff[1]) <= eps);
    REQUIRE(std::fabs(epdiff[2]) <= eps);
    Rotation eatt = scanner->getHeadRelativeEmitterAttitude();
    REQUIRE(eatt.getQ0() == 1);
    REQUIRE(eatt.getQ1() == 0);
    REQUIRE(eatt.getQ2() == 0);
    REQUIRE(eatt.getQ3() == 0);
    glm::dvec3 eraxis = scanner->getScannerHead()->cfg_device_rotateAxis;
    REQUIRE(eraxis[0] == 0);
    REQUIRE(eraxis[1] == 0);
    REQUIRE(eraxis[2] == 1);

    // Riegl LMS-Q560
    scanner = std::static_pointer_cast<Scanner>(
      loader.getAssetById("scanner", "riegl_lms-q560"));
    REQUIRE(std::dynamic_pointer_cast<SingleScanner>(scanner));
    REQUIRE_FALSE(std::dynamic_pointer_cast<MultiScanner>(scanner));
    REQUIRE(scanner->getScannerId() == "riegl_lms-q560");
    REQUIRE(scanner->getDetector()->cfg_device_accuracy_m == 0.02);
    REQUIRE(scanner->getBeamDivergence() == 0.0005);
    REQUIRE(scanner->name == "RIEGL LMS-Q560");
    REQUIRE(std::dynamic_pointer_cast<PolygonMirrorBeamDeflector>(
      scanner->getBeamDeflector()));
    pfs = scanner->getSupportedPulseFreqs_Hz();
    REQUIRE(pfs.size() == 5);
    pfsit = pfs.begin();
    REQUIRE(*pfsit++ == 50000);
    REQUIRE(*pfsit++ == 100000);
    REQUIRE(*pfsit++ == 180000);
    REQUIRE(*pfsit++ == 200000);
    REQUIRE(*pfsit++ == 240000);
    REQUIRE(scanner->getPulseLength() == 4e-9);
    REQUIRE(std::fabs(scanner->getBeamDeflector()->cfg_device_scanAngleMax_rad -
                      0.7853982) <= eps);
    REQUIRE(std::fabs(std::dynamic_pointer_cast<PolygonMirrorBeamDeflector>(
                        scanner->getBeamDeflector())
                        ->getScanAngleEffectiveMax_rad() -
                      0.3926991) <= eps);
    REQUIRE(scanner->getBeamDeflector()->cfg_device_scanFreqMin_Hz == 10);
    REQUIRE(scanner->getBeamDeflector()->cfg_device_scanFreqMax_Hz == 160);

    // RIEGL VQ-880-G
    scanner = std::static_pointer_cast<Scanner>(
      loader.getAssetById("scanner", "riegl_vq-880g", nullptr));
    REQUIRE(std::dynamic_pointer_cast<SingleScanner>(scanner));
    REQUIRE_FALSE(std::dynamic_pointer_cast<MultiScanner>(scanner));
    REQUIRE(scanner->getScannerId() == "riegl_vq-880g");
    REQUIRE(scanner->getDetector()->cfg_device_accuracy_m == 0.025);
    REQUIRE(scanner->getBeamDivergence() == 0.0003);
    REQUIRE(scanner->name == "RIEGL VQ-880-G");
    REQUIRE(std::dynamic_pointer_cast<ConicBeamDeflector>(
      scanner->getBeamDeflector()));
    pfs = scanner->getSupportedPulseFreqs_Hz();
    REQUIRE(pfs.size() == 4);
    pfsit = pfs.begin();
    REQUIRE(*pfsit++ == 150000);
    REQUIRE(*pfsit++ == 300000);
    REQUIRE(*pfsit++ == 600000);
    REQUIRE(*pfsit++ == 900000);
    REQUIRE(scanner->getPulseLength() == 2e-9);
    REQUIRE(std::fabs(scanner->getBeamDeflector()->cfg_device_scanAngleMax_rad -
                      0.3490659) <= eps);
    REQUIRE(scanner->getBeamDeflector()->cfg_device_scanFreqMin_Hz == 28);
    REQUIRE(scanner->getBeamDeflector()->cfg_device_scanFreqMax_Hz == 200);
    REQUIRE(std::fabs(scanner->getWavelength() - 1064e-9) <= eps);
    epdiff =
      scanner->getHeadRelativeEmitterPosition() - glm::dvec3(0, 0.085, 0.06);
    REQUIRE(std::fabs(epdiff[0]) <= eps);
    REQUIRE(std::fabs(epdiff[1]) <= eps);
    REQUIRE(std::fabs(epdiff[2]) <= eps);
    eatt = scanner->getHeadRelativeEmitterAttitude();
    REQUIRE(eatt.getQ0() == 1);
    REQUIRE(eatt.getQ1() == 0);
    REQUIRE(eatt.getQ2() == 0);
    REQUIRE(eatt.getQ3() == 0);
    eraxis = scanner->getScannerHead()->cfg_device_rotateAxis;
    REQUIRE(eraxis[0] == 0);
    REQUIRE(eraxis[1] == 0);
    REQUIRE(eraxis[2] == 1);

    // Livox Mid-70
    scanner = std::static_pointer_cast<Scanner>(
      loader.getAssetById("scanner", "livox_mid-70", nullptr));
    REQUIRE(std::dynamic_pointer_cast<SingleScanner>(scanner));
    REQUIRE_FALSE(std::dynamic_pointer_cast<MultiScanner>(scanner));
    REQUIRE(scanner->getScannerId() == "livox_mid-70");
    REQUIRE(scanner->getDetector()->cfg_device_accuracy_m == 0.02);
    REQUIRE(scanner->getBeamDivergence() == 0.004887);
    REQUIRE(scanner->name == "Livox Mid-70");
    REQUIRE(std::dynamic_pointer_cast<RisleyBeamDeflector>(
      scanner->getBeamDeflector()));
    pfs = scanner->getSupportedPulseFreqs_Hz();
    REQUIRE(pfs.size() == 1);
    REQUIRE(pfs.front() == 100000);
    REQUIRE(scanner->getPulseLength() == 4e-9);
    REQUIRE(scanner->getDetector()->cfg_device_rangeMin_m == 2);
    REQUIRE(std::fabs(std::dynamic_pointer_cast<RisleyBeamDeflector>(
                        scanner->getBeamDeflector())
                        ->prisms[0]
                        .rotation_speed_rad +
                      488.4129379) // Hz / (2 pi)
            <= eps);
    REQUIRE(std::fabs(std::dynamic_pointer_cast<RisleyBeamDeflector>(
                        scanner->getBeamDeflector())
                        ->prisms[1]
                        .rotation_speed_rad -
                      763.8258938) // Hz / (2 pi)
            <= eps);
    REQUIRE(std::fabs(scanner->getWavelength() - 905e-9) <= eps);
    REQUIRE(scanner->getMaxNOR() == 1);
    REQUIRE(scanner->getFWFSettings().beamSampleQuality == 3);
    epdiff = scanner->getHeadRelativeEmitterPosition();
    REQUIRE(std::fabs(epdiff[0]) <= eps);
    REQUIRE(std::fabs(epdiff[1]) <= eps);
    REQUIRE(std::fabs(epdiff[2]) <= eps);
    eatt = scanner->getHeadRelativeEmitterAttitude();
    REQUIRE(std::fabs(eatt.getQ0() - 0.5) <= eps);
    REQUIRE(std::fabs(eatt.getQ1() + 0.5) <= eps);
    REQUIRE(std::fabs(eatt.getQ2() + 0.5) <= eps);
    REQUIRE(std::fabs(eatt.getQ3() + 0.5) <= eps);
    eraxis = scanner->getScannerHead()->cfg_device_rotateAxis;
    REQUIRE(eraxis[0] == 1);
    REQUIRE(eraxis[1] == 0);
    REQUIRE(eraxis[2] == 0);

    // Load and validate DJI Zenmuse L2
    scanner = std::static_pointer_cast<Scanner>(
      loader.getAssetById("scanner", "dji-zenmuse-l2", nullptr));
    REQUIRE(std::dynamic_pointer_cast<SingleScanner>(scanner) == nullptr);
    REQUIRE(std::dynamic_pointer_cast<MultiScanner>(scanner) != nullptr);
    REQUIRE(scanner->getScannerId() == "dji-zenmuse-l2");
    REQUIRE(scanner->getDetector()->cfg_device_accuracy_m == 0.02);
    REQUIRE(scanner->getBeamDivergence() == 0.0027);
    REQUIRE(scanner->name == "DJI Zenmuse L2");
    REQUIRE(std::dynamic_pointer_cast<RisleyBeamDeflector>(
              scanner->getBeamDeflector()) != nullptr);
    pfs = scanner->getSupportedPulseFreqs_Hz();
    REQUIRE(pfs.size() == 1);
    REQUIRE(pfs.front() == 240000);
    REQUIRE(scanner->getPulseLength() == 4e-9);
    REQUIRE(scanner->getDetector()->cfg_device_rangeMin_m == 2);
    REQUIRE(std::fabs(std::dynamic_pointer_cast<RisleyBeamDeflector>(
                        scanner->getBeamDeflector())
                        ->prisms[0]
                        .rotation_speed_rad -
                      66.15126) // Hz / (2 pi)
            <= eps);
    REQUIRE(std::fabs(std::dynamic_pointer_cast<RisleyBeamDeflector>(
                        scanner->getBeamDeflector())
                        ->prisms[1]
                        .rotation_speed_rad +
                      324.55542) // Hz / (2 pi)
            <= eps);
    REQUIRE(std::fabs(std::dynamic_pointer_cast<RisleyBeamDeflector>(
                        scanner->getBeamDeflector())
                        ->prisms[2]
                        .rotation_speed_rad -
                      66.15145) // Hz / (2 pi)
            <= eps);
    REQUIRE(std::fabs(scanner->getWavelength() - 905e-9) <= eps);
    REQUIRE(scanner->getFWFSettings().beamSampleQuality == 3);
    epdiff = scanner->getHeadRelativeEmitterPosition();
    REQUIRE(std::fabs(epdiff[0]) <= eps);
    REQUIRE(std::fabs(epdiff[1]) <= eps);
    REQUIRE(std::fabs(epdiff[2]) <= eps);
    eatt = scanner->getHeadRelativeEmitterAttitude();
    REQUIRE(std::fabs(eatt.getQ0() - 0.707107) <= eps);
    REQUIRE(std::fabs(eatt.getQ1()) <= eps);
    REQUIRE(std::fabs(eatt.getQ2()) <= eps);
    REQUIRE(std::fabs(eatt.getQ3() - 0.707107) <= eps);
    eraxis = scanner->getScannerHead()->cfg_device_rotateAxis;
    REQUIRE(eraxis[0] == 1);
    REQUIRE(eraxis[1] == 0);
    REQUIRE(eraxis[2] == 0);

    // Livox Mid-100 (MultiScanner)
    scanner = std::static_pointer_cast<Scanner>(
      loader.getAssetById("scanner", "livox-mid-100", nullptr));
    REQUIRE_FALSE(std::dynamic_pointer_cast<SingleScanner>(scanner));
    REQUIRE(std::dynamic_pointer_cast<MultiScanner>(scanner));
    REQUIRE(scanner->getScannerId() == "livox-mid-100");
    REQUIRE(scanner->getDetector(0)->cfg_device_accuracy_m == 0.02);
    REQUIRE(scanner->getDetector(1)->cfg_device_accuracy_m == 0.03);
    REQUIRE(scanner->getDetector(2)->cfg_device_accuracy_m == 0.02);
    REQUIRE(scanner->getBeamDivergence(0) == 0.0027);
    REQUIRE(scanner->getBeamDivergence(1) == 0.0027);
    REQUIRE(scanner->getBeamDivergence(2) == 0.0027);
    REQUIRE(std::dynamic_pointer_cast<RisleyBeamDeflector>(
      scanner->getBeamDeflector(0)));
    REQUIRE(std::dynamic_pointer_cast<RisleyBeamDeflector>(
      scanner->getBeamDeflector(1)));
    REQUIRE_FALSE(std::dynamic_pointer_cast<RisleyBeamDeflector>(
      scanner->getBeamDeflector(2)));
    REQUIRE(std::dynamic_pointer_cast<ConicBeamDeflector>(
      scanner->getBeamDeflector(2)));
    pfs = scanner->getSupportedPulseFreqs_Hz();
    REQUIRE(pfs.size() == 1);
    REQUIRE(pfs.front() == 50000);
    REQUIRE(scanner->getPulseLength(0) == 4e-9);
    REQUIRE(scanner->getPulseLength(1) == 4e-9);
    REQUIRE(scanner->getPulseLength(2) == 4e-9);
    REQUIRE(scanner->getDetector(0)->cfg_device_rangeMin_m == 2);
    REQUIRE(scanner->getDetector(1)->cfg_device_rangeMin_m == 2);
    REQUIRE(scanner->getDetector(2)->cfg_device_rangeMin_m == 2);
    REQUIRE(std::fabs(std::dynamic_pointer_cast<RisleyBeamDeflector>(
                        scanner->getBeamDeflector(0))
                        ->prisms[0]
                        .rotation_speed_rad +
                      488.4129379) // Hz / (2 pi)
            <= eps);
    REQUIRE(std::fabs(std::dynamic_pointer_cast<RisleyBeamDeflector>(
                        scanner->getBeamDeflector(1))
                        ->prisms[0]
                        .rotation_speed_rad +
                      488.4129379) // Hz / (2 pi)
            <= eps);
    REQUIRE(std::fabs(std::dynamic_pointer_cast<RisleyBeamDeflector>(
                        scanner->getBeamDeflector(0))
                        ->prisms[1]
                        .rotation_speed_rad -
                      763.8258938) <= eps);
    REQUIRE(std::fabs(std::dynamic_pointer_cast<RisleyBeamDeflector>(
                        scanner->getBeamDeflector(1))
                        ->prisms[1]
                        .rotation_speed_rad -
                      763.8258938) <= eps);
    REQUIRE(std::fabs(scanner->getWavelength(0) - 905e-9) <= eps);
    REQUIRE(std::fabs(scanner->getWavelength(1) - 905e-9) <= eps);
    REQUIRE(std::fabs(scanner->getWavelength(2) - 905e-9) <= eps);
    REQUIRE(scanner->getFWFSettings(0).beamSampleQuality == 2);
    REQUIRE(scanner->getFWFSettings(1).beamSampleQuality == 3);
    REQUIRE(scanner->getFWFSettings(2).beamSampleQuality == 4);
    epdiff = scanner->getHeadRelativeEmitterPosition(0) - glm::dvec3(0, 0, 0.1);
    REQUIRE(std::fabs(epdiff[0]) <= eps);
    REQUIRE(std::fabs(epdiff[1]) <= eps);
    REQUIRE(std::fabs(epdiff[2]) <= eps);
    epdiff =
      scanner->getHeadRelativeEmitterPosition(1) - glm::dvec3(0, 0, -0.1);
    REQUIRE(std::fabs(epdiff[0]) <= eps);
    REQUIRE(std::fabs(epdiff[1]) <= eps);
    REQUIRE(std::fabs(epdiff[2]) <= eps);
    epdiff = scanner->getHeadRelativeEmitterPosition(2);
    REQUIRE(std::fabs(epdiff[0]) <= eps);
    REQUIRE(std::fabs(epdiff[1]) <= eps);
    REQUIRE(std::fabs(epdiff[2]) <= eps);
    eatt = scanner->getHeadRelativeEmitterAttitude(0);
    REQUIRE(std::fabs(eatt.getQ0() - 0.965926) <= eps);
    REQUIRE(std::fabs(eatt.getQ1()) <= eps);
    REQUIRE(std::fabs(eatt.getQ2()) <= eps);
    REQUIRE(std::fabs(eatt.getQ3() - 0.258819) <= eps);
    eatt = scanner->getHeadRelativeEmitterAttitude(1);
    REQUIRE(std::fabs(eatt.getQ0() - 1) <= eps);
    REQUIRE(std::fabs(eatt.getQ1()) <= eps);
    REQUIRE(std::fabs(eatt.getQ2()) <= eps);
    REQUIRE(std::fabs(eatt.getQ3()) <= eps);
    eatt = scanner->getHeadRelativeEmitterAttitude(2);
    REQUIRE(std::fabs(eatt.getQ0() - 0.965926) <= eps);
    REQUIRE(std::fabs(eatt.getQ1()) <= eps);
    REQUIRE(std::fabs(eatt.getQ2()) <= eps);
    REQUIRE(std::fabs(eatt.getQ3() + 0.258819) <= eps);
    eraxis = scanner->getScannerHead(0)->cfg_device_rotateAxis;
    REQUIRE(eraxis[0] == 1);
    REQUIRE(eraxis[1] == 0);
    REQUIRE(eraxis[2] == 0);
    eraxis = scanner->getScannerHead(1)->cfg_device_rotateAxis;
    REQUIRE(eraxis[0] == 0);
    REQUIRE(eraxis[1] == 1);
    REQUIRE(eraxis[2] == 0);
    eraxis = scanner->getScannerHead(2)->cfg_device_rotateAxis;
    REQUIRE(eraxis[0] == 0);
    REQUIRE(eraxis[1] == 1);
    REQUIRE(eraxis[2] == 0);

    // Unexistent scanner
    REQUIRE_THROWS_AS(
      loader.getAssetById("scanner", "_unexistent_scanner_", nullptr),
      HeliosException);
  }

  SECTION("Test Platform Loading")
  {
    std::string testPlatformsPath = "data/test/test_platforms.xml";
    std::vector<std::string> assetsPath = { "assets/" };
    XmlAssetsLoader loader(testPlatformsPath, assetsPath);

    // Quadrocopter UAV
    std::shared_ptr<Platform> platf = std::dynamic_pointer_cast<Platform>(
      loader.getAssetById("platform", "quadcopter", nullptr));
    std::shared_ptr<HelicopterPlatform> hplatf =
      std::dynamic_pointer_cast<HelicopterPlatform>(platf);
    REQUIRE(hplatf);
    REQUIRE(platf->name == "Quadrocopter UAV");
    REQUIRE(hplatf->mCfg_drag == 0.0099);
    REQUIRE(hplatf->ef_xy_max == 0.099);
    REQUIRE(hplatf->cfg_speedup_magnitude == 1.99);
    REQUIRE(hplatf->cfg_slowdown_magnitude == 1.99);
    REQUIRE(hplatf->cfg_slowdown_dist_xy == 4.99);
    REQUIRE(std::fabs(hplatf->cfg_pitch_base + 0.0959931) <= eps);
    REQUIRE(std::fabs(hplatf->cfg_roll_speed - 0.5087635) <= eps);
    REQUIRE(std::fabs(hplatf->cfg_pitch_speed - 1.5086626) <= eps);
    REQUIRE(std::fabs(hplatf->cfg_yaw_speed - 1.4999360) <= eps);
    REQUIRE(std::fabs(hplatf->cfg_max_roll_offset - 0.4433136) <= eps);
    REQUIRE(std::fabs(hplatf->cfg_max_pitch_offset - 0.6038839) <= eps);
    glm::dvec3 mpdiff =
      platf->cfg_device_relativeMountPosition - glm::dvec3(0, 0, 0.21);
    REQUIRE(std::fabs(mpdiff[0]) <= eps);
    REQUIRE(std::fabs(mpdiff[1]) <= eps);
    REQUIRE(std::fabs(mpdiff[2]) <= eps);
    Rotation matt = platf->cfg_device_relativeMountAttitude;
    REQUIRE(std::fabs(matt.getQ0() - 0) <= eps);
    REQUIRE(std::fabs(matt.getQ1() - 0) <= eps);
    REQUIRE(std::fabs(matt.getQ2() + 1) <= eps);
    REQUIRE(std::fabs(matt.getQ3() - 0) <= eps);

    // Cirrus SR-22
    platf = std::dynamic_pointer_cast<Platform>(
      loader.getAssetById("platform", "sr22", nullptr));
    REQUIRE(platf->name == "Cirrus SR-22");
    mpdiff = platf->cfg_device_relativeMountPosition - glm::dvec3(0, 0, 0.7);
    REQUIRE(std::fabs(mpdiff[0]) <= eps);
    REQUIRE(std::fabs(mpdiff[1]) <= eps);
    REQUIRE(std::fabs(mpdiff[2]) <= eps);
    matt = platf->cfg_device_relativeMountAttitude;
    REQUIRE(std::fabs(matt.getQ0() - 0.5) <= eps);
    REQUIRE(std::fabs(matt.getQ1() - 0.5) <= eps);
    REQUIRE(std::fabs(matt.getQ2() - 0.5) <= eps);
    REQUIRE(std::fabs(matt.getQ3() + 0.5) <= eps);
    REQUIRE(platf->positionXNoiseSource->getClipMin() == 0.0);
    REQUIRE(platf->positionXNoiseSource->getClipMax() == 0.0);
    REQUIRE_FALSE(platf->positionXNoiseSource->isClipEnabled());
    REQUIRE(platf->positionXNoiseSource->getFixedLifespan() == 5);
    std::shared_ptr<NormalNoiseSource<double>> nns =
      std::dynamic_pointer_cast<NormalNoiseSource<double>>(
        platf->positionXNoiseSource);
    REQUIRE(nns);
    REQUIRE_FALSE(std::dynamic_pointer_cast<UniformNoiseSource<double>>(
      platf->positionXNoiseSource));
    REQUIRE(nns->getMean() == 0.01);
    REQUIRE(nns->getStdev() == 0.021);
    REQUIRE(platf->positionYNoiseSource->getClipMin() == -0.01);
    REQUIRE(platf->positionYNoiseSource->getClipMax() == 0.0);
    REQUIRE_FALSE(platf->positionYNoiseSource->isClipEnabled());
    REQUIRE(platf->positionYNoiseSource->getFixedLifespan() == 7);
    nns = std::dynamic_pointer_cast<NormalNoiseSource<double>>(
      platf->positionYNoiseSource);
    REQUIRE(nns);
    REQUIRE_FALSE(std::dynamic_pointer_cast<UniformNoiseSource<double>>(
      platf->positionYNoiseSource));
    REQUIRE(nns->getMean() == -0.01);
    REQUIRE(nns->getStdev() == 0.019);
    REQUIRE(platf->positionZNoiseSource->getClipMin() == -0.03);
    REQUIRE(platf->positionZNoiseSource->getClipMax() == 0.03);
    REQUIRE(platf->positionZNoiseSource->isClipEnabled());
    REQUIRE(platf->positionZNoiseSource->getFixedLifespan() == 1);
    nns = std::dynamic_pointer_cast<NormalNoiseSource<double>>(
      platf->positionZNoiseSource);
    REQUIRE(nns);
    REQUIRE_FALSE(std::dynamic_pointer_cast<UniformNoiseSource<double>>(
      platf->positionZNoiseSource));
    REQUIRE(nns->getMean() == 0.0);
    REQUIRE(nns->getStdev() == 0.02);
    REQUIRE(platf->attitudeXNoiseSource->getClipMin() == 0.0);
    REQUIRE(platf->attitudeXNoiseSource->getClipMax() == 0.0);
    REQUIRE_FALSE(platf->attitudeXNoiseSource->isClipEnabled());
    REQUIRE(platf->attitudeXNoiseSource->getFixedLifespan() == 1);
    nns = std::dynamic_pointer_cast<NormalNoiseSource<double>>(
      platf->attitudeXNoiseSource);
    REQUIRE(nns);
    REQUIRE_FALSE(std::dynamic_pointer_cast<UniformNoiseSource<double>>(
      platf->attitudeXNoiseSource));
    REQUIRE(nns->getMean() == 0.0);
    REQUIRE(nns->getStdev() == 0.001);
    REQUIRE(platf->attitudeYNoiseSource->getClipMin() == 0.0);
    REQUIRE(platf->attitudeYNoiseSource->getClipMax() == 0.0);
    REQUIRE_FALSE(platf->attitudeYNoiseSource->isClipEnabled());
    REQUIRE(platf->attitudeYNoiseSource->getFixedLifespan() == 3);
    nns = std::dynamic_pointer_cast<NormalNoiseSource<double>>(
      platf->attitudeYNoiseSource);
    REQUIRE(nns);
    REQUIRE_FALSE(std::dynamic_pointer_cast<UniformNoiseSource<double>>(
      platf->attitudeYNoiseSource));
    REQUIRE(nns->getMean() == 0.0);
    REQUIRE(nns->getStdev() == 0.001);
    REQUIRE(platf->attitudeZNoiseSource->getClipMin() == 0.0);
    REQUIRE(platf->attitudeZNoiseSource->getClipMax() == 0.0);
    REQUIRE_FALSE(platf->attitudeZNoiseSource->isClipEnabled());
    REQUIRE(platf->attitudeZNoiseSource->getFixedLifespan() == 11);
    nns = std::dynamic_pointer_cast<NormalNoiseSource<double>>(
      platf->attitudeZNoiseSource);
    REQUIRE(nns);
    REQUIRE_FALSE(std::dynamic_pointer_cast<UniformNoiseSource<double>>(
      platf->attitudeZNoiseSource));
    REQUIRE(nns->getMean() == 0.0);
    REQUIRE(nns->getStdev() == 0.001);

    // Tractor
    platf = std::dynamic_pointer_cast<Platform>(
      loader.getAssetById("platform", "tractor"));
    REQUIRE(platf->name == "Tractor");
    mpdiff = platf->cfg_device_relativeMountPosition - glm::dvec3(0, 1, 4);
    REQUIRE(std::fabs(mpdiff[0]) <= eps);
    REQUIRE(std::fabs(mpdiff[1]) <= eps);
    REQUIRE(std::fabs(mpdiff[2]) <= eps);
    matt = platf->cfg_device_relativeMountAttitude;
    REQUIRE(std::fabs(matt.getQ0() - 0.6830127) <= eps);
    REQUIRE(std::fabs(matt.getQ1() + 0.1830127) <= eps);
    REQUIRE(std::fabs(matt.getQ2() - 0.1830127) <= eps);
    REQUIRE(std::fabs(matt.getQ3() + 0.6830127) <= eps);
    std::shared_ptr<GroundVehiclePlatform> gplatf =
      std::dynamic_pointer_cast<GroundVehiclePlatform>(platf);
    REQUIRE(gplatf);
    REQUIRE(gplatf->mCfg_drag == 0.00499);

    // Tripod
    platf = std::dynamic_pointer_cast<Platform>(
      loader.getAssetById("platform", "tripod", nullptr));
    REQUIRE(platf->name == "TLS Tripod");
    mpdiff = platf->cfg_device_relativeMountPosition - glm::dvec3(0, 0, 1.5);
    REQUIRE(std::fabs(mpdiff[0]) <= eps);
    REQUIRE(std::fabs(mpdiff[1]) <= eps);
    REQUIRE(std::fabs(mpdiff[2]) <= eps);
  }

  SECTION("Test reading material from a .mtl file with spaces in the filename")
  {
    namespace fs = std::filesystem;

    const fs::path tempDir =
      fs::temp_directory_path() / "helios_wavefront_obj_space_mtl_test";
    fs::create_directories(tempDir);

    const fs::path mtlPath = tempDir / "my material file.mtl";
    const fs::path objPath = tempDir / "test_file.obj";
    {
      std::ofstream mtlOut(mtlPath);
      REQUIRE(mtlOut.is_open());

      mtlOut << "newmtl SpaceMat\n"
                "Ka 0.10 0.20 0.30\n"
                "Kd 0.40 0.50 0.60\n"
                "Ks 0.70 0.80 0.90\n";
    }

    {
      std::ofstream objOut(objPath);
      REQUIRE(objOut.is_open());

      objOut << "mtllib my material file.mtl\n"
                "usemtl SpaceMat\n"
                "v 0 0 0\n"
                "v 1 0 0\n"
                "v 0 1 0\n"
                "f 1 2 3\n";
    }
    WavefrontObjFileLoader loader;
    std::vector<std::string> assetsDir = { tempDir.string() };
    loader.setAssetsDir(assetsDir);

    std::map<std::string, ObjectT> params;
    params["filepath"] = objPath.filename().string();
    params["up"] = std::string("z");
    params["recomputeVertexNormals"] = false;
    loader.params = params;

    ScenePart* scenePart = loader.run();
    REQUIRE(scenePart != nullptr);
    REQUIRE(scenePart->mPrimitives.size() == 1);

    auto* tri = dynamic_cast<Triangle*>(scenePart->mPrimitives[0]);
    REQUIRE(tri != nullptr);
    REQUIRE(tri->material != nullptr);
    REQUIRE(tri->material->matFilePath == mtlPath.string());
    REQUIRE(tri->material->name == "SpaceMat");
    REQUIRE(tri->material->ks == Catch::Approx(0.7 / 1.1));
    REQUIRE_FALSE(tri->material->isDirectionIndependent);

    fs::remove_all(tempDir);
  }
}

TEST_CASE("MTL scattering resolves explicit weights before Wavefront colours",
          "[assetloading][material]")
{
  auto path = std::filesystem::temp_directory_path() /
              "helios_explicit_material_test.mtl";
  struct Cleanup
  {
    std::filesystem::path path;
    ~Cleanup() { std::filesystem::remove(path); }
  } cleanup{ path };
  {
    std::ofstream out(path);
    out << "newmtl first\nhelios_ks 0.25\nNs 4\nKd 0 0 0\nKs 0 0 0\n"
           "newmtl second\nhelios_is_direction_independent "
           "TRUE\nhelios_ks 0\n"
           "newmtl last\nKd 1 1 1\nKs 1 1 1\n";
  }
  auto mats = MaterialsFileReader::loadMaterials(path.string());
  REQUIRE(mats.at("first")->ks == 0.25);
  REQUIRE(mats.at("first")->specularExponent == 4);
  REQUIRE_FALSE(mats.at("first")->isDirectionIndependent);
  REQUIRE(mats.at("second")->isDirectionIndependent);
  REQUIRE(mats.at("second")->ks == 0);
  REQUIRE(mats.size() == 3);
  REQUIRE(mats.at("last")->ks == 0.5);

  for (auto const& [properties, expected] :
       std::vector<std::pair<std::string, double>>{
         { "", 0 },
         { "Kd 0.1 0.8 0.5", 0 },
         { "Ks 0.3 0.8 0.7", 0.3 },
         { "Ks 0.2 1 1\nKd 0.6 0 0", 0.25 },
         { "Kd 0.8\nKs 0.2", 0.2 },
         { "Kd 0 1 1\nKs 0 1 1", 0 },
         { "Kd 0\nKs 0.1", 1 },
         { "Ks 0.9\nKs 0.3", 0.3 },
         { "Ks 0.9\nhelios_is_direction_independent true", 0 },
         { "Ks xyz 0 0 0\nhelios_kd 0.8", 0.2 },
         { "helios_kd 0\nKs 0", 1 },
         { "helios_ks 0\nKs 1", 0 },
         { "helios_kd 1\nhelios_ks 0", 0 },
         { "helios_kd 0.999999\nhelios_ks 0", 0 },
         { "helios_kd 0.25\nhelios_ks 0.750001", 0.750001 },
         { "helios_ks 1\nhelios_ks 0.4\nhelios_kd 0.6000009", 0.4 },
         { "  Kd\t0.2 0 0 # diffuse\n  Ks 0.6 # specular", 0.75 },
         { "Ks", 0 },
         { "Ks 1 0", 0 },
         { "Ks -0.5", 0 },
         { "Ks 1.1", 0 },
         { "Ks nan", 0 },
         { "Ks inf", 0 },
         { "Ks spectral file.rfl", 0 },
         { "Ks 1\nKd xyz 1 1 1", 0 },
         { "Ks 1\nKd invalid", 0 },
       }) {
    CAPTURE(properties);
    {
      std::ofstream out(path);
      out << "newmtl sample\n" << properties;
    }
    auto const loaded = MaterialsFileReader::loadMaterials(path.string());
    REQUIRE(loaded.at("sample")->ks == Catch::Approx(expected));
  }
  for (auto line : { "helios_reflectance 50",
                     "helios_reflectance -0.1",
                     "helios_reflectance inf" }) {
    {
      std::ofstream out(path);
      out << "newmtl invalid\n" << line << "\n";
    }
    REQUIRE_THROWS(MaterialsFileReader::loadMaterials(path.string()));
  }
  for (auto line : { "helios_ks -1",
                     "helios_ks 1.1",
                     "helios_ks nan",
                     "helios_ks inf",
                     "helios_kd",
                     "helios_kd inf",
                     "helios_kd nan",
                     "helios_kd -0.1",
                     "helios_kd 1.1",
                     "helios_kd 0.5\nhelios_ks 0.500002",
                     "helios_kd 0.5\nhelios_ks 0.499998",
                     "helios_is_direction_independent true\nhelios_kd 2" }) {
    CAPTURE(line);
    {
      std::ofstream out(path);
      out << "newmtl invalid\n" << line << "\nnewmtl next\n";
    }
    REQUIRE_THROWS(MaterialsFileReader::loadMaterials(path.string()));
  }
  {
    std::ofstream out(path);
    out << "newmtl invalid\nhelios_is_direction_independent maybe\n";
  }
  REQUIRE_THROWS(MaterialsFileReader::loadMaterials(path.string()));
}

TEST_CASE("Obsolete material randomization is rejected",
          "[assetloading][material]")
{
  WavefrontObjFileLoader loader;
  loader.params[GENERATE("randomMaterials", "randomRange")] = 1;
  REQUIRE_THROWS(loader.parseMaterials());
}
