#include "GeoTiffFileLoader.h"
#include <FileUtils.h>
#include <Triangle.h>
#include <Vertex.h>
#include <cmath>
#include <fstream>
#include <logger_core.hpp>
#include <ogrsf_frmts.h>
#include <sstream>
#include <variant>
// ***  R U N  *** //
// *************** //
ScenePart*
GeoTiffFileLoader::run()
{
  auto filePaths = FileUtils::handleFilePath(params, assetsDir);
  if (filePaths.empty()) {
    throw HeliosException(
      "GeoTiffFileLoader could not resolve any file path from params.");
  }
  const std::string& filePathString = filePaths.front();

  std::stringstream ss;
  ss << "Reading 3D model from GeoTiff file '" << filePathString << "'...";
  LOG_INFO(ss.str());
  ss.str("");

  std::fstream file;
  GDALDataset* tiff = nullptr;

  try {
    // Extract data from tiff file
    tiff =
      static_cast<GDALDataset*>(GDALOpen(filePathString.c_str(), GA_ReadOnly));
    if (!tiff) {
      ss << "GDALOpen failed for file: " << filePathString << "\n";
      throw HeliosException(ss.str());
    }

    // Obtain coordinate reference system, layer, raster and envelope
    obtainCRS(tiff);
    obtainLayer(tiff);
    obtainRaster(tiff);
    obtainEnvelope(tiff);

    // Fill vertices and build triangles
    fillVertices();
    buildTriangles();
    loadMaterial();

    // Finish primsOut
    primsOut->mEnv = env;
    primsOut->smoothVertexNormals();

    // Release vertices
    releaseVertices();

    // Fail early with a clear message instead of producing an empty part
    if (primsOut->mPrimitives.empty()) {
      int hasNoData = 0;
      double const nodata = raster->GetNoDataValue(&hasNoData);
      std::stringstream emptySs;
      emptySs << "GeoTIFF produced no geometry (raster size " << rasterWidth
              << " x " << rasterHeight << "). A triangle needs three valid "
              << "neighbouring pixels; pixels are invalid if they are NaN";
      if (hasNoData)
        emptySs << " or equal to the nodata value (" << nodata << ")";
      emptySs << ".";
      throw HeliosException(emptySs.str());
    }
  } catch (std::exception& e) {
    if (tiff != nullptr)
      GDALClose(tiff);
    ss.str("");
    ss << "File (" << filePathString << ") could not be successfully read."
       << "\n\tException: " << e.what() << "\n"
       << "Aborting load attempt.";
    LOG_ERR(ss.str());
    throw HeliosException(ss.str());
  }

  // Close tiff
  GDALClose(tiff);

  // Return
  return primsOut;
}

// ***  METHODS  *** //
// ***************** //
void
GeoTiffFileLoader::obtainCRS(GDALDataset* tiff)
{
  const OGRSpatialReference* crs = tiff->GetSpatialRef();
  std::shared_ptr<OGRSpatialReference> crsDefault = nullptr;
  if (crs != nullptr) {
    sourceCRS = std::shared_ptr<OGRSpatialReference>(crs->Clone());
  } else {
    crsDefault =
      std::shared_ptr<OGRSpatialReference>(new OGRSpatialReference());
    sourceCRS = std::shared_ptr<OGRSpatialReference>(crsDefault);
    std::stringstream ss;
    ss << "WARNING (GeoTiffFileLoader.run):\n\t"
       << "No coordinate reference system was available.\n\t"
          "Using default one. ";
    LOG_WARN(ss.str());
  }
}

void
GeoTiffFileLoader::obtainLayer(GDALDataset* tiff)
{
  layer = tiff->GetLayer(0); // Start at 0
}

void
GeoTiffFileLoader::obtainRaster(GDALDataset* tiff)
{
  raster = tiff->GetRasterBand(1);
  rasterWidth = raster->GetXSize();
  rasterHeight = raster->GetYSize();
}

void
GeoTiffFileLoader::obtainEnvelope(GDALDataset* tiff)
{
  // Get geometry if available
  OGRGeometry* geom = nullptr;
  if (layer != nullptr) {
    geom = layer->GetSpatialFilter();
  }

  // Build initial envelope
  env = new OGREnvelope();

  if (geom != nullptr) { // Envelope from geometry
    geom->getEnvelope(env);
  } else if (layer != nullptr) { //
    std::stringstream ss;
    if (layer->GetExtent(env, true) != OGRERR_NONE) {
      ss << "ERROR at GeoTiffFileLoader::run when "
         << "retrieving envelope from layer.";
      LOG_ERR(ss.str());
      throw HeliosException(ss.str());
    }
    ss << "WARNING! Unexpected secenario at GeoTiffFileLoader when "
       << "obtaining envelope";
    LOG_WARN(ss.str());
  } else { // Envelope from GeoTransform
    double transform[6];
    tiff->GetGeoTransform(transform);
    if (transform[1] > 0.0) {
      env->MinX = transform[0];
      env->MaxX = env->MinX + transform[1] * rasterWidth;
    } else {
      env->MaxX = transform[0];
      env->MinX = env->MaxX + transform[2] * rasterWidth;
    }
    if (transform[4] > 0.0) {
      env->MinY = transform[3];
      env->MaxY = env->MinY + transform[4] * rasterHeight;
    } else {
      env->MaxY = transform[3];
      env->MinY = env->MaxY + transform[5] * rasterHeight;
    }

    std::stringstream ss;
    ss << "GeoTiffFileLoader is using envelope from GeoTransform "
       << "because a layer-based one was not found.\n"
       << "\t(x,y) boundaries go from (" << env->MinX << "," << env->MinY
       << ") to (" << env->MaxX << "," << env->MaxY << ")";
    LOG_INFO(ss.str());
    ss.str("");
  }
  minx = env->MinX;
  miny = env->MinY;
  width = env->MaxX - env->MinX;
  height = env->MaxY - env->MinY;
  pixelWidth = width / rasterWidth;
  pixelHeight = height / rasterHeight;

  // Envelope logging
  std::stringstream ss;
  ss << "GeoTiffLoader envelope description:\n"
     << "\tenvelope dimensions " << width << " x " << height << "\n"
     << "\traster dimensions " << rasterWidth << " x " << rasterHeight << "\n"
     << "\tpixel dimension " << pixelWidth << " x " << pixelHeight;
  LOG_INFO(ss.str());
}

void
GeoTiffFileLoader::fillVertices()
{
  float z;
  // GDAL returns a placeholder (e.g. 0.0) if no nodata value is set, so only
  // compare against it when the band actually defines one.
  // We pass a pointer to the hasNoData flag, so GDAL writes to the variable
  // whether it found a NoData value or not
  int hasNoData = 0;
  float const nodata = raster->GetNoDataValue(&hasNoData);
  Vertex* v;
  vertices = new Vertex**[rasterWidth];
  double halfPixelWidth = pixelWidth / 2.0;
  double halfPixelHeight = pixelHeight / 2.0;
  for (int x = 0; x < rasterWidth; x++) {
    vertices[x] = new Vertex*[rasterHeight];
    for (int y = 0; y < rasterHeight; y++) {
      if (raster->RasterIO(GF_Read,
                           x, // Pixel x-offset, starting at top left corner
                           y, // Pixel y-offset, starting at top left corner
                           1,
                           1,
                           &z,
                           1, // Buffer image width
                           1, // Buffer image height
                           GDT_Float32,
                           0,      // Pixel offset for &z
                           0,      // Scanline offset for &z,
                           nullptr // Extra args
                           ) == CE_Failure) {
        std::stringstream ss;
        ss << "Raster failure at GeoTiffFileLoader::filVertices\n\t"
           << "(" << x << ", " << y << ")" << std::endl;
        LOG_WARN(ss.str());
      }
      if (std::isnan(z) || (hasNoData && std::abs(z - nodata) < eps)) {
        v = nullptr;
      } else {
        v = new Vertex();
        v->pos = glm::dvec3(minx + x * pixelWidth + halfPixelWidth,
                            miny - y * pixelHeight - halfPixelHeight + height,
                            z);
        v->texcoords =
          glm::dvec2(((double)x) / ((double)rasterWidth),
                     ((double)(rasterHeight - y)) / ((double)rasterHeight));
      }
      vertices[x][y] = v;
    }
  }
}

void
GeoTiffFileLoader::loadMaterial()
{
  // Parse material
  std::vector<std::shared_ptr<Material>> matvec = parseMaterials();
  std::shared_ptr<Material> mat;
  if (matvec.empty())
    mat = getMaterial("default");
  else
    mat = matvec[0];

  // Assign material
  for (Primitive* primitive : primsOut->mPrimitives) {
    primitive->material = mat;
  }
}

void
GeoTiffFileLoader::releaseVertices()
{
  for (int x = 0; x < rasterWidth; x++) {
    for (int y = 0; y < rasterHeight; y++) {
      if (vertices[x][y] != nullptr) {
        delete vertices[x][y];
      }
    }
  }
}

void
GeoTiffFileLoader::buildTriangles()
{
  Triangle *tri1, *tri2;
  Vertex *vert0, *vert1, *vert2, *vert3;
  for (int x = 0; x < rasterWidth - 1; ++x) {
    for (int y = 0; y < rasterHeight - 1; ++y) {
      vert0 = vertices[x][y];
      vert1 = vertices[x][y + 1];
      vert2 = vertices[x + 1][y + 1];
      vert3 = vertices[x + 1][y];

      if (vert0 != nullptr && vert1 != nullptr && vert3 != nullptr) {
        tri1 = new Triangle(*vert0, *vert1, *vert3);
        primsOut->mPrimitives.push_back(tri1);
      }

      if (vert1 != nullptr && vert2 != nullptr && vert3 != nullptr) {
        tri2 = new Triangle(*vert1, *vert2, *vert3);
        primsOut->mPrimitives.push_back(tri2);
      }
    }
  }
}
