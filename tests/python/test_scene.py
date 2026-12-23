from helios.scene import *
from helios.settings import *
from helios.survey import *
from helios.settings import *
from helios.survey import *
from helios.platforms import *
from helios.scanner import *
from helios.utils import *

import copy
import math
import struct
from pathlib import Path
from pydantic import ValidationError

import _helios
import laspy
import numpy as np
import pytest
from helios import HeliosException
from helios.validation import CompressionLevel

o3d = pytest.importorskip("open3d")


def _write_float32_tiff(path: Path, values: list[list[float]]) -> None:
    """Write a minimal uncompressed single-band float32 TIFF (no georeferencing)."""

    height = len(values)
    width = len(values[0])
    pixels = b"".join(struct.pack("<f", v) for row in values for v in row)

    entries = [
        # (tag, type, count, value); type 3 = SHORT, 4 = LONG
        (256, 4, 1, width),  # ImageWidth
        (257, 4, 1, height),  # ImageLength
        (258, 3, 1, 32),  # BitsPerSample
        (259, 3, 1, 1),  # Compression: none
        (262, 3, 1, 1),  # PhotometricInterpretation: BlackIsZero
        (273, 4, 1, 0),  # StripOffsets, patched below
        (277, 3, 1, 1),  # SamplesPerPixel
        (278, 4, 1, height),  # RowsPerStrip
        (279, 4, 1, len(pixels)),  # StripByteCounts
        (339, 3, 1, 3),  # SampleFormat: IEEE floating point
    ]
    ifd_offset = 8
    pixel_offset = ifd_offset + 2 + 12 * len(entries) + 4

    ifd = struct.pack("<H", len(entries))
    for tag, typ, count, value in entries:
        if tag == 273:
            value = pixel_offset
        packed_value = (
            struct.pack("<HH", value, 0) if typ == 3 else struct.pack("<I", value)
        )
        ifd += struct.pack("<HHI", tag, typ, count) + packed_value
    ifd += struct.pack("<I", 0)  # no further IFD

    path.write_bytes(b"II*\x00" + struct.pack("<I", ifd_offset) + ifd + pixels)


def _write_xyz_file(path: Path, separator: str = " ") -> None:
    rows = [
        [0.0, 0.0, 0.0, 255, 0, 0],
        [1.0, 0.0, 0.0, 0, 255, 0],
        [0.0, 1.0, 0.0, 0, 0, 255],
        [1.0, 1.0, 0.0, 255, 255, 0],
    ]
    with path.open("w", encoding="utf-8") as handle:
        for row in rows:
            handle.write(separator.join(str(value) for value in row))
            handle.write("\n")


def _write_only_points_xyz_file(path: Path) -> None:
    points = [
        [0.0, 0.0, 0.0],
        [1.0, 0.0, 0.0],
        [0.0, 1.0, 0.0],
        [1.0, 1.0, 0.0],
    ]
    with path.open("w", encoding="utf-8") as handle:
        for point in points:
            handle.write(" ".join(str(value) for value in point))
            handle.write("\n")


@pytest.mark.open3d
def _write_o3d_mesh_file(path) -> None:
    vertices = np.array(
        [
            [50, -50, 50],
            [50, -50, -50],
            [-50, -50, 50],
            [-50, -50, -50],
            [50, 50, 50],
            [50, 50, -50],
            [-50, 50, 50],
            [-50, 50, -50],
        ],
        dtype=np.float64,
    )

    triangles = np.array(
        [
            [0, 4, 6],
            [0, 6, 2],
            [3, 2, 6],
            [3, 6, 7],
            [7, 6, 4],
            [7, 4, 5],
            [5, 1, 3],
            [5, 3, 7],
            [1, 0, 2],
            [1, 2, 3],
            [5, 4, 0],
            [5, 0, 1],
        ],
        dtype=np.int32,
    )

    mesh = o3d.geometry.TriangleMesh()
    mesh.vertices = o3d.utility.Vector3dVector(vertices)
    mesh.triangles = o3d.utility.Vector3iVector(triangles)

    mesh.compute_vertex_normals()
    o3d.io.write_triangle_mesh(str(path), mesh)


@pytest.fixture
def xyz_file(tmp_path) -> Path:
    path = tmp_path / "small.xyz"
    _write_xyz_file(path)
    return path


@pytest.fixture
def xyz_scenepart_f(xyz_file):
    return lambda: ScenePart.from_xyz(str(xyz_file), separator=" ", voxel_size=1.0)


@pytest.fixture
def only_points_xyz_file(tmp_path) -> Path:
    path = tmp_path / "small_only_points.xyz"
    _write_only_points_xyz_file(path)
    return path


@pytest.fixture
def xyz_file_comma(tmp_path) -> Path:
    path = tmp_path / "small_sepcomma.xyz"
    _write_xyz_file(path, separator=",")
    return path


@pytest.fixture
def xyz_parts_dir(tmp_path) -> Path:
    _write_xyz_file(tmp_path / "part1.xyz")
    _write_xyz_file(tmp_path / "part2.xyz")
    _write_xyz_file(tmp_path / "part3_sepcomma.xyz", separator=",")
    return tmp_path


@pytest.fixture
def o3d_mesh_file(tmp_path) -> Path:
    path = tmp_path / "mesh.ply"
    _write_o3d_mesh_file(path)
    return path


def _configure_fast_survey_legs(survey: Survey) -> Survey:
    for leg in survey.legs:
        leg.scanner_settings.pulse_frequency = 2000
        leg.scanner_settings.scan_frequency = 20
        leg.scanner_settings.head_rotation = "30 deg/s"
        leg.scanner_settings.rotation_start_angle = "0 deg"
        leg.scanner_settings.rotation_stop_angle = "20 deg"
    return survey


def _find_single_las_file(output_dir: Path) -> Path:
    files = sorted(output_dir.rglob("leg000_points.las"))
    assert len(files) == 1, (
        f"Expected exactly one LAS file named 'leg000_points.las' in '{output_dir}', "
        f"found {len(files)}: {[str(path) for path in files]}"
    )
    return files[0]


def _single_thread_execution_settings() -> ExecutionSettings:
    return ExecutionSettings(
        num_threads=1,
        kdt_num_threads=1,
        kdt_geom_num_threads=1,
    )


def _run_tls_npy(scene: StaticScene, execution_settings: ExecutionSettings):
    survey = Survey(scanner=riegl_vz_400(), platform=tripod(), scene=scene)
    survey.add_leg(
        scanner_settings=ScannerSettings(
            pulse_frequency=2000,
            scan_angle="20 deg",
            head_rotation="10 deg/s",
            rotation_start_angle="0 deg",
            rotation_stop_angle="10 deg",
            scan_frequency=120,
        ),
        platform_settings=StaticPlatformSettings(x=0, y=0, z=0),
    )
    return survey.run(format=OutputFormat.NPY, execution_settings=execution_settings)


def _assert_scene_binary_roundtrip_output_eq(
    scene: StaticScene,
    tmp_path: Path,
    test_name: str,
    compression_level: CompressionLevel = 6,
):
    execution_settings = _single_thread_execution_settings()
    scene_binary = tmp_path / f"{test_name}.bin"
    scene.to_binary(scene_binary, compression_level=compression_level)

    restored_scene = StaticScene.from_binary(scene_binary)

    set_rng_seed(42)
    points1, trajectory1 = _run_tls_npy(scene, execution_settings)
    set_rng_seed(42)
    points2, trajectory2 = _run_tls_npy(restored_scene, execution_settings)

    np.testing.assert_array_equal(points1, points2)
    np.testing.assert_array_equal(trajectory1, trajectory2)


def test_construct_scene_from_xml():
    scene = StaticScene.from_xml("data/scenes/toyblocks/toyblocks_scene.xml")

    assert len(scene.scene_parts) == 5


def test_construct_dynamic_scene_from_xml():
    from helios.utils import is_xml_loaded

    scene = DynamicScene.from_xml("data/scenes/dyn/dyn_cube_scene.xml")

    assert isinstance(scene, DynamicScene)
    assert isinstance(scene._cpp_object, _helios.DynamicScene)
    assert not isinstance(scene, StaticScene)
    assert not hasattr(scene, "scene_parts")
    assert is_xml_loaded(scene)
    assert scene._provenance["constructor"]["method"] == "from_xml"


def test_dynamic_scene_direct_construction_is_rejected():
    with pytest.raises(
        TypeError,
        match=r"DynamicScene cannot be constructed directly; use "
        r"DynamicScene\.from_xml\(\.\.\.\)",
    ):
        DynamicScene()


def test_static_scene_loader_rejects_dynamic_xml():
    with pytest.raises(TypeError, match=r"use DynamicScene\.from_xml\(\) instead"):
        StaticScene.from_xml("data/scenes/dyn/dyn_cube_scene.xml")


def test_dynamic_scene_loader_rejects_static_xml():
    with pytest.raises(HeliosException, match="produced a static scene"):
        DynamicScene.from_xml("data/scenes/demo/box_scene.xml")


def test_dynamic_scene_clone_and_deepcopy_are_rejected():
    scene = DynamicScene.from_xml("data/scenes/dyn/dyn_cube_scene.xml")

    with pytest.raises(NotImplementedError, match="Cloning DynamicScene"):
        scene.clone()
    with pytest.raises(NotImplementedError, match="Deep copying DynamicScene"):
        copy.deepcopy(scene)


def test_construct_scene_part_from_xml():
    part = ScenePart.from_xml("data/scenes/toyblocks/toyblocks_scene.xml", id=0)
    assert len(part._cpp_object.primitives) > 0


def test_finalize_scene():
    part = ScenePart.from_xml("data/scenes/toyblocks/toyblocks_scene.xml", id=0)

    scene = StaticScene(scene_parts=[part])
    assert len(scene._cpp_object.primitives) == 0
    scene._finalize()
    assert len(scene._cpp_object.primitives) > 0


def test_scene_invalidation():
    part = ScenePart.from_xml("data/scenes/toyblocks/toyblocks_scene.xml", id=0)
    part2 = ScenePart.from_xml("data/scenes/toyblocks/toyblocks_scene.xml", id=0)
    scene = StaticScene(scene_parts=[part])
    scene._finalize()

    scene.scene_parts = [part, part2]
    assert len(scene._cpp_object.primitives) == 0
    scene._finalize()
    assert len(scene._cpp_object.primitives) > 0


def test_static_scene_clone_and_deepcopy(scene):
    scene._is_finalized = True
    scene.runtime_note = "temporary"
    execution_settings = ExecutionSettings(num_threads=1)

    for copied in (scene.clone(), copy.deepcopy(scene)):
        assert copied is not scene
        assert len(copied.scene_parts) == len(scene.scene_parts)
        assert copied.scene_parts[0] is not scene.scene_parts[0]
        assert not hasattr(copied, "_is_finalized")
        assert not hasattr(copied, "runtime_note")

        survey = Survey(scanner=riegl_vz_400(), platform=tripod(), scene=copied)
        survey.add_leg(
            scanner_settings=ScannerSettings(
                pulse_frequency=2000,
                scan_angle="20 deg",
                head_rotation="10 deg/s",
                rotation_start_angle="0 deg",
                rotation_stop_angle="10 deg",
                scan_frequency=120,
            ),
            x=0,
            y=0,
            z=0,
        )
        points, trajectory = survey.run(
            format=OutputFormat.NPY, execution_settings=execution_settings
        )
        assert points.shape[0] > 0
        assert trajectory.shape[0] > 0

        copied.scene_parts[0].force_on_ground = ForceOnGroundStrategy.MOST_COMPLEX
        assert scene.scene_parts[0].force_on_ground == ForceOnGroundStrategy.NONE


def test_scene_part_clone_and_deepcopy_run_survey():
    scene_part = ScenePart.from_obj("data/sceneparts/basic/box/box100.obj")
    scene_part.runtime_note = "temporary"

    for copied in (scene_part.clone(), copy.deepcopy(scene_part)):
        assert copied is not scene_part
        assert copied._cpp_object is not scene_part._cpp_object
        assert not hasattr(copied, "runtime_note")

        survey = Survey(
            scanner=riegl_vz_400(),
            platform=tripod(),
            scene=StaticScene(scene_parts=[copied]),
        )
        survey.add_leg(
            scanner_settings=ScannerSettings(
                pulse_frequency=2000,
                scan_angle="20 deg",
                head_rotation="10 deg/s",
                rotation_start_angle="0 deg",
                rotation_stop_angle="10 deg",
                scan_frequency=120,
            ),
            x=0,
            y=0,
            z=0,
        )
        points, trajectory = survey.run(
            format=OutputFormat.NPY, execution_settings=ExecutionSettings(num_threads=1)
        )
        assert points.shape[0] > 0
        assert trajectory.shape[0] > 0


def test_material_clone_and_deepcopy_run_survey():
    material = Material(name="clone_mat", reflectance=0.5, classification=2)
    material.runtime_note = "temporary"

    for copied in (material.clone(), copy.deepcopy(material)):
        assert copied is not material
        assert copied._cpp_object is not material._cpp_object
        assert copied.name == "clone_mat"
        assert copied.reflectance == 0.5
        assert copied.classification == 2
        assert not hasattr(copied, "runtime_note")

        scene_part = ScenePart.from_obj("data/sceneparts/basic/box/box100.obj")
        scene_part.update_material(copied)

        survey = Survey(
            scanner=riegl_vz_400(),
            platform=tripod(),
            scene=StaticScene(scene_parts=[scene_part]),
        )
        survey.add_leg(
            scanner_settings=ScannerSettings(
                pulse_frequency=2000,
                scan_angle="20 deg",
                head_rotation="10 deg/s",
                rotation_start_angle="0 deg",
                rotation_stop_angle="10 deg",
                scan_frequency=120,
            ),
            x=0,
            y=0,
            z=0,
        )
        points, trajectory = survey.run(
            format=OutputFormat.NPY, execution_settings=ExecutionSettings(num_threads=1)
        )
        assert points.shape[0] > 0
        assert trajectory.shape[0] > 0


def test_bounding_box_clone_and_deepcopy(scene):
    scene._finalize()
    bbox = scene.bbox
    bbox.runtime_note = "temporary"

    for copied in (bbox.clone(), copy.deepcopy(bbox)):
        assert copied is not bbox
        assert copied._cpp_object is not bbox._cpp_object
        assert copied.bounds == bbox.bounds
        assert not hasattr(copied, "runtime_note")


def test_scenepart_from_obj():
    box = ScenePart.from_obj("data/sceneparts/basic/box/box100.obj")
    scene = StaticScene(scene_parts=[box])
    scene._finalize()

    assert scene.original_bbox.bounds is not None
    assert scene.bbox.bounds is not None
    assert len(scene.original_bbox.centroid) > 0
    assert len(scene.bbox.centroid) > 0


def test_sceneparts_from_obj_wildcard():
    box = ScenePart.from_objs("data/sceneparts/basic/**/*.obj")
    assert len(box) == 4
    scene = StaticScene(scene_parts=box)
    scene._finalize()

    assert scene.original_bbox.bounds is not None
    assert scene.bbox.bounds is not None
    assert len(scene.original_bbox.centroid) > 0
    assert len(scene.bbox.centroid) > 0


def test_scenepart_from_obj_yisup():
    box = ScenePart.from_obj("data/sceneparts/basic/box/box100.obj", up_axis="y")
    scene = StaticScene(scene_parts=[box])
    scene._finalize()

    assert scene.original_bbox.bounds is not None
    assert scene.bbox.bounds is not None
    assert len(scene.original_bbox.centroid) > 0
    assert len(scene.bbox.centroid) > 0


def test_scenepart_from_obj_wrong_axis_argument():
    with pytest.raises(ValueError):
        ScenePart.from_obj("data/sceneparts/basic/box/box100.obj", up_axis="x")


def test_scenepart_from_tiff():
    scene_part = ScenePart.from_tiff("data/test/dem_hd_sub.tif")
    assert len(scene_part._cpp_object.primitives) > 0


def test_scenepart_from_tiffs():
    scene_parts = ScenePart.from_tiffs("data/test/*.tif")
    assert len(scene_parts) == 2


@pytest.mark.parametrize(
    "tiff_file",
    [
        "data/sceneparts/basic/plane/plane.tif",
        "data/sceneparts/basic/groundplane/groundplane.tif",
    ],
)
def test_flat_tiff_without_nodata_is_loaded(tiff_file):
    # All-zero rasters without a nodata value must not be treated as nodata:
    # GDAL reports 0.0 as placeholder nodata value when none is set.
    # 201 x 201 raster -> 200 x 200 cells with two triangles each
    scene_part = ScenePart.from_tiff(tiff_file)
    assert len(scene_part._cpp_object.primitives) == 2 * 200 * 200
    StaticScene(scene_parts=[scene_part])


def test_tiff_with_nan_pixels_skips_them(tmp_path):
    tiff_file = tmp_path / "partial_nan.tif"
    # Only the top-left cell has three valid corners -> exactly one triangle
    _write_float32_tiff(
        tiff_file,
        [
            [1.0, 1.0, math.nan],
            [1.0, math.nan, math.nan],
            [math.nan, math.nan, math.nan],
        ],
    )
    scene_part = ScenePart.from_tiff(tiff_file)
    assert len(scene_part._cpp_object.primitives) == 1


def test_tiff_without_valid_pixels_raises_clear_error(tmp_path):
    tiff_file = tmp_path / "all_nan.tif"
    _write_float32_tiff(tiff_file, [[math.nan, math.nan], [math.nan, math.nan]])
    with pytest.raises(HeliosException, match="GeoTIFF produced no geometry"):
        ScenePart.from_tiff(tiff_file)


def test_scenepart_from_xyz(xyz_file, xyz_file_comma):
    scene_part1 = ScenePart.from_xyz(
        str(xyz_file),
        separator=" ",
        voxel_size=1.0,
        max_color_value=255.0,
        default_normal=[0.0, 0.0, 1.0],
    )

    scene_part2 = ScenePart.from_xyz(
        str(xyz_file_comma),
        separator=",",
        voxel_size=1.0,
        max_color_value=255.0,
    )

    scene_part3 = ScenePart.from_xyz(
        str(xyz_file),
        separator=" ",
        voxel_size=1.0,
    )

    scene_part4 = ScenePart.from_xyz(
        str(xyz_file),
        voxel_size=1.0,
        default_normal=[0.0, 0.0, 1.0],
        sparse=False,
    )

    assert len(scene_part1._cpp_object.primitives) > 0
    assert len(scene_part2._cpp_object.primitives) > 0
    assert len(scene_part3._cpp_object.primitives) > 0
    assert len(scene_part4._cpp_object.primitives) > 0


def test_scenepart_from_xyzs(xyz_parts_dir):
    scene_parts1 = ScenePart.from_xyzs(
        str(xyz_parts_dir / "part[12].xyz"), voxel_size=1.0
    )

    scene_parts2 = ScenePart.from_xyzs(
        str(xyz_parts_dir / "part[12].xyz"),
        voxel_size=1.0,
        max_color_value=255.0,
        default_normal=[0.0, 0.0, 1.0],
    )

    assert len(scene_parts1) > 0
    assert len(scene_parts2) > 0

    with pytest.raises(HeliosException, match="separator mismatch"):
        ScenePart.from_xyzs(
            str(xyz_parts_dir / "*.xyz"),
            voxel_size=1.0,
            separator=",",
        )


def test_scenepart_from_vox():
    # 36 voxels, of which 16 have PAD = 0 or NaN and are discarded
    scene_parts1 = ScenePart.from_vox(
        "data/test/transmittive_voxels.vox",
        intersection_mode="transmittive",
    )
    scene_parts2 = ScenePart.from_vox(
        "data/test/semitransparent_voxels.vox",
        intersection_mode="fixed",
    )
    scene_parts3 = ScenePart.from_vox(
        "data/test/semitransparent_voxels.vox",
        intersection_mode="scaled",
        intersection_argument=0.5,
    )
    scene_parts4 = ScenePart.from_vox(
        "data/test/semitransparent_voxels.vox",
        intersection_mode="scaled",
    )

    assert len(scene_parts1._cpp_object.primitives) == 20
    assert len(scene_parts2._cpp_object.primitives) > 0
    assert len(scene_parts3._cpp_object.primitives) > 0
    assert len(scene_parts4._cpp_object.primitives) > 0

    with pytest.raises(ValueError):
        ScenePart.from_vox(
            "data/test/semitransparent_voxels.vox",
            intersection_mode="fixed",
            intersection_argument=0.1,
        )


def test_scenepart_from_vox_lad(tmp_path):
    vox = "data/test/transmittive_voxels.vox"

    named = ScenePart.from_vox(vox, lad="Planophile")
    assert len(named._cpp_object.primitives) > 0

    lad_file = tmp_path / "erectophile.txt"
    lad_file.write_text(
        "# inclination_deg,g_L\n"
        + "".join(f"{deg},{1 - math.cos(2 * math.radians(deg))}\n" for deg in range(91))
    )
    from_file = ScenePart.from_vox(vox, lad=str(lad_file))
    assert len(from_file._cpp_object.primitives) > 0

    with pytest.raises(HeliosException, match="lad_does_not_exist"):
        ScenePart.from_vox(vox, lad="lad_does_not_exist.txt")


def test_scenepart_from_xml_vox_lad(tmp_path):
    vox = Path("data/test/transmittive_voxels.vox").absolute()
    xml = tmp_path / "vox_scene.xml"
    xml.write_text(
        '<?xml version="1.0" encoding="UTF-8"?>\n'
        "<document>\n"
        '  <scene id="vox" name="vox">\n'
        "    <part>\n"
        '      <filter type="detailedvoxels">\n'
        f'        <param type="string" key="filepath" value="{vox.as_posix()}" />\n'
        '        <param type="string" key="lad" value="erectophile" />\n'
        "      </filter>\n"
        "    </part>\n"
        "  </scene>\n"
        "</document>\n"
    )
    part = ScenePart.from_xml(str(xml), id=0)
    assert len(part._cpp_object.primitives) == 20


def test_scenepart_bbox_extraction(box):
    bbox = box.bbox
    assert isinstance(bbox, BoundingBox)
    assert np.allclose(np.array(bbox.bounds), np.array(box._cpp_object.bbox.bounds))


def test_boundingbox_centroid(box):
    bbox = box.bbox
    expected = np.mean(np.array(bbox.bounds), axis=0)
    assert np.allclose(np.array(bbox.centroid), expected)


def test_scene_bbox_extraction(box):
    scene = StaticScene(scene_parts=[box])
    bbox = scene.bbox
    assert isinstance(bbox, BoundingBox)
    assert np.allclose(
        np.array(bbox.bounds),
        np.array(scene._cpp_object.bbox.bounds),
    )


def test_scenepart_bbox_updates_after_transformations(box):
    def _expected_bounds(part):
        vertices = np.array([v.position for v in part._cpp_object.all_vertices])
        return np.array([vertices.min(axis=0), vertices.max(axis=0)])

    assert np.allclose(np.array(box.bbox.bounds), _expected_bounds(box))

    box.translate([10.0, -20.0, 30.0])
    assert np.allclose(np.array(box.bbox.bounds), _expected_bounds(box))

    box.scale(1.5)
    assert np.allclose(np.array(box.bbox.bounds), _expected_bounds(box))

    box.rotate(axis=[1.0, 0.0, 0.0], angle=np.pi / 6)
    assert np.allclose(np.array(box.bbox.bounds), _expected_bounds(box))


def check_rotation(box1, box2):
    bbox1 = np.array(box1.bbox.bounds)
    bbox1[0][1] = bbox1[0][1] * math.sqrt(2)
    bbox1[0][2] = bbox1[0][2] * math.sqrt(2)
    bbox1[1][1] = bbox1[1][1] * math.sqrt(2)
    bbox1[1][2] = bbox1[1][2] * math.sqrt(2)

    bbox2 = np.array(box2.bbox.bounds)
    assert np.allclose(bbox1, bbox2)


def test_rotate_scenepart_axis_angle(box_f):
    box1 = box_f()
    box2 = box_f()

    box2.rotate(axis=[1.0, 0.0, 0.0], angle=np.pi / 4)

    check_rotation(box1, box2)


def test_rotate_scenepart_quaternion(box_f):
    box1 = box_f()
    box2 = box_f()

    box2.rotate(quaternion=[0.9238795325112867, -0.3826834323650898, 0.0, 0.0])

    check_rotation(box1, box2)


def test_rotate_scenepart_two_vectors(box_f):
    box1 = box_f()
    box2 = box_f()

    box2.rotate(from_axis=np.array([0, 1.0, 0]), to_axis=np.array([0.0, 1.0, 1.0]))

    check_rotation(box1, box2)


def test_rotate_scenepart_no_parameter(box):
    with pytest.raises(ValueError):
        box.rotate()


def test_rotate_scenepart_too_many_parameters(box):
    with pytest.raises(ValueError):
        box.rotate(quaternion=[1.0, 0, 0, 0], axis=[1.0, 0, 0])

    with pytest.raises(ValueError):
        box.rotate(quaternion=[1.0, 0, 0, 0], from_axis=[1.0, 0, 0])

    with pytest.raises(ValueError):
        box.rotate(axis=[1.0, 0, 0], angle=0.0, from_axis=[0, 0, 0])


def test_rotate_scenepart_missing_parameters(box):
    with pytest.raises(ValueError):
        box.rotate(axis=[1.0, 0, 0])

    with pytest.raises(ValueError):
        box.rotate(angle=0.0)

    with pytest.raises(ValueError):
        box.rotate(from_axis=[0.0, 0.0, 0.0])

    with pytest.raises(ValueError):
        box.rotate(to_axis=[1.0, 0, 0])


def test_rotate_scenepart_rotation_center(box_f):
    box1 = box_f()
    box2 = box_f()

    box1.rotate(angle="180 deg", axis=[0, 0, 1.0], rotation_center=[100.0, 0.0, 0.0])
    box2.translate([200.0, 0.0, 0.0])
    bbox1 = np.array(box1.bbox.bounds)
    bbox2 = np.array(box2.bbox.bounds)

    assert np.allclose(bbox1, bbox2)


@pytest.mark.parametrize(
    "factory_fixture",
    ["box_f", "xyz_scenepart_f", "vox_f"],
)
def test_scale_scenepart_scale_center(factory_fixture, request):
    factory = request.getfixturevalue(factory_fixture)
    part = factory()
    original_bbox = np.array(part.bbox.bounds)

    center = np.array([100.0, 0.0, 50.0])
    factor = 5.0
    part.scale(factor, scale_center=center)

    expected_bbox = center + (original_bbox - center) * factor
    assert np.allclose(expected_bbox, np.array(part.bbox.bounds))


def test_scale_mesh_scenepart(box_f):
    box1 = box_f()
    box2 = box_f()

    scale = 2.0
    box2.scale(scale)

    bbox1 = np.array(box1.bbox.bounds)
    bbox2 = np.array(box2.bbox.bounds)

    assert np.allclose(bbox1 * scale, bbox2)


@pytest.mark.parametrize(
    "factory_fixture,scale",
    [
        ("xyz_scenepart_f", 2.0),
        ("xyz_scenepart_f", 0.5),
        ("vox_f", 2.0),
        ("vox_f", 0.5),
    ],
)
def test_scale_voxelized_scenepart(factory_fixture, scale, request):
    factory = request.getfixturevalue(factory_fixture)
    vox1 = factory()
    vox2 = factory()

    vox2.scale(scale)

    bbox1 = np.array(vox1.bbox.bounds)
    bbox2 = np.array(vox2.bbox.bounds)
    assert np.allclose(bbox1 * scale, bbox2)

    half_size1 = np.array([p.half_size for p in vox1._cpp_object.primitives])
    half_size2 = np.array([p.half_size for p in vox2._cpp_object.primitives])
    assert np.allclose(half_size1 * scale, half_size2)

    ratio1 = (bbox1[1] - bbox1[0]) / half_size1[0]
    ratio2 = (bbox2[1] - bbox2[0]) / half_size2[0]
    assert np.allclose(ratio1, ratio2)


def test_transform_scenepart(box_f):
    box1 = box_f()
    box2 = box_f()

    offset = np.array([10.0, 0, 0])
    box2.translate(offset)

    bbox1 = np.array(box1.bbox.bounds)
    bbox2 = np.array(box2.bbox.bounds)

    assert np.allclose(bbox1 + offset, bbox2)


def test_scene_from_xml_reproducible_run():
    survey1 = Survey.from_xml("data/surveys/demo/box_survey_static_puck.xml")
    _configure_fast_survey_legs(survey1)
    points1, _ = survey1.run()

    survey2 = Survey.from_xml("data/surveys/demo/box_survey_static_puck.xml")
    _configure_fast_survey_legs(survey2)
    points2, _ = survey2.run()

    assert len(points1) == len(points2)


def test_scene_binary_roundtrip_reproducible_run(tmp_path):
    execution_settings = _single_thread_execution_settings()

    survey1 = Survey.from_xml("data/surveys/demo/box_survey_static_puck.xml")
    _configure_fast_survey_legs(survey1)
    survey1.scene._finalize(execution_settings=execution_settings)

    scene_binary = tmp_path / "scene.bin"
    survey1.scene.to_binary(scene_binary)

    restored_scene = StaticScene.from_binary(scene_binary)
    assert len(restored_scene.scene_parts) == len(survey1.scene.scene_parts)
    assert np.allclose(
        np.array(restored_scene.bbox.bounds),
        np.array(survey1.scene.bbox.bounds),
    )

    survey2 = Survey.from_xml("data/surveys/demo/box_survey_static_puck.xml")
    _configure_fast_survey_legs(survey2)
    survey2.scene = restored_scene

    set_rng_seed(42)
    points1, trajectory1 = survey1.run(
        format=OutputFormat.NPY,
        execution_settings=execution_settings,
    )
    set_rng_seed(42)
    points2, trajectory2 = survey2.run(
        format=OutputFormat.NPY,
        execution_settings=execution_settings,
    )

    np.testing.assert_array_equal(points1, points2)
    np.testing.assert_array_equal(trajectory1, trajectory2)


def test_scene_to_binary_non_finalized_roundtrip(tmp_path):
    scene = StaticScene(
        scene_parts=[ScenePart.from_obj("data/sceneparts/basic/box/box100.obj")]
    )
    assert len(scene._cpp_object.primitives) == 0
    _assert_scene_binary_roundtrip_output_eq(
        scene=scene,
        tmp_path=tmp_path,
        test_name="scene_non_finalized",
    )


def test_scene_to_binary_finalized_roundtrip(tmp_path):
    scene = StaticScene(
        scene_parts=[ScenePart.from_obj("data/sceneparts/basic/box/box100.obj")]
    )
    scene._finalize(execution_settings=_single_thread_execution_settings())
    assert len(scene._cpp_object.primitives) > 0
    _assert_scene_binary_roundtrip_output_eq(
        scene=scene,
        tmp_path=tmp_path,
        test_name="scene_finalized",
    )


def test_scene_to_binary_invalidated_roundtrip(tmp_path):
    scene = StaticScene(
        scene_parts=[ScenePart.from_obj("data/sceneparts/basic/box/box100.obj")]
    )
    scene._finalize(execution_settings=_single_thread_execution_settings())
    assert len(scene._cpp_object.primitives) > 0

    scene.scene_parts = scene.scene_parts + (
        ScenePart.from_obj("data/sceneparts/toyblocks/cylinder.obj").scale(0.5),
    )
    assert len(scene._cpp_object.primitives) == 0

    _assert_scene_binary_roundtrip_output_eq(
        scene=scene,
        tmp_path=tmp_path,
        test_name="scene_invalidated",
    )


@pytest.mark.parametrize("compression_level", ["none", "default", "fast", "best", 0, 5])
def test_scene_to_binary_compressed_roundtrip(tmp_path, compression_level):
    scene = StaticScene(
        scene_parts=[ScenePart.from_obj("data/sceneparts/basic/box/box100.obj")]
    )
    _assert_scene_binary_roundtrip_output_eq(
        scene=scene,
        tmp_path=tmp_path,
        test_name=f"scene_compressed_{compression_level}",
        compression_level=compression_level,
    )


def test_ground_plane():
    """
    Test the force_on_groundfunctionality of the ScenePart class.
    This test verifies that scene parts are correctly adjusted vertically to the ground plane
    depending on their force_on_ground flag.

    Here, the following is tested:
    - Scene parts with not NONE force_on_ground value will have their z-coordinate translated
      to the ground plane's z-coordinate after finalization.
    - Scene parts with force_on_ground = NONE will not be vertically adjusted.
    - Scene parts with optional positive int value for force_on_ground will specify
      the number of search steps to be performed.
    """

    sp1 = ScenePart.from_obj("data/sceneparts/toyblocks/cube.obj")
    sp1.force_on_ground = ForceOnGroundStrategy.LEAST_COMPLEX

    sp2 = ScenePart.from_obj("data/sceneparts/toyblocks/cube.obj")
    sp2.force_on_ground = ForceOnGroundStrategy.NONE

    sp3 = ScenePart.from_obj("data/sceneparts/basic/groundplane/groundplane.obj")
    sp3.scale(70)

    sp4 = ScenePart.from_obj("data/sceneparts/toyblocks/cube.obj")
    sp4.force_on_ground = 5

    scene = StaticScene(scene_parts=[sp1, sp2, sp3, sp4])
    scene._finalize()

    assert np.isclose(
        sp1._cpp_object.all_vertices[0].position[2],
        sp3._cpp_object.all_vertices[0].position[2],
    )
    assert not np.isclose(
        sp2._cpp_object.all_vertices[0].position[2],
        sp3._cpp_object.all_vertices[0].position[2],
    )
    assert np.isclose(
        sp4._cpp_object.all_vertices[0].position[2],
        sp3._cpp_object.all_vertices[0].position[2],
    )


def test_is_ground():
    """
    Test the effect of the is_ground flag on the Z-coordinate adjustment of a scene part.
    If is_ground is set to False for the ground plane, indicating that there are no valid ground scene parts in the scene,
    any other scene part should not be adjusted or aligned to the ground plane.
    """

    sp1 = ScenePart.from_obj("data/sceneparts/toyblocks/cube.obj")
    sp1.force_on_ground = ForceOnGroundStrategy.MOST_COMPLEX

    sp2 = ScenePart.from_obj("data/sceneparts/basic/groundplane/groundplane.obj")
    sp2.scale(70)
    sp2.materials["None"].is_ground = False

    scene = StaticScene(scene_parts=[sp1, sp2])
    scene._finalize()

    assert not np.isclose(
        sp1._cpp_object.all_vertices[0].position[2],
        sp2._cpp_object.all_vertices[0].position[2],
    )


def test_add_scene_part():
    """
    Test that a scene part can be added to an existing scene.
    """
    scene_part1 = ScenePart.from_obj(
        "data/sceneparts/basic/groundplane/groundplane.obj"
    )
    scene_part1.scale(70)
    scene_part1.translate([20.0, 0.0, 0.0])

    scene_part2 = ScenePart.from_obj("data/sceneparts/toyblocks/cube.obj")
    scene_part2.scale(1)
    scene_part3 = ScenePart.from_obj("data/sceneparts/toyblocks/cube.obj")
    scene_part3.rotate(angle="45 deg", axis=[0, 0, 1.0])
    scene_part3.scale(0.5)
    scene_part3.force_on_ground = ForceOnGroundStrategy.MOST_COMPLEX
    scene_part3.translate([-45.0, 10.0, 10.0])
    scene_part4 = ScenePart.from_obj("data/sceneparts/toyblocks/sphere.obj")
    scene_part4.scale(0.5)

    scene = StaticScene(
        scene_parts=[scene_part1, scene_part2, scene_part3, scene_part4]
    )

    scene_part5 = ScenePart.from_obj("data/sceneparts/toyblocks/cylinder.obj")
    scene_part5.scale(1)
    scene.add_scene_part(scene_part5)

    assert len(scene.scene_parts) == 5
    assert len(scene._cpp_object.scene_parts) == 5
    assert scene_part5 in scene.scene_parts


def test_add_scene_part_invalid():
    """
    Test that adding a duplicate of scene_part raises an error. As well as usage of append method.
    """
    scene = StaticScene.from_xml("data/scenes/toyblocks/toyblocks_scene.xml")
    assert len(scene.scene_parts) == 5

    new_part = ScenePart.from_obj("data/sceneparts/basic/box/box100.obj")
    with pytest.raises(
        RuntimeError, match="The scene loaded from XML cannot be modified."
    ):
        scene.add_scene_part(new_part)


def test_run_after_add_scene_part():
    scene = StaticScene(
        scene_parts=[ScenePart.from_obj("data/sceneparts/basic/box/box100.obj")]
    )
    added_scene_part = ScenePart.from_obj("data/sceneparts/toyblocks/cylinder.obj")
    added_scene_part.scale(0.5)
    scene.add_scene_part(added_scene_part)

    scanner_settings = ScannerSettings(
        is_active=True,
        pulse_frequency=2000,
        scan_frequency=20,
        scan_angle="20 deg",
        head_rotation="30 deg/s",
        rotation_start_angle="0 deg",
        rotation_stop_angle="20 deg",
    )
    platform_settings = StaticPlatformSettings(x=0, y=0, z=0, force_on_ground=True)

    survey = Survey(scanner=riegl_vz_400(), platform=tripod(), scene=scene)
    survey.add_leg(
        scanner_settings=scanner_settings, platform_settings=platform_settings
    )
    points, _ = survey.run(format=OutputFormat.NPY)

    scene2 = StaticScene(
        scene_parts=[
            ScenePart.from_obj("data/sceneparts/basic/box/box100.obj"),
            ScenePart.from_obj("data/sceneparts/toyblocks/cylinder.obj").scale(0.5),
        ]
    )
    survey2 = Survey(scanner=riegl_vz_400(), platform=tripod(), scene=scene2)
    survey2.add_leg(
        scanner_settings=scanner_settings, platform_settings=platform_settings
    )
    points2, _ = survey2.run(format=OutputFormat.NPY)
    assert len(points) == len(points2)


def test_scenepart_flag_from_xml_set(xyz_file):
    from helios.utils import is_xml_loaded

    part = ScenePart.from_xml("data/scenes/toyblocks/toyblocks_scene.xml", id=0)
    assert is_xml_loaded(part)

    part2 = ScenePart.from_vox(
        "data/test/semitransparent_voxels.vox",
        intersection_mode="scaled",
        intersection_argument=0.5,
    )
    assert not is_xml_loaded(part2)
    part3 = ScenePart.from_obj("data/sceneparts/basic/box/box100.obj")
    assert not is_xml_loaded(part3)
    part4 = ScenePart.from_xyz(
        str(xyz_file),
        separator=" ",
        voxel_size=1.0,
    )
    assert not is_xml_loaded(part4)
    part5 = ScenePart.from_tiff("data/test/dem_hd_sub.tif")
    assert not is_xml_loaded(part5)


def test_scene_flag_from_xml_set():
    from helios.utils import is_xml_loaded

    scene = StaticScene.from_xml("data/scenes/toyblocks/toyblocks_scene.xml")
    assert is_xml_loaded(scene)


def test_flags_assosiated_with_scene():
    survey = Survey.from_xml("data/surveys/toyblocks/tls_toyblocks.xml")
    assert is_xml_loaded(survey)
    assert is_xml_loaded(survey.scene)

    scene2 = StaticScene.from_xml("data/scenes/toyblocks/toyblocks_scene.xml")
    assert is_xml_loaded(scene2)


def test_manual_vs_xml_write_to_file(tmp_path):
    """
    Test that writing a scene to a file works correctly both manually and through XML.
    """
    scanner_settings = ScannerSettings(
        is_active=True,
        pulse_frequency=2000,
        scan_frequency=20,
        scan_angle="20 deg",
        head_rotation="30 deg/s",
        rotation_start_angle="0 deg",
        rotation_stop_angle="20 deg",
    )
    platform_settings = StaticPlatformSettings(x=0, y=0, z=0, force_on_ground=True)

    manual_scene = StaticScene(
        scene_parts=[ScenePart.from_obj("data/sceneparts/basic/box/box100.obj")]
    )
    survey_manual = Survey(
        scanner=riegl_vz_400(), platform=tripod(), scene=manual_scene
    )
    survey_manual.add_leg(
        scanner_settings=scanner_settings, platform_settings=platform_settings
    )
    manual_dir = tmp_path / "manual"
    survey_manual.run(format=OutputFormat.LAS, output_dir=manual_dir)
    manual_las = laspy.read(_find_single_las_file(manual_dir))

    xml_scene = StaticScene.from_xml("data/scenes/demo/box_scene.xml")
    survey_xml = Survey(scanner=riegl_vz_400(), platform=tripod(), scene=xml_scene)
    survey_xml.add_leg(
        scanner_settings=scanner_settings, platform_settings=platform_settings
    )
    xml_dir = tmp_path / "xml"
    survey_xml.run(format=OutputFormat.LAS, output_dir=xml_dir)
    xml_las = laspy.read(_find_single_las_file(xml_dir))

    assert manual_las.X.shape[0] > 0
    assert manual_las.X.shape[0] == xml_las.X.shape[0]


def test_read_materials_from_file():
    mat1 = Material.from_file("data/sceneparts/toyblocks/sphere.mtl", "Material.008")
    assert mat1.name == "Material.008"
    assert mat1._cpp_object.name == "Material.008"
    assert mat1._cpp_object.mat_file_path.endswith("sphere.mtl")
    assert mat1.reflectance == 0.2


def test_read_incorrect_file_for_material():
    with pytest.raises(FileNotFoundError):
        Material.from_file(
            "data/sceneparts/toyblocks/incorrectfile.mtl", "Material.008"
        )


def test_read_incorrect_material_name():
    with pytest.raises(RuntimeError):
        Material.from_file(
            "data/sceneparts/toyblocks/sphere.mtl", "IncorrectMaterialName"
        )


def test_apply_material_to_all_primitives():
    scene_part = ScenePart.from_obj("data/sceneparts/toyblocks/cylinder.obj")
    assert scene_part._cpp_object.primitives[4].material.name == "Material.007"
    mat1 = Material.from_file("data/sceneparts/toyblocks/sphere.mtl", "Material.008")
    scene_part.update_material(mat1)

    assert scene_part._cpp_object.primitives[4].material.name == "Material.008"
    mat2 = Material.from_file("data/sceneparts/toyblocks/cylinder.mtl", "Material.007")
    scene_part.materials["Material.008"] = mat2
    assert scene_part._cpp_object.primitives[4].material.name == "Material.007"


def test_apply_material_to_primitives_in_specific_range():
    scene_part = ScenePart.from_obj("data/sceneparts/toyblocks/cylinder.obj")
    assert scene_part._cpp_object.primitives[17].material.reflectance == 0.5
    mat1 = Material.from_file("data/sceneparts/toyblocks/sphere.mtl", "Material.008")

    scene_part.update_material(mat1, range_start=10, range_stop=20)
    assert scene_part._cpp_object.primitives[17].material.reflectance == 0.2

    mat2 = Material.from_file("data/sceneparts/toyblocks/cube_rot.mtl", "Material.002")

    scene_part.update_material(mat2, range_stop=5)
    assert scene_part._cpp_object.primitives[3].material.name == "Material.002"

    scene_part.update_material(mat2, range_start=25)
    assert scene_part._cpp_object.primitives[27].material.name == "Material.002"


def test_apply_material_to_primitives_incorrect_range():
    scene_part = ScenePart.from_obj("data/sceneparts/toyblocks/cylinder.obj")
    mat1 = Material.from_file("data/sceneparts/toyblocks/sphere.mtl", "Material.008")

    with pytest.raises(ValueError):
        scene_part.update_material(mat1, range_start=20, range_stop=10)

    with pytest.raises(ValueError):
        scene_part.update_material(mat1, range_start=-5, range_stop=10)


def test_apply_material_to_indices():
    scene_part = ScenePart.from_obj("data/sceneparts/toyblocks/cylinder.obj")
    assert scene_part._cpp_object.primitives[3].material.spectra == "shingle_red"
    mat1 = Material.from_file("data/sceneparts/toyblocks/sphere.mtl", "Material.008")

    scene_part.update_material(mat1, indices=[1, 3, 5])
    assert scene_part._cpp_object.primitives[3].material.spectra == "conifer"


def test_apply_material_to_incorrect_indices():
    scene_part = ScenePart.from_obj("data/sceneparts/toyblocks/cylinder.obj")
    mat1 = Material.from_file("data/sceneparts/toyblocks/sphere.mtl", "Material.008")

    with pytest.raises(IndexError):
        scene_part.update_material(mat1, indices=[-1, 3000000])


def test_update_material_attribute_for_specific_primitives(xyz_file):
    scene_part_obj = ScenePart.from_obj("data/sceneparts/toyblocks/cylinder.obj")

    scene_part_obj.materials["Material.007"].classification = 7
    assert scene_part_obj._cpp_object.primitives[5].material.classification == 7

    scene_part_xyz = ScenePart.from_xyz(
        str(xyz_file),
        voxel_size=1.0,
    )
    scene_part_xyz.materials["default"].reflectance = 0.658
    assert scene_part_xyz._cpp_object.primitives[0].material.reflectance == 0.658

    scene_part_vox = ScenePart.from_vox(
        "data/test/semitransparent_voxels.vox",
        intersection_mode="scaled",
        intersection_argument=0.5,
    )
    scene_part_vox.materials["default"].ks = 0.1437
    scene_part_vox.materials["default"].is_direction_independent = True
    assert scene_part_vox._cpp_object.primitives[0].material.ks == 0.1437
    assert scene_part_vox._cpp_object.primitives[0].material.is_direction_independent

    scene_part_tif = ScenePart.from_tiff("data/test/dem_hd_sub.tif")
    scene_part_tif.materials["default"].specular_exponent = 25.0
    assert scene_part_tif._cpp_object.primitives[0].material.specular_exponent == 25.0

    mat1 = Material.from_file("data/sceneparts/toyblocks/sphere.mtl", "Material.008")
    scene_part_xyz.materials["default"] = mat1
    assert scene_part_xyz._cpp_object.primitives[0].material.reflectance == 0.2


def test_update_material_attribute_incorrect_name():
    scene_part = ScenePart.from_obj("data/sceneparts/toyblocks/cylinder.obj")

    with pytest.raises(KeyError):
        scene_part.materials["IncorrectMaterialName"].reflectance = 0.9

    with pytest.raises(TypeError):
        not_mat = ScenePart()
        scene_part.materials["Material.007"] = not_mat

    with pytest.raises(KeyError):
        scene_part_tif = ScenePart.from_tiff("data/sceneparts/basic/plane/plane.tif")
        scene_part_tif.materials["IncorrectMaterialName"].reflectance = 0.3


def test_material_dict_iteration():
    scene_part = ScenePart.from_obj("data/sceneparts/toyblocks/cylinder.obj")
    material_names = [name for name in scene_part.materials.keys()]
    expected_name = "Material.007"
    assert len(material_names) == 1
    assert material_names[0] == expected_name
    scene_part.update_material(
        Material.from_file(
            "data/sceneparts/toyblocks/sphere.mtl", material_id="Material.008"
        ),
        range_start=0,
        range_stop=10,
    )
    material_names = [name for name in scene_part.materials.keys()]
    expected_names = ["Material.007", "Material.008"]
    assert set(material_names) == set(expected_names)
    assert scene_part.materials.keys().__len__() == 2


def test_material_dict_length():
    scene_part = ScenePart.from_obj("data/sceneparts/toyblocks/cylinder.obj")
    assert len(scene_part.materials) == 1
    scene_part.update_material(
        Material.from_file(
            "data/sceneparts/toyblocks/sphere.mtl", material_id="Material.008"
        ),
        range_start=0,
        range_stop=10,
    )
    assert len(scene_part.materials) == 2


def test_material_dict_contains():
    scene_part = ScenePart.from_obj("data/sceneparts/toyblocks/cylinder.obj")
    assert "Material.007" in scene_part.materials
    assert "Material.008" not in scene_part.materials
    scene_part.update_material(
        Material.from_file(
            "data/sceneparts/toyblocks/sphere.mtl", material_id="Material.008"
        ),
        range_start=0,
        range_stop=10,
    )
    assert "Material.008" in scene_part.materials


def test_material_dict_getitem():
    scene_part = ScenePart.from_obj("data/sceneparts/toyblocks/cylinder.obj")
    mat = scene_part.materials["Material.007"]
    assert isinstance(mat, Material)
    assert mat.name == "Material.007"
    scene_part.update_material(
        Material.from_file(
            "data/sceneparts/toyblocks/sphere.mtl", material_id="Material.008"
        ),
        range_start=0,
        range_stop=10,
    )
    mat2 = scene_part.materials["Material.008"]
    assert isinstance(mat2, Material)
    assert mat2.name == "Material.008"


def test_material_dict_cache_invalidation_on_update_material():
    scene_part = ScenePart.from_obj("data/sceneparts/toyblocks/cylinder.obj")

    mats1 = scene_part.materials._snapshot()
    assert "Material.007" in mats1
    assert len(mats1) == 1

    mat1 = Material.from_file("data/sceneparts/toyblocks/sphere.mtl", "Material.008")
    scene_part.update_material(mat1, range_start=0, range_stop=10)

    mats2 = scene_part.materials._snapshot()

    assert mats1 is not mats2
    assert "Material.008" in mats2
    assert len(mats2) == 2


def test_material_dict_cache_reflects_cpp_changes():
    scene_part = ScenePart.from_obj("data/sceneparts/toyblocks/cylinder.obj")

    mats1 = scene_part.materials._snapshot()

    mat1 = Material.from_file("data/sceneparts/toyblocks/sphere.mtl", "Material.008")
    scene_part.update_material(mat1)

    mats2 = scene_part.materials._snapshot()

    assert mats1 is not mats2
    assert "Material.008" in mats2


def test_material_dict_cache_mutation_propagates():
    scene_part = ScenePart.from_obj("data/sceneparts/toyblocks/cylinder.obj")

    mat = scene_part.materials["Material.007"]
    mat.reflectance = 0.123

    assert scene_part._cpp_object.primitives[5].material.reflectance == 0.123

    mats2 = scene_part.materials._snapshot()
    assert mats2["Material.007"].reflectance == 0.123


def test_setitem_replaces_material_and_key_changes():
    scene_part = ScenePart.from_obj("data/sceneparts/toyblocks/cylinder.obj")

    mat = Material(name="Plastic", reflectance=0.5)
    scene_part.materials["Material.007"] = mat

    assert "Material.007" not in scene_part.materials
    assert "Plastic" in scene_part.materials
    assert scene_part.materials["Plastic"].reflectance == 0.5
    assert scene_part._cpp_object.primitives[5].material.name == "Plastic"

    with pytest.raises(KeyError):
        scene_part.materials["Material.007"].reflectance = 0.9


def test_scene_part_from_numpy_basic():
    """Test basic creation of scene part from numpy array."""
    points = np.array(
        [
            [0.0, 0.0, 0.0, 255, 0, 0],
            [1.0, 0.0, 0.0, 0, 255, 0],
            [0.0, 1.0, 0.0, 0, 0, 255],
            [1.0, 1.0, 0.0, 255, 255, 0],
        ]
    )
    scene_part = ScenePart.from_numpy_array(
        points,
        voxel_size=1.0,
        max_color_value=255.0,
        rgb_file_columns=[3, 4, 5],
        default_normal=[0.0, 0.0, 1.0],
    )
    assert len(scene_part._cpp_object.primitives) > 0


def test_scene_part_from_numpy_matches_xyz(xyz_file):
    """Test that numpy array creation produces same result as XYZ file."""
    points = np.array(
        [
            [0.0, 0.0, 0.0, 255, 0, 0],
            [1.0, 0.0, 0.0, 0, 255, 0],
            [0.0, 1.0, 0.0, 0, 0, 255],
            [1.0, 1.0, 0.0, 255, 255, 0],
        ]
    )
    scene_part = ScenePart.from_numpy_array(
        points,
        voxel_size=1.0,
        max_color_value=255.0,
        rgb_file_columns=[3, 4, 5],
        default_normal=[0.0, 0.0, 1.0],
    )
    scene_part_xyz = ScenePart.from_xyz(
        str(xyz_file),
        separator=" ",
        voxel_size=1.0,
        max_color_value=255.0,
        default_normal=[0.0, 0.0, 1.0],
    )
    assert len(scene_part._cpp_object.primitives) == len(
        scene_part_xyz._cpp_object.primitives
    )


def test_scene_part_from_numpy_with_normals():
    """Test creating scene part from numpy array with normal vectors."""
    points = np.array(
        [
            [0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 255, 0, 0],
            [1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0, 255, 0],
            [0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0, 0, 255],
            [1.0, 1.0, 0.0, 0.0, 0.0, 1.0, 255, 255, 0],
        ]
    )
    scene_part = ScenePart.from_numpy_array(
        points,
        voxel_size=1.0,
        normals_file_columns=[3, 4, 5],
        rgb_file_columns=[6, 7, 8],
        max_color_value=255.0,
    )
    assert len(scene_part._cpp_object.primitives) > 0


def test_scene_part_from_numpy_with_normals_only():
    """Test creating scene part from numpy array with only normal vectors, no RGB."""
    points = np.array(
        [
            [0.0, 0.0, 0.0, 0.0, 0.0, 1.0],
            [1.0, 0.0, 0.0, 0.0, 0.0, 1.0],
            [0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
            [1.0, 1.0, 0.0, 0.0, 0.0, 1.0],
        ]
    )
    scene_part = ScenePart.from_numpy_array(
        points,
        voxel_size=1.0,
        normals_file_columns=[3, 4, 5],
    )
    assert len(scene_part._cpp_object.primitives) > 0


def test_scene_part_from_numpy_no_rgb_no_normals(only_points_xyz_file):
    """Test creating scene part from numpy array with only XYZ coordinates."""
    points = np.array(
        [
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [1.0, 1.0, 0.0],
        ]
    )
    scene_part = ScenePart.from_numpy_array(points, voxel_size=1.0)
    scene_part_xyz = ScenePart.from_xyz(
        str(only_points_xyz_file),
        separator=" ",
        voxel_size=1.0,
    )
    assert len(scene_part._cpp_object.primitives) == len(
        scene_part_xyz._cpp_object.primitives
    )


def test_scene_part_from_numpy_transformations():
    """Test transformations on numpy-created scene part."""
    points = np.array(
        [
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [1.0, 1.0, 0.0],
        ]
    )
    scene_part = ScenePart.from_numpy_array(points, voxel_size=1.0)
    original_bbox = np.array(scene_part.bbox.bounds)

    scene_part.translate([10.0, 20.0, 0.0])
    translated_bbox = np.array(scene_part.bbox.bounds)

    assert not np.allclose(original_bbox, translated_bbox)
    assert np.allclose(original_bbox + [10.0, 20.0, 0.0], translated_bbox)


def test_scene_part_from_numpy_material_update():
    """Test updating material on numpy-created scene part."""
    points = np.array(
        [
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [1.0, 1.0, 0.0],
        ]
    )
    scene_part = ScenePart.from_numpy_array(points, voxel_size=1.0)

    mat = Material(name="test_material", reflectance=0.7)
    assert len(scene_part._cpp_object.primitives) > 0
    scene_part.update_material(mat)

    assert len(scene_part.materials) > 0


@pytest.mark.open3d
def test_scene_part_from_open3d():
    """Test creating scene part from Open3D point cloud."""

    points = np.array(
        [
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [1.0, 1.0, 0.0],
        ]
    )
    colors = np.array(
        [
            [255, 0, 0],
            [0, 255, 0],
            [0, 0, 255],
            [255, 255, 0],
        ]
    )
    pcd = o3d.geometry.PointCloud()
    pcd.points = o3d.utility.Vector3dVector(points)
    pcd.colors = o3d.utility.Vector3dVector(colors)
    scene_part = ScenePart.from_open3d(pcd, voxel_size=1.0, max_color_value=255.0)
    assert len(scene_part._cpp_object.primitives) > 0


@pytest.mark.open3d
def test_scene_part_from_open3d_points_only():
    points = np.array(
        [
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [1.0, 1.0, 0.0],
        ]
    )
    pcd = o3d.geometry.PointCloud()
    pcd.points = o3d.utility.Vector3dVector(points)

    scene_part = ScenePart.from_open3d(pcd, voxel_size=1.0)
    assert len(scene_part._cpp_object.primitives) > 0


@pytest.mark.open3d
def test_scene_part_from_open3d_with_colors_and_normals():
    points = np.array(
        [
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [1.0, 1.0, 0.0],
        ]
    )
    normals = np.array([[0.0, 0.0, 1.0]] * 4)
    colors = np.array(
        [
            [255.0, 0.0, 0.0],
            [0.0, 255.0, 0.0],
            [0.0, 0.0, 255.0],
            [255.0, 255.0, 0.0],
        ]
    )
    pcd = o3d.geometry.PointCloud()
    pcd.points = o3d.utility.Vector3dVector(points)
    pcd.normals = o3d.utility.Vector3dVector(normals)
    pcd.colors = o3d.utility.Vector3dVector(colors)

    scene_part = ScenePart.from_open3d(pcd, voxel_size=1.0, max_color_value=255.0)

    assert len(scene_part._cpp_object.primitives) > 0


@pytest.mark.open3d
def test_scene_part_from_open3d_defaults_max_color_value_zero():
    points = np.array(
        [
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
        ]
    )
    colors = np.array(
        [
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 1.0],
        ]
    )
    pcd = o3d.geometry.PointCloud()
    pcd.points = o3d.utility.Vector3dVector(points)
    pcd.colors = o3d.utility.Vector3dVector(colors)

    scene_part = ScenePart.from_open3d(pcd, voxel_size=1.0)

    assert len(scene_part._cpp_object.primitives) > 0


@pytest.mark.open3d
def test_scene_part_from_open3d_rejects_empty_point_cloud():
    pcd = o3d.geometry.PointCloud()
    pcd.points = o3d.utility.Vector3dVector(np.empty((0, 3)))

    with pytest.raises(ValueError, match="must contain at least one row"):
        ScenePart.from_open3d(pcd, voxel_size=1.0)


@pytest.mark.open3d
def test_scene_part_from_open3d_rejects_non_point_cloud():
    mesh = o3d.geometry.LineSet()

    with pytest.raises(TypeError, match="open3d.geometry.PointCloud"):
        ScenePart.from_open3d(mesh, voxel_size=1.0)


def test_scene_part_from_o3d_mesh_file(o3d_mesh_file):
    """Test creating a scene part from an Open3D mesh file."""
    geometry = o3d.io.read_triangle_mesh(str(o3d_mesh_file))
    scene_part = ScenePart.from_open3d(geometry)
    assert len(scene_part._cpp_object.primitives) > 0


def test_scene_part_from_o3d_mesh_with_up_axis_y(o3d_mesh_file):
    geometry = o3d.io.read_triangle_mesh(str(o3d_mesh_file))
    scene_part = ScenePart.from_open3d(geometry, up_axis="y")
    assert len(scene_part._cpp_object.primitives) > 0


@pytest.mark.open3d
def test_scene_part_from_o3d_mesh_rejects_invalid_up_axis():
    vertices = np.array(
        [
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
        ],
        dtype=np.float64,
    )
    triangles = np.array([[0, 1, 2]], dtype=np.int32)

    mesh = o3d.geometry.TriangleMesh()
    mesh.vertices = o3d.utility.Vector3dVector(vertices)
    mesh.triangles = o3d.utility.Vector3iVector(triangles)
    with pytest.raises(ValueError, match="up_axis"):
        ScenePart.from_open3d(mesh, up_axis="x")


@pytest.mark.open3d
def test_scene_part_from_o3d_mesh_rejects_empty_vertices():
    mesh = o3d.geometry.TriangleMesh()
    mesh.vertices = o3d.utility.Vector3dVector(np.empty((0, 3), dtype=np.float64))
    mesh.triangles = o3d.utility.Vector3iVector(np.array([[0, 1, 2]], dtype=np.int32))

    with pytest.raises(ValueError, match="must contain at least one row"):
        ScenePart.from_open3d(mesh)


@pytest.mark.open3d
def test_scene_part_from_o3d_mesh_rejects_no_triangles():
    mesh = o3d.geometry.TriangleMesh()
    mesh.vertices = o3d.utility.Vector3dVector(
        np.array(
            [
                [0.0, 0.0, 0.0],
                [1.0, 0.0, 0.0],
                [0.0, 1.0, 0.0],
            ],
            dtype=np.float64,
        )
    )
    mesh.triangles = o3d.utility.Vector3iVector(np.empty((0, 3), dtype=np.int32))

    with pytest.raises(ValueError, match="must contain at least one row"):
        ScenePart.from_open3d(mesh)


@pytest.mark.open3d
def test_scene_part_from_o3d_mesh_accepts_vertex_normals_and_colors(o3d_mesh_file):
    geometry = o3d.io.read_triangle_mesh(str(o3d_mesh_file))

    n_vertices = np.asarray(geometry.vertices).shape[0]
    normals = np.tile(np.array([[0.0, 0.0, 1.0]], dtype=np.float64), (n_vertices, 1))
    colors = np.tile(np.array([[1.0, 0.0, 0.0]], dtype=np.float64), (n_vertices, 1))

    geometry.vertex_normals = o3d.utility.Vector3dVector(normals)
    geometry.vertex_colors = o3d.utility.Vector3dVector(colors)

    scene_part = ScenePart.from_open3d(geometry)
    assert len(scene_part._cpp_object.primitives) > 0


@pytest.mark.open3d
def test_scene_part_from_o3d_mesh_accepts_triangle_normals(o3d_mesh_file):
    geometry = o3d.io.read_triangle_mesh(str(o3d_mesh_file))

    n_triangles = np.asarray(geometry.triangles).shape[0]
    triangle_normals = np.tile(
        np.array([[0.0, 0.0, 1.0]], dtype=np.float64), (n_triangles, 1)
    )

    geometry.triangle_normals = o3d.utility.Vector3dVector(triangle_normals)

    scene_part = ScenePart.from_open3d(geometry)
    assert len(scene_part._cpp_object.primitives) > 0


@pytest.mark.open3d
def test_scene_part_from_o3d_mesh_accepts_triangle_uvs(o3d_mesh_file):
    geometry = o3d.io.read_triangle_mesh(str(o3d_mesh_file))

    n_triangles = np.asarray(geometry.triangles).shape[0]
    triangle_uvs = np.tile(
        np.array(
            [
                [0.0, 0.0],
                [1.0, 0.0],
                [0.0, 1.0],
            ],
            dtype=np.float64,
        ),
        (n_triangles, 1),
    )

    geometry.triangle_uvs = o3d.utility.Vector2dVector(triangle_uvs)

    scene_part = ScenePart.from_open3d(geometry)
    assert len(scene_part._cpp_object.primitives) > 0


@pytest.mark.open3d
def test_scene_part_from_o3d_mesh_accepts_all_supported_mesh_attributes(o3d_mesh_file):
    geometry = o3d.io.read_triangle_mesh(str(o3d_mesh_file))

    n_vertices = np.asarray(geometry.vertices).shape[0]
    n_triangles = np.asarray(geometry.triangles).shape[0]

    vertex_normals = np.tile(
        np.array([[0.0, 0.0, 1.0]], dtype=np.float64), (n_vertices, 1)
    )
    triangle_normals = np.tile(
        np.array([[0.0, 1.0, 0.0]], dtype=np.float64), (n_triangles, 1)
    )
    colors = np.tile(np.array([[1.0, 0.0, 0.0]], dtype=np.float64), (n_vertices, 1))
    triangle_uvs = np.tile(
        np.array(
            [
                [0.0, 0.0],
                [1.0, 0.0],
                [0.0, 1.0],
            ],
            dtype=np.float64,
        ),
        (n_triangles, 1),
    )

    geometry.vertex_normals = o3d.utility.Vector3dVector(vertex_normals)
    geometry.triangle_normals = o3d.utility.Vector3dVector(triangle_normals)
    geometry.vertex_colors = o3d.utility.Vector3dVector(colors)
    geometry.triangle_uvs = o3d.utility.Vector2dVector(triangle_uvs)

    scene_part = ScenePart.from_open3d(geometry)
    assert len(scene_part._cpp_object.primitives) > 0


def test_survey_measurement_and_trajectory_positions_are_reproducible():
    groundplane = ScenePart.from_obj(
        "data/sceneparts/basic/groundplane/groundplane.obj"
    )
    cube = ScenePart.from_obj("data/sceneparts/toyblocks/sphere.obj")

    scanner0 = scanner_from_name("riegl_vz_400")
    platform0 = platform_from_name("tripod")

    fwf_settings = FullWaveformSettings(
        bin_size=0.1 * units.ns,
    )

    scanner_settings = ScannerSettings(
        pulse_frequency=300_000 * units.Hz,
        vertical_resolution=0.03 * units.deg,
        horizontal_resolution=0.03 * units.deg,
        min_vertical_angle=-40 * units.deg,
        max_vertical_angle=60 * units.deg,
    )

    def run_survey(scene, scanner, platform):
        survey = Survey(
            scanner=scanner,
            platform=platform,
            scene=scene,
            full_waveform_settings=fwf_settings,
        )
        survey.add_leg(
            x=0,
            y=-10,
            z=0,
            scanner_settings=scanner_settings,
            rotation_start_angle=-45 * units.deg,
            rotation_stop_angle=45 * units.deg,
        )
        return survey.run()

    scene_0 = StaticScene([groundplane, cube])
    meas0, traj0 = run_survey(scene_0, scanner0, platform0)

    scene_1 = StaticScene([copy.deepcopy(groundplane), copy.deepcopy(cube)])
    meas1, traj1 = run_survey(
        scene_1,
        copy.deepcopy(scanner0),
        copy.deepcopy(platform0),
    )

    scene_2 = copy.deepcopy(scene_0)
    meas2, traj2 = run_survey(
        scene_2,
        copy.deepcopy(scanner0),
        copy.deepcopy(platform0),
    )

    assert len(meas0) == len(meas1) == len(meas2)
    assert len(traj0) == len(traj1) == len(traj2)

    assert np.allclose(meas0["position"][0], meas1["position"][0], rtol=1e-1, atol=1e-1)
    assert np.allclose(meas0["position"][0], meas2["position"][0], rtol=1e-1, atol=1e-1)
    assert np.allclose(traj0["position"][0], traj1["position"][0], rtol=1e-1, atol=1e-1)
    assert np.allclose(traj0["position"][0], traj2["position"][0], rtol=1e-1, atol=1e-1)


def test_take_vis_buffer_from_scene_part():
    part = ScenePart.from_xml("data/scenes/toyblocks/toyblocks_scene.xml", id=0)
    buffers = part._get_visualization_buffers()
    triangle_vertices = np.asarray(buffers.triangle_vertices, dtype=np.float32)
    triangle_indices = np.asarray(buffers.triangle_indices, dtype=np.int32)

    assert triangle_vertices.shape[0] > 0
    assert triangle_vertices.shape[1] == 3
    assert triangle_indices.shape[0] > 0


def test_scene_show_fails_wo_finalisation():
    scene = StaticScene()
    with pytest.raises(
        RuntimeError, match="The scene must be finalized before it can be visualized."
    ):
        scene.show()


def test_change_sp_id():
    part = ScenePart.from_xml("data/scenes/toyblocks/toyblocks_scene.xml", id=0)
    assert part.id == 0
    part.id = 1
    assert part.id == 1

    part2 = ScenePart.from_obj("data/sceneparts/toyblocks/cylinder.obj")
    assert part2.id is None
    part2.id = 5
    assert part2.id == 5


def test_provide_incorrect_id_type():
    with pytest.raises(ValidationError):
        ScenePart.from_obj("data/sceneparts/toyblocks/cylinder.obj", id="not_an_int")
    with pytest.raises(ValidationError):
        ScenePart.from_obj("data/sceneparts/toyblocks/cylinder.obj", id=3.14)


def test_read_xyz_w_id(xyz_file_comma):
    part = ScenePart.from_xyz(str(xyz_file_comma), separator=",", voxel_size=1.0, id=42)
    assert part.id == 42


def test_read_xyzs_w_id(xyz_parts_dir):
    parts = ScenePart.from_xyzs(
        str(xyz_parts_dir / "part[12].xyz"), voxel_size=1.0, shared_id=99
    )
    assert len(parts) > 1
    assert all(part.id == 99 for part in parts)


def test_read_obj_w_id():
    part = ScenePart.from_obj("data/sceneparts/toyblocks/cylinder.obj", id=7)
    assert part.id == 7


def test_read_objs_w_id():
    parts = ScenePart.from_objs("data/sceneparts/basic/**/*.obj", shared_id=13)
    assert all(part.id == 13 for part in parts)


def test_read_vox_w_id():
    part = ScenePart.from_vox(
        "data/test/semitransparent_voxels.vox", intersection_mode="transmittive", id=21
    )
    assert part.id == 21


def test_read_tiff_w_id():
    part = ScenePart.from_tiff("data/test/dem_hd_sub.tif", id=55)
    assert part.id == 55


def test_read_tiffs_w_id():
    parts = ScenePart.from_tiffs("data/test/dem_hd_sub.tif", shared_id=88)
    assert all(part.id == 88 for part in parts)


def test_read_numpy_w_id():
    points = np.array(
        [
            [0.0, 0.0, 0.0, 255, 0, 0],
            [1.0, 0.0, 0.0, 0, 255, 0],
            [0.0, 1.0, 0.0, 0, 0, 255],
            [1.0, 1.0, 0.0, 255, 255, 0],
        ]
    )
    scene_part = ScenePart.from_numpy_array(
        points,
        voxel_size=1.0,
        max_color_value=255.0,
        rgb_file_columns=[3, 4, 5],
        default_normal=[0.0, 0.0, 1.0],
        id=123,
    )
    assert scene_part.id == 123


def test_read_o3d_pc_w_id():
    points = np.array(
        [
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [1.0, 1.0, 0.0],
        ]
    )
    colors = np.array(
        [
            [255, 0, 0],
            [0, 255, 0],
            [0, 0, 255],
            [255, 255, 0],
        ]
    )
    pcd = o3d.geometry.PointCloud()
    pcd.points = o3d.utility.Vector3dVector(points)
    pcd.colors = o3d.utility.Vector3dVector(colors)
    scene_part = ScenePart.from_open3d(
        pcd, voxel_size=1.0, max_color_value=255.0, id=456
    )
    assert scene_part.id == 456


def test_read_o3d_mesh_w_id(o3d_mesh_file):
    geometry = o3d.io.read_triangle_mesh(str(o3d_mesh_file))
    scene_part = ScenePart.from_open3d(geometry, id=789)
    assert scene_part.id == 789


def test_original_bbox_wo_finalisation():
    part = ScenePart.from_xml("data/scenes/toyblocks/toyblocks_scene.xml", id="0")
    scene = StaticScene(scene_parts=[part])
    with pytest.raises(
        RuntimeError,
        match="The original bounding box is not available before the scene is finalized",
    ):
        _ = scene.original_bbox


def test_scene_finalization_w_finalisation():
    part = ScenePart.from_xml("data/scenes/toyblocks/toyblocks_scene.xml", id="0")
    scene = StaticScene(scene_parts=[part])
    scene._finalize()
    orig_bbox = scene.original_bbox
    assert orig_bbox is not None
    assert orig_bbox.centroid.shape == (3,)


def test_npy_beam_origin_in_scene_coordinates():
    survey = Survey.from_xml("data/surveys/toyblocks/tls_toyblocks.xml")
    assert np.any(np.asarray(survey.scene._cpp_object.shift) != 0)

    points, _ = survey.run(
        format=OutputFormat.NPY, execution_settings=ExecutionSettings(num_threads=1)
    )
    assert points.shape[0] > 0

    # beam_origin must share the coordinate system of position
    reconstructed = (
        points["beam_origin"]
        + points["beam_direction"] * points["distance"][:, np.newaxis]
    )
    np.testing.assert_allclose(reconstructed, points["position"], atol=1e-6)


@pytest.mark.parametrize("value", [-0.1, 1.1, float("nan"), float("inf")])
def test_material_rejects_invalid_ks(value):
    with pytest.raises(ValueError):
        Material(ks=value)
    material = Material()
    with pytest.raises(ValueError):
        material.ks = value
    assert material.ks == 0
