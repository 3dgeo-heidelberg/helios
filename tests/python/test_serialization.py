import copy
import json
import os
import shutil
import struct
from pathlib import Path

import numpy as np
import pooch
import pytest
import yaml

import doiggie
from doiggie.license import License, LicenseIdentifier, LicenseIdentifierScheme

import helios
import helios.serialization as serialization
from helios.platforms import DynamicPlatformSettings, Platform, TrajectorySettings
from helios.serialization import _MIGRATIONS, register_migration
from helios.scanner import Scanner
from helios.scene import DynamicScene, Material, ScenePart, StaticScene
from helios.settings import ExecutionSettings, OutputFormat, ProgressBarStrategy
from helios.survey import Survey
from helios.utils import add_asset_directory, get_asset_directories, set_rng_seed
from helios.validation import Model


class SerializationLeaf(Model):
    value: int = 0


class SerializationRoot(Model):
    leaf: SerializationLeaf = SerializationLeaf()
    label: str = "default"
    values: tuple[int, ...] = (1, 2, 3)


class HookedFilenameRoot(Model):
    leaf: SerializationLeaf = SerializationLeaf()

    def _serialization_filename(self) -> str:
        return "custom_root.yaml"


class OperationModel(Model):
    value: int = 0

    @classmethod
    def make(cls):
        return cls()


class RecursivePayloadModel(Model):
    payload: object = None


@pytest.mark.parametrize("version", ["2.2.2", "3.0.0a2"])
def test_serialization_schema_git_reference_uses_clean_version_tag(version):
    assert serialization._serialization_schema_git_reference(version) == f"v{version}"


@pytest.mark.parametrize(
    "version",
    ["3.0.0a3.dev184+gc4b3ea39f", "2.2.2+dirty"],
)
def test_serialization_schema_git_reference_uses_main_for_unclean_version(version):
    assert serialization._serialization_schema_git_reference(version) == "main"


def test_replace_nonfinite_values_recursively_replaces_nonfinite_floats():
    value = {
        "finite": 1.5,
        "nested": [float("nan"), {"positive_inf": float("inf")}],
        "tuple": (float("-inf"), "unchanged"),
    }

    result = serialization.replace_nonfinite_values(value, replacement="nonfinite")

    assert result == {
        "finite": 1.5,
        "nested": ["nonfinite", {"positive_inf": "nonfinite"}],
        "tuple": ("nonfinite", "unchanged"),
    }


def _build_manual_survey() -> Survey:
    scanner = Scanner.from_xml("data/scanners_tls.xml", scanner_id="riegl_vz400")
    platform = Platform.from_xml("data/platforms.xml", platform_id="tripod")
    scene = StaticScene(
        scene_parts=[ScenePart.from_obj("data/sceneparts/basic/box/box100.obj")]
    )
    survey = Survey(scanner=scanner, platform=platform, scene=scene, name="manual")
    survey.add_leg(
        x=0.0,
        y=0.0,
        z=0.0,
        pulse_frequency=2000,
        scan_angle="20 deg",
        head_rotation="10 deg/s",
        rotation_start_angle="0 deg",
        rotation_stop_angle="10 deg",
        scan_frequency=120,
    )
    return survey


def _build_xml_survey() -> Survey:
    return Survey.from_xml("data/test/serialization_survey.xml")


def _build_manual_dynamic_survey(scene: DynamicScene | None = None) -> Survey:
    scanner = Scanner.from_xml("data/scanners_tls.xml", scanner_id="riegl_vz400")
    platform = Platform.from_xml("data/platforms.xml", platform_id="tripod")
    scene = scene or DynamicScene.from_xml("data/scenes/dyn/dyn_cube_scene.xml")
    survey = Survey(scanner=scanner, platform=platform, scene=scene, name="dynamic")
    survey.add_leg(
        x=-30,
        y=-30,
        z=0,
        force_on_ground=True,
        pulse_frequency=100000,
        scan_frequency=120,
        head_rotation="-10 deg/s",
        rotation_start_angle="340 deg",
        rotation_stop_angle="339 deg",
        min_vertical_angle="-40 deg",
        max_vertical_angle="60 deg",
    )
    return survey


def _run_survey_npy(survey: Survey):
    execution_settings = ExecutionSettings(num_threads=1)
    set_rng_seed(42)
    return survey.run(format=OutputFormat.NPY, execution_settings=execution_settings)


def _assert_point_cloud_equal(
    points: np.ndarray, loaded_points: np.ndarray, ignore_fields: tuple[str, ...] = ()
):
    if not ignore_fields:
        np.testing.assert_array_equal(points, loaded_points)
        return

    points_cmp = points.copy()
    loaded_points_cmp = loaded_points.copy()
    for field_name in ignore_fields:
        if field_name in points_cmp.dtype.names:
            points_cmp[field_name] = 0
            loaded_points_cmp[field_name] = 0

    np.testing.assert_array_equal(points_cmp, loaded_points_cmp)


def test_roundtrip_yaml_inline(tmp_path):
    root = DynamicPlatformSettings(
        trajectory_settings=TrajectorySettings(
            start_time=1.5, end_time=9.0, teleport_to_start=True
        ),
        speed_m_s=42.0,
        x=1.0,
        y=2.0,
        z=3.0,
    )

    yaml_path = tmp_path / "inline.yaml"
    written = root.to_yaml(yaml_path, shallow=False)
    assert written == yaml_path

    first_line = yaml_path.read_text(encoding="utf-8").splitlines()[0]
    assert first_line == (
        f"# yaml-language-server: $schema={serialization.SERIALIZATION_SCHEMA_URL}"
    )
    with yaml_path.open("r", encoding="utf-8") as handle:
        document = yaml.safe_load(handle)
    assert "$schema" not in document
    assert "model_ref" not in str(document["fields"]["trajectory_settings"])
    assert document["serialization_major_version"] == 2
    assert (
        document["serialization_minor_version"]
        == serialization.SERIALIZATION_FORMAT_MINOR_VERSION
    )

    loaded = DynamicPlatformSettings.from_yaml(yaml_path)
    assert loaded.speed_m_s == 42.0
    assert loaded.trajectory_settings.start_time == 1.5
    assert loaded.trajectory_settings.end_time == 9.0
    assert loaded.trajectory_settings.teleport_to_start is True


def test_repr_json_matches_inline_yaml_without_writing_files(tmp_path):
    root = SerializationRoot(
        leaf=SerializationLeaf(value=7),
        label="rich display",
        values=(4, 5, 6),
    )

    document = root._repr_json_()

    assert list(tmp_path.iterdir()) == []
    assert "model_ref" not in str(document)
    assert "$schema" not in document
    assert json.loads(json.dumps(document)) == document

    yaml_path = root.to_yaml(tmp_path / "root.yaml", shallow=False)
    with yaml_path.open("r", encoding="utf-8") as handle:
        assert yaml.safe_load(handle) == document


def test_repr_json_preserves_yaml_serializable_guard():
    model = SerializationLeaf(value=9)
    model._yaml_serializable = False

    with pytest.raises(RuntimeError, match="implicitly constructed"):
        model._repr_json_()


def test_roundtrip_yaml_shallow_with_references(tmp_path):
    root = DynamicPlatformSettings(
        trajectory_settings=TrajectorySettings(
            start_time=2.0, end_time=8.0, teleport_to_start=False
        ),
        speed_m_s=33.0,
        x=7.0,
        y=8.0,
        z=9.0,
    )

    root_yaml = root.to_yaml(tmp_path, shallow=True)
    assert root_yaml == tmp_path / "dynamicplatformsettings.yaml"

    with root_yaml.open("r", encoding="utf-8") as handle:
        document = yaml.safe_load(handle)
    trajectory_ref = document["fields"]["trajectory_settings"]["model_ref"]
    trajectory_path = tmp_path / trajectory_ref
    assert trajectory_path.exists()
    with trajectory_path.open("r", encoding="utf-8") as handle:
        trajectory_document = yaml.safe_load(handle)
    assert trajectory_path.read_text(encoding="utf-8").startswith(
        f"# yaml-language-server: $schema={serialization.SERIALIZATION_SCHEMA_URL}\n"
    )
    assert "$schema" not in trajectory_document

    loaded = DynamicPlatformSettings.from_yaml(root_yaml)
    assert loaded.speed_m_s == 33.0
    assert loaded.trajectory_settings.start_time == 2.0
    assert loaded.trajectory_settings.end_time == 8.0
    assert loaded.trajectory_settings.teleport_to_start is False


def test_serialization_filename_hook_is_used(tmp_path):
    root = HookedFilenameRoot(leaf=SerializationLeaf(value=3))

    root_yaml = root.to_yaml(tmp_path, shallow=True)
    assert root_yaml == tmp_path / "custom_root.yaml"
    assert root_yaml.exists()


def test_invalid_yaml_fails_schema_validation(tmp_path):
    yaml_path = tmp_path / "invalid.yaml"
    with yaml_path.open("w", encoding="utf-8") as handle:
        yaml.safe_dump(
            {
                "serialization_major_version": 2,
                "serialization_minor_version": 0,
                "fields": {},
            },
            handle,
        )

    with pytest.raises(ValueError, match="Invalid YAML serialization format"):
        DynamicPlatformSettings.from_yaml(yaml_path)


def test_from_yaml_raises_for_missing_file(tmp_path):
    missing = tmp_path / "does_not_exist.yaml"
    with pytest.raises(FileNotFoundError, match="YAML file not found"):
        DynamicPlatformSettings.from_yaml(missing)


def test_to_yaml_existing_non_yaml_path_gets_yaml_suffix(tmp_path):
    root = DynamicPlatformSettings(
        trajectory_settings=TrajectorySettings(
            start_time=1.0, end_time=2.0, teleport_to_start=False
        ),
        speed_m_s=15.0,
        x=0.0,
        y=0.0,
        z=0.0,
    )
    existing_non_yaml = tmp_path / "target.txt"
    existing_non_yaml.write_text("placeholder", encoding="utf-8")

    written = root.to_yaml(existing_non_yaml, shallow=False)
    assert written == tmp_path / "target.yaml"
    assert written.exists()


def test_to_bundle_errors_if_target_path_is_file(tmp_path):
    bundle_target = tmp_path / "bundle_target"
    bundle_target.write_text("not a directory", encoding="utf-8")

    with pytest.raises(ValueError, match="Bundle path must be a directory"):
        SerializationLeaf(value=5).to_bundle(bundle_target)


def test_register_migration_registers_and_rejects_negative_minor_version():
    with pytest.raises(ValueError, match="must be non-negative"):
        register_migration(-1)

    previous = dict(_MIGRATIONS)
    try:

        @register_migration(9999)
        def _dummy_migration(document):
            migrated = dict(document)
            migrated["serialization_minor_version"] = (
                migrated["serialization_minor_version"] + 1
            )
            return migrated

        assert _MIGRATIONS[9999] is _dummy_migration
    finally:
        _MIGRATIONS.clear()
        _MIGRATIONS.update(previous)


def test_inline_cycle_detection_raises_for_non_shallow_serialization(tmp_path):
    model = RecursivePayloadModel()
    model.payload = model

    with pytest.raises(ValueError, match="Detected cyclic model graph"):
        model.to_yaml(tmp_path / "recursive.yaml", shallow=False)

    with pytest.raises(ValueError, match="Detected cyclic model graph"):
        model._repr_json_()


def test_load_model_from_file_uses_cache(tmp_path):
    yaml_path = DynamicPlatformSettings().to_yaml(
        tmp_path / "settings.yaml", shallow=False
    )
    context = serialization._DeserializationContext()

    first = serialization._load_model_from_file(yaml_path, context)
    second = serialization._load_model_from_file(yaml_path, context)

    assert first is second


def test_from_yaml_raises_for_cyclic_model_references(tmp_path):
    dynamic_yaml = tmp_path / "dynamic.yaml"
    platform_yaml = tmp_path / "platform.yaml"

    platform_doc = {
        "serialization_major_version": 2,
        "serialization_minor_version": 0,
        "model_class": "helios.platforms.Platform",
        "fields": {"platform_settings": {"model_ref": dynamic_yaml.name}},
    }
    dynamic_doc = {
        "serialization_major_version": 2,
        "serialization_minor_version": 0,
        "model_class": "helios.platforms.DynamicPlatformSettings",
        "fields": {"trajectory_settings": {"model_ref": platform_yaml.name}},
    }

    platform_yaml.write_text(
        yaml.safe_dump(platform_doc, sort_keys=False), encoding="utf-8"
    )
    dynamic_yaml.write_text(
        yaml.safe_dump(dynamic_doc, sort_keys=False), encoding="utf-8"
    )

    with pytest.raises(ValueError, match="Cyclic model reference detected"):
        Platform.from_yaml(platform_yaml)


def test_from_yaml_raises_for_non_mapping_yaml_document(tmp_path):
    yaml_path = tmp_path / "list.yaml"
    yaml_path.write_text("- 1\n- 2\n", encoding="utf-8")

    with pytest.raises(ValueError, match="Expected YAML document object"):
        DynamicPlatformSettings.from_yaml(yaml_path)


def test_deserialize_model_from_yaml_rejects_non_instance_result(tmp_path, monkeypatch):
    yaml_path = tmp_path / "dummy.yaml"
    yaml_path.write_text("{}", encoding="utf-8")

    monkeypatch.setattr(
        serialization, "_load_model_from_file", lambda *_args, **_kw: []
    )
    with pytest.raises(
        TypeError,
        match="Expected YAML to deserialize into DynamicPlatformSettings, got list",
    ):
        serialization.deserialize_model_from_yaml(DynamicPlatformSettings, yaml_path)


def test_binary_deserialization_requires_existing_loader(tmp_path):
    yaml_path = tmp_path / "platform_binary.yaml"
    yaml_path.write_text(
        yaml.safe_dump(
            {
                "serialization_major_version": 2,
                "serialization_minor_version": 0,
                "model_class": "helios.platforms.Platform",
                "fields": {},
                "binary": {"method": "from_binary", "path": "platform.bin"},
            },
            sort_keys=False,
        ),
        encoding="utf-8",
    )

    with pytest.raises(ValueError, match="Binary method 'from_binary' not found"):
        Platform.from_yaml(yaml_path)


def test_binary_deserialization_rejects_unknown_loader_method(tmp_path):
    yaml_path = tmp_path / "platform_binary_unknown.yaml"
    yaml_path.write_text(
        yaml.safe_dump(
            {
                "serialization_major_version": 2,
                "serialization_minor_version": 0,
                "model_class": "helios.platforms.Platform",
                "fields": {},
                "binary": {"method": "missing_loader", "path": "platform.bin"},
            },
            sort_keys=False,
        ),
        encoding="utf-8",
    )

    with pytest.raises(ValueError, match="Binary method 'missing_loader' not found"):
        Platform.from_yaml(yaml_path)


def test_provenance_deserialization_rejects_unknown_constructor(tmp_path):
    yaml_path = tmp_path / "settings_unknown_ctor.yaml"
    yaml_path.write_text(
        yaml.safe_dump(
            {
                "serialization_major_version": 2,
                "serialization_minor_version": 0,
                "model_class": "helios.platforms.DynamicPlatformSettings",
                "fields": {},
                "provenance": {
                    "constructor": {"method": "does_not_exist", "kwargs": {}}
                },
            },
            sort_keys=False,
        ),
        encoding="utf-8",
    )

    with pytest.raises(
        ValueError, match="Provenance constructor 'does_not_exist' not found"
    ):
        DynamicPlatformSettings.from_yaml(yaml_path)


def test_provenance_deserialization_rejects_operations_without_constructor(tmp_path):
    yaml_path = tmp_path / "settings_ops_without_ctor.yaml"
    yaml_path.write_text(
        yaml.safe_dump(
            {
                "serialization_major_version": 2,
                "serialization_minor_version": 0,
                "model_class": "helios.platforms.DynamicPlatformSettings",
                "fields": {},
                "provenance": {"operations": [{"method": "rotate", "kwargs": {}}]},
            },
            sort_keys=False,
        ),
        encoding="utf-8",
    )

    with pytest.raises(ValueError, match="Cannot replay provenance operations"):
        DynamicPlatformSettings.from_yaml(yaml_path)


def test_deserialize_model_document_rejects_missing_provenance_operation_method(
    tmp_path,
):
    document = {
        "serialization_major_version": 2,
        "serialization_minor_version": 0,
        "model_class": f"{OperationModel.__module__}.{OperationModel.__qualname__}",
        "fields": {},
        "provenance": {
            "constructor": {"method": "make", "kwargs": {}},
            "operations": [{"method": "missing_method", "kwargs": {}}],
        },
    }

    with pytest.raises(
        ValueError, match="Provenance operation 'missing_method' not found"
    ):
        serialization._deserialize_model_document(
            document=document,
            expected_cls=None,
            source_dir=tmp_path,
            context=serialization._DeserializationContext(),
        )


def test_deserialize_model_document_rejects_invalid_class_identifier(tmp_path):
    document = {
        "serialization_major_version": 2,
        "serialization_minor_version": 0,
        "model_class": "InvalidClassName",
        "fields": {},
    }

    with pytest.raises(ValueError, match="Invalid model class identifier"):
        serialization._deserialize_model_document(
            document=document,
            expected_cls=None,
            source_dir=tmp_path,
            context=serialization._DeserializationContext(),
        )


def test_deserialize_model_document_rejects_unresolvable_class(tmp_path):
    document = {
        "serialization_major_version": 2,
        "serialization_minor_version": 0,
        "model_class": "helios.platforms.DoesNotExist",
        "fields": {},
    }

    with pytest.raises(ValueError, match="Cannot resolve model class"):
        serialization._deserialize_model_document(
            document=document,
            expected_cls=None,
            source_dir=tmp_path,
            context=serialization._DeserializationContext(),
        )


def test_deserialize_model_document_rejects_non_model_class(tmp_path):
    document = {
        "serialization_major_version": 2,
        "serialization_minor_version": 0,
        "model_class": "helios.platforms.Printable",
        "fields": {},
    }

    with pytest.raises(TypeError, match="is not a Model subclass"):
        serialization._deserialize_model_document(
            document=document,
            expected_cls=None,
            source_dir=tmp_path,
            context=serialization._DeserializationContext(),
        )


def test_deserialize_model_document_rejects_incompatible_expected_type(tmp_path):
    document = {
        "serialization_major_version": 2,
        "serialization_minor_version": 0,
        "model_class": "helios.platforms.PlatformSettings",
        "fields": {},
    }

    with pytest.raises(
        TypeError, match="is not compatible with DynamicPlatformSettings"
    ):
        serialization._deserialize_model_document(
            document=document,
            expected_cls=DynamicPlatformSettings,
            source_dir=tmp_path,
            context=serialization._DeserializationContext(),
        )


def test_apply_migrations_raises_if_migration_missing(monkeypatch):
    previous_minor = serialization.SERIALIZATION_FORMAT_MINOR_VERSION
    previous = dict(serialization._MIGRATIONS)
    monkeypatch.setattr(serialization, "SERIALIZATION_FORMAT_MINOR_VERSION", 1)
    serialization._MIGRATIONS.clear()
    try:
        with pytest.raises(
            ValueError, match="No migration available from minor version 0"
        ):
            serialization._apply_migrations(
                {
                    "serialization_major_version": 2,
                    "serialization_minor_version": 0,
                    "model_class": "helios.scanner.Scanner",
                    "fields": {},
                },
                None,
            )
    finally:
        monkeypatch.setattr(
            serialization, "SERIALIZATION_FORMAT_MINOR_VERSION", previous_minor
        )
        serialization._MIGRATIONS.clear()
        serialization._MIGRATIONS.update(previous)


def test_apply_migrations_rejects_invalid_major_version_from_migration(monkeypatch):
    previous_minor = serialization.SERIALIZATION_FORMAT_MINOR_VERSION
    previous = dict(serialization._MIGRATIONS)
    monkeypatch.setattr(serialization, "SERIALIZATION_FORMAT_MINOR_VERSION", 1)
    serialization._MIGRATIONS.clear()

    @register_migration(0)
    def _invalid_major(document):
        migrated = dict(document)
        migrated["serialization_major_version"] = 99
        migrated["serialization_minor_version"] = 1
        return migrated

    try:
        with pytest.raises(ValueError, match="Invalid migration result: expected"):
            serialization._apply_migrations(
                {
                    "serialization_major_version": 2,
                    "serialization_minor_version": 0,
                    "model_class": "helios.scanner.Scanner",
                    "fields": {},
                },
                None,
            )
    finally:
        monkeypatch.setattr(
            serialization, "SERIALIZATION_FORMAT_MINOR_VERSION", previous_minor
        )
        serialization._MIGRATIONS.clear()
        serialization._MIGRATIONS.update(previous)


def test_apply_migrations_rejects_non_increasing_minor_version(monkeypatch):
    previous_minor = serialization.SERIALIZATION_FORMAT_MINOR_VERSION
    previous = dict(serialization._MIGRATIONS)
    monkeypatch.setattr(serialization, "SERIALIZATION_FORMAT_MINOR_VERSION", 1)
    serialization._MIGRATIONS.clear()

    @register_migration(0)
    def _non_increasing_minor(document):
        migrated = dict(document)
        migrated["serialization_minor_version"] = 0
        return migrated

    try:
        with pytest.raises(ValueError, match="serialization_minor_version > 0"):
            serialization._apply_migrations(
                {
                    "serialization_major_version": 2,
                    "serialization_minor_version": 0,
                    "model_class": "helios.scanner.Scanner",
                    "fields": {},
                },
                None,
            )
    finally:
        monkeypatch.setattr(
            serialization, "SERIALIZATION_FORMAT_MINOR_VERSION", previous_minor
        )
        serialization._MIGRATIONS.clear()
        serialization._MIGRATIONS.update(previous)


def test_clone_and_deepcopy_keep_provenance():
    obj = SerializationLeaf(value=9)
    obj._yaml_serializable = False
    obj._set_constructor_provenance("from_example", "path", path=Path("example.dat"))
    obj._append_operation_provenance("shift", x=1)

    cloned = obj.clone()
    copied = copy.deepcopy(obj)

    assert cloned._provenance == obj._provenance
    assert copied._provenance == obj._provenance
    assert cloned._provenance is not obj._provenance
    assert copied._provenance is not obj._provenance
    assert cloned._primary_filename == Path("example.dat")
    assert copied._primary_filename == Path("example.dat")
    assert cloned._yaml_serializable is False
    assert copied._yaml_serializable is False


def test_constructor_provenance_without_primary_filename():
    obj = SerializationLeaf(value=9)

    obj._set_constructor_provenance("from_example", None, value=9)

    assert not hasattr(obj, "_primary_filename")
    assert obj._provenance["constructor"]["kwargs"] == {"value": 9}


def test_scene_part_filename_is_read_only():
    part = ScenePart.from_obj("data/sceneparts/toyblocks/cylinder.obj")

    assert part.filename.name == "cylinder.obj"
    with pytest.raises(AttributeError):
        part.filename = Path("replacement.obj")


def test_scenepart_transform_provenance_roundtrip(tmp_path):
    part = ScenePart.from_obj("data/sceneparts/basic/box/box100.obj")
    part.translate([1.0, 2.0, 3.0]).scale(1.2).rotate(axis=[0, 0, 1], angle=np.pi / 8)

    yaml_path = part.to_yaml(tmp_path / "scenepart.yaml", shallow=False)
    loaded = ScenePart.from_yaml(yaml_path)

    assert loaded._provenance["constructor"]["method"] == "from_obj"
    assert [op["method"] for op in loaded._provenance["operations"]] == [
        "translate",
        "scale",
        "rotate",
    ]
    np.testing.assert_allclose(loaded.bbox.bounds[0], part.bbox.bounds[0], atol=1e-8)
    np.testing.assert_allclose(loaded.bbox.bounds[1], part.bbox.bounds[1], atol=1e-8)


def test_static_scene_yaml_roundtrip(tmp_path):
    scene = StaticScene(
        scene_parts=[ScenePart.from_obj("data/sceneparts/basic/box/box100.obj")]
    )

    root_yaml = scene.to_yaml(tmp_path, shallow=True)
    with root_yaml.open("r", encoding="utf-8") as handle:
        document = yaml.safe_load(handle)

    assert "binary" not in document

    loaded = StaticScene.from_yaml(root_yaml)
    scene._finalize()
    loaded._finalize()
    assert len(scene._cpp_object.primitives) == len(loaded._cpp_object.primitives)


def test_dynamic_scene_yaml_roundtrip_replays_only_xml_provenance(tmp_path):
    scene = DynamicScene.from_xml("data/scenes/dyn/dyn_cube_scene.xml")
    scene._claim_for_playback()
    scene._consume_after_playback()

    yaml_path = scene.to_yaml(tmp_path / "dynamic_scene.yaml", shallow=False)
    with yaml_path.open("r", encoding="utf-8") as handle:
        document = yaml.safe_load(handle)

    assert document["serialization_major_version"] == 2
    assert (
        document["serialization_minor_version"]
        == serialization.SERIALIZATION_FORMAT_MINOR_VERSION
    )
    assert document["model_class"] == "helios.scene.DynamicScene"
    assert document["fields"] == {}
    assert document["provenance"] == {
        "constructor": {
            "method": "from_xml",
            "kwargs": {"scene_file": "data/scenes/dyn/dyn_cube_scene.xml"},
        },
        "operations": [],
    }
    assert "binary" not in document
    assert "playback" not in str(document).lower()
    assert "consumed" not in str(document).lower()

    loaded = DynamicScene.from_yaml(yaml_path)
    assert isinstance(loaded, DynamicScene)
    assert loaded._playback_state().name == "FRESH"
    assert loaded._cpp_object is not scene._cpp_object

    survey = _build_manual_dynamic_survey(loaded)
    points, trajectory = survey.run(
        format=OutputFormat.NPY,
        execution_settings=ExecutionSettings(
            num_threads=1, progressbar=ProgressBarStrategy.NONE
        ),
    )
    assert points.shape[0] > 0
    assert trajectory.shape[0] > 0


@pytest.mark.parametrize("shallow", [False, True])
def test_manual_dynamic_survey_yaml_roundtrip(tmp_path, shallow: bool):
    survey = _build_manual_dynamic_survey()
    yaml_path = survey.to_yaml(
        tmp_path / f"dynamic_survey_{shallow}.yaml", shallow=shallow
    )

    with yaml_path.open("r", encoding="utf-8") as handle:
        survey_document = yaml.safe_load(handle)
    serialized_scene = survey_document["fields"]["scene"]
    if shallow:
        scene_yaml = tmp_path / serialized_scene["model_ref"]
        with scene_yaml.open("r", encoding="utf-8") as handle:
            scene_document = yaml.safe_load(handle)
    else:
        scene_document = serialized_scene

    assert scene_document["model_class"] == "helios.scene.DynamicScene"
    assert scene_document["fields"] == {}
    assert scene_document["provenance"]["constructor"]["method"] == "from_xml"
    assert "binary" not in scene_document

    loaded = Survey.from_yaml(yaml_path)
    assert isinstance(loaded.scene, DynamicScene)
    assert loaded.scene._playback_state().name == "FRESH"
    assert loaded.scene._cpp_object is not survey.scene._cpp_object


def test_dynamic_xml_survey_yaml_uses_root_provenance(tmp_path):
    survey = Survey.from_xml("data/surveys/dyn/tls_dyn_cube.xml")
    yaml_path = survey.to_yaml(tmp_path / "dynamic_xml_survey.yaml", shallow=True)

    with yaml_path.open("r", encoding="utf-8") as handle:
        document = yaml.safe_load(handle)
    assert document["model_class"] == "helios.survey.Survey"
    assert document["provenance"]["constructor"] == {
        "method": "from_xml",
        "kwargs": {"survey_file": "data/surveys/dyn/tls_dyn_cube.xml"},
    }

    loaded = Survey.from_yaml(yaml_path)
    assert isinstance(loaded.scene, DynamicScene)
    assert loaded.scene._playback_state().name == "FRESH"
    assert loaded.scene._yaml_serializable is False
    with pytest.raises(RuntimeError, match="implicitly constructed"):
        loaded.scene.to_yaml(tmp_path / "implicit_dynamic_scene.yaml")


def test_dynamic_scene_non_binary_bundle_roundtrip(tmp_path, monkeypatch):
    scene = DynamicScene.from_xml("data/scenes/dyn/dyn_cube_scene.xml")
    bundle_dir = tmp_path / "dynamic_scene_bundle"
    root_yaml = scene.to_bundle(bundle_dir, binary=False)

    assert root_yaml.read_text(encoding="utf-8").startswith(
        f"# yaml-language-server: $schema={serialization.SERIALIZATION_SCHEMA_URL}\n"
    )
    with root_yaml.open("r", encoding="utf-8") as handle:
        document = yaml.safe_load(handle)
    bundled_scene_file = document["provenance"]["constructor"]["kwargs"]["scene_file"]
    assert bundled_scene_file == "dyn_cube_scene.xml"
    assert (bundle_dir / bundled_scene_file).exists()
    expected_sceneparts = ["groundplane.obj", "groundplane.mtl", "cube.obj", "cube.mtl"]
    for sp in expected_sceneparts:
        assert (bundle_dir / sp).exists()
    bundled_xml = (bundle_dir / bundled_scene_file).read_text(encoding="utf-8")
    assert 'value="groundplane.obj"' in bundled_xml
    assert 'value="cube.obj"' in bundled_xml
    assert "binary" not in document

    # Load the relocated bundle in isolation, so files missing from the bundle
    # cannot be resolved from the repository's "data" directory. The first
    # built-in asset directory is the cwd captured at import time (the repo
    # root), so chdir alone is not enough: replace it, keep the package dirs
    # (XSD schemas). monkeypatch restores everything after the test.
    relocated_bundle = bundle_dir.rename(tmp_path / "relocated_bundle")
    monkeypatch.chdir(tmp_path)
    builtin_dirs = [tmp_path, *helios.utils._builtin_asset_directories[1:]]
    monkeypatch.setattr(helios.utils, "_custom_asset_directories", [])
    monkeypatch.setattr(helios.utils, "_builtin_asset_directories", builtin_dirs)
    with pytest.raises(FileNotFoundError):
        DynamicScene.from_xml("data/scenes/dyn/dyn_cube_scene.xml")

    loaded = DynamicScene.from_bundle(relocated_bundle)
    assert isinstance(loaded, DynamicScene)
    assert loaded._playback_state().name == "FRESH"
    # from_bundle must not leak the bundle directory into the search path
    assert get_asset_directories() == builtin_dirs


def test_scene_xml_bundle_copies_matfile(tmp_path):
    scene_xml = tmp_path / "geotiff_matfile_scene.xml"
    scene_xml.write_text(
        """<?xml version="1.0" encoding="UTF-8"?>
<document>
    <!-- comment must survive bundling -->
    <scene id="geotiff_matfile_scene" name="GeoTiffMatfileScene">
        <part>
            <filter type="geotiffloader">
                <param type="string" key="filepath" value="data/sceneparts/basic/groundplane/groundplane.tif" />
                <param type="string" key="matfile" value="data/sceneparts/toyblocks/cube.mtl" />
                <param type="string" key="matname" value="Material.001" />
            </filter>
        </part>
    </scene>
</document>
""",
        encoding="utf-8",
    )
    scene = StaticScene.from_xml(scene_xml)
    bundle_dir = tmp_path / "bundle"
    scene.to_bundle(bundle_dir, binary=False)

    assert (bundle_dir / "groundplane.tif").exists()
    assert (bundle_dir / "cube.mtl").exists()
    bundled_xml = (bundle_dir / scene_xml.name).read_text(encoding="utf-8")
    assert 'value="groundplane.tif"' in bundled_xml
    assert 'value="cube.mtl"' in bundled_xml
    assert "comment must survive bundling" in bundled_xml


def test_scene_xml_bundle_rejects_efilepath(tmp_path):
    scene_xml = tmp_path / "efilepath_scene.xml"
    scene_xml.write_text(
        """<?xml version="1.0" encoding="UTF-8"?>
<document>
    <scene id="efilepath_scene" name="EFilePathScene">
        <part>
            <filter type="objloader">
                <param type="string" key="efilepath" value="data/sceneparts/toyblocks/cube.obj" />
            </filter>
        </part>
    </scene>
</document>
""",
        encoding="utf-8",
    )
    scene = StaticScene.from_xml(scene_xml)
    with pytest.raises(NotImplementedError, match="efilepath"):
        scene.to_bundle(tmp_path / "bundle", binary=False)


def test_dynamic_scene_binary_serialization_is_unavailable(tmp_path):
    scene = DynamicScene.from_xml("data/scenes/dyn/dyn_cube_scene.xml")
    assert not hasattr(scene, "to_binary")
    assert not hasattr(DynamicScene, "from_binary")

    with pytest.raises(NotImplementedError, match="Binary serialization.*DynamicScene"):
        scene.to_bundle(tmp_path / "dynamic_binary_bundle", binary=True)

    survey = _build_manual_dynamic_survey()
    with pytest.raises(NotImplementedError, match="Binary serialization.*DynamicScene"):
        survey.to_bundle(tmp_path / "dynamic_survey_binary_bundle", binary=True)


def test_from_binary_to_yaml_uses_provenance_reference(tmp_path):
    source = StaticScene(
        scene_parts=[ScenePart.from_obj("data/sceneparts/basic/box/box100.obj")]
    )
    binary_path = tmp_path / "scene.bin"
    source.to_binary(binary_path)

    loaded_from_binary = StaticScene.from_binary(binary_path)
    yaml_path = loaded_from_binary.to_yaml(tmp_path / "scene_from_binary.yaml")

    with yaml_path.open("r", encoding="utf-8") as handle:
        document = yaml.safe_load(handle)

    assert "binary" not in document
    assert document["provenance"]["constructor"]["method"] == "from_binary"
    assert document["fields"] == {}


def test_from_constructors_store_provenance():
    scanner = Scanner.from_xml("data/scanners_als.xml", scanner_id="leica_als50")
    platform = Platform.from_xml("data/platforms.xml", platform_id="tripod")
    survey = Survey.from_xml("data/surveys/toyblocks/als_toyblocks.xml")

    assert scanner._provenance["constructor"]["method"] == "from_xml"
    assert scanner._provenance["constructor"]["kwargs"]["scanner_id"] == "leica_als50"
    assert platform._provenance["constructor"]["method"] == "from_xml"
    assert platform._provenance["constructor"]["kwargs"]["platform_id"] == "tripod"
    assert survey._provenance["constructor"]["method"] == "from_xml"
    assert scanner._primary_filename.name == "scanners_als.xml"
    assert platform._primary_filename.name == "platforms.xml"
    assert survey._primary_filename.name == "als_toyblocks.xml"
    assert scanner._yaml_serializable is True
    assert platform._yaml_serializable is True
    assert survey._yaml_serializable is True
    assert survey.scene._yaml_serializable is False
    assert survey.scanner._yaml_serializable is False
    assert survey.platform._yaml_serializable is False
    assert all(not leg._yaml_serializable for leg in survey.legs)


def test_xml_loaded_roots_serialize_with_provenance(tmp_path):
    scanner = Scanner.from_xml("data/scanners_als.xml", scanner_id="leica_als50")
    platform = Platform.from_xml("data/platforms.xml", platform_id="tripod")
    survey = Survey.from_xml("data/surveys/toyblocks/als_toyblocks.xml")

    scanner_yaml = scanner.to_yaml(tmp_path / "scanner.yaml")
    with scanner_yaml.open("r", encoding="utf-8") as handle:
        scanner_document = yaml.safe_load(handle)
    assert scanner_document["provenance"]["constructor"]["method"] == "from_xml"
    assert (
        scanner_document["provenance"]["constructor"]["kwargs"]["scanner_id"]
        == "leica_als50"
    )
    scanner_file = scanner_document["provenance"]["constructor"]["kwargs"][
        "scanner_file"
    ]
    assert not Path(scanner_file).is_absolute()

    platform_yaml = platform.to_yaml(tmp_path / "platform.yaml")
    with platform_yaml.open("r", encoding="utf-8") as handle:
        platform_document = yaml.safe_load(handle)
    assert platform_document["provenance"]["constructor"]["method"] == "from_xml"
    assert (
        platform_document["provenance"]["constructor"]["kwargs"]["platform_id"]
        == "tripod"
    )
    platform_file = platform_document["provenance"]["constructor"]["kwargs"][
        "platform_file"
    ]
    assert not Path(platform_file).is_absolute()

    survey_yaml = survey.to_yaml(tmp_path / "survey.yaml")
    with survey_yaml.open("r", encoding="utf-8") as handle:
        survey_document = yaml.safe_load(handle)
    assert survey_document["provenance"]["constructor"]["method"] == "from_xml"
    survey_file = survey_document["provenance"]["constructor"]["kwargs"]["survey_file"]
    assert not Path(survey_file).is_absolute()


def test_xml_implicit_children_cannot_serialize_directly(tmp_path):
    survey = Survey.from_xml("data/surveys/toyblocks/als_toyblocks.xml")
    assert len(survey.legs) > 0

    with pytest.raises(RuntimeError, match="implicitly constructed"):
        survey.scene.to_yaml(tmp_path / "scene.yaml")

    with pytest.raises(RuntimeError, match="implicitly constructed"):
        survey.scanner.to_yaml(tmp_path / "scanner.yaml")

    with pytest.raises(RuntimeError, match="implicitly constructed"):
        survey.platform.to_yaml(tmp_path / "platform.yaml")

    with pytest.raises(RuntimeError, match="implicitly constructed"):
        survey.legs[0].to_yaml(tmp_path / "leg.yaml")


def test_nested_xml_loaded_components_keep_from_xml_provenance(tmp_path):
    scanner = Scanner.from_xml("data/scanners_als.xml", scanner_id="leica_als50")
    platform = Platform.from_xml("data/platforms.xml", platform_id="tripod")
    scene = StaticScene(
        scene_parts=[ScenePart.from_obj("data/sceneparts/basic/box/box100.obj")]
    )
    survey = Survey(scanner=scanner, platform=platform, scene=scene)
    survey.add_leg(x=0.0, y=0.0, z=0.0)

    survey_yaml = survey.to_yaml(tmp_path / "survey_inline.yaml", shallow=False)
    with survey_yaml.open("r", encoding="utf-8") as handle:
        survey_document = yaml.safe_load(handle)

    assert (
        survey_document["fields"]["scanner"]["provenance"]["constructor"]["method"]
        == "from_xml"
    )
    assert (
        survey_document["fields"]["platform"]["provenance"]["constructor"]["method"]
        == "from_xml"
    )


@pytest.mark.parametrize(
    ("constructor", "shallow"),
    [
        ("manual", False),
        ("manual", True),
        ("xml", False),
        ("xml", True),
    ],
)
def test_full_survey_roundtrip_preserves_point_cloud(
    tmp_path, constructor: str, shallow: bool
):
    if constructor == "manual":
        baseline_survey = _build_manual_survey()
        survey_to_serialize = _build_manual_survey()
    else:
        baseline_survey = _build_xml_survey()
        survey_to_serialize = _build_xml_survey()

    points, trajectory = _run_survey_npy(baseline_survey)

    yaml_path = survey_to_serialize.to_yaml(
        tmp_path / f"survey_{constructor}_{shallow}.yaml",
        shallow=shallow,
    )
    assert yaml_path.exists()

    loaded = Survey.from_yaml(yaml_path)

    loaded_points, loaded_trajectory = _run_survey_npy(loaded)

    assert points.shape[0] > 0
    assert trajectory.shape[0] > 0
    if constructor == "xml":
        _assert_point_cloud_equal(
            points,
            loaded_points,
            ignore_fields=("channel_id", "hit_object_id"),
        )
    else:
        _assert_point_cloud_equal(points, loaded_points)
    np.testing.assert_array_equal(trajectory, loaded_trajectory)


@pytest.mark.parametrize(
    ("constructor", "binary"),
    [
        ("manual", False),
        ("manual", True),
        ("xml", False),
        ("xml", True),
    ],
)
def test_full_survey_bundle_roundtrip_preserves_point_cloud(
    tmp_path, constructor: str, binary: bool
):
    if constructor == "manual":
        baseline_survey = _build_manual_survey()
        survey_to_serialize = _build_manual_survey()
    else:
        baseline_survey = _build_xml_survey()
        survey_to_serialize = _build_xml_survey()

    points, trajectory = _run_survey_npy(baseline_survey)

    bundle_dir = tmp_path / f"bundle_{constructor}_{binary}"
    root_yaml = survey_to_serialize.to_bundle(bundle_dir, binary=binary)
    assert root_yaml.exists()

    if binary:
        with root_yaml.open("r", encoding="utf-8") as handle:
            root_document = yaml.safe_load(handle)
        scene_ref = root_document["fields"]["scene"]["model_ref"]
        scene_yaml = bundle_dir / scene_ref
        with scene_yaml.open("r", encoding="utf-8") as handle:
            scene_document = yaml.safe_load(handle)
        assert "binary" in scene_document
        assert (bundle_dir / scene_document["binary"]["path"]).exists()

    loaded = Survey.from_bundle(bundle_dir)
    loaded_points, loaded_trajectory = _run_survey_npy(loaded)

    assert points.shape[0] > 0
    assert trajectory.shape[0] > 0
    if constructor == "xml":
        _assert_point_cloud_equal(
            points,
            loaded_points,
            ignore_fields=("channel_id", "hit_object_id"),
        )
    else:
        _assert_point_cloud_equal(points, loaded_points)
    np.testing.assert_array_equal(trajectory, loaded_trajectory)


def test_to_bundle_errors_on_non_empty_directory_without_force(tmp_path):
    bundle_dir = tmp_path / "bundle"
    bundle_dir.mkdir()
    stale = bundle_dir / "stale.txt"
    stale.write_text("stale", encoding="utf-8")

    model = SerializationLeaf(value=5)
    with pytest.raises(RuntimeError, match="not empty"):
        model.to_bundle(bundle_dir)

    root_yaml = model.to_bundle(bundle_dir, force=True)
    assert root_yaml.exists()
    assert not stale.exists()


def test_from_bundle_uses_class_default_filename(tmp_path):
    model = DynamicPlatformSettings(speed_m_s=5.0)
    bundle_dir = tmp_path / "bundle"
    model.to_bundle(bundle_dir)

    loaded = DynamicPlatformSettings.from_bundle(bundle_dir)
    assert isinstance(loaded, DynamicPlatformSettings)
    assert loaded.speed_m_s == 5.0


def test_from_bundle_allows_explicit_filename(tmp_path):
    model = DynamicPlatformSettings(speed_m_s=9.0)
    bundle_dir = tmp_path / "bundle"
    root_yaml = model.to_bundle(bundle_dir)

    loaded = DynamicPlatformSettings.from_bundle(bundle_dir, filename=root_yaml.name)
    assert isinstance(loaded, DynamicPlatformSettings)
    assert loaded.speed_m_s == 9.0


def test_from_bundle_uses_custom_default_filename_hook(tmp_path, monkeypatch):
    monkeypatch.setattr(
        DynamicPlatformSettings,
        "_serialization_filename",
        lambda _self: "custom_root.yaml",
    )
    model = DynamicPlatformSettings(speed_m_s=11.0)
    bundle_dir = tmp_path / "bundle"
    model.to_bundle(bundle_dir)

    loaded = DynamicPlatformSettings.from_bundle(bundle_dir)
    assert isinstance(loaded, DynamicPlatformSettings)
    assert loaded.speed_m_s == 11.0


def test_from_doi_downloads_repository_contents(tmp_path, monkeypatch):
    source_directory = tmp_path / "source"
    root_yaml = DynamicPlatformSettings(speed_m_s=13.0).to_bundle(source_directory)
    custom_root_yaml = source_directory / "settings.yaml"
    root_yaml.rename(custom_root_yaml)
    repository_files = {
        path.relative_to(source_directory).as_posix(): "unused hash"
        for path in source_directory.rglob("*")
        if path.is_file()
    }
    fetches = []
    repository_arguments = {}

    class FakeDOIPooch:
        def __init__(self, path, doi, **kwargs):
            self.path = Path(path)
            self.registry = repository_files
            repository_arguments.update(path=path, doi=doi, kwargs=kwargs)

        def fetch(self, repository_filename, processor=None):
            fetches.append((repository_filename, processor))
            target = self.path / repository_filename
            target.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(source_directory / repository_filename, target)
            return str(target)

        def licenses(self):
            return [
                License(
                    name="Creative Commons Attribution 4.0",
                    identifiers=(
                        LicenseIdentifier(
                            scheme=LicenseIdentifierScheme.SPDX,
                            value="CC-BY-4.0",
                        ),
                    ),
                )
            ]

    cache_root = tmp_path / "cache"
    monkeypatch.setattr(pooch, "os_cache", lambda application: cache_root)
    monkeypatch.setattr(doiggie, "DOIPooch", FakeDOIPooch)

    loaded = DynamicPlatformSettings.from_doi(
        "https://doi.org/10.1234/example%2Fbundle", filename="settings.yaml"
    )

    assert loaded.speed_m_s == 13.0
    assert repository_arguments["doi"] == "10.1234/example/bundle"
    assert Path(repository_arguments["path"]).parent == cache_root / "doi"
    assert repository_arguments["kwargs"] == {
        "registry": {},
        "populate_registry": True,
    }
    assert {name for name, _ in fetches} == set(repository_files)
    assert all(processor is None for _, processor in fetches)

    report = helios.licensing_report()
    assert "DOI: 10.1234/example/bundle" in report
    assert "Loaded objects: DynamicPlatformSettings × 1" in report
    assert "License: Creative Commons Attribution 4.0" in report
    assert "Identifier (spdx): CC-BY-4.0" in report


@pytest.mark.parametrize(
    ("archive_format", "archive_suffix"),
    [("zip", ".zip"), ("gztar", ".tar.gz")],
)
def test_from_doi_downloads_and_extracts_archive(
    tmp_path,
    monkeypatch,
    archive_format,
    archive_suffix,
):
    source_directory = tmp_path / "source"
    DynamicPlatformSettings(speed_m_s=17.0).to_bundle(source_directory)
    archive_path = Path(
        shutil.make_archive(
            str(tmp_path / "bundle"), archive_format, root_dir=source_directory
        )
    )
    assert archive_path.name.endswith(archive_suffix)
    fetches = []

    class FakeDOIPooch:
        def __init__(self, path, doi, **kwargs):
            self.path = Path(path)
            self.registry = {
                archive_path.name: "unused hash",
                "not-downloaded.txt": "unused hash",
            }

        def fetch(self, repository_filename, processor=None):
            fetches.append((repository_filename, processor))
            target = self.path / repository_filename
            target.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(archive_path, target)
            return processor(str(target), "download", self)

        def licenses(self):
            return []

    monkeypatch.setattr(pooch, "os_cache", lambda application: tmp_path / "cache")
    monkeypatch.setattr(doiggie, "DOIPooch", FakeDOIPooch)

    loaded = DynamicPlatformSettings.from_doi(
        "10.1234/archive", archive_filename=archive_path.name
    )

    assert loaded.speed_m_s == 17.0
    assert len(fetches) == 1
    assert fetches[0][0] == archive_path.name


def test_from_doi_rejects_unsupported_archive_format(tmp_path, monkeypatch):
    invalid_archive = tmp_path / "bundle.7z"
    invalid_archive.write_text("not an archive", encoding="utf-8")

    class FakeDOIPooch:
        def __init__(self, path, doi, **kwargs):
            self.path = Path(path)
            self.registry = {invalid_archive.name: "unused hash"}

        def fetch(self, repository_filename, processor=None):
            target = self.path / repository_filename
            target.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(invalid_archive, target)
            return processor(str(target), "download", self)

        def licenses(self):
            return []

    monkeypatch.setattr(pooch, "os_cache", lambda application: tmp_path / "cache")
    monkeypatch.setattr(doiggie, "DOIPooch", FakeDOIPooch)

    with pytest.raises(ValueError, match="Unsupported archive format"):
        DynamicPlatformSettings.from_doi(
            "10.1234/archive", archive_filename="bundle.7z"
        )


def test_manual_survey_to_bundle_roundtrip_with_assets(tmp_path):
    survey = _build_manual_survey()
    bundle_dir = tmp_path / "bundle"

    root_yaml = survey.to_bundle(bundle_dir, binary=False)
    assert root_yaml.exists()

    with root_yaml.open("r", encoding="utf-8") as handle:
        survey_doc = yaml.safe_load(handle)

    scanner_yaml = bundle_dir / survey_doc["fields"]["scanner"]["model_ref"]
    platform_yaml = bundle_dir / survey_doc["fields"]["platform"]["model_ref"]
    scene_yaml = bundle_dir / survey_doc["fields"]["scene"]["model_ref"]
    assert scanner_yaml.exists()
    assert platform_yaml.exists()
    assert scene_yaml.exists()

    with scanner_yaml.open("r", encoding="utf-8") as handle:
        scanner_doc = yaml.safe_load(handle)
    scanner_file = scanner_doc["provenance"]["constructor"]["kwargs"]["scanner_file"]
    assert len(Path(scanner_file).parts) == 1
    assert (bundle_dir / scanner_file).exists()

    with platform_yaml.open("r", encoding="utf-8") as handle:
        platform_doc = yaml.safe_load(handle)
    platform_file = platform_doc["provenance"]["constructor"]["kwargs"]["platform_file"]
    assert len(Path(platform_file).parts) == 1
    assert (bundle_dir / platform_file).exists()

    with scene_yaml.open("r", encoding="utf-8") as handle:
        scene_doc = yaml.safe_load(handle)
    assert "binary" not in scene_doc

    scene_part_yaml = bundle_dir / scene_doc["fields"]["scene_parts"][0]["model_ref"]
    with scene_part_yaml.open("r", encoding="utf-8") as handle:
        scene_part_doc = yaml.safe_load(handle)
    obj_file = scene_part_doc["provenance"]["constructor"]["kwargs"]["obj_file"]
    assert len(Path(obj_file).parts) == 1
    bundled_obj = bundle_dir / obj_file
    assert bundled_obj.exists()
    source_obj = Path("data/sceneparts/basic/box/box100.obj")
    assert bundled_obj.read_text(encoding="utf-8") == source_obj.read_text(
        encoding="utf-8"
    )
    assert (bundle_dir / Path(obj_file).with_suffix(".mtl")).exists()
    assert not any(entry.is_dir() for entry in bundle_dir.iterdir())

    with add_asset_directory(bundle_dir):
        loaded = Survey.from_yaml(root_yaml)

    baseline_points, baseline_traj = _run_survey_npy(_build_manual_survey())
    loaded_points, loaded_traj = _run_survey_npy(loaded)
    _assert_point_cloud_equal(baseline_points, loaded_points)
    np.testing.assert_array_equal(baseline_traj, loaded_traj)


def test_scene_bundle_copies_material_files_from_loaded_scene_part(tmp_path):
    source_obj = Path("data/sceneparts/basic/box/box100.obj").resolve()
    source_mtl = source_obj.with_suffix(".mtl")
    staged_obj = tmp_path / source_obj.name
    staged_mtl = tmp_path / source_mtl.name
    shutil.copy2(source_obj, staged_obj)
    shutil.copy2(source_mtl, staged_mtl)
    texture = tmp_path / "diffuse.png"
    texture.write_bytes(b"texture data")
    with staged_mtl.open("a", encoding="utf-8") as handle:
        handle.write("\nmap_Kd diffuse.png\nhelios_useVertexColors true\n")

    scene_part = ScenePart.from_obj(staged_obj)
    scene = StaticScene(scene_parts=[scene_part])

    original_obj = staged_obj.read_text(encoding="utf-8")
    stripped_lines = [
        line
        for line in original_obj.splitlines()
        if not line.lstrip().lower().startswith("mtllib ")
    ]
    rewritten_obj = "\n".join(stripped_lines)
    if original_obj.endswith("\n"):
        rewritten_obj += "\n"
    staged_obj.write_text(rewritten_obj, encoding="utf-8")
    assert "mtllib " not in rewritten_obj.lower()

    bundle_dir = tmp_path / "scene_bundle"
    root_yaml = scene.to_bundle(bundle_dir, binary=False)
    assert root_yaml.exists()

    with root_yaml.open("r", encoding="utf-8") as handle:
        scene_doc = yaml.safe_load(handle)
    scene_part_yaml = bundle_dir / scene_doc["fields"]["scene_parts"][0]["model_ref"]

    with scene_part_yaml.open("r", encoding="utf-8") as handle:
        scene_part_doc = yaml.safe_load(handle)
    obj_file = scene_part_doc["provenance"]["constructor"]["kwargs"]["obj_file"]
    assert (bundle_dir / obj_file).exists()

    mtl_files = sorted(bundle_dir.glob("*.mtl"))
    assert [path.name for path in mtl_files] == [source_mtl.name]
    assert "map_Kd diffuse.png" in mtl_files[0].read_text(encoding="utf-8")
    assert (bundle_dir / texture.name).read_bytes() == texture.read_bytes()


def test_to_bundle_passes_binary_flag(tmp_path):
    survey = _build_manual_survey()
    bundle_dir = tmp_path / "bundle_binary"
    root_yaml = survey.to_bundle(bundle_dir, binary=True)

    with root_yaml.open("r", encoding="utf-8") as handle:
        survey_doc = yaml.safe_load(handle)

    scene_yaml = bundle_dir / survey_doc["fields"]["scene"]["model_ref"]
    with scene_yaml.open("r", encoding="utf-8") as handle:
        scene_doc = yaml.safe_load(handle)
    assert "binary" in scene_doc
    assert (bundle_dir / scene_doc["binary"]["path"]).exists()


def test_from_binary_stores_provenance(tmp_path):
    scene = StaticScene(
        scene_parts=[ScenePart.from_obj("data/sceneparts/basic/box/box100.obj", id=4)]
    )
    binary_path = tmp_path / "scene.bin"
    scene.to_binary(binary_path, compression_level=0)
    with binary_path.open("rb") as stream:
        assert stream.read(12) == struct.pack("=8sI", b"HELIOSSC", 1)

    loaded = StaticScene.from_binary(binary_path)
    assert loaded._provenance["constructor"]["method"] == "from_binary"
    recorded_binary_file = loaded._provenance["constructor"]["kwargs"]["binary_file"]
    recorded_path = Path(recorded_binary_file)

    asset_root = Path(get_asset_directories()[0]).expanduser().resolve()
    try:
        os.path.relpath(binary_path.resolve(), start=asset_root)
    except ValueError:
        assert recorded_path.is_absolute()
    else:
        assert not recorded_path.is_absolute()

    assert Path(recorded_binary_file).name == binary_path.name


def test_material_document_roundtrip_and_old_major_rejected(tmp_path):
    material = Material(ks=0.3, is_direction_independent=True)
    path = material.to_yaml(tmp_path / "material.yaml")
    restored = Material.from_yaml(path)
    assert restored.ks == 0.3
    assert restored.is_direction_independent
    document = yaml.safe_load(path.read_text())
    document["serialization_major_version"] = 0
    with pytest.raises(ValueError, match="Unsupported serialization major"):
        serialization._apply_migrations(document, path)


@pytest.mark.parametrize("compressed", [False, True])
@pytest.mark.parametrize(
    "payload",
    [
        struct.pack("=8sI", b"INVALID!", 1),
        struct.pack("=8sI", b"HELIOSSC", 2),
    ],
)
def test_binary_scene_rejects_invalid_header(tmp_path, compressed, payload):
    import zlib

    path = tmp_path / "invalid.bin"
    path.write_bytes(zlib.compress(payload) if compressed else payload)
    import _helios

    with pytest.raises(_helios.HeliosException, match="Unsupported scene format"):
        StaticScene.from_binary(path)


def test_mtl_scattering_matches_obj_and_yaml(tmp_path):
    part = ScenePart.from_obj("data/sceneparts/toyblocks/cylinder.obj")
    material = Material.from_file(
        "data/sceneparts/toyblocks/cylinder.mtl", "Material.007"
    )
    assert material.ks == pytest.approx(0.5 / (0.64 + 0.5))
    assert part.materials["Material.007"].ks == material.ks
    path = material.to_yaml(tmp_path / "inferred.yaml")
    assert Material.from_yaml(path).ks == material.ks


def test_mtl_scattering_error_identifies_material(tmp_path):
    path = tmp_path / "invalid.mtl"
    path.write_text("newmtl brick\nhelios_kd 0.4\nhelios_ks 0.2\n")
    with pytest.raises(RuntimeError, match=r"invalid.mtl.*brick.*helios_kd.*helios_ks"):
        Material.from_file(path, "brick")
