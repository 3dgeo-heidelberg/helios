from __future__ import annotations

import importlib
import sys
import types
from types import SimpleNamespace

import numpy as np
import pytest

from helios.settings import OutputFormat
from helios.utils import extract_position, meas_dtype, traj_dtype, _color_from_int
from helios.scene import DynamicScene, StaticScene, ScenePart
import inspect


def _make_measurements(positions):
    arr = np.zeros((len(positions),), dtype=meas_dtype)
    for i, pos in enumerate(positions):
        arr[i]["position"] = pos
    return arr


def _make_trajectories(positions):
    arr = np.zeros((len(positions),), dtype=traj_dtype)
    for i, pos in enumerate(positions):
        arr[i]["position"] = pos
    return arr


class _FakeInteractor:
    def __init__(self, done: bool = False):
        self.done = done
        self.process_events_calls = 0

    def GetDone(self):
        return self.done

    def ProcessEvents(self):
        self.process_events_calls += 1


class _FakeActor:
    def __init__(self, *args, **kwargs):
        self.args = args
        self.kwargs = kwargs
        self.alpha_value = None
        self.color_value = kwargs.get("c")
        self.pickable_value = None
        self.lw_value = kwargs.get("lw")
        self.r_value = kwargs.get("r", None)

    def alpha(self, value):
        self.alpha_value = value
        return self

    def c(self, value):
        self.color_value = value
        return self

    def pickable(self, value):
        self.pickable_value = value
        return self


class _FakePoints(_FakeActor):
    pass


class _FakeLine(_FakeActor):
    pass


class _FakeMesh(_FakeActor):
    pass


class _FakePlotter:
    def __init__(self, *args, **kwargs):
        self.args = args
        self.kwargs = kwargs
        self.shown = []
        self.added = []
        self.render_calls = 0
        self.close_calls = 0
        self.interactor = _FakeInteractor(done=False)

    def show(self, *actors, **kwargs):
        self.shown.extend(actors)
        return self

    def add(self, actor):
        self.added.append(actor)
        return self

    def render(self):
        self.render_calls += 1
        return self

    def close(self):
        self.close_calls += 1


def _import_modules_with_fake_vedo(monkeypatch):
    fake_plotter = _FakePlotter()

    def _plotter_factory(*args, **kwargs):
        fake_plotter.args = args
        fake_plotter.kwargs = kwargs
        return fake_plotter

    fake_vedo = SimpleNamespace(
        Plotter=_plotter_factory,
        Points=_FakePoints,
        Mesh=_FakeMesh,
        Line=_FakeLine,
        settings=SimpleNamespace(default_backend=None),
        embedWindow=lambda *args, **kwargs: None,
    )

    fake_ipython = SimpleNamespace(get_ipython=lambda: None)

    monkeypatch.setitem(sys.modules, "vedo", fake_vedo)
    monkeypatch.setitem(sys.modules, "IPython", fake_ipython)

    sys.modules.pop("helios.live", None)
    sys.modules.pop("helios.survey", None)

    live_module = importlib.import_module("helios.live")
    survey_module = importlib.import_module("helios.survey")

    return live_module, survey_module, fake_plotter


def test_extract_position_returns_position_field():
    arr = _make_measurements([(1.0, 2.0, 3.0), (4.0, 5.0, 6.0)])

    result = extract_position(arr)

    np.testing.assert_array_equal(
        result,
        np.array([[1.0, 2.0, 3.0], [4.0, 5.0, 6.0]]),
    )


def test_extract_position_returns_none_for_empty_input():
    assert extract_position(None) is None
    assert extract_position(np.zeros((0,), dtype=meas_dtype)) is None


def test_live_update_keeps_payload():
    live_module, _, _ = _import_modules_with_fake_vedo(pytest.MonkeyPatch())
    update = live_module.LiveUpdate(
        ctx="ctx",
        measurements=None,
        trajectories=None,
    )

    assert update.ctx == "ctx"
    assert update.measurements is None
    assert update.trajectories is None


def test_live_producer_callbacks_configured_as_expected(monkeypatch):
    live_module, _, _ = _import_modules_with_fake_vedo(monkeypatch)
    producer = live_module.LiveProducer(period=0.25)

    callbacks = producer.callbacks()

    assert len(callbacks) == 1
    hook = callbacks[0]
    assert hook.callback == producer._on_hook
    assert hook.period == 0.25


def test_live_producer_drain_returns_empty_tuple_when_empty(monkeypatch):
    live_module, _, _ = _import_modules_with_fake_vedo(monkeypatch)
    producer = live_module.LiveProducer()

    assert producer.drain() == ()


def test_live_producer_appends_and_drains_all_updates(monkeypatch):
    live_module, _, _ = _import_modules_with_fake_vedo(monkeypatch)
    producer = live_module.LiveProducer()

    measurements = _make_measurements([(1.0, 2.0, 3.0)])
    trajectories = _make_trajectories([(4.0, 5.0, 6.0)])

    producer._on_hook("ctx-1", measurements, trajectories)

    updates = producer.drain()

    assert len(updates) == 1
    update = updates[0]
    assert update.ctx == "ctx-1"
    np.testing.assert_array_equal(update.measurements, np.array([[1.0, 2.0, 3.0]]))
    np.testing.assert_array_equal(update.trajectories, np.array([[4.0, 5.0, 6.0]]))
    assert producer.drain() == ()


def test_live_producer_wait_for_data_is_set_after_hook(monkeypatch):
    live_module, _, _ = _import_modules_with_fake_vedo(monkeypatch)
    producer = live_module.LiveProducer()

    assert producer.wait_for_data(0.0) is False

    producer._on_hook("ctx", _make_measurements([(1.0, 2.0, 3.0)]), None)

    assert producer.wait_for_data(0.0) is True
    assert producer.drain() != ()
    assert producer.wait_for_data(0.0) is False


def test_live_producer_close_prevents_new_updates(monkeypatch):
    live_module, _, _ = _import_modules_with_fake_vedo(monkeypatch)
    producer = live_module.LiveProducer()
    producer.close()

    producer._on_hook("ctx", _make_measurements([(1.0, 2.0, 3.0)]), None)

    assert producer.closed.is_set()
    assert producer.drain() == ()


def test_resolve_live_session_returns_none_for_false_and_none(monkeypatch):
    _, survey_module, _ = _import_modules_with_fake_vedo(monkeypatch)

    assert survey_module._resolve_live_session(False) is None
    assert survey_module._resolve_live_session(None) is None


def test_resolve_live_session_true_creates_viewer(monkeypatch):
    live_module, survey_module, _ = _import_modules_with_fake_vedo(monkeypatch)

    live_session = survey_module._resolve_live_session(True)

    assert isinstance(live_session, live_module.LiveViewer)


def test_resolve_live_session_existing_viewer_is_returned(monkeypatch):
    live_module, survey_module, _ = _import_modules_with_fake_vedo(monkeypatch)
    viewer = live_module.LiveViewer()

    assert survey_module._resolve_live_session(viewer) is viewer


def test_resolve_live_session_rejects_invalid_value(monkeypatch):
    _, survey_module, _ = _import_modules_with_fake_vedo(monkeypatch)

    with pytest.raises(
        TypeError, match="live must be False, True, or LiveViewer instance"
    ):
        survey_module._resolve_live_session("bad")


def test_live_viewer_attach_to_survey_sets_scene_once(monkeypatch):
    live_module, _, _ = _import_modules_with_fake_vedo(monkeypatch)
    viewer = live_module.LiveViewer()
    survey1 = SimpleNamespace(scene="scene-1")
    survey2 = SimpleNamespace(scene="scene-2")

    viewer.attach_to_survey(survey1)
    assert viewer.scene == "scene-1"
    with pytest.raises(RuntimeError, match="attach_to_survey already called"):
        viewer.attach_to_survey(survey2)


def test_live_viewer_rejects_dynamic_scene_attachment(monkeypatch):
    live_module, _, _ = _import_modules_with_fake_vedo(monkeypatch)
    viewer = live_module.LiveViewer()
    dynamic_scene = DynamicScene.from_xml("data/scenes/dyn/dyn_cube_scene.xml")

    with pytest.raises(NotImplementedError, match="Live viewing.*DynamicScene"):
        viewer.attach_to_survey(SimpleNamespace(scene=dynamic_scene))

    assert viewer.scene is None


def test_ensure_scene_actors_builds_static_scene(monkeypatch):
    live_module, _, _ = _import_modules_with_fake_vedo(monkeypatch)

    viewer = live_module.LiveViewer()
    viewer.scene = SimpleNamespace(
        original_bbox=SimpleNamespace(
            centroid=np.array([0.0, 0.0, 0.0], dtype=np.float64)
        ),
        scene_parts=[
            SimpleNamespace(
                _get_visualization_buffers=lambda diff: SimpleNamespace(
                    triangle_vertices=np.array(
                        [
                            [0.0, 0.0, 0.0],
                            [1.0, 0.0, 0.0],
                            [0.0, 1.0, 0.0],
                        ],
                        dtype=np.float32,
                    ),
                    triangle_indices=np.array([[0, 1, 2]], dtype=np.int32),
                    voxel_centers=np.array([[5.0, 5.0, 5.0]], dtype=np.float32),
                )
            )
        ],
    )
    viewer._ensure_scene_actors()

    assert len(viewer._scene_actors) == 2
    assert isinstance(viewer._scene_actors[0], _FakeMesh)
    assert isinstance(viewer._scene_actors[1], _FakePoints)


def test_viewer_setup_uses_prebuilt_static_actors(monkeypatch):
    live_module, _, fake_plotter = _import_modules_with_fake_vedo(monkeypatch)

    viewer = live_module.LiveViewer()
    viewer.scene = SimpleNamespace(scene_parts=[])
    viewer._scene_actors = [_FakeMesh(), _FakePoints(np.array([[1.0, 2.0, 3.0]]))]

    viewer._viewer_setup()

    assert viewer.plotter is fake_plotter
    assert fake_plotter.shown == viewer._scene_actors


def test_create_scene_actors_returns_mesh_and_points(monkeypatch):
    live_module, _, _ = _import_modules_with_fake_vedo(monkeypatch)

    viewer = live_module.LiveViewer()
    viewer.scene = SimpleNamespace(
        original_bbox=SimpleNamespace(
            centroid=np.array([0.0, 0.0, 0.0], dtype=np.float64)
        ),
        scene_parts=[
            SimpleNamespace(
                _get_visualization_buffers=lambda diff: SimpleNamespace(
                    triangle_vertices=np.array(
                        [[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]],
                        dtype=np.float32,
                    ),
                    triangle_indices=np.array([[0, 1, 2]], dtype=np.int32),
                    voxel_centers=np.array([[5.0, 5.0, 5.0]], dtype=np.float32),
                )
            )
        ],
    )

    actors = viewer._create_scene_actors()

    assert len(actors) == 2
    assert isinstance(actors[0], _FakeMesh)
    assert isinstance(actors[1], _FakePoints)


def test_consume_pending_adds_measurements_and_trajectory_points(monkeypatch):
    live_module, _, fake_plotter = _import_modules_with_fake_vedo(monkeypatch)

    viewer = live_module.LiveViewer(trajectory_style="points")
    viewer.plotter = fake_plotter

    producer = live_module.LiveProducer()
    producer._on_hook(
        "ctx",
        _make_measurements([(1.0, 2.0, 3.0)]),
        _make_trajectories([(4.0, 5.0, 6.0), (7.0, 8.0, 9.0)]),
    )
    viewer.producer = producer

    processed = viewer._consume_pending()

    assert processed == 2
    assert len(fake_plotter.added) == 2
    assert isinstance(fake_plotter.added[0], _FakePoints)
    assert isinstance(fake_plotter.added[1], _FakePoints)
    assert fake_plotter.added[0].color_value == "red"
    assert fake_plotter.added[1].color_value == "black"


def test_consume_pending_creates_line_when_requested(monkeypatch):
    live_module, _, fake_plotter = _import_modules_with_fake_vedo(monkeypatch)

    viewer = live_module.LiveViewer(trajectory_style="line")
    viewer.plotter = fake_plotter

    producer = live_module.LiveProducer()
    producer._on_hook(
        "ctx",
        None,
        _make_trajectories([(4.0, 5.0, 6.0), (7.0, 8.0, 9.0)]),
    )
    viewer.producer = producer

    processed = viewer._consume_pending()

    assert processed == 1
    assert len(fake_plotter.added) == 1
    assert isinstance(fake_plotter.added[0], _FakeLine)
    assert fake_plotter.added[0].color_value == "black"


def test_window_is_closed_uses_interactor_done(monkeypatch):
    live_module, _, fake_plotter = _import_modules_with_fake_vedo(monkeypatch)

    viewer = live_module.LiveViewer()
    viewer.plotter = fake_plotter

    fake_plotter.interactor.done = True

    assert viewer._window_is_closed() is True


def test_viewer_close_closes_producer_and_releases_plotter(monkeypatch):
    live_module, _, fake_plotter = _import_modules_with_fake_vedo(monkeypatch)

    viewer = live_module.LiveViewer()
    viewer.plotter = fake_plotter

    viewer._viewer_close()

    assert viewer.producer.closed.is_set()
    assert viewer.plotter is None
    assert fake_plotter.close_calls == 1


def test_survey_run_closes_live_input(monkeypatch, survey):
    calls = []

    class _FakeViewer:
        def attach_to_survey(self, survey_obj):
            calls.append(("attach", survey_obj))

        def callbacks(self):
            return ()

        def start(self):
            calls.append(("start", None))

        def close_producer_input(self):
            calls.append(("close_producer_input", None))

    def _fake_start_playback_interruptible(playback):
        survey.scanner._cpp_object.all_measurements = np.zeros((1,), dtype=meas_dtype)
        survey.scanner._cpp_object.all_trajectories = np.zeros((1,), dtype=traj_dtype)
        survey.scanner._cpp_object.all_measurements[0]["position"] = (0.0, 0.0, 0.0)
        survey.scanner._cpp_object.all_trajectories[0]["position"] = (0.0, 0.0, 0.0)

    run_fn = inspect.unwrap(type(survey).run)

    monkeypatch.setitem(
        run_fn.__globals__,
        "_resolve_live_session",
        lambda live: _FakeViewer(),
    )
    monkeypatch.setitem(
        run_fn.__globals__,
        "_start_playback_interruptible",
        _fake_start_playback_interruptible,
    )

    result = survey.run(format=OutputFormat.NPY, live=True)

    assert result is not None
    assert calls == [
        ("attach", survey),
        ("start", None),
        ("close_producer_input", None),
    ]


def test_start_requires_attached_scene(monkeypatch):
    from helios.live import LiveViewer

    viewer = LiveViewer()

    with pytest.raises(RuntimeError, match="Call attach_to_survey"):
        viewer.start()


def test_start_times_out(monkeypatch):
    from helios.live import LiveViewer

    viewer = LiveViewer()
    viewer.scene = SimpleNamespace(scene_parts=[])

    monkeypatch.setattr(viewer, "_ensure_scene_actors", lambda: None)
    monkeypatch.setattr(viewer, "_start_viewer_thread", lambda: None)
    monkeypatch.setattr(viewer._ready_event, "wait", lambda timeout: False)

    with pytest.raises(RuntimeError, match="Viewer not ready after"):
        viewer.start()


def test_start_propagates_viewer_error(monkeypatch):
    from helios.live import LiveViewer

    viewer = LiveViewer()
    viewer.scene = SimpleNamespace(scene_parts=[])

    monkeypatch.setattr(viewer, "_ensure_scene_actors", lambda: None)

    def _fake_start_thread():
        viewer._error = RuntimeError("viewer boom")
        viewer._ready_event.set()

    monkeypatch.setattr(viewer, "_start_viewer_thread", _fake_start_thread)
    monkeypatch.setattr(viewer._ready_event, "wait", lambda timeout: True)

    with pytest.raises(RuntimeError, match="viewer boom"):
        viewer.start()


def test_close_producer_input_closes_producer(monkeypatch):
    from helios.live import LiveViewer

    viewer = LiveViewer()
    assert not viewer.producer.closed.is_set()

    viewer.close_producer_input()

    assert viewer.producer.closed.is_set()


def test_stop_thread_event_joins_thread(monkeypatch):
    from helios.live import LiveViewer

    viewer = LiveViewer()

    joined = []

    class _FakeThread:
        def join(self, timeout=None):
            joined.append(timeout)

    viewer._viewer_thread = _FakeThread()
    viewer._stop_thread_event()

    assert joined == [0.5]
    assert viewer._viewer_thread is None


def test_window_is_closed_handles_interactor_error(monkeypatch):
    from helios.live import LiveViewer

    viewer = LiveViewer()

    class _BadInteractor:
        def GetDone(self):
            raise RuntimeError("bad interactor")

    viewer.plotter = SimpleNamespace(interactor=_BadInteractor())

    assert viewer._window_is_closed() is True
    assert isinstance(viewer._error, RuntimeError)
    assert viewer._stop_event.is_set()


def test_viewer_main_processes_and_renders(monkeypatch):
    from helios.live import LiveViewer

    viewer = LiveViewer()
    viewer._viewer_started = True

    calls = {"setup": 0, "consume": 0, "render": 0, "closed": 0}

    monkeypatch.setattr(
        viewer, "_viewer_setup", lambda: calls.__setitem__("setup", calls["setup"] + 1)
    )

    window_states = [False, False, True]
    monkeypatch.setattr(viewer, "_window_is_closed", lambda: window_states.pop(0))

    def _consume():
        calls["consume"] += 1
        return 1 if calls["consume"] == 1 else 0

    monkeypatch.setattr(viewer, "_consume_pending", _consume)
    monkeypatch.setattr(
        viewer, "_render_once", lambda: calls.__setitem__("render", calls["render"] + 1)
    )
    monkeypatch.setattr(viewer.producer, "wait_for_data", lambda timeout: True)
    monkeypatch.setattr(
        viewer,
        "_viewer_close",
        lambda: calls.__setitem__("closed", calls["closed"] + 1),
    )

    viewer._viewer_main()

    assert calls["setup"] == 1
    assert calls["consume"] >= 1
    assert calls["render"] >= 1
    assert calls["closed"] == 1
    assert viewer._viewer_started is False


def test_viewer_main_waits_when_no_data(monkeypatch):
    from helios.live import LiveViewer

    viewer = LiveViewer()
    viewer._viewer_started = True

    calls = {"wait": []}

    monkeypatch.setattr(viewer, "_viewer_setup", lambda: None)

    window_states = [False, True]
    monkeypatch.setattr(viewer, "_window_is_closed", lambda: window_states.pop(0))
    monkeypatch.setattr(viewer, "_consume_pending", lambda: 0)
    monkeypatch.setattr(viewer, "_render_once", lambda: None)
    monkeypatch.setattr(
        viewer.producer, "wait_for_data", lambda timeout: calls["wait"].append(timeout)
    )
    monkeypatch.setattr(viewer, "_viewer_close", lambda: None)

    viewer._viewer_main()

    assert calls["wait"] == [0.005]
    assert viewer._viewer_started is False


def test_viewer_main_resets_started_on_exception(monkeypatch):
    from helios.live import LiveViewer

    viewer = LiveViewer()
    viewer._viewer_started = True

    monkeypatch.setattr(
        viewer, "_viewer_setup", lambda: (_ for _ in ()).throw(RuntimeError("boom"))
    )
    monkeypatch.setattr(viewer, "_viewer_close", lambda: None)

    viewer._viewer_main()

    assert viewer._viewer_started is False
    assert isinstance(viewer._error, RuntimeError)


def test_scene_show(monkeypatch):
    _, _, fake_plotter = _import_modules_with_fake_vedo(monkeypatch)

    scene_module = importlib.import_module("helios.scene")
    monkeypatch.setattr(scene_module, "vedo", sys.modules["vedo"], raising=False)
    monkeypatch.setattr(scene_module, "_is_in_jupyter", lambda: False, raising=False)

    scene = StaticScene()
    scene._is_finalized = True

    fake_parts = [
        SimpleNamespace(
            _get_visualization_buffers=lambda diff: SimpleNamespace(
                triangle_vertices=np.array(
                    [[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]],
                    dtype=np.float32,
                ),
                triangle_indices=np.array([[0, 1, 2]], dtype=np.int32),
                voxel_centers=np.array([[5.0, 5.0, 5.0]], dtype=np.float32),
            )
        )
    ]

    monkeypatch.setattr(
        type(scene),
        "scene_parts",
        property(lambda self: fake_parts),
    )

    monkeypatch.setattr(
        type(scene),
        "original_bbox",
        property(
            lambda self: SimpleNamespace(
                centroid=np.array([0.0, 0.0, 0.0], dtype=np.float64)
            )
        ),
    )

    plotter = scene.show(title="Test Scene", axes=0)

    assert plotter is fake_plotter
    assert fake_plotter.shown
    assert fake_plotter.kwargs.get("title") == "Test Scene"
    assert fake_plotter.kwargs.get("axes") == 0


def test_scene_show_switches_to_trame_if_in_jupyter(monkeypatch):
    _, _, fake_plotter = _import_modules_with_fake_vedo(monkeypatch)

    scene_module = importlib.import_module("helios.scene")
    monkeypatch.setattr(scene_module, "vedo", sys.modules["vedo"], raising=False)
    monkeypatch.setattr(scene_module, "_is_in_jupyter", lambda: True, raising=False)

    scene = StaticScene()
    scene._is_finalized = True
    fake_parts = [
        SimpleNamespace(
            _get_visualization_buffers=lambda diff: SimpleNamespace(
                triangle_vertices=np.array(
                    [[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]],
                    dtype=np.float32,
                ),
                triangle_indices=np.array([[0, 1, 2]], dtype=np.int32),
                voxel_centers=np.array([[5.0, 5.0, 5.0]], dtype=np.float32),
            )
        )
    ]

    monkeypatch.setattr(
        type(scene),
        "scene_parts",
        property(lambda self: fake_parts),
    )

    monkeypatch.setattr(
        type(scene),
        "original_bbox",
        property(
            lambda self: SimpleNamespace(
                centroid=np.array([0.0, 0.0, 0.0], dtype=np.float64)
            )
        ),
    )
    plotter = scene.show(title="Test Scene", axes=0)
    assert plotter is fake_plotter
    assert sys.modules["vedo"].settings.default_backend == "trame"
    assert fake_plotter.shown
    assert fake_plotter.kwargs.get("title") == "Test Scene"
    assert fake_plotter.kwargs.get("axes") == 0


def test_scene_show_raises_wo_sp_id():
    scene_part = ScenePart.from_obj("data/sceneparts/basic/box/box100.obj")
    scene = StaticScene(scene_parts=[scene_part])
    scene._is_finalized = True

    with pytest.raises(ValueError, match="Scene part at index"):
        scene.show(axes=1, color_by_id=True)


def test_color_from_int_returns_different_colors_for_different_ints():
    color1 = _color_from_int(1)
    color2 = _color_from_int(2)
    color3 = _color_from_int(1)

    assert color1 != color2
    assert color1 == color3


def test_part_color_default_to_gray():
    scene = StaticScene.from_xml("data/scenes/toyblocks/toyblocks_scene.xml")
    scene._finalize()
    color1 = scene._part_color(scene.scene_parts[0], 0, False)
    color2 = scene._part_color(scene.scene_parts[1], 1, False)

    assert color1 != color2
    assert color1 == "gray"
    assert color2 == "lightgray"


def test_live_viewer_rejects_unknown_backend(monkeypatch):
    live_module, _, _ = _import_modules_with_fake_vedo(monkeypatch)

    with pytest.raises(ValueError, match="backend must be"):
        live_module.LiveViewer(backend="bad")


@pytest.mark.parametrize(
    "backend, in_jupyter, expected",
    [
        ("auto", True, True),
        ("auto", False, False),
        ("notebook", False, True),
        ("window", True, False),
    ],
)
def test_live_viewer_backend_resolution(monkeypatch, backend, in_jupyter, expected):
    live_module, _, _ = _import_modules_with_fake_vedo(monkeypatch)
    monkeypatch.setattr(live_module, "_is_in_jupyter", lambda: in_jupyter)

    viewer = live_module.LiveViewer(backend=backend)

    assert viewer._use_notebook() is expected


def test_viewer_setup_notebook_uses_offscreen_plotter(monkeypatch):
    live_module, _, fake_plotter = _import_modules_with_fake_vedo(monkeypatch)

    viewer = live_module.LiveViewer(backend="notebook", notebook_size=(320, 240))
    viewer.scene = SimpleNamespace(scene_parts=[])
    viewer._notebook = True

    viewer._viewer_setup()

    assert fake_plotter.kwargs["offscreen"] is True
    assert fake_plotter.kwargs["size"] == (320, 240)


def test_render_once_notebook_pushes_frame(monkeypatch):
    live_module, _, fake_plotter = _import_modules_with_fake_vedo(monkeypatch)

    viewer = live_module.LiveViewer(backend="notebook")
    viewer.plotter = fake_plotter
    viewer._notebook = True
    pushed = []
    monkeypatch.setattr(viewer, "_push_notebook_frame", lambda: pushed.append(1))

    assert viewer._render_once() is True
    assert fake_plotter.render_calls == 1
    assert pushed == [1]
    assert fake_plotter.interactor.process_events_calls == 0
