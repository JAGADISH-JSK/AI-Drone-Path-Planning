"""Headless Streamlit UI tests using st.testing.v1.AppTest."""

from pathlib import Path
from streamlit.testing.v1 import AppTest

APP_PATH = str(Path(__file__).resolve().parent.parent / "app.py")


def test_mission_simulator_page_loads_cleanly():
    at = AppTest.from_file(APP_PATH, default_timeout=45).run()
    assert not at.exception
    assert len(at.metric) == 0
    assert any(button.label == "Run mission" for button in at.button)

    endpoint_inputs = {widget.key: widget for widget in at.number_input}
    endpoint_inputs["source_x_Pop-Up Surprise"].set_value(10.0)
    endpoint_inputs["source_y_Pop-Up Surprise"].set_value(8.0)
    endpoint_inputs["source_z_Pop-Up Surprise"].set_value(5.0)
    endpoint_inputs["destination_x_Pop-Up Surprise"].set_value(30.0)
    endpoint_inputs["destination_y_Pop-Up Surprise"].set_value(31.0)
    at.form_submit_button[0].click().run()

    assert not at.exception
    assert len(at.metric) == 0

    next(button for button in at.button if button.label == "Run mission").click().run()
    assert not at.exception
    assert len(at.metric) >= 5

    world = at.session_state["mission_cache"]["latest_world"]
    assert world.start == (10.0, 8.0, 5.0)
    assert world.goal == (30.0, 31.0, 6.0)
    result = at.session_state["mission_cache"]["latest_result"]
    assert result.steps[0].drone_state.position == world.start
    assert result.route_waypoints == [world.goal]
    assert result.initial_path[0] == world.start

    play_button = next(button for button in at.button if button.label == "Play real-time 3D flight")
    play_button.click().run()
    assert not at.exception


def test_perception_and_benchmark_pages_switch_cleanly():
    at = AppTest.from_file(APP_PATH, default_timeout=45).run()
    at.switch_page("app_pages/obstacle_perception.py").run()
    assert not at.exception
    assert len(at.metric) >= 4

    at.switch_page("app_pages/evaluation_benchmarks.py").run()
    assert not at.exception
    assert len(at.dataframe) >= 1
