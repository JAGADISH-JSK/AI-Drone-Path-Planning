"""Headless Streamlit UI tests using st.testing.v1.AppTest."""

from pathlib import Path
from streamlit.testing.v1 import AppTest

APP_PATH = str(Path(__file__).resolve().parent.parent / "app.py")


def test_mission_simulator_page_loads_cleanly():
    at = AppTest.from_file(APP_PATH, default_timeout=45).run()
    assert not at.exception
    assert len(at.metric) >= 5


def test_perception_and_benchmark_pages_switch_cleanly():
    at = AppTest.from_file(APP_PATH, default_timeout=45).run()
    at.switch_page("app_pages/obstacle_perception.py").run()
    assert not at.exception
    assert len(at.metric) >= 4

    at.switch_page("app_pages/evaluation_benchmarks.py").run()
    assert not at.exception
    assert len(at.dataframe) >= 1
