"""Runs mmTraCI.py on a small generated network. Needs SUMO, for example from `pip install eclipse-sumo`."""
import csv
import os
import subprocess
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

ROOT = Path(__file__).parents[1]

if "SUMO_HOME" not in os.environ:
    try:
        import sumo
    except ImportError:
        pytest.skip("SUMO is not installed", allow_module_level=True)
    os.environ["SUMO_HOME"] = sumo.SUMO_HOME

ROUTES = """<routes>
    <vType id="escooter" vClass="scooter"/>
    <vType id="car" vClass="passenger"/>
    <route id="across" edges="A0A1 A1A2 A2B2"/>
    {vehicles}
    <person id="walker" depart="0"><walk edges="A0A1 A1A2"/></person>
</routes>"""


@pytest.fixture(scope="module")
def network(tmp_path_factory):
    path = tmp_path_factory.mktemp("network") / "grid.net.xml"
    netgenerate = Path(os.environ["SUMO_HOME"]) / "bin" / "netgenerate"
    subprocess.run([str(netgenerate), "--grid", "--grid.number", "3", "--grid.length", "100", "-L", "2",
                    "-o", str(path)], check=True, capture_output=True)
    return path


def simulate(network, folder, vehicles, *options, begin=0, closed_edge=None):
    """
    Runs the simulation in the given folder and returns its output and the rows of both log files.
    E-scooters are not allowed on edges whose ID starts with closed_edge.
    """
    (folder / "demand.rou.xml").write_text(ROUTES.format(vehicles=vehicles))
    net = ET.parse(network)
    for edge in net.getroot().iter("edge"):
        if closed_edge is not None and edge.get("function") != "internal" and edge.get("id").startswith(closed_edge):
            for lane in edge.iter("lane"):
                lane.set("disallow", "scooter")
    net.write(folder / "grid.net.xml")
    (folder / "defaultView.xml").write_bytes((ROOT / "defaultView.xml").read_bytes())
    config = folder / "grid.sumocfg"
    config.write_text('<configuration><input><net-file value="grid.net.xml"/>'
                      '<route-files value="demand.rou.xml"/></input>'
                      f'<time><begin value="{begin}"/></time></configuration>')
    run = subprocess.run([sys.executable, str(ROOT / "mmTraCI.py"), "--nogui", "--time_steps", "150",
                          "--scenario_path", str(config), *options], cwd=folder, capture_output=True, text=True,
                         timeout=100)
    assert run.returncode == 0, run.stdout[-1000:] + run.stderr
    logs = {}
    for name in ("mm-log", "mm-encounter-log"):
        [path] = folder.glob(f"results/*/*/{name}-*.csv")
        with open(path, newline="") as file:
            logs[name] = list(csv.DictReader(file, delimiter=";"))
    return run.stdout, logs


def test_converted_and_native_escooters_finish_their_trips(network, tmp_path):
    vehicles = "".join(f'<vehicle id="car{i}" type="car" route="across" depart="0"/>' for i in range(4))
    vehicles += '<vehicle id="native" type="escooter" route="across" depart="0"/>'
    output, logs = simulate(network, tmp_path, vehicles, "--mm_start_density", "1.0")
    assert "Error" not in output
    terminated = {row["escooterID"]: row for row in logs["mm-log"] if row["event"] == "terminated"}
    assert set(terminated) == {"native", "car0_escooter", "car1_escooter", "car2_escooter", "car3_escooter"}
    assert terminated["native"]["originalId"] == "native"
    assert terminated["native"]["originalVType"] == "escooter"
    assert logs["mm-encounter-log"]


def test_step_length_below_one_second(network, tmp_path):
    vehicle = '<vehicle id="car0" type="car" route="across" depart="0"/>'
    _, logs = simulate(network, tmp_path, vehicle, "--mm_start_density", "1.0", "--step_length", "0.1")
    selections = [float(row["step"]) for row in logs["mm-log"] if row["event"] == "laneSelection"]
    assert selections and all(step % 12 == 0 for step in selections)


def test_duration_counts_from_the_begin_of_the_scenario(network, tmp_path):
    vehicle = '<vehicle id="car0" type="car" route="across" depart="50000"/>'
    _, logs = simulate(network, tmp_path, vehicle, "--mm_start_density", "1.0", begin=50000)
    assert [row["event"] for row in logs["mm-log"]][-1:] == ["terminated"]


def test_escooters_start_on_another_edge_if_they_are_not_allowed_on_the_first(network, tmp_path):
    vehicle = '<vehicle id="car0" type="car" route="across" depart="0"/>'
    _, logs = simulate(network, tmp_path, vehicle, "--mm_start_density", "1.0", "-v", "none", closed_edge="A0A1")
    assert {row["event"] for row in logs["mm-log"]} >= {"new", "terminated"}


def test_vehicle_is_skipped_if_no_edge_allows_escooters(network, tmp_path):
    vehicle = '<vehicle id="car0" type="car" route="across" depart="0"/>'
    _, logs = simulate(network, tmp_path, vehicle, "--mm_start_density", "1.0", "-v", "none", closed_edge="")
    assert logs["mm-log"] == []


def test_missing_scenario_is_explained(tmp_path):
    run = subprocess.run([sys.executable, str(ROOT / "mmTraCI.py"), "--nogui"], cwd=tmp_path, capture_output=True,
                         text=True)
    assert run.returncode == 1
    assert "allowEscootersOnSidewalks.py" in run.stderr and "Traceback" not in run.stderr
