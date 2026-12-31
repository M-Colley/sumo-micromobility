"""Runs mmTraCI.py on a small generated network. Needs SUMO, for example from `pip install eclipse-sumo`."""
import csv
import os
import subprocess
import sys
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


def simulate(network, folder, vehicles, *options):
    """Runs the simulation in the given folder and returns its output and the rows of both log files."""
    (folder / "demand.rou.xml").write_text(ROUTES.format(vehicles=vehicles))
    (folder / "grid.net.xml").write_bytes(network.read_bytes())
    (folder / "defaultView.xml").write_bytes((ROOT / "defaultView.xml").read_bytes())
    config = folder / "grid.sumocfg"
    config.write_text('<configuration><input><net-file value="grid.net.xml"/>'
                      '<route-files value="demand.rou.xml"/></input></configuration>')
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
