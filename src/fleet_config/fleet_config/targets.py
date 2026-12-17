from __future__ import annotations

from dataclasses import replace

from fleet_config.classes.aeroscout import AEROSCOUT
from fleet_config.classes.terrascout import TERRASCOUT
from fleet_config.model import (
    Datum,
    Features,
    PhysicalTarget,
    RobotGroup,
    SimTarget,
    SourceFile,
    StationTarget,
    Target,
    Topology,
    World,
)
from pathlib import Path

FOREST = World(name="forest", template=SourceFile("fleet_simulation", "worlds/forest.sdf.in"))

WORKSPACE = Path(__file__).resolve().parents[3]

SPAWN_Z = float(
    (WORKSPACE / "src/fleet_simulation/terrain/spawn_height.txt")
    .read_text()
    .strip()
)

SIM = SimTarget(
    world=FOREST,
    datum=Datum(lat=59.637061, lon=16.583254, elevation=488.0),
    seed=1,
    gpu=True,
    groups={
        "scouts": RobotGroup(TERRASCOUT, count=1, spawn_poses=((0.0, 0.0, SPAWN_Z, 0.0, 0.0, 0.0),)),
        #"aeros": RobotGroup(AEROSCOUT, count=1, spawn_poses=((5.0, 2.0, 0.0, 0.0, 0.0, 0.0),)),
    },
)

TARGETS: dict[str, Target] = {
    "terrascout1": PhysicalTarget(robot_class=TERRASCOUT, id="terrascout1"),
    "terrascout-physical": PhysicalTarget(robot_class=TERRASCOUT,id="terrascout1", deployment="physical-jetson-nuc"),
    "sim": SIM,
    "sim-record": replace(SIM, features=Features(recording_enabled=True)),
    "sim-madum": replace(SIM, features=Features(recording_enabled=True, madum_enabled=True)),
    "station": StationTarget(robots=(("terrascout1", TERRASCOUT),)),
    # Change the uplink_address to the IP address of the PC sending LiDAR data to Jetson 10.132.135.87 (i.e., check "ip -4 addr show eno1" on the PC and use the address of the eno1 interface)
    "sim-elevation-pc": replace(
        SIM,
        deployment="elevation-pc",
        gui_enabled=True,
        topology=Topology(uplink_address="10.132.135.87", uplink_interface="eno1"),
        features=Features(recording_enabled=False),
    ),

}
