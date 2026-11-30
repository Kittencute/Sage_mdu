"""Target-scoped, standalone Zenoh NUC: local unit/fleet socket and Jetson TCP endpoint."""

import json
from pathlib import Path

import pytest
import yaml

from fleet_config import model
from fleet_config.model import Instance
from fleet_config.paths import FLEET_SOCKET_PATH
from fleet_config.render import render_target


@pytest.fixture
def example_site(monkeypatch):
    monkeypatch.setattr(
        model, "SITE_FILE", model.SOURCE_ROOT / "fleet_config" / "site.example.yaml"
    )


def rendered(name: str, tmp_path: Path) -> Path:
    out = tmp_path / name
    render_target(name, Instance(1), out)
    return out


def test_physical_uses_local_socket_and_lan_listener(example_site, monkeypatch, tmp_path):
    monkeypatch.setenv("SAGE_PHYSICAL_ROUTER_ADDRESS", "10.132.134.193")
    out = rendered("terrascout-physical", tmp_path)

    services = yaml.safe_load((out / "compose.yaml").read_text())["services"]
    assert "fleet-router" in services
    assert "fleet-router" in services["unit-terrascout1"]["depends_on"]
    assert "mosquitto" not in services

    fleet = json.loads((out / "zenoh/fleet-router.json5").read_text())
    assert "tcp/10.132.134.193:7447" in fleet["listen"]["endpoints"]
    socket = f"unixsock-stream/{FLEET_SOCKET_PATH}"
    assert socket in fleet["listen"]["endpoints"]

    unit = json.loads((out / "units/terrascout1/zenoh-router.json5").read_text())
    assert unit["connect"]["endpoints"] == [socket]
    assert {s["id"] for s in unit["access_control"]["subjects"]} == {"internal", "boundary"}
    boundary = next(s for s in unit["access_control"]["subjects"] if s["id"] == "boundary")
    assert boundary["link_protocols"] == ["unixsock-stream"]
    assert "interfaces" not in boundary
    if "downsampling" in unit:
        assert all(block["link_protocols"] == ["unixsock-stream"] for block in unit["downsampling"])


def test_physical_defaults_to_loopback_only(example_site, monkeypatch, tmp_path):
    monkeypatch.delenv("SAGE_PHYSICAL_ROUTER_ADDRESS", raising=False)
    out = rendered("terrascout-physical", tmp_path)
    fleet = json.loads((out / "zenoh/fleet-router.json5").read_text())
    assert "tcp/127.0.0.1:7447" in fleet["listen"]["endpoints"]
    unit = json.loads((out / "units/terrascout1/zenoh-router.json5").read_text())
    assert unit["connect"]["endpoints"] == [f"unixsock-stream/{FLEET_SOCKET_PATH}"]


def test_original_physical_target_unchanged(example_site, monkeypatch, tmp_path):
    monkeypatch.setenv("SAGE_PHYSICAL_ROUTER_ADDRESS", "10.132.134.193")
    out = rendered("terrascout1", tmp_path)
    services = yaml.safe_load((out / "compose.yaml").read_text())["services"]
    assert "fleet-router" not in services
    assert not (out / "zenoh/fleet-router.json5").exists()
    unit = json.loads((out / "units/terrascout1/zenoh-router.json5").read_text())
    assert unit["connect"]["endpoints"] == ["tcp/192.0.2.1:7447"]
    subjects = unit["access_control"]["subjects"]
    assert any(subject["id"].startswith("boundary_") for subject in subjects)


def test_simulation_router_unchanged(example_site, monkeypatch, tmp_path):
    monkeypatch.setenv("SAGE_PHYSICAL_ROUTER_ADDRESS", "10.132.134.193")
    out = rendered("sim-elevation-pc", tmp_path)
    services = yaml.safe_load((out / "compose.yaml").read_text())["services"]
    assert "fleet-router" in services
    fleet = json.loads((out / "zenoh/fleet-router.json5").read_text())
    assert "tcp/10.132.135.87:7447" in fleet["listen"]["endpoints"]
