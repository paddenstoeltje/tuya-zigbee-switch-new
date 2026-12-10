from typing import Iterator

import pytest

from tests.conftest import Device
from tests.zcl_consts import (
    ZCL_ATTR_ONOFF,
    ZCL_CLUSTER_LEVEL_CONTROL,
    ZCL_CLUSTER_ON_OFF,
    ZCL_CMD_LEVEL_MOVE,
    ZCL_CMD_LEVEL_MOVE_TO_LEVEL_WITH_ON_OFF,
    ZCL_CMD_LEVEL_MOVE_WITH_ON_OFF,
    ZCL_CMD_LEVEL_STOP,
    ZCL_CMD_ONOFF_OFF,
    ZCL_CMD_ONOFF_ON,
    ZCL_LEVEL_MOVE_UP,
)

EP = 1
RELAY = "C0"
ATTR_TIME_BEFORE_DIM = 0xFF11
ATTR_MAX_DIM_TIME = 0xFF12
ATTR_MIN_LEVEL = 0xFF14
ZCL_ATTR_CURRENT_LEVEL = 0x0000


@pytest.fixture
def device_config() -> str:
    return "StubManufacturer;StubDevice;PC0;"


@pytest.fixture
def dev(device: Device) -> Iterator[Device]:
    device.freeze_time()
    yield device


def relay_closed(dev: Device) -> bool:
    return dev.get_gpio(RELAY, refresh=True)


def on_off(dev: Device) -> bool:
    return dev.read_zigbee_attr(EP, ZCL_CLUSTER_ON_OFF, ZCL_ATTR_ONOFF) == "1"


def level(dev: Device) -> int:
    return int(
        dev.read_zigbee_attr(EP, ZCL_CLUSTER_LEVEL_CONTROL, ZCL_ATTR_CURRENT_LEVEL)
    )


def attr(dev: Device, a: int) -> int:
    return int(dev.read_zigbee_attr(EP, ZCL_CLUSTER_ON_OFF, a))


def move(dev: Device) -> None:
    dev.call_zigbee_cmd(
        EP, ZCL_CLUSTER_LEVEL_CONTROL, ZCL_CMD_LEVEL_MOVE, bytes([ZCL_LEVEL_MOVE_UP, 50])
    )


def stop(dev: Device) -> None:
    dev.call_zigbee_cmd(EP, ZCL_CLUSTER_LEVEL_CONTROL, ZCL_CMD_LEVEL_STOP)


def test_move_holds_relay_until_stop(dev: Device):
    move(dev)
    assert relay_closed(dev)
    dev.step_time(attr(dev, ATTR_TIME_BEFORE_DIM) + 1000)
    assert relay_closed(dev)
    stop(dev)
    assert not relay_closed(dev)


def test_move_from_off_ends_on_with_ramped_level(dev: Device):
    before = attr(dev, ATTR_TIME_BEFORE_DIM)
    full = attr(dev, ATTR_MAX_DIM_TIME)
    move(dev)
    dev.step_time(before + full // 2)
    stop(dev)
    assert on_off(dev)
    assert abs(level(dev) - (attr(dev, ATTR_MIN_LEVEL) + 127)) <= 5


def test_plain_stop_after_move_with_onoff_from_off(dev: Device):
    assert int(dev.read_zigbee_attr(EP, ZCL_CLUSTER_LEVEL_CONTROL, 0x000F)) == 0
    dev.call_zigbee_cmd(
        EP, ZCL_CLUSTER_LEVEL_CONTROL, ZCL_CMD_LEVEL_MOVE_WITH_ON_OFF,
        bytes([ZCL_LEVEL_MOVE_UP, 50]),
    )
    dev.step_time(attr(dev, ATTR_TIME_BEFORE_DIM) + 500)
    assert relay_closed(dev)
    assert not on_off(dev)
    # Telink checks ExecuteIfOff before forwarding plain STOP while off.
    options = int(dev.read_zigbee_attr(EP, ZCL_CLUSTER_LEVEL_CONTROL, 0x000F))
    assert options & 0x01
    stop(dev)
    assert not relay_closed(dev)
    assert on_off(dev)
    assert int(dev.read_zigbee_attr(EP, ZCL_CLUSTER_LEVEL_CONTROL, 0x000F)) == 0


def test_short_move_stop_toggles(dev: Device):
    move(dev)
    dev.step_time(attr(dev, ATTR_TIME_BEFORE_DIM) // 2)
    stop(dev)
    assert on_off(dev)


def test_stop_during_on_pulse_still_releases_relay_and_keeps_state(dev: Device):
    dev.call_zigbee_cmd(EP, ZCL_CLUSTER_ON_OFF, ZCL_CMD_ONOFF_ON)
    assert relay_closed(dev)
    dev.step_time(10)
    stop(dev)
    assert not relay_closed(dev)
    assert on_off(dev)


def test_on_then_move_then_stop_keeps_light_on(dev: Device):
    dev.call_zigbee_cmd(EP, ZCL_CLUSTER_ON_OFF, ZCL_CMD_ONOFF_ON)
    dev.step_time(10)
    move(dev)
    assert relay_closed(dev)
    dev.step_time(attr(dev, ATTR_TIME_BEFORE_DIM) + 500)
    stop(dev)
    assert not relay_closed(dev)
    assert on_off(dev)


def test_stop_cancels_move_to_level_sequence(dev: Device):
    dev.call_zigbee_cmd(
        EP,
        ZCL_CLUSTER_LEVEL_CONTROL,
        ZCL_CMD_LEVEL_MOVE_TO_LEVEL_WITH_ON_OFF,
        bytes([200, 0, 0]),
    )
    assert relay_closed(dev)
    dev.step_time(attr(dev, ATTR_TIME_BEFORE_DIM) + 200)
    stop(dev)
    assert not relay_closed(dev)
    dev.step_time(60000)
    assert not relay_closed(dev)
    assert on_off(dev)
    assert level(dev) < 200


def test_move_to_level_completes_at_target(dev: Device):
    dev.call_zigbee_cmd(
        EP,
        ZCL_CLUSTER_LEVEL_CONTROL,
        ZCL_CMD_LEVEL_MOVE_TO_LEVEL_WITH_ON_OFF,
        bytes([200, 0, 0]),
    )
    dev.step_time(attr(dev, ATTR_TIME_BEFORE_DIM) + attr(dev, ATTR_MAX_DIM_TIME) + 500)
    assert not relay_closed(dev)
    assert on_off(dev)
    assert level(dev) == 200


def test_off_command_after_stop(dev: Device):
    move(dev)
    dev.step_time(attr(dev, ATTR_TIME_BEFORE_DIM) + 500)
    stop(dev)
    dev.call_zigbee_cmd(EP, ZCL_CLUSTER_ON_OFF, ZCL_CMD_ONOFF_OFF)
    dev.step_time(500)
    assert not on_off(dev)
    assert not relay_closed(dev)
