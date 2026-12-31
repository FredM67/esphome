"""Tests for the emontx shared_uart option, a second UART served by a serial_proxy."""

from pathlib import Path

import pytest

from esphome import config, yaml_util
from esphome.components import uart
from esphome.core import CORE, ID

CONFIG = """
esphome:
  name: test

esp32:
  board: esp32dev
  framework:
    type: esp-idf

wifi:
  ssid: MySSID
  password: password1

uart:
  - id: uart_bus
    rx_pin: GPIO16
    tx_pin: GPIO17
    baud_rate: 115200
    rx_buffer_size: 2048

emontx:
  uart_id: uart_bus
"""

SHARED_UART = "  shared_uart: emontx_port\n"
API = "\napi:\n"


def _proxies(*uart_ids: str) -> str:
    entries = "".join(
        f"  - uart_id: {uart_id}\n    name: {uart_id}\n    port_type: TTL\n"
        for uart_id in uart_ids
    )
    return f"\nserial_proxy:\n{entries}"


def _validate(tmp_path: Path, extra: str = "") -> list[str]:
    path = tmp_path / "emontx_shared_uart.yaml"
    path.write_text(CONFIG + extra, encoding="utf-8")
    CORE.config_path = path
    result = config.validate_config(yaml_util.load_yaml(path), {})
    return [str(error) for error in result.errors]


def test_shared_uart_with_proxy_is_accepted(tmp_path: Path) -> None:
    assert _validate(tmp_path, SHARED_UART + API + _proxies("emontx_port")) == []


def test_shared_uart_without_proxy_is_refused(tmp_path: Path) -> None:
    errors = _validate(tmp_path, SHARED_UART + API)
    assert any(
        "shared_uart needs a serial_proxy with uart_id emontx_port" in error
        for error in errors
    ), errors


def test_proxy_on_the_real_uart_is_refused(tmp_path: Path) -> None:
    errors = _validate(
        tmp_path, SHARED_UART + API + _proxies("emontx_port", "uart_bus")
    )
    assert any(
        "serial_proxy can't use uart_bus while emontx shares it" in error
        for error in errors
    ), errors


def test_shared_uart_as_the_real_uart_is_refused(tmp_path: Path) -> None:
    path = tmp_path / "emontx_shared_uart.yaml"
    path.write_text(
        CONFIG.replace("  uart_id: uart_bus", "  uart_id: emontx_port")
        + SHARED_UART
        + API
        + _proxies("emontx_port"),
        encoding="utf-8",
    )
    CORE.config_path = path
    result = config.validate_config(yaml_util.load_yaml(path), {})
    errors = [str(error) for error in result.errors]
    assert len(errors) == 1, errors
    assert "uart_id and shared_uart must be different UARTs" in errors[0]


def test_shared_uart_without_api_is_refused(tmp_path: Path) -> None:
    errors = _validate(tmp_path, SHARED_UART + _proxies("emontx_port"))
    assert any("requires component api" in error for error in errors), errors


@pytest.mark.parametrize(
    "extra", ["", API + _proxies("uart_bus")], ids=["alone", "proxy_on_the_real_uart"]
)
def test_no_shared_uart_changes_nothing(tmp_path: Path, extra: str) -> None:
    assert _validate(tmp_path, extra) == []


def test_shared_uart_is_unclocked(tmp_path: Path) -> None:
    assert _validate(tmp_path, SHARED_UART + API + _proxies("emontx_port")) == []
    assert uart.is_unclocked(ID("emontx_port"))
    assert not uart.is_unclocked(ID("uart_bus"))
