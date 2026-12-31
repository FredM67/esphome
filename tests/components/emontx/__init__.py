import esphome.codegen as cg
from esphome.types import ConfigType
from tests.testing_helpers import ComponentManifestOverride


def override_manifest(manifest: ComponentManifestOverride) -> None:
    # Only the defines that keep core/line_reader.cpp, the shared UART and its debugger calls in the test build
    async def to_code(config: ConfigType) -> None:
        cg.add_define("USE_LINE_READER")
        cg.add_define("USE_EMONTX_SHARED_UART")
        cg.add_define("USE_SERIAL_PROXY")
        cg.add_define("USE_UART_DEBUGGER")

    manifest.to_code = to_code
    # The shared UART's client is the one subscribed to its serial proxy
    manifest.dependencies = manifest.dependencies + ["api", "serial_proxy"]
