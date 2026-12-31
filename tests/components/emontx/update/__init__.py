from pathlib import Path

import esphome.codegen as cg
from esphome.components import sha256
from esphome.types import ConfigType
from tests.testing_helpers import ComponentManifestOverride

SDK_DOUBLE = Path(__file__).parent / "__sdk"
# A shared test binary needs one FreeRTOS queue double
FREERTOS_DOUBLE = Path(__file__).parents[2] / "speaker_source" / "__sdk"


def override_manifest(manifest: ComponentManifestOverride) -> None:
    # The platform's own to_code needs a configured hub; only its defines are wanted here,
    # the shared UART of the hub, and what emontx_visitor_block_test.cpp needs to build the updater.
    async def to_code_testing(config: ConfigType) -> None:
        cg.add_define("USE_EMONTX_VERSION")
        cg.add_define("USE_EMONTX_VERSION_CALLBACK")
        cg.add_define("USE_EMONTX_SHARED_UART")
        cg.add_define("USE_SERIAL_PROXY")
        cg.add_build_flag(f"-I{SDK_DOUBLE}")
        cg.add_build_flag(f"-I{FREERTOS_DOUBLE}")
        # Suppressed for a dependency, but the host needs the library it links
        await sha256.to_code({})

    manifest.to_code = to_code_testing
    manifest.dependencies = manifest.dependencies + [
        "api",
        "json",
        "serial_proxy",
        "update",
    ]
