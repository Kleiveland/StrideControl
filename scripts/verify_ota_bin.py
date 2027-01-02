import hashlib
import os
import struct
import sys

Import("env")

OTA_DESC_OFFSET = 0x120
OTA_DESC_MAGIC = 0x53434F54  # "SCOT"
OTA_DESC_VERSION = 1
OTA_DESC_SIZE = 40

ENV_TARGETS = {
    "seeed_xiao_esp32s3_testbench": ("xiao-s3-testbench", 0x280000),
    "esp32-s3-devkitc-1-testbench": ("xiao-s3-testbench", 0x400000),
    "esp32-s3-devkitc-1": ("devkitc1-t610", 0x400000),
    "seeed_xiao_esp32s3": ("devkitc1-t610", 0x280000),
}


def verify_ota_binary(source, target, env):
    pio_env = env.get("PIOENV", "")
    if pio_env not in ENV_TARGETS:
        return

    # Skip OTA descriptor check for PlatformIO unit test binaries (pio test), which do not link OtaManager.
    cppdefs = env.get("CPPDEFINES", [])
    if env.get("PIOTEST_RUNNING_NAME") or os.environ.get("PIOTEST_RUNNING_NAME") or any(
        (d == "UNIT_TEST" or (isinstance(d, (list, tuple)) and len(d) > 0 and d[0] == "UNIT_TEST"))
        for d in cppdefs
    ):
        return

    expected_target, max_part_size = ENV_TARGETS[pio_env]
    bin_path = str(target[0])
    if not os.path.isfile(bin_path):
        sys.stderr.write(f"[verify_ota_bin] ERROR: firmware binary not found: {bin_path}\n")
        env.Exit(1)

    with open(bin_path, "rb") as f:
        data = f.read()

    size = len(data)
    if size < OTA_DESC_OFFSET + OTA_DESC_SIZE:
        sys.stderr.write(f"[verify_ota_bin] ERROR: binary too small ({size} bytes)\n")
        env.Exit(1)

    if size > max_part_size:
        sys.stderr.write(
            f"[verify_ota_bin] ERROR: binary size {size} exceeds OTA partition {max_part_size}\n"
        )
        env.Exit(1)

    if data[0] != 0xE9:
        sys.stderr.write(f"[verify_ota_bin] ERROR: missing 0xE9 ESP32 magic (got 0x{data[0]:02X})\n")
        env.Exit(1)

    (app_magic,) = struct.unpack_from("<I", data, 0x20)
    if app_magic != 0xABCD5432:
        sys.stderr.write(
            f"[verify_ota_bin] ERROR: missing esp_app_desc_t magic at 0x20 (got 0x{app_magic:08X})\n"
        )
        env.Exit(1)

    magic, version, reserved, raw_target = struct.unpack_from("<IHH32s", data, OTA_DESC_OFFSET)
    if magic != OTA_DESC_MAGIC or version != OTA_DESC_VERSION:
        sys.stderr.write(
            f"[verify_ota_bin] ERROR: invalid StrideControlOtaDesc at 0x{OTA_DESC_OFFSET:X} "
            f"(magic=0x{magic:08X}, version={version})\n"
        )
        env.Exit(1)

    nul_idx = raw_target.find(b"\x00")
    if nul_idx < 0:
        sys.stderr.write("[verify_ota_bin] ERROR: targetId in descriptor is not NUL-terminated\n")
        env.Exit(1)

    actual_target = raw_target[:nul_idx].decode("ascii", errors="replace")
    if actual_target != expected_target:
        sys.stderr.write(
            f"[verify_ota_bin] ERROR: target mismatch at 0x{OTA_DESC_OFFSET:X}: "
            f"expected '{expected_target}', found '{actual_target}'\n"
        )
        env.Exit(1)

    sha256 = hashlib.sha256(data).hexdigest()
    pct = (size * 100.0) / max_part_size
    print(
        f"[verify_ota_bin] OK: env={pio_env} target='{actual_target}' "
        f"offset=0x{OTA_DESC_OFFSET:X} size={size} B ({pct:.1f}% of 0x{max_part_size:X}) sha256={sha256[:16]}..."
    )


env.AddPostAction("$BUILD_DIR/${PROGNAME}.bin", verify_ota_binary)
