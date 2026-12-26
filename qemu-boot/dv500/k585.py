"""Local SIP-K585K5 test inputs and expectations for the DV500 bench."""

from dataclasses import dataclass
from pathlib import Path

from defib.protocol.base import ProtocolError
from defib.protocol.hisilicon_cv6xx import HiSiliconCV6xx, parse_cv6xx_boot
from defib.recovery.fit import PROMPT, _until, boot_fit, read_fit
from defib.recovery.session import RecoverySession

CHIP = "hi3519dv500"
LOADER = "u-boot-hi3519dv500-sip-k585k5.bin"
FIT = "k585-ram.itb"
ADDRESS = 0x44000000
READY = b"K585-RAM-READY"
SHELL = b"K585-Linux # "


async def offline_console(link, banner):
    """Enter the RAM shell without starting the network or video services."""
    startup, ready, reply = banner.rpartition(READY)
    if not ready:
        raise ProtocolError("Missing RAM ready marker")
    # Only k585-start consumes a record. A diagnostic FIT starts sh directly.
    auto = b"K585-AUTO-V1" in startup
    if auto and not reply.strip():
        await link.write(b"OFFLINE\n")

    # The read that found READY may also contain part or all of the prompt.
    if SHELL not in reply:
        last_line = reply.rsplit(b"\n", 1)[-1]
        remaining = SHELL.removeprefix(last_line)
        reply += await _until(link, remaining, 10)
    if b"K585_AUTO_FAILED" in reply or (auto and b"K585_OFFLINE" not in reply):
        raise ProtocolError("RAM image did not confirm offline startup")
    return reply


@dataclass(frozen=True)
class RamBundle:
    loader: bytes
    fit: bytes

    @classmethod
    def read(cls, directory: Path) -> "RamBundle":
        loader = (directory / LOADER).read_bytes()
        parse_cv6xx_boot(loader)
        return cls(loader, read_fit(directory / FIT))


async def ramboot(link, bundle, *, network=None, log=print):
    """Keep the live board's DDR checks and Linux markers in the bench."""
    session = RecoverySession(chip=CHIP, firmware_data=bundle.loader)
    protocol = HiSiliconCV6xx(require_uart_ddr=True, expected_board_id=7, expected_ddr_mib=1024)
    log("Waiting for BootROM UART DDR mode at 115200 baud")
    result = await session.run(link, protocol=protocol, handshake_timeout=60)
    if not result.success:
        raise ProtocolError(result.error or "U-Boot transfer failed")
    if bundle.fit:
        output = await boot_fit(link, bundle.fit, ADDRESS, network=network, ready=READY,
                                stop=(b"SIP-K585K5 RAM STOP:",), log=log)
    else:
        output = await _until(link, PROMPT, 30)
    log(output.decode("utf-8", errors="replace"))
    return output


if __name__ == "__main__":
    import argparse
    parser = argparse.ArgumentParser(description="Check local images without opening the UART.")
    parser.add_argument("--bundle", type=Path, required=True)
    data = RamBundle.read(parser.parse_args().bundle)
    print(f"{CHIP}: U-Boot {len(data.loader)} bytes, FIT {len(data.fit)} bytes")
