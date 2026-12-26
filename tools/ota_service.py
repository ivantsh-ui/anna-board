#!/usr/bin/env python3
"""Rig side of the pet's OTA: serve the built firmware to the board.

Two endpoints on the rig service the board ALREADY talks to, so the
firmware needs no second address and no second port:

    GET /firmware/manifest   {"version": "...", "size": N, "sha256": "..."}
    GET /firmware/app.bin     the app image (firmware.bin), raw bytes

The board pulls the image, verifies the sha256 against the manifest,
writes it into app1 and reboots into it. The rig never pushes: the
board sits behind the router and cannot be connected TO.

The served image is the APP image (.pio/build/<env>/firmware.bin), not
the merged factory image -- the board writes the app into its own
app1 slot, and the bootloader and partition table do not change.

The version comes from the build's own define, and is cross-checked
against the STACKCHAN_BUILD= record the image itself embeds. If the
two disagree the image is stale, and serving it would put a version on
the board that the rig does not expect -- the board would then try to
update again, forever. So the service refuses instead.

This module is a ROUTER, mounted into tools/tts_service.py's app. It
is not a server of its own: the board has exactly one rig address
configured, and firmware has to arrive on that same one.

Undo: git checkout HEAD -- tools/tts_service.py tools/ota_service.py
"""
from __future__ import annotations

import hashlib
import logging
import os
import re
from pathlib import Path

from fastapi import APIRouter, HTTPException, Response

log = logging.getLogger("ota")

# Where the project lives. The service is started from the project
# root by its systemd unit, but resolve it from this file so it does
# not depend on the working directory.
ROOT = Path(__file__).resolve().parent.parent

# The PlatformIO environment for the board that is on the desk.
ENV = os.environ.get("STACKCHAN_OTA_ENV", "esp32s3-8mb")

# The image the board writes into app1.
APP_IMAGE = ROOT / ".pio" / "build" / ENV / "firmware.bin"

# The version define lives in platformio.ini.
PLATFORMIO_INI = ROOT / "platformio.ini"

router = APIRouter()


def _version() -> str:
    """The firmware version the build carries.

    Read from platformio.ini's build_flags for this env.
    """
    version = "dev"
    try:
        ini = PLATFORMIO_INI.read_text(encoding="utf-8")
    except OSError:
        return "dev"
    # The env block for this board, then the version define in it.
    env_match = re.search(
        r"^\[env:" + re.escape(ENV) + r"\](.*?)(?=^\[env:|\Z)",
        ini,
        re.MULTILINE | re.DOTALL,
    )
    block = env_match.group(1) if env_match else ini
    ver_match = re.search(
        r"VIBESTACKCHAN_FIRMWARE_VERSION=\\?\"([^\"\\]+)", block)
    if ver_match:
        version = ver_match.group(1)
    return version


def _image_version() -> str:
    """The version embedded in the built image itself."""
    try:
        data = APP_IMAGE.read_bytes()
    except OSError:
        return ""
    m = re.search(rb"STACKCHAN_BUILD=([0-9A-Za-z._+-]+)", data)
    return m.group(1).decode() if m else ""


def _sha256(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as fh:
        for block in iter(lambda: fh.read(1 << 20), b""):
            h.update(block)
    return h.hexdigest()


def _manifest() -> dict:
    if not APP_IMAGE.is_file():
        raise HTTPException(
            status_code=503,
            detail=f"no built image at {APP_IMAGE} -- run pio run -e {ENV}",
        )
    version = _version()
    embedded = _image_version()
    if embedded and embedded != version:
        raise HTTPException(
            status_code=409,
            detail=(f"image carries {embedded!r} but platformio.ini says "
                    f"{version!r} -- rebuild before serving"),
        )
    return {
        "version": version,
        "size": APP_IMAGE.stat().st_size,
        "sha256": _sha256(APP_IMAGE),
    }


@router.get("/firmware/manifest")
async def manifest():
    m = _manifest()
    log.info("manifest: %s %s bytes", m["version"], m["size"])
    return m


@router.get("/firmware/app.bin")
async def app_bin():
    if not APP_IMAGE.is_file():
        raise HTTPException(status_code=503, detail="no built image")
    # Read it once and hand it over. The image is ~1 MB, which is fine
    # to hold in memory for one request.
    data = APP_IMAGE.read_bytes()
    return Response(
        content=data,
        media_type="application/octet-stream",
        headers={
            "Content-Length": str(len(data)),
            "X-Firmware-Version": _version(),
        },
    )


@router.get("/firmware/status")
async def status():
    """What the rig knows about the built firmware, without serving it."""
    try:
        return _manifest()
    except HTTPException as exc:
        return {"error": exc.detail, "env": ENV, "path": str(APP_IMAGE)}
