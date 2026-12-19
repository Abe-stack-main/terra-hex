#!/usr/bin/env python3
"""Auto-download official hardware datasheets and generate offline reference index."""

from pathlib import Path
import ssl
import sys
import time
import urllib.error
import urllib.request

ROOT = Path(__file__).resolve().parent.parent
PDF_DIR = ROOT / "docs" / "references" / "pdfs"
INDEX_MD = ROOT / "docs" / "references" / "INDEX.md"

PDF_RESOURCES = {
    "feetech_sts3215_datasheet.pdf": [
        "https://www.mouser.com/datasheet/3/1361/1/108090003.pdf",
        "https://m.media-amazon.com/images/I/A11ODNKF0NL.pdf",
    ],
    "raspberry_pi_5_product_brief.pdf": [
        "https://pip.raspberrypi.com/documents/RP-008348-DS-raspberry-pi-5-product-brief.pdf",
    ],
    "esp32_series_datasheet.pdf": [
        "https://documentation.espressif.com/esp32_datasheet_en.pdf",
    ],
    "bosch_bno055_datasheet.pdf": [
        "https://www.bosch-sensortec.com/media/boschsensortec/downloads/datasheets/bst-bno055-ds000.pdf",
        "https://cdn-shop.adafruit.com/datasheets/BST_BNO055_DS000_12.pdf",
    ],
    "ceva_bno085_datasheet.pdf": [
        "https://www.ceva-ip.com/wp-content/uploads/BNO080_085-Datasheet.pdf",
        "https://raw.githubusercontent.com/sparkfun/SparkFun_VR_IMU_Breakout_BNO086_QWIIC/main/docs/component_documentation/BNO080_085-Datasheet_v1.16.pdf",
    ],
    "luxonis_oak_d_lite_datasheet.pdf": [
        "https://raw.githubusercontent.com/luxonis/depthai-hardware/master/DM9095_OAK-D-LITE_DepthAI_USB3C/Datasheet/OAK-D-Lite_Datasheet.pdf",
    ],
    "slamtec_rplidar_a1m8_datasheet.pdf": [
        "https://bucket.download.slamtec.com/b90ae0a89feba3756bc5aaa0654c296dc76ba3ff/LD108_SLAMTEC_rplidar_datasheet_A1M8_v2.2_en.pdf",
        "http://bucket.download.slamtec.com/b90ae0a89feba3756bc5aaa0654c296dc76ba3ff/LD108_SLAMTEC_rplidar_datasheet_A1M8_v2.2_en.pdf",
    ],
    "ldrobot_ld19_manual.pdf": [
        "https://m.media-amazon.com/images/I/A1ynnn3ujzL.pdf",
    ],
}

WEB_REFERENCES = [
    ("ROS 2 Jazzy + Webots Ubuntu Installation", "https://docs.ros.org/en/jazzy/Tutorials/Advanced/Simulators/Webots/Installation-Ubuntu.html"),
    ("webots_ros2 GitHub Repository", "https://github.com/cyberbotics/webots_ros2"),
    ("Nav2 Jazzy Documentation & Quickstart", "https://docs.nav2.org/jazzy/getting_started/quickstart/quickstart/"),
    ("MoveIt 2 Documentation", "https://moveit.picknik.ai/"),
    ("pymoveit2 Jazzy Python Interface", "https://docs.ros.org/en/jazzy/p/pymoveit2/"),
    ("Raspberry Pi 5 Hardware & CAD STEP Portal", "https://pip.raspberrypi.com/categories/892-raspberry-pi-5"),
]


def download_pdf(urls: list[str], dest: Path, retries: int = 1) -> tuple[bool, str]:
    headers = {
        "User-Agent": (
            "Mozilla/5.0 (X11; Linux x86_64) AppleWebKit/537.36 "
            "(KHTML, like Gecko) Chrome/126.0.0.0 Safari/537.36 TerraHexDocFetcher/1.0"
        ),
        "Accept": "application/pdf,*/*;q=0.8",
    }
    ctx = ssl.create_default_context()
    last_err = "No URLs provided"
    for url in urls:
        for attempt in range(1, retries + 1):
            try:
                req = urllib.request.Request(url, headers=headers)
                with urllib.request.urlopen(req, timeout=15, context=ctx) as resp:
                    data = resp.read()
                if not data.startswith(b"%PDF-"):
                    last_err = f"Non-PDF response from {url}"
                    break
                dest.write_bytes(data)
                return True, f"Downloaded ({len(data) // 1024} KB) from {url}"
            except (urllib.error.URLError, TimeoutError, OSError) as exc:
                last_err = f"{url} -> {exc}"
                if attempt < retries:
                    time.sleep(1.0 * attempt)
    return False, last_err


def main() -> int:
    PDF_DIR.mkdir(parents=True, exist_ok=True)
    lines = ["# TERRA-HEX Documentation & Datasheet Index\n", "## Local PDF Datasheets\n"]
    failures = 0

    for filename, urls in PDF_RESOURCES.items():
        dest = PDF_DIR / filename
        if dest.exists() and dest.read_bytes().startswith(b"%PDF-"):
            size_kb = dest.stat().st_size // 1024
            print(f"[SKIP] {filename} already exists ({size_kb} KB, valid %PDF-).", flush=True)
            lines.append(f"- `{filename}` — Cached locally (`pdfs/{filename}`, {size_kb} KB)")
            continue
        ok, msg = download_pdf(urls, dest)
        status = "OK" if ok else "FAIL"
        print(f"[{status}] {filename}: {msg}", flush=True)
        if ok:
            lines.append(f"- `{filename}` — {msg}")
        else:
            failures += 1
            lines.append(f"- `{filename}` — Download failed ({msg}); fallback URL: {urls[0]}")

    lines.append("\n## Official Software & Simulation References\n")
    for title, url in WEB_REFERENCES:
        lines.append(f"- [{title}]({url})")

    INDEX_MD.write_text("\n".join(lines) + "\n", encoding="utf-8")
    print(f"\nIndex written to {INDEX_MD}. Failures: {failures}/{len(PDF_RESOURCES)}", flush=True)
    return 0 if failures == 0 else 1


if __name__ == "__main__":
    sys.exit(main())
