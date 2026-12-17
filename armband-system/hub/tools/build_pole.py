"""Build the shareable pole downloads in a directory outside the repo.
Run with Python 3.12, bleak==3.1.0, ifaddr==0.2.0 and pyinstaller==6.22.3 on Windows.
"""
import argparse
import base64
import hashlib
import io
import importlib.metadata
from pathlib import Path
import subprocess
import sys
import tempfile
import zipfile

HERE = Path(__file__).resolve().parent
JUDGE = HERE.parents[2] / "judge-view"
ASSETS = [HERE / name for name in ("pole.html", "ble_map_pole.html", "room.workshop.example.json",
                                   "room.example.json")] + [JUDGE / "views/live-map.html", JUDGE / "theme.css"]
SOURCES = [HERE / name for name in ("pole_app.py", "ble_map.py", "ble_range.py")]

# Official uv wheels from PyPI. macOS needs no preinstalled Python or developer tools.
MAC = r'''#!/bin/bash
set -euo pipefail
umask 077
echo "SafeFlow Pole • Opening the receiver in your browser."
echo "First launch downloads uv, Python 3.12 and Bleak. Keep this window open."
trap 'echo "Setup failed. Check your internet connection, then try again."; read -r -p "Press Return to close." || true' ERR
base="$HOME/Library/Application Support/SafeFlow Pole"
mkdir -p "$base"
cd "$base"
case "$(/usr/bin/uname -m)" in
  arm64)
    wheel="b2/26/bd6438cf6d84a6b0b608bcbe9f353d8e424f8fe3b1b73a768984a76bf80b/uv-0.9.5-py3-none-macosx_11_0_arm64.whl"
    digest="8603bb902e578463c50c3ddd4ee376ba4172ccdf4979787f8948747d1bb0e18b";;
  x86_64)
    wheel="4e/6c/3508d67f80aac0ddb5806680a6735ff6cb5a14e9b697e5ae145b01050880/uv-0.9.5-py3-none-macosx_10_12_x86_64.whl"
    digest="922cd784cce36bbdc7754b590d28c276698c85791c18cd4c6a7e917db4480440";;
  *) echo "Unsupported Mac architecture"; exit 1;;
esac
bin="$base/uv-0.9.5-$(/usr/bin/uname -m)"
if [ ! -x "$bin" ]; then
  /usr/bin/curl --fail --show-error --location --proto '=https' --retry 2 "https://files.pythonhosted.org/packages/$wheel" -o runtime.whl
  printf '%s  runtime.whl\n' "$digest" | /usr/bin/shasum -a 256 -c -
  /usr/bin/unzip -p runtime.whl '*/scripts/uv' > "$bin.tmp"
  /bin/chmod 700 "$bin.tmp"
  /bin/mv "$bin.tmp" "$bin"
  /bin/rm runtime.whl
fi
/usr/bin/base64 -D > pole.zip <<'SAFEEOF'
__BUNDLE__
SAFEEOF
printf '%s  pole.zip\n' "__SHA__" | /usr/bin/shasum -a 256 -c -
/usr/bin/unzip -oq pole.zip -d app
"$bin" run --no-project --managed-python --python 3.12 --with bleak==3.1.0 --with ifaddr==0.2.0 python -B app/pole_app.py
'''


def entry(name, mode=0o644):
    info = zipfile.ZipInfo(name)
    info.create_system = 3
    info.external_attr = (0o100000 | mode) << 16
    info.compress_type = zipfile.ZIP_DEFLATED
    return info


def mac(out):
    bundle = io.BytesIO()
    with zipfile.ZipFile(bundle, "w") as z:
        for path in ASSETS + SOURCES:
            z.writestr(entry(path.name),path.read_bytes())
    raw = bundle.getvalue()
    script = MAC.replace("__BUNDLE__",base64.encodebytes(raw).decode().rstrip()).replace(
        "__SHA__",hashlib.sha256(raw).hexdigest())
    with zipfile.ZipFile(out/"SafeFlow-Pole-Mac.zip", "w") as z:
        z.writestr(entry("SafeFlow Pole.command",0o755),script.encode("utf-8"))


def windows(out):
    with tempfile.TemporaryDirectory(prefix="sfpole-") as temp:
        notices = Path(temp) / "Third-party-notices.txt"
        with notices.open("w", encoding="utf-8") as file:
            license_path = Path(sys.base_prefix) / "LICENSE.txt"
            if license_path.exists():
                file.write(license_path.read_text(encoding="utf-8",errors="replace"))
            for dist in importlib.metadata.distributions():
                if dist.name.lower().startswith(("bleak","winrt","typing_extensions","ifaddr")):
                    for item in dist.files or []:
                        if "license" in item.name.lower():
                            file.write("\n\n" + dist.name + " " + dist.version + "\n")
                            file.write(item.read_text(encoding="utf-8"))
        cmd = [sys.executable, "-m", "PyInstaller", "--noconfirm", "--onefile", "--windowed",
               "--noupx", "--exclude-module", "numpy", "--exclude-module", "PIL", "--name", "SafeFlow-Pole-Windows", "--distpath", str(out),
               "--workpath", temp, "--specpath", temp, "--collect-submodules", "winrt",
               "--hidden-import", "bleak.backends.winrt.scanner", "--log-level", "WARN"]
        for path in [*ASSETS, notices]:
            cmd.extend(["--add-data", str(path)+";."])
        subprocess.run([*cmd, str(HERE / "pole_app.py")], check=True, cwd=temp)
        (out/notices.name).write_bytes(notices.read_bytes())
        subprocess.run([str(out/"SafeFlow-Pole-Windows.exe"),"--self-test"], check=True,timeout=45)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("out", type=Path)
    args = parser.parse_args()
    out = args.out.resolve()
    out.mkdir(parents=True, exist_ok=True)
    mac(out)
    if sys.platform == "win32":
        windows(out)
