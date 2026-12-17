# PlatformIO pre-script: bake the git version into the firmware as FW_VERSION
# (shown on the serial console and in the mDNS TXT record "fw").
import subprocess

Import("env")

try:
    version = subprocess.check_output(
        ["git", "describe", "--always", "--dirty", "--tags"],
        cwd=env.subst("$PROJECT_DIR"), stderr=subprocess.DEVNULL, text=True,
    ).strip()
except Exception:
    version = "unknown"

env.Append(CPPDEFINES=[("FW_VERSION", env.StringifyMacro(version))])
print("FW_VERSION =", version)
