# PlatformIO extra script (env:native).
#
# `pio test -e native` and `pio run -e native` share .pio/build/native/. By
# default both link `program.exe`, so running the tests would overwrite the
# simulator that the hub starts. For test builds we link `test_program.exe`
# instead (same name on every OS), and platformio.ini points
# test_testing_command at it.
Import("env")  # noqa: F821  (provided by PlatformIO/SCons)

if "PIOTEST_RUNNING_NAME" in env:  # noqa: F821
    env.Replace(PROGNAME="test_program", PROGSUFFIX=".exe")  # noqa: F821
