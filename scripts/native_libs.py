# PlatformIO pre-script for the native (host simulator) environment:
# link Winsock on Windows, pthreads elsewhere.
Import("env")  # noqa: F821  (provided by PlatformIO/SCons)
import sys

if sys.platform.startswith("win"):
    env.Append(LIBS=["ws2_32"])  # noqa: F821
else:
    env.Append(LIBS=["pthread"])  # noqa: F821
env.Append(LINKFLAGS=["-pthread"])  # noqa: F821
