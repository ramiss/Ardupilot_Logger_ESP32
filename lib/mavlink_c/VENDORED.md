# Vendored MAVLink C library

Official mavgen C output (MAVLink 2, `ardupilotmega` dialect and everything it
includes), generated from **exactly the message definitions ArduPlane 4.7.2 is
built with**:

- ArduPilot tag `Plane-4.7.2`
- `modules/mavlink` submodule commit `288b907c384a892c8519bfe271682424b1e1a3a0` (2026-04-06)
- `modules/mavlink/pymavlink` (mavgen) commit `ec06837a50688b5974094876c3c9d1b8bf86629d`

Taken from the ArduPilot SITL build tree
(`build/sitl/libraries/GCS_MAVLink/include/mavlink/v2.0`), where waf runs mavgen.
Nothing was edited. Only the dialects that `ardupilotmega/mavlink.h` pulls in are kept.

To regenerate (any ArduPilot checkout):

    python modules/mavlink/pymavlink/tools/mavgen.py --lang=C --wire-protocol=2.0 \
        --output=OUT modules/mavlink/message_definitions/v1.0/ardupilotmega.xml

Messages the logger uses: HEARTBEAT (0), SYSTEM_TIME (2), STATUSTEXT (253),
REMOTE_LOG_DATA_BLOCK (184), REMOTE_LOG_BLOCK_STATUS (185).
