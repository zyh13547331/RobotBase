RobotBase - STM32F407 robot chassis controller
================================================

This file is intentionally ASCII-only so that it renders correctly in the
Keil uVision editor (which uses the system ANSI codepage).

Current documentation (UTF-8) is here:

  README.md                  project overview, hardware map, build, safety model
  TOOLS/PROTOCOL.md          STM32 <-> RDK X5 binary protocol v2 (frames, CRC, states)
  TOOLS/ACCEPTANCE.md        on-vehicle safety acceptance checklist

Tools:

  TOOLS/x5_protocol.py            protocol codec (pure python, no serial deps)
  TOOLS/rdk_x5_comm.py            X5-side demo / CLI (pyserial)
  TOOLS/test_rdk_x5_protocol.py   offline protocol conformance tests
  TOOLS/fault_inject.py           hardware-in-the-loop fault injection / safety tests

Quick start:

  python TOOLS/test_rdk_x5_protocol.py -v      # no hardware needed
  python TOOLS/rdk_x5_comm.py --selftest       # no hardware needed
  python TOOLS/rdk_x5_comm.py COM7             # talk to the board
  python TOOLS/fault_inject.py --port COM7     # safety / comm fault injection

WARNING: OPEN_LOOP_TEST must stay 0 in any build that can drive a real vehicle.
         Setting it to 1 bypasses the whole safety supervisor (bench use only).

Historical note: this project was originally created from the ALIENTEK
STM32F4 demo template. The template's Chinese readme described only the
vendor's "new project" wizard steps and had no relation to the current
firmware; it has been removed to avoid confusion.
