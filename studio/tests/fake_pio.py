"""A stand-in for `pio` in the firmware tests: prints realistic PlatformIO output.

FAKE_PIO_MODE: ok (default) | fail | slow (runs ~60 s, printing) | testfail
FAKE_PIO_LOG: append argv (one JSON list per line) and the pid to this file.
"""
import json
import os
import sys
import time

argv = sys.argv[1:]
mode = os.environ.get("FAKE_PIO_MODE", "ok")
if os.environ.get("FAKE_PIO_LOG"):
    with open(os.environ["FAKE_PIO_LOG"], "a") as f:
        f.write(json.dumps({"argv": argv, "pid": os.getpid()}) + "\n")


def out(s, err=False):
    print(s, file=sys.stderr if err else sys.stdout, flush=True)


if argv[:2] == ["device", "list"]:
    out(json.dumps([
        {"port": "/dev/ttyS0", "description": "n/a", "hwid": "n/a"},
        {"port": "/dev/ttyACM0", "description": "USB JTAG/serial debug unit",
         "hwid": "USB VID:PID=303A:1001 SER=F4:12:FA:00:11:22 LOCATION=1-4:1.0"},
        {"port": "/dev/ttyUSB1", "description": "FT232R USB UART", "hwid": "USB VID:PID=0403:6001 SER=A1"},
        {"port": "/dev/ttyUSB0", "description": "CP2102 USB to UART Bridge Controller",
         "hwid": "USB VID:PID=10C4:EA60 SER=0001 LOCATION=1-2:1.0"},
    ]))
    sys.exit(0)

if argv[:1] == ["test"]:
    out("Verbosity level can be increased via `-v, -vv, or -vvv` option")
    out("Collected 2 tests")
    out("Processing test_fwp1 in native environment")
    out("test/test_fwp1/test_fwp1.cpp:360: test_crc_check_value\t[PASSED]")
    if mode == "testfail":
        out("test/test_fwp1/test_fwp1.cpp:173: test_every_vector_encodes\t[FAILED]")
        out("============ 12 test cases: 1 failed, 11 succeeded in 00:00:01.200 ============")
        sys.exit(1)
    out("============ 12 test cases: 12 succeeded in 00:00:01.200 ============")
    sys.exit(0)

if argv[:1] == ["run"]:
    env = argv[argv.index("-e") + 1] if "-e" in argv else "default"
    out(f"Processing {env} (platform: espressif32 @ 8.0.0; board: esp32-s3-devkitc-1; framework: arduino)")
    out("-" * 60)
    if "clean" in argv:
        out(f"Removing .pio/build/{env}")
        out("Done cleaning")
        sys.exit(0)
    out("\x1b[32mCompiling .pio/build/x/src/main.cpp.o\x1b[0m")
    if mode == "slow":
        for i in range(600):
            out(f"Compiling .pio/build/x/src/file{i}.cpp.o")
            time.sleep(0.1)
    if mode == "fail":
        out("src/main.cpp:12:5: error: 'foo' was not declared in this scope", err=True)
        out("*** [.pio/build/x/src/main.cpp.o] Error 1", err=True)
        out("========================= [FAILED] Took 2.10 seconds =========================")
        sys.exit(1)
    out("Linking .pio/build/x/firmware.elf")
    out("RAM:   [=         ]  14.6% (used 47812 bytes from 327680 bytes)")
    out("Flash: [==        ]  21.3% (used 1395281 bytes from 6553600 bytes)")
    if "upload" in argv:
        port = argv[argv.index("--upload-port") + 1] if "--upload-port" in argv else "/dev/ttyUSB0"
        out(f"Uploading .pio/build/{env}/firmware.bin")
        out(f"Serial port {port}")
        out("Writing at 0x00010000... (10 %)\rWriting at 0x00020000... (100 %)")
        out("Hard resetting via RTS pin...")
    out("========================= [SUCCESS] Took 3.14 seconds =========================")
    sys.exit(0)

out(f"fake pio: unsupported {argv}", err=True)
sys.exit(2)
