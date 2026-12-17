"""Stand-in for the MediaPipe worker (landmarks.serve) used by tests.

argv: mode [n]
  ok           READY, then answer every frame with two points
  never_ready  sleep without printing READY
  exit_start   exit before READY
  hang N       answer N frames, then stop answering (but keep running)
  crash N      answer N frames, then exit
  error N      frame number N gets an error object, others are fine
"""

import json
import struct
import sys
import time

TIMESTAMP = struct.Struct("<Q")
FRAME = 4 * 3 * 3  # tests use width=4, height=3

mode = sys.argv[1]
n = int(sys.argv[2]) if len(sys.argv) > 2 else 0
out = sys.stdout.buffer
inp = sys.stdin.buffer

if mode == "never_ready":
    time.sleep(60)
    sys.exit(0)
if mode == "exit_start":
    sys.exit(3)

out.write(b"READY\n")
out.flush()
count = 0
while True:
    header = inp.read(TIMESTAMP.size)
    if len(header) != TIMESTAMP.size:
        break
    data = inp.read(FRAME)
    if len(data) != FRAME:
        break
    count += 1
    if mode == "hang" and count > n:
        time.sleep(60)
    if mode == "crash" and count > n:
        sys.exit(4)
    if mode == "error" and count == n:
        reply = {"error": "ValueError: bad timestamp"}
    else:
        reply = [[0.25, 0.5], [0.75, 0.5]]
    out.write(json.dumps(reply).encode() + b"\n")
    out.flush()
