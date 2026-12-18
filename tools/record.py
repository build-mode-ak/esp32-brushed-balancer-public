"""Records the charts of the web page into a CSV file.

    python tools/record.py                              the robot at 192.168.4.1 into run.csv, until Ctrl+C
    python tools/record.py 192.168.1.50 30 push.csv     another address, 30 seconds, another file

The PC must be on the Wi-Fi network of the robot. The robot sends 100 points a second (src/app/telemetry.h): tilt, tilt
rate, speed, turn rate, their targets, the command to the motors and what each of the three controllers asked for.

Needs the standard library only.
"""

import argparse
import base64
import os
import socket
import struct
import time

CHART_FRAME = 1                     # the first byte of a frame with chart points
POINT = struct.Struct("<I11hBB")    # one point, see ChartSample in src/app/telemetry.h
NO_VALUE = -32768                   # the robot had nothing to send, for example no LQR in idle
STEP_S = 0.002
MODES = ("idle", "armed", "balancing")
CONTROLLERS = ("PID", "LQR", "NN")

# The numbers of a point in their order: the column and what one unit is divided by
VALUES = (("theta_deg", 100), ("theta_target_deg", 100), ("omega_dps", 10), ("u_pct", 100), ("u_pid_pct", 100),
          ("u_lqr_pct", 100), ("u_nn_pct", 100), ("v_mps", 1000), ("v_ref_mps", 1000), ("yaw_dps", 10),
          ("yaw_ref_dps", 10))
COLUMNS = ["t_s"] + [name for name, _ in VALUES] + ["mode", "leader", "motors_on"]


def connect(host, port=80):
    """Opens the WebSocket at /ws. Returns the socket and the bytes that came after the handshake."""
    s = socket.create_connection((host, port), timeout=5)
    key = base64.b64encode(os.urandom(16)).decode()
    s.sendall(("GET /ws HTTP/1.1\r\nHost: %s\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n"
               "Sec-WebSocket-Key: %s\r\nSec-WebSocket-Version: 13\r\n\r\n" % (host, key)).encode())
    reply = b""
    while b"\r\n\r\n" not in reply:
        chunk = s.recv(1024)
        if not chunk:
            raise ConnectionError("the robot closed the connection")
        reply += chunk
    first_line = reply.split(b"\r\n")[0]
    if b" 101 " not in first_line:
        raise ConnectionError("no WebSocket at %s: %s" % (host, first_line.decode()))
    return s, reply.split(b"\r\n\r\n", 1)[1]


def frame_size(data):
    """(bytes before the payload, bytes of the payload) of the first frame in data. None if its header is not here yet.
    The robot sends nothing longer than 65535 bytes."""
    if len(data) < 2:
        return None
    length = data[1] & 0x7F
    if length < 126:
        return 2, length
    if len(data) < 4:
        return None
    return 4, struct.unpack(">H", data[2:4])[0]


def payloads(s, data):
    """Yields what the robot sends, frame by frame. data: the bytes that are here already."""
    while True:
        size = frame_size(data)
        if size is None or len(data) < sum(size):
            chunk = s.recv(4096)
            if not chunk:
                return
            data += chunk
            continue
        end = sum(size)
        yield data[size[0]:end]
        data = data[end:]


def points(payload):
    """The chart points in a frame, or nothing if it is another kind of frame."""
    if len(payload) < 4 or payload[0] != CHART_FRAME:
        return
    for i in range(payload[1]):
        yield POINT.unpack_from(payload, 4 + POINT.size * i)


def csv_row(point, first_step):
    step, *numbers, flags, _ = point
    row = ["%.3f" % ((step - first_step) * STEP_S)]
    row += ["" if n == NO_VALUE else "%g" % (n / scale) for n, (_, scale) in zip(numbers, VALUES)]
    row += [MODES[flags & 3], CONTROLLERS[(flags >> 2) & 3], "1" if flags & 16 else "0"]
    return ",".join(row) + "\n"


def record(s, data, out, seconds):
    """Writes points until the time is up, Ctrl+C or the end of the connection. Returns how many."""
    out.write(",".join(COLUMNS) + "\n")
    started = time.time()
    first_step = None
    count = 0
    try:
        for payload in payloads(s, data):
            if seconds is not None and time.time() - started >= seconds:
                break
            for point in points(payload):
                if first_step is None:
                    first_step = point[0]
                out.write(csv_row(point, first_step))
                count += 1
    except KeyboardInterrupt:
        pass
    except socket.timeout:
        print("no data for 3 s: is the robot still on?")
    return count


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("robot", nargs="?", default="192.168.4.1", help="address or address:port (default %(default)s)")
    ap.add_argument("seconds", nargs="?", type=float, help="how long to record (default: until Ctrl+C)")
    ap.add_argument("file", nargs="?", default="run.csv", help="the CSV file to write (default %(default)s)")
    args = ap.parse_args()

    host, _, port = args.robot.partition(":")
    s, data = connect(host, int(port or 80))
    s.settimeout(3)
    print("recording %s into %s%s" % (args.robot, args.file,
                                      "" if args.seconds is None else " for %.0f s" % args.seconds))
    with open(args.file, "w", newline="\n") as out:
        count = record(s, data, out, args.seconds)
    print("%d points, %.1f s" % (count, count / 100.0))


if __name__ == "__main__":
    main()
