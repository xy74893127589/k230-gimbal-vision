#!/usr/bin/env python3

import argparse
import math
import socket
import time


PARAMS = {
    "speed_kp": [8.0, 0.0, 30.0],
    "speed_ki": [0.1, 0.0, 5.0],
    "speed_kd": [0.0, 0.0, 10.0],
    "line_kp": [11.0, 0.0, 40.0],
    "line_kd": [6.0, 0.0, 30.0],
    "straight_speed": [30.0, 5.0, 60.0],
    "corner_speed_min": [18.0, 5.0, 40.0],
    "turn_limit": [14.0, 1.0, 25.0],
    "bias_reduction": [8.0, 0.0, 25.0],
    "hit_reduction": [2.0, 0.0, 10.0],
    "search_speed": [16.0, 5.0, 35.0],
    "search_turn": [7.0, 1.0, 20.0],
    "corner_speed": [16.0, 5.0, 35.0],
    "corner_turn": [8.0, 1.0, 20.0],
    "corner_exit_bias": [0.3, 0.05, 1.0],
    "corner_min_hold_ms": [250.0, 50.0, 1000.0],
    "corner_exit_stable_ms": [60.0, 20.0, 500.0],
    "corner_max_hold_ms": [1200.0, 50.0, 3000.0],
    "line_lost_stop_ms": [900.0, 100.0, 3000.0],
    "max_target_pulses": [25.0, 5.0, 40.0],
}


def send_line(client, line):
    client.sendall((line + "\r\n").encode("ascii"))


def send_config(client, sequence):
    send_line(client, f"$CFGSTART,{sequence},{len(PARAMS)}")
    for name, (value, minimum, maximum) in PARAMS.items():
        send_line(client, f"$C,{name},{value:.4f},{minimum:.4f},{maximum:.4f}")
    send_line(client, f"$CFGEND,{sequence}")


def handle_command(client, line, config_sequence):
    if line == "$GET":
        config_sequence += 1
        send_config(client, config_sequence)
    elif line == "$START":
        send_line(client, "$ACKCMD,start")
    elif line == "$STOP":
        send_line(client, "$ACKCMD,stop")
    elif line.startswith("$SET,"):
        try:
            _, seq, name, value_text = line.split(",", 3)
            value = float(value_text)
            current, minimum, maximum = PARAMS[name]
            if minimum <= value <= maximum:
                PARAMS[name][0] = value
                send_line(client, f"$ACK,{seq},{name},{value:.4f}")
            else:
                send_line(client, f"$REJECT,{seq},{name},{value:.4f}")
        except (ValueError, KeyError):
            send_line(client, "$ERR,0,parse")
    return config_sequence


def serve(host, port):
    listener = socket.socket()
    listener.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    listener.bind((host, port))
    listener.listen(1)
    print(f"mock car: {host}:{port}", flush=True)
    while True:
        client, address = listener.accept()
        print(f"client: {address}", flush=True)
        client.settimeout(0.02)
        send_line(client, "$HELLO,2025e-car,1")
        started = time.monotonic()
        last_sample = 0.0
        buffer = b""
        config_sequence = 0
        try:
            while True:
                now = time.monotonic()
                try:
                    chunk = client.recv(4096)
                    if not chunk:
                        break
                    buffer += chunk
                    while b"\n" in buffer:
                        raw, buffer = buffer.split(b"\n", 1)
                        line = raw.rstrip(b"\r").decode("ascii")
                        config_sequence = handle_command(client, line, config_sequence)
                except socket.timeout:
                    pass
                if now - last_sample >= 0.05:
                    elapsed = now - started
                    bias = math.sin(elapsed * 1.3) * 0.38
                    turn = -(PARAMS["line_kp"][0] * bias)
                    target_l = 20.5 - turn
                    target_r = 20.3 + turn
                    measured_l = target_l + math.sin(elapsed * 4.0) * 0.8
                    measured_r = target_r + math.cos(elapsed * 3.7) * 0.7
                    send_line(
                        client,
                        "$T,{},{},{:.3f},{:.3f},{:.3f},{:.3f},{:.3f},{:.3f},{:.4f},{:.4f},{:.3f},{:.2f},{:.2f},{},{},{},{},{}".format(
                            int(elapsed * 1000), 1, target_l, measured_l, 12.0,
                            target_r, measured_r, 11.5, bias, turn,
                            elapsed * 5.2, elapsed * 42.0, elapsed * 22.0,
                            1, int((int(elapsed) % 8) == 6),
                            int(elapsed // 12), 3, 0,
                        ),
                    )
                    last_sample = now
        except (BrokenPipeError, ConnectionResetError):
            pass
        finally:
            client.close()


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=3334)
    args = parser.parse_args()
    serve(args.host, args.port)
