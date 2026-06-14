import time
import socket

import click
import cv2 as cv
import robomasterpy as rm


VIDEO_PORT = 40921


def raw_command(ip: str, command: str, timeout: float = 5.0) -> str:
    with socket.create_connection((ip, 40923), timeout=timeout) as sock:
        sock.settimeout(timeout)
        sock.sendall((command + ";").encode())
        return sock.recv(1024).decode(errors="replace").strip()


def wait_for_port(ip: str, port: int, seconds: float) -> bool:
    deadline = time.time() + seconds
    while time.time() < deadline:
        try:
            with socket.create_connection((ip, port), timeout=0.5):
                return True
        except OSError:
            time.sleep(0.2)
    return False


@click.command()
@click.option("--ip", required=True, type=str, help="Robot IP address")
@click.option("--timeout", default=10.0, type=float, show_default=True, help="SDK command timeout")
@click.option("--seconds", default=0.0, type=float, show_default=True, help="Stop after N seconds; 0 runs until q/Ctrl+C")
@click.option("--skip-sdk-on", is_flag=True, help="Do not send the experimental sdk on WIFI command")
@click.option("--no-window", is_flag=True, help="Receive frames without opening an OpenCV window")
def cli(ip: str, timeout: float, seconds: float, skip_sdk_on: bool, no_window: bool) -> None:
    cmd = rm.Commander(ip=ip, timeout=timeout)
    resolved_ip = cmd.get_ip()
    print("robot ip:", resolved_ip)

    cap = None
    start = time.time()
    last_report = start
    frames = 0

    try:
        if not skip_sdk_on:
            print("sdk:", raw_command(resolved_ip, "sdk on WIFI", timeout))

        print("enabling stream")
        print("stream:", cmd.stream(True))

        if not wait_for_port(resolved_ip, VIDEO_PORT, 5.0):
            raise RuntimeError("video port %d did not open" % VIDEO_PORT)

        url = "tcp://%s:%d" % (resolved_ip, VIDEO_PORT)
        print("opening:", url)
        cap = cv.VideoCapture(url)
        if not cap.isOpened():
            raise RuntimeError("failed to open video stream")
        cap.set(cv.CAP_PROP_BUFFERSIZE, 4)

        while True:
            ok, frame = cap.read()
            if not ok:
                raise RuntimeError("failed to receive frame")

            frames += 1
            now = time.time()
            if now - last_report >= 2.0:
                elapsed = now - start
                print("frames: %d  fps: %.1f" % (frames, frames / elapsed))
                last_report = now

            if not no_window:
                cv.imshow("RoboMaster video", frame)
                if cv.waitKey(1) & 0xFF == ord("q"):
                    break

            if seconds and now - start >= seconds:
                break
    finally:
        if cap is not None:
            cap.release()
        cv.destroyAllWindows()
        try:
            print("stream:", cmd.stream(False))
        except Exception as exc:
            print("stream off failed:", repr(exc))
        if not skip_sdk_on:
            try:
                print("sdk:", raw_command(resolved_ip, "sdk off", timeout))
            except Exception as exc:
                print("sdk off failed:", repr(exc))


if __name__ == "__main__":
    cli()
