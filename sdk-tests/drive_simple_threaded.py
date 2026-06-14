import logging
import socket
import threading
import time
from dataclasses import dataclass
from typing import List, Optional, Tuple

import click
import cv2 as cv
import robomasterpy as rm
from pynput import keyboard
from pynput.keyboard import Key, KeyCode


VIDEO_PORT = 40921


def raw_command(ip: str, command: str, timeout: float = 5.0) -> str:
    with socket.create_connection((ip, 40923), timeout=timeout) as sock:
        sock.settimeout(timeout)
        sock.sendall((command + ";").encode())
        return sock.recv(1024).decode(errors="replace").strip()


def reset_plaintext_sdk(ip: str, timeout: float = 5.0) -> None:
    for command in ("chassis speed x 0 y 0 z 0", "gimbal speed p 0 y 0", "stream off", "sdk off", "quit"):
        try:
            raw_command(ip, command, timeout)
        except Exception:
            pass


def wait_for_port(ip: str, port: int, seconds: float) -> bool:
    deadline = time.time() + seconds
    while time.time() < deadline:
        try:
            with socket.create_connection((ip, port), timeout=0.5):
                return True
        except OSError:
            time.sleep(0.2)
    return False


@dataclass(frozen=True)
class MotionCommand:
    chassis: Optional[Tuple[float, float]] = None
    gimbal: Optional[Tuple[float, float]] = None
    fire: bool = False


class CommandWorker:
    def __init__(self, cmd: rm.Commander, logger: logging.Logger, command_hz: float):
        self._cmd = cmd
        self._logger = logger
        self._min_command_interval = 1.0 / command_hz if command_hz > 0 else 0.0
        self._mu = threading.Lock()
        self._wakeup = threading.Event()
        self._stop = False
        self._pending = MotionCommand()
        self._last_sent = MotionCommand()
        self._last_command_t = 0.0
        self._thread = threading.Thread(target=self._run, name="robomaster-command-worker", daemon=True)

    def start(self) -> None:
        self._thread.start()

    def stop(self) -> None:
        self.submit(MotionCommand(chassis=(0, 0), gimbal=(0, 0)))
        time.sleep(min(self._min_command_interval, 0.1))
        with self._mu:
            self._stop = True
        self._wakeup.set()
        self._thread.join(timeout=2)

    def submit(self, command: MotionCommand) -> None:
        with self._mu:
            self._pending = MotionCommand(
                chassis=command.chassis if command.chassis is not None else self._pending.chassis,
                gimbal=command.gimbal if command.gimbal is not None else self._pending.gimbal,
                fire=self._pending.fire or command.fire,
            )
        self._wakeup.set()

    def _run(self) -> None:
        while True:
            self._wakeup.wait(timeout=self._min_command_interval or 0.05)
            self._wakeup.clear()

            with self._mu:
                command = self._pending
                should_stop = self._stop
                self._pending = MotionCommand(
                    chassis=command.chassis,
                    gimbal=command.gimbal,
                    fire=False,
                )

            if command == self._last_sent and not command.fire:
                if should_stop:
                    return
                continue

            elapsed = time.time() - self._last_command_t
            has_zero_stop = command.chassis == (0, 0) or command.gimbal == (0, 0)
            if self._min_command_interval and elapsed < self._min_command_interval and not has_zero_stop:
                time.sleep(self._min_command_interval - elapsed)

            self._send(command)
            self._last_sent = MotionCommand(chassis=command.chassis, gimbal=command.gimbal, fire=False)
            self._last_command_t = time.time()

            if should_stop:
                return

    def _send(self, command: MotionCommand) -> None:
        try:
            if command.chassis is not None and command.chassis != self._last_sent.chassis:
                x, y = command.chassis
                self._logger.debug("chassis speed x=%s y=%s", x, y)
                self._cmd.chassis_speed(x, y, 0)
            if command.gimbal is not None and command.gimbal != self._last_sent.gimbal:
                pitch, yaw = command.gimbal
                self._logger.debug("gimbal speed p=%s y=%s", pitch, yaw)
                self._cmd.gimbal_speed(pitch, yaw)
            if command.fire:
                self._logger.debug("blaster fire")
                self._cmd.blaster_fire()
        except Exception:
            self._logger.exception("command failed")


class Controller:
    UNIT_DELTA_SPEED = 0.2
    UNIT_DELTA_DEGREE = 20

    def __init__(self, command_worker: CommandWorker, logger: logging.Logger, allow_fire: bool = False):
        self._mu = threading.Lock()
        self.command_worker = command_worker
        self.logger = logger
        self.allow_fire = allow_fire
        self.gear = 1
        self.delta_v = self.UNIT_DELTA_SPEED
        self.delta_d = self.UNIT_DELTA_DEGREE
        self.v: List[float] = [0, 0]
        self.previous_v: List[float] = [0, 0]
        self.v_gimbal: List[float] = [0, 0]
        self.previous_v_gimbal: List[float] = [0, 0]
        self.ctrl_pressed = False

    def on_press(self, key):
        with self._mu:
            if key == Key.ctrl:
                self.ctrl_pressed = True
                return
            if self.ctrl_pressed and key == KeyCode(char="c"):
                self.stop()
                return False
            if key == Key.space:
                if self.allow_fire:
                    self.command_worker.submit(MotionCommand(fire=True))
                return

            if key == KeyCode(char="w"):
                self.v[0] = self.delta_v
            elif key == KeyCode(char="s"):
                self.v[0] = -self.delta_v
            elif key == KeyCode(char="a"):
                self.v[1] = -self.delta_v
            elif key == KeyCode(char="d"):
                self.v[1] = self.delta_v
            elif key == Key.up:
                self.v_gimbal[0] = self.delta_d
            elif key == Key.down:
                self.v_gimbal[0] = -self.delta_d
            elif key == Key.left:
                self.v_gimbal[1] = -self.delta_d
            elif key == Key.right:
                self.v_gimbal[1] = self.delta_d

            self.send_command()

    def on_release(self, key):
        with self._mu:
            if key == Key.ctrl:
                self.ctrl_pressed = False
                return

            if key in (KeyCode(char="1"), KeyCode(char="2"), KeyCode(char="3"), KeyCode(char="4"), KeyCode(char="5")):
                self.gear = int(key.char)
                self.delta_v = self.gear * self.UNIT_DELTA_SPEED
                self.delta_d = self.gear * self.UNIT_DELTA_DEGREE
                self.logger.info("gear: %s", self.gear)
                return

            if key in (KeyCode(char="w"), KeyCode(char="s")):
                self.v[0] = 0
            elif key in (KeyCode(char="a"), KeyCode(char="d")):
                self.v[1] = 0
            elif key in (Key.up, Key.down):
                self.v_gimbal[0] = 0
            elif key in (Key.left, Key.right):
                self.v_gimbal[1] = 0

            self.send_command()

    def send_command(self):
        chassis = None
        gimbal = None

        if self.v != self.previous_v:
            self.previous_v = [*self.v]
            chassis = (self.v[0], self.v[1])
        if self.v_gimbal != self.previous_v_gimbal:
            self.previous_v_gimbal = [*self.v_gimbal]
            gimbal = (self.v_gimbal[0], self.v_gimbal[1])

        if chassis is not None or gimbal is not None:
            self.command_worker.submit(MotionCommand(chassis=chassis, gimbal=gimbal))

    def stop(self):
        self.v = [0, 0]
        self.v_gimbal = [0, 0]
        self.previous_v = [0, 0]
        self.previous_v_gimbal = [0, 0]
        self.command_worker.submit(MotionCommand(chassis=(0, 0), gimbal=(0, 0)))


class LatestFrame:
    def __init__(self):
        self._mu = threading.Lock()
        self._frame = None
        self._frame_id = 0

    def set(self, frame) -> None:
        with self._mu:
            self._frame = frame
            self._frame_id += 1

    def get(self, last_frame_id: int):
        with self._mu:
            if self._frame_id == last_frame_id:
                return last_frame_id, None
            return self._frame_id, self._frame


def capture_video(ip: str, stop_event: threading.Event, logger: logging.Logger, latest_frame: LatestFrame, video_buffer: int) -> None:
    cap = cv.VideoCapture("tcp://%s:%d" % (ip, VIDEO_PORT))
    if not cap.isOpened():
        logger.error("failed to connect to video stream")
        stop_event.set()
        return
    cap.set(cv.CAP_PROP_BUFFERSIZE, video_buffer)

    frames = 0
    start = time.time()
    last_report = start

    try:
        while not stop_event.is_set():
            ok, frame = cap.read()
            if not ok:
                logger.error("failed to receive frame")
                stop_event.set()
                break

            frames += 1
            latest_frame.set(frame)
            now = time.time()
            if now - last_report >= 2.0:
                logger.info("capture fps: %.1f", frames / (now - start))
                last_report = now
    finally:
        cap.release()


def display_video(stop_event: threading.Event, logger: logging.Logger, latest_frame: LatestFrame, display_hz: float) -> None:
    last_frame_id = 0
    frames = 0
    start = time.time()
    last_report = start
    min_interval = 1.0 / display_hz if display_hz > 0 else 0.0
    next_display_t = 0.0

    try:
        while not stop_event.is_set():
            now = time.time()
            if min_interval and now < next_display_t:
                cv.waitKey(1)
                time.sleep(min(0.002, next_display_t - now))
                continue

            last_frame_id, frame = latest_frame.get(last_frame_id)
            if frame is not None:
                cv.imshow("RoboMaster video", frame)
                frames += 1
                next_display_t = time.time() + min_interval

            if cv.waitKey(1) & 0xFF == ord("q"):
                stop_event.set()
                break

            now = time.time()
            if now - last_report >= 2.0:
                logger.info("display fps: %.1f", frames / (now - start))
                last_report = now
    finally:
        cv.destroyAllWindows()


def run_video_loop(ip: str, stop_event: threading.Event, logger: logging.Logger, video_buffer: int, display_hz: float) -> None:
    latest_frame = LatestFrame()
    capture_thread = threading.Thread(
        target=capture_video,
        args=(ip, stop_event, logger, latest_frame, video_buffer),
        name="robomaster-video-capture",
        daemon=True,
    )
    capture_thread.start()

    try:
        display_video(stop_event, logger, latest_frame, display_hz)
    finally:
        stop_event.set()
        capture_thread.join(timeout=2)

@click.command()
@click.option("--ip", required=True, type=str, help="Robot IP address")
@click.option("--timeout", default=10.0, type=float, show_default=True, help="SDK command timeout")
@click.option("--allow-fire", is_flag=True, help="Enable spacebar blaster fire")
@click.option("--no-video", is_flag=True, help="Drive without opening the video stream")
@click.option("--command-hz", default=8.0, type=float, show_default=True, help="Max movement command rate; 0 disables throttling")
@click.option("--video-buffer", default=4, type=int, show_default=True, help="OpenCV capture buffer size")
@click.option("--display-hz", default=30.0, type=float, show_default=True, help="Max display refresh rate; 0 disables throttling")
def cli(ip: str, timeout: float, allow_fire: bool, no_video: bool, command_hz: float, video_buffer: int, display_hz: float):
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(name)s: %(levelname)s %(message)s")
    logger = logging.getLogger("drive_simple_threaded")
    stop_event = threading.Event()
    listener = None

    reset_plaintext_sdk(ip, timeout)
    cmd = rm.Commander(ip=ip, timeout=timeout)
    ip = cmd.get_ip()
    print("robot ip:", ip)

    command_worker = CommandWorker(cmd, logger, command_hz=command_hz)
    command_worker.start()
    controller = Controller(command_worker, logger, allow_fire=allow_fire)

    try:
        cmd.robot_mode(rm.MODE_GIMBAL_LEAD)

        if not no_video:
            print("sdk:", raw_command(ip, "sdk on WIFI", timeout))
            print("stream:", cmd.stream(True))
            if not wait_for_port(ip, VIDEO_PORT, 5.0):
                raise RuntimeError("video port %d did not open" % VIDEO_PORT)

        listener = keyboard.Listener(on_press=controller.on_press, on_release=controller.on_release)
        listener.start()
        print("Ready. WASD drives, arrows move gimbal, 1-5 changes gear, q closes video, Ctrl+C exits.")

        if no_video:
            while not stop_event.is_set():
                time.sleep(0.1)
        else:
            run_video_loop(ip, stop_event, logger, video_buffer, display_hz)
    except KeyboardInterrupt:
        stop_event.set()
    finally:
        stop_event.set()
        if listener is not None:
            listener.stop()
        try:
            controller.stop()
        except Exception as exc:
            print("stop failed:", repr(exc))
        command_worker.stop()
        if not no_video:
            try:
                print("stream:", cmd.stream(False))
            except Exception as exc:
                print("stream off failed:", repr(exc))
            try:
                print("sdk:", raw_command(ip, "sdk off", timeout))
            except Exception as exc:
                print("sdk off failed:", repr(exc))
        try:
            print("quit:", raw_command(ip, "quit", timeout))
        except Exception as exc:
            print("quit failed:", repr(exc))


if __name__ == "__main__":
    cli()
