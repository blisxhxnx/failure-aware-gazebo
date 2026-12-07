"""Robot backends for the hardware adapter: real myCobot 280 Pi (pymycobot, serial or socket) and a mock.

All angles at this interface are RADIANS in ARM_JOINTS order; the pymycobot API uses degrees.
Pump wiring differs between myCobot 280 Pi units / suction kits, so it is selectable (`pump_mode`):
  'atom' (default, vendor mycobot_ros2/mycobot_280pi simple_gui.py): pins on the ATOM end board
      on : set_basic_output(5, 0)
      off: set_basic_output(5, 1); set_basic_output(2, 0); set_basic_output(2, 1)   (pump off + vent pulse)
  'gpio' (Elephant 280 Pi suction-pump docs): Raspberry Pi BCM GPIO 20 (pump) / 21 (vent valve), active low,
      same sequence. Only possible with backend 'serial' running ON the Pi (needs RPi.GPIO).
Joint calibration: ros_rad = sign * radians(robot_deg) + offset_rad  (defaults: sign 1, offset 0 = vendor
mapping). Use it only if commissioning step 3 shows a joint sign / zero mismatch against RViz.
Hardware joint limits (Elephant 280 Pi datasheet, degrees) are enforced by the adapter in addition to the URDF.
"""
import math
import threading
import time

import numpy as np


class BackendError(RuntimeError):
    pass


class MyCobotBackend:
    """Real robot through pymycobot. Never instantiated in simulation."""

    def __init__(self, mode='serial', port='/dev/ttyAMA0', baud=1000000, ip='192.168.1.159', tcp_port=9000,
                 speed=50, pump_mode='atom', pump_pin=None, valve_pin=None, signs=None, offsets=None):
        self.mode, self.port, self.baud, self.ip, self.tcp_port = mode, port, int(baud), ip, int(tcp_port)
        self.speed = int(speed)
        if pump_mode not in ('atom', 'gpio'):
            raise BackendError(f"pump_mode must be 'atom' or 'gpio', not {pump_mode!r}")
        if pump_mode == 'gpio' and mode == 'socket':
            raise BackendError("pump_mode 'gpio' drives the Pi's own GPIO: run the adapter on the Pi (backend serial)")
        self.pump_mode = pump_mode
        dflt = (5, 2) if pump_mode == 'atom' else (20, 21)
        self.pump_pin = int(pump_pin) if pump_pin not in (None, -1) else dflt[0]
        self.valve_pin = int(valve_pin) if valve_pin not in (None, -1) else dflt[1]
        self.signs = [float(v) for v in (signs or [1.0] * 6)]
        self.offsets = [float(v) for v in (offsets or [0.0] * 6)]
        if len(self.signs) != 6 or len(self.offsets) != 6 or any(abs(abs(v) - 1.0) > 1e-9 for v in self.signs):
            raise BackendError('joint_signs must be 6 values of +1/-1 and joint_offsets 6 values (rad)')
        self.gpio = None
        self.mc = None
        self.lock = threading.Lock()

    def connect(self):
        try:
            if self.mode == 'socket':
                from pymycobot import MyCobot280Socket
                self.mc = MyCobot280Socket(self.ip, self.tcp_port)
            else:
                try:
                    from pymycobot import MyCobot280          # pymycobot >= 3.6
                except ImportError:
                    from pymycobot.mycobot import MyCobot as MyCobot280   # older images on the Pi
                self.mc = MyCobot280(self.port, self.baud)
            if self.pump_mode == 'gpio':
                import RPi.GPIO as GPIO
                GPIO.setwarnings(False)
                GPIO.setmode(GPIO.BCM)
                GPIO.setup(self.pump_pin, GPIO.OUT, initial=GPIO.HIGH)    # active low: HIGH = pump off
                GPIO.setup(self.valve_pin, GPIO.OUT, initial=GPIO.HIGH)
                self.gpio = GPIO
            time.sleep(0.5)
            with self.lock:
                self.mc.set_fresh_mode(1)          # latest command overrides the queue (streaming)
        except Exception as e:  # noqa: BLE001
            raise BackendError(f'cannot connect to myCobot ({self.mode} {self.port or self.ip}): {e}')

    def read(self):
        with self.lock:
            a = self.mc.get_angles()
        if not a or len(a) != 6 or any(v is None for v in a):
            return None
        return [s * math.radians(v) + o for v, s, o in zip(a, self.signs, self.offsets)]

    def command(self, q, speed=None):
        with self.lock:
            self.mc.send_angles([round(math.degrees((v - o) / s), 2) for v, s, o in zip(q, self.signs, self.offsets)],
                                int(speed or self.speed))

    def stop(self):
        with self.lock:
            self.mc.stop()

    def enable(self, on):
        with self.lock:
            if on:
                self.mc.power_on()
                self.mc.focus_all_servos()
            else:
                self.mc.release_all_servos()

    def _out(self, pin, level):
        if self.gpio is not None:
            self.gpio.output(pin, level)
        else:
            self.mc.set_basic_output(pin, level)

    def pump(self, on):
        with self.lock:
            if on:
                self._out(self.pump_pin, 0)
                time.sleep(0.05)
            else:
                self._out(self.pump_pin, 1)
                time.sleep(0.05)
                self._out(self.valve_pin, 0)
                time.sleep(0.05)
                self._out(self.valve_pin, 1)
                time.sleep(0.05)

    def close(self):
        # GPIO pins are deliberately NOT cleaned up: cleanup() makes them inputs, and a floating active-low
        # pump input could switch the pump on. They keep their last (commanded) level.
        self.mc = None


class MockBackend:
    """Software stand-in for validation without hardware: rate-limited servo model (first order, max speed)."""

    def __init__(self, initial=None, vmax=2.0, fail_reads=False):
        self.q = np.array(initial if initial is not None else [0.0] * 6, float)
        self.target = self.q.copy()
        self.vmax = vmax
        self.enabled = False
        self.pump_on = False
        self.fail_reads = fail_reads
        self.t = time.time()
        self.lock = threading.Lock()
        self.log = []

    def connect(self):
        self.log.append('connect')

    def _advance(self):
        now = time.time()
        dt, self.t = now - self.t, now
        if self.enabled:
            d = self.target - self.q
            step = np.clip(d, -self.vmax * dt, self.vmax * dt)
            self.q = self.q + step

    def read(self):
        with self.lock:
            if self.fail_reads:
                return None
            self._advance()
            return list(self.q)

    def command(self, q, speed=None):
        with self.lock:
            self._advance()
            self.target = np.array(q, float)
            self.log.append(('cmd', [round(v, 4) for v in q]))

    def stop(self):
        with self.lock:
            self._advance()
            self.target = self.q.copy()
            self.log.append('stop')

    def enable(self, on):
        with self.lock:
            self.enabled = bool(on)
            self.log.append(('enable', on))

    def pump(self, on):
        self.pump_on = bool(on)
        self.log.append(('pump', on))

    def close(self):
        pass
