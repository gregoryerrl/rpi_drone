"""CH8 handover from your manual control to the Pi on an armed PX4, with camera follow.

Start this script, then arm with CH5 while CH8 is low and CH6 is low or middle. You control the motors with
the TX16S. While you stay armed and leave CH6 there, the Pi streams an Offboard setpoint. PX4 uses CH8
as its Offboard switch (RC_MAP_OFFB_SW=8), so CH8 high hands the motors to the Pi and CH8 low
gives them straight back to you, even if the Pi hangs. CH6 still kills the motors.

Two settings decide the thrust:
  stand (default)   for a restrained frame. Without a lock, collective thrust settles to
                    20% (--thrust) at level. An uncertain or stale match starts a return to
                    level on the next setpoint. By default thrust rises with lean up to 50%
                    (--max-thrust). The boot service adds --centre-thrust 100. With a
                    confirmed lock it uses 50% for steering and ramps toward 100% within
                    3 degrees of centre. PX4 mixes the four motor outputs for attitude
                    control. The stand must restrain the aircraft at full thrust.
  flight (--flight) the Pi holds the height the drone had at the handover, starting from the
                    thrust you were flying with. It only offers control while you fly in
                    Stabilized or Altitude, PX4 reports the drone in the air and it is below
                    FLIGHT_CEILING. It gives control back if the height drifts HEIGHT_LIMIT from
                    the hold or PX4's height data stops. Keep your throttle stick at hover while
                    the Pi flies: taking control back returns your stick's thrust at once.

In both settings the setpoint is level (0 degrees roll and pitch) at the heading the drone had
when CH8 went high, and PX4's attitude controller does the levelling.

The follow camera (follow_camera/, website on port 8004) shows a box in the middle of the
aircraft camera, which looks straight up with the drone's nose at the top of the picture.
Moving CH8 from low to the middle locks the object in the box. During the handover the camera
works out the roll and pitch that would put the locked object in the middle of the picture. The
Pi aims there, plus a look-ahead (FOLLOW_DAMPING in flight, STAND_LEAD on the jig, at most MAX_LEAD)
times how fast that angle is changing, so a flying drone
settles under the object instead of swinging past it. The tilt changes at up to TILT_RATE, never
passes the tilt limit (--max-tilt, MAX_TILT by default) combined, and eases back to level when
nothing is locked. A larger limit lets the drone lean further to bring an object far from the
centre back to the middle. On the stand the limit goes up to TILT_CAP, 90 degrees, which in
practice caps nothing. The flight setting stops at FLIGHT_TILT_CAP, because past about 48 degrees
the height hold's 75% thrust ceiling can no longer carry a 50% hover. The camera's mount
geometry lives in follow_camera/camera.py.

The Pi withdraws its setpoint when CH5 drops, CH6 moves, the radio or attitude data
stops, the drone tilts past 30 degrees, PX4 disarms, the stand setting sees more than 1.5 m of
climb since arming, or you press Ctrl-C. The stand setting also refuses to offer control while
PX4 reports the drone in the air under your control: it holds no height, so it must never take
a flying drone. If PX4 is in Offboard at that moment, the Pi asks it
to return to your mode. After a withdrawal, CH8 must be low again before the Pi offers control.
PX4 refuses to disarm in Offboard while it thinks it is flying, so lower CH8 before CH5, or use
CH6.

Run venv/bin/python ch8_takeover.py [--flight] from haras-amor, or let the ch8-takeover user
service (ch8-takeover.service, stand setting) run it from boot. Either way it holds the FC's
USB port and the camera; --no-camera leaves the camera free. Without the FC it retries every 5 s.
"""
import argparse
import math
import signal
import struct
import termios
import threading
import time

from pymavlink.dialects.v20 import common as mav
from serial import Serial

DEVICE = "/dev/serial/by-id/usb-MicoAir_MicoAir743v2_0-if00"
THRUST = 0.2               # stand setting: level thrust without a lock
STAND_MAX_THRUST = 0.5     # stand setting: top thrust, for a big lean or a lean still to make
THRUST_CAP = 0.5           # most leaning force: every motor can go fully up or down from here
FULL_THRUST_LEAN = math.radians(30)    # stand setting: the lean that takes the top thrust...
FULL_THRUST_BEHIND = math.radians(15)  # ...or how far behind its lean the drone is
# The stand can request extra collective only within this angle of a confirmed lock.
CENTRED = math.radians(3)
CENTRE_RISE, CENTRE_FALL = 0.5, 3.0   # fastest change of thrust above the leaning range, per second
THRUST_RATE = 1.0          # stand setting: fastest thrust change, per second (20% to 50% in 0.3 s)
SETPOINT_PERIOD = 0.02     # 50 Hz; PX4 leaves Offboard if setpoints stop for COM_OF_LOSS_T
RADIO_TIMEOUT = 0.25       # same freshness window as ch8_bench.py
SWITCH_CONFIRM = 3         # radio messages in a row a switch must hold a new position to count: a corrupted
                           # message can show every channel at a random value for an instant
HEARTBEAT_TIMEOUT = 1.6
ALTITUDE_TIMEOUT = 1.0
ATTITUDE_TIMEOUT = 0.5
POSITION_TIMEOUT = 0.5     # PX4 height and climb rate
THRUST_TIMEOUT = 0.5       # PX4's current thrust, read before a flight handover
CLIMB_LIMIT = 1.5          # stand setting: metres of barometric climb since arming...
PROP_WASH = 3.0            # ...plus this many metres per unit of thrust: the props' air makes the barometer
                           # read high (1.1 m at 37% on the jig, with peaks to 1.7 m)
WASH_FADE = 0.5            # thrust per second the allowance fades by once the thrust drops
STAND_SETTLE = 5.0         # stand setting: seconds after the Pi had the motors in which PX4 may still
                           # report "in the air" from the Pi's own thrust (it took up to 4 s on the jig)
TILT_RATE = math.radians(180)  # fastest change of the Pi's roll and pitch setpoint, per second;
                               # close to PX4's own 220 deg/s roll rate, so it adds little delay
MAX_TILT = math.radians(10)    # default largest combined roll and pitch the Pi asks for
TILT_CAP_DEGREES = 90          # largest --max-tilt on the stand: in practice no cap at all
TILT_CAP = math.radians(TILT_CAP_DEGREES)
FLIGHT_TILT_CAP_DEGREES = 45   # flight setting: past this the drone cannot hold its height
FLIGHT_TILT_CAP = math.radians(FLIGHT_TILT_CAP_DEGREES)
TILT_LIMIT = math.radians(30)  # measured roll or pitch at which the Pi withdraws...
TILT_MARGIN = math.radians(15)  # ...or this much past the tilt limit, whichever is larger
FOLLOW_DAMPING = 0.5           # s: flight setting's extra tilt per rad/s of change in the object's angle
# Stand setting's look-ahead for (roll, pitch), in seconds: how far the drone's lean trails the lean
# it is asked for. In the 22 December jig follows on this frame the lean trailed the target by about
# 0.15 s in roll and 0.25 s in pitch on top of the 0.15 s used then. Part of that is added here.
STAND_LEAD = (0.22, 0.30)
MAX_LEAD = math.radians(10)    # the look-ahead never adds more than this to the centring angle
# Stand setting's lean boost: the jig resists leaning, so the drone stays short of the lean it is
# asked for. The Pi measures that shortfall and slowly asks for more on top, only while the wanted
# lean is changing slowly (a fast-moving lean is just the drone's normal lag).
BOOST_RATE = 2.0               # 1/s: extra lean added per second per degree still missing
BOOST_BLEED = 10.0             # 1/s: how fast to release the boost near a crossing
BOOST_LOOKAHEAD = 0.08         # s: ease off extra lean as the stand closes the remaining gap
MAX_BOOST = math.radians(20)   # the boost never adds more than this
BOOST_STILL = math.radians(30)  # rad/s: the boost only builds while the wanted lean moves slower
# Flight setting: height hold, as an upward acceleration turned into thrust around hover.
G = 9.81
# Stiff enough that a gust costs little height, with about 40 degrees of phase margin left for
# 0.2 s of delay in PX4's height and the motors.
HOLD_OMEGA, HOLD_ZETA = 1.5, 1.0   # rad/s and damping ratio of the height hold
MAX_VERTICAL_ACCEL = 3.0           # m/s^2 the height hold may ask for
HOVER_LEARN = 0.04                 # hover-thrust correction per metre-second below the hold
LIFT_TILT = math.radians(50)       # the thrust is raised for the measured tilt up to this angle
THRUST_RANGE = (0.10, 0.75)        # collective thrust limits while the Pi holds height
HEIGHT_LIMIT = 1.0                 # metres from the hold at which the Pi gives control back
FLIGHT_CEILING = 3.0               # metres above the arming point; no flight handover above it
ASSISTED = (2, 7)                  # PX4 Altitude and Stabilized: the modes a flight handover follows
LOW, HIGH = 1250, 1850     # same switch thresholds as ch8_bench.py
SWITCH_ON = 1750           # PX4's 0.75 threshold for its Offboard and kill switches
OFFBOARD = 6               # PX4 custom main mode
# Attitude setpoint: PX4 uses the quaternion and thrust, not body rates.
RATES_IGNORED = (mav.ATTITUDE_TARGET_TYPEMASK_BODY_ROLL_RATE_IGNORE
                 | mav.ATTITUDE_TARGET_TYPEMASK_BODY_PITCH_RATE_IGNORE
                 | mav.ATTITUDE_TARGET_TYPEMASK_BODY_YAW_RATE_IGNORE)
MODES = {1: "Manual", 2: "Altitude", 3: "Position", 4: "Auto", 5: "Acro", 6: "Offboard", 7: "Stabilized"}


def say(text):
    print(text, flush=True)


def mode_name(mode):
    return MODES.get(mode[0], f"mode {mode[0]}")


def clamp(value, low, high):
    return max(low, min(high, value))


def next_boost(boost, error, projected, still):
    """Release extra lean before crossing the target, without slowing a stand still far short."""
    if boost * error < 0 or boost * projected < 0:
        return boost * (1 - BOOST_BLEED * SETPOINT_PERIOD)
    if not still or error * projected <= 0:
        return boost
    return clamp(boost + BOOST_RATE * error * SETPOINT_PERIOD, -MAX_BOOST, MAX_BOOST)


def quaternion(roll, pitch, yaw):
    """Attitude quaternion [w, x, y, z] for these Euler angles (ZYX order, as PX4 uses)."""
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return [cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy]


class SetupError(Exception):
    """The flight controller is missing or not set up for the handover."""


def switch_position(pulse):
    """A three-position switch as "low", "middle" or "high"."""
    return "low" if pulse <= LOW else "middle" if pulse <= SWITCH_ON else "high"


class Takeover:
    def __init__(self, device=DEVICE, say=say, camera=None, flight=False, max_tilt=MAX_TILT,
                 thrust=THRUST, max_thrust=STAND_MAX_THRUST, lean_boost=True, centre_thrust=None):
        cap, cap_degrees = (FLIGHT_TILT_CAP, FLIGHT_TILT_CAP_DEGREES) if flight else (TILT_CAP, TILT_CAP_DEGREES)
        if not 0 < max_tilt <= cap:
            raise ValueError(f"the tilt limit must be above 0 and at most {cap_degrees} degrees"
                             + (" in the flight setting" if flight else ""))
        if not 0.05 <= thrust <= max_thrust <= THRUST_CAP:
            raise ValueError(f"the stand thrust must be between 5% and {THRUST_CAP:.0%}, "
                             "with the base no higher than the top")
        if centre_thrust is not None and (flight or not thrust <= centre_thrust <= 1.0):
            raise ValueError("the centre thrust is for the stand setting, from its base thrust to 100%")
        self.stand_thrust, self.stand_max_thrust, self.centre_thrust = thrust, max_thrust, centre_thrust
        self.lean_boost = lean_boost and not flight  # in flight nothing holds the drone back
        self.say, self.camera, self.flight = say, camera, flight
        self.max_tilt, self.tilt_limit = max_tilt, max(TILT_LIMIT, max_tilt + TILT_MARGIN)
        self.port = Serial(device, 57600, timeout=0.01, write_timeout=0.05, exclusive=True)
        try:
            self.port.reset_input_buffer()
            self.wire = mav.MAVLink(self.port, srcSystem=255, srcComponent=190)
            self.wire.robust_parsing = True
        except BaseException:
            self.port.close()
            raise
        self.system = self.armed = self.mode = self.manual_mode = None
        self.session = self.ch8_low_seen = self.offering = False
        self.heartbeat_time = self.radio_time = self.altitude_time = self.attitude_time = -math.inf
        self.position_time = self.thrust_time = -math.inf
        self.ch5 = self.ch6 = self.ch8 = self.stamp = None
        self.places, self.pending = None, (None, 0)  # confirmed switch positions; new ones and their count
        self.ch6_home = None      # CH6 position when the Pi began offering; moving it withdraws the Pi
        self.altitude = self.arm_altitude = self.outputs = None
        self.roll = self.pitch = self.yaw = None
        self.z = self.vz = self.px4_thrust = self.landed_state = None
        self.wash = 0.0           # recent thrust, for the barometer's error in the props' air
        self.stand_ended = -math.inf  # when the Pi last had the motors in the stand setting
        self.hover = None  # hover thrust for the flight setting
        self.reset_follow()
        self.thrust = thrust
        self.waiting = None       # why the Pi is not offering control, as last reported
        self.next_setpoint = self.next_report = 0.0
        self.params = {}

    def pump(self):
        data = self.port.read(4096)
        now = time.monotonic()
        for msg in self.wire.parse_buffer(data) or ():
            self.observe(msg, now)

    def observe(self, msg, now):
        kind = msg.get_type()
        if kind == "BAD_DATA" or msg.get_srcComponent() != mav.MAV_COMP_ID_AUTOPILOT1:
            return
        if (self.system is None and kind == "HEARTBEAT" and msg.autopilot == mav.MAV_AUTOPILOT_PX4
                and msg.type == mav.MAV_TYPE_QUADROTOR):
            self.system = msg.get_srcSystem()
        if msg.get_srcSystem() != self.system:
            return
        if kind == "HEARTBEAT":
            self.heartbeat(msg, now)
        elif kind == "RC_CHANNELS":
            self.radio(msg, now)
        elif kind == "ALTITUDE" and math.isfinite(msg.altitude_monotonic):
            self.altitude, self.altitude_time = msg.altitude_monotonic, now
            if self.session and self.arm_altitude is None:
                self.arm_altitude = self.altitude
        elif kind == "ATTITUDE" and all(map(math.isfinite, (msg.roll, msg.pitch, msg.yaw))):
            self.roll, self.pitch, self.yaw, self.attitude_time = msg.roll, msg.pitch, msg.yaw, now
        elif kind == "LOCAL_POSITION_NED" and math.isfinite(msg.z) and math.isfinite(msg.vz):
            self.z, self.vz, self.position_time = msg.z, msg.vz, now
        elif kind == "ATTITUDE_TARGET" and math.isfinite(msg.thrust):
            # Your thrust while you fly; the Pi's own setpoint once it has the motors.
            faded = self.wash - WASH_FADE * min(1.0, max(0.0, now - self.thrust_time))
            self.wash = max(faded, clamp(msg.thrust, 0.0, THRUST_CAP))
            self.px4_thrust, self.thrust_time = msg.thrust, now
        elif kind == "EXTENDED_SYS_STATE":
            self.landed_state = msg.landed_state
        elif kind == "SERVO_OUTPUT_RAW" and msg.port == 0:
            self.outputs = (msg.servo1_raw, msg.servo2_raw, msg.servo3_raw, msg.servo4_raw)
        elif kind == "PARAM_VALUE":
            value = msg.param_value
            if msg.param_type == mav.MAV_PARAM_TYPE_INT32:
                # PX4 encodes integers byte-for-byte in the MAVLink float field.
                value, = struct.unpack("<i", struct.pack("<f", value))
            self.params[msg.param_id] = value
        elif kind == "STATUSTEXT":
            self.say(f"PX4: {msg.text}")

    def heartbeat(self, msg, now):
        armed = bool(msg.base_mode & mav.MAV_MODE_FLAG_SAFETY_ARMED)
        mode = (msg.custom_mode >> 16 & 0xFF, msg.custom_mode >> 24 & 0xFF)
        if armed and self.armed is False:
            # Only an arming seen by this script starts a session, with its own climb reference.
            self.session, self.ch8_low_seen = True, False
            self.arm_altitude = self.altitude if now - self.altitude_time <= ALTITUDE_TIMEOUT else None
            self.say("PX4 armed. You have the motors.")
        elif self.armed and not armed:
            self.session = False
            self.say("PX4 disarmed.")
        if self.mode is not None and mode != self.mode:
            self.say(f"PX4 mode: {mode_name(mode)}")
        if self.peak_gap is not None and self.offboard_delay is None and mode[0] == OFFBOARD:
            self.offboard_delay = now - self.stand_started
        if armed and mode[0] != OFFBOARD:
            self.manual_mode = mode
        self.armed, self.mode, self.heartbeat_time = armed, mode, now

    def radio(self, msg, now):
        switches = (msg.chan5_raw, msg.chan6_raw, msg.chan8_raw)
        advancing = self.stamp is None or 0 < (msg.time_boot_ms - self.stamp) % (1 << 32) < 1 << 31
        self.stamp = msg.time_boot_ms
        if msg.chancount >= 8 and msg.rssi != 0 and advancing and all(800 <= v <= 2200 for v in switches):
            places = tuple(switch_position(v) for v in switches)
            if places != self.places:
                # Unconfirmed: keep the old switches, and let the radio go stale if it never settles.
                self.pending = (places, self.pending[1] + 1 if places == self.pending[0] else 1)
                if self.pending[1] < SWITCH_CONFIRM:
                    return
                self.places = places
            self.pending = (None, 0)
            self.ch5, self.ch6, self.ch8 = switches
            self.radio_time = now
        else:
            self.radio_time = -math.inf

    def problem(self, now):
        """Why the Pi must not offer its setpoint now, or None."""
        if now - self.heartbeat_time > HEARTBEAT_TIMEOUT:
            return "PX4 heartbeat lost"
        if not self.armed:
            return "PX4 disarmed"
        if not self.session:
            return "disarm and arm again to start a session"
        if now - self.radio_time > RADIO_TIMEOUT:
            return "radio data stopped"
        if self.ch5 < HIGH:
            return "CH5 low"
        if self.ch6 > SWITCH_ON:
            return "CH6 raised"  # the kill switch
        if self.offering and switch_position(self.ch6) != self.ch6_home:
            return "CH6 moved"
        if self.camera is not None and not getattr(self.camera, "calibrated", True):
            return "camera mount not calibrated on this drone (run calibrate_by_hand.py)"
        if now - self.attitude_time > ATTITUDE_TIMEOUT:
            return "no attitude data"
        if max(abs(self.roll), abs(self.pitch)) > self.tilt_limit:
            return f"tilted past {math.degrees(self.tilt_limit):.0f} degrees"
        if self.arm_altitude is None or now - self.altitude_time > ALTITUDE_TIMEOUT:
            return "no barometer data"
        climb = self.altitude - self.arm_altitude
        if self.flight:
            return self.flight_problem(now, climb)
        if (self.held_yaw is None and self.landed_state == mav.MAV_LANDED_STATE_IN_AIR
                and now - self.stand_ended > STAND_SETTLE):
            # The stand setting holds no height: it would drop a flying drone to its base thrust.
            # Once the Pi has the motors on the stand, PX4 reports "in the air" from the thrust
            # alone, and for a few seconds after.
            return "PX4 reports the drone in the air, and the stand setting holds no height (fly with --flight)"
        wash = PROP_WASH * self.wash if now - self.thrust_time <= THRUST_TIMEOUT else 0.0
        if climb > CLIMB_LIMIT + wash:
            self.session = False  # A climb ends a stand session until PX4 is armed again.
            return f"barometer shows {climb:.1f} m of climb since arming"
        return None

    def flight_problem(self, now, climb):
        """Extra conditions for the flight setting, or None."""
        if climb > FLIGHT_CEILING:
            return f"above the {FLIGHT_CEILING:g} m test ceiling"
        if now - self.position_time > POSITION_TIMEOUT:
            return "no height data from PX4"
        if self.hold_z is not None:  # the Pi is holding height
            if abs(self.z - self.hold_z) > HEIGHT_LIMIT:
                return f"height drifted {abs(self.z - self.hold_z):.1f} m from the hold"
            return None
        if self.manual_mode is None or self.manual_mode[0] not in ASSISTED:
            return "fly in Stabilized or Altitude for a flight handover"
        if self.landed_state != mav.MAV_LANDED_STATE_IN_AIR:
            return "PX4 does not report the drone in the air"
        if now - self.thrust_time > THRUST_TIMEOUT:
            return "no thrust reading from PX4"
        return None

    def step(self, now):
        if self.camera is not None:
            self.camera.radio(self.ch8 if now - self.radio_time <= RADIO_TIMEOUT else None)
            fresh = now - self.attitude_time <= ATTITUDE_TIMEOUT
            self.camera.attitude(self.roll if fresh else None, self.pitch if fresh else None,
                                 self.attitude_time)
        problem = self.problem(now)
        if problem != self.waiting:
            self.waiting = problem
            if problem and self.armed and self.session and not self.offering:
                self.say(f"Pi waiting: {problem}.")
        if problem:
            self.ch8_low_seen = False
        elif self.ch8 <= LOW:
            self.ch8_low_seen = True
        offer = problem is None and self.ch8_low_seen
        if offer and not self.offering:
            self.offering, self.ch6_home = True, switch_position(self.ch6)
            lift = ("level, holding this height" if self.flight else f"level, {self.stand_thrust:.0%} thrust"
                    + ("" if self.stand_max_thrust == self.stand_thrust
                       else f", up to {self.stand_max_thrust:.0%} to lean")
                    + ("" if self.centre_thrust is None else f", {self.centre_thrust:.0%} with the object centred"))
            self.say(f"Pi ready: CH8 high hands the motors to the Pi ({lift}), CH8 low gives them back.")
        elif self.offering and not offer:
            self.release(problem)
        if self.offering and now >= self.next_setpoint:
            self.next_setpoint = now + SETPOINT_PERIOD
            request_mode = False
            # Follow the drone's heading until CH8 hands over, then hold that heading. While the
            # Pi has the motors it tilts toward the camera's locked object, or back to level.
            if self.ch8 <= SWITCH_ON:
                self.reset_follow()
            elif self.held_yaw is None:
                self.held_yaw = self.yaw
                if self.flight:  # start from your height and thrust: no jump at the handover
                    self.hold_z, self.hover = self.z, clamp(self.px4_thrust, *THRUST_RANGE)
                else:
                    self.stand_started = now
                    self.peak_gap = (0.0, 0.0)
                    self.follow(now)
                    request_mode = self.centre_thrust is not None and self.camera is not None
            else:
                self.follow(now)
            if self.held_yaw is not None and not self.flight:
                self.stand_ended = now
            self.thrust = self.lift() if self.flight else self.stand_lift()
            yaw = self.yaw if self.held_yaw is None else self.held_yaw
            command = self.command()
            self.wire.set_attitude_target_send(int(now * 1000) & 0xFFFFFFFF, self.system, 1,
                                               RATES_IGNORED, quaternion(*command, yaw),
                                               0, 0, 0, self.thrust)
            if request_mode:
                # Ask once, after sending the first command. Only a heartbeat can confirm Offboard.
                self.wire.command_long_send(self.system, 1, mav.MAV_CMD_REQUEST_MESSAGE, 0,
                                            mav.MAVLINK_MSG_ID_HEARTBEAT, 0, 0, 0, 0, 0, 0)
            if self.peak_gap is not None:
                self.record_handover(now, command)
        if self.camera is not None:  # after this step's decisions, so the website matches them
            self.camera.vehicle(self.vehicle(now))
        if self.armed and now >= self.next_report:
            self.next_report = now + 1
            who = "you"
            if self.mode[0] == OFFBOARD:
                who = "Pi at {:.0%} thrust, target roll {:+.1f}° pitch {:+.1f}°".format(
                    self.thrust, *map(math.degrees, self.tilt))
                if any(self.boost):
                    who += " (+boost {:+.1f}° {:+.1f}°)".format(*map(math.degrees, self.boost))
                if self.hold_z is not None:
                    who += f", {self.z - self.hold_z:+.2f} m below the hold"
            tilt = ("" if self.roll is None else
                    f", roll {math.degrees(self.roll):+.1f}° pitch {math.degrees(self.pitch):+.1f}°")
            camera = "" if self.camera is None else f", camera {self.camera.summary()}"
            self.say(f"  {mode_name(self.mode)}: {who} in control{tilt}{camera}, "
                     f"MAIN1-4 outputs {self.outputs}")

    def lift(self):
        """Flight setting: your thrust until the handover, then the height hold's thrust."""
        if self.hold_z is None:
            return clamp(self.px4_thrust, *THRUST_RANGE)
        below = self.z - self.hold_z  # PX4's z and vz point down
        accel = HOLD_OMEGA ** 2 * below + 2 * HOLD_ZETA * HOLD_OMEGA * self.vz
        accel = clamp(accel, -MAX_VERTICAL_ACCEL, MAX_VERTICAL_ACCEL)  # upward, m/s^2
        self.hover = clamp(self.hover + HOVER_LEARN * below * SETPOINT_PERIOD, *THRUST_RANGE)
        # A tilted drone needs more thrust for the same lift. Use the tilt it has, not the tilt
        # asked for: a gust tips the drone before the Pi asks for anything.
        level = max(math.cos(self.roll) * math.cos(self.pitch), math.cos(LIFT_TILT))
        return clamp(self.hover * (1 + accel / G) / level, *THRUST_RANGE)

    def stand_lift(self):
        """Use the lean-based range for recovery and the configured steering/centre pair on lock."""
        if self.held_yaw is None or self.roll is None:
            return self.stand_thrust
        lean = math.hypot(*self.tilt)
        behind = math.hypot(self.tilt[0] - self.roll, self.tilt[1] - self.pitch)
        need = min(1.0, max(lean / FULL_THRUST_LEAN, behind / FULL_THRUST_BEHIND))
        goal = self.stand_thrust + (self.stand_max_thrust - self.stand_thrust) * need
        rise = fall = THRUST_RATE
        # An Offboard heartbeat from a previous handover cannot authorize extra thrust.
        if (not self.stand_levelling and self.centre_thrust is not None
                and self.camera is not None and self.mode[0] == OFFBOARD
                and self.stand_started is not None and self.heartbeat_time >= self.stand_started):
            miss = self.camera.lock_error(self.roll, self.pitch)
            if miss is not None:
                # Leave PX4 room to speed up some motors and slow down others while steering.
                goal = self.centre_thrust if miss <= CENTRED else self.stand_max_thrust
        if self.thrust < self.stand_max_thrust:
            goal = min(goal, self.stand_max_thrust)
        elif goal > self.stand_max_thrust:
            rise = CENTRE_RISE
        if self.thrust > self.stand_max_thrust:
            fall = CENTRE_FALL
            goal = max(goal, self.stand_max_thrust)  # resume the normal rate below steering thrust
        return self.thrust + clamp(goal - self.thrust, -fall * SETPOINT_PERIOD, rise * SETPOINT_PERIOD)

    def vehicle(self, now):
        """Drone status for the camera website, or None without a fresh PX4 heartbeat."""
        if self.mode is None or now - self.heartbeat_time > HEARTBEAT_TIMEOUT:
            return None
        control = None if not self.armed else "Pi" if self.mode[0] == OFFBOARD else "pilot"
        status = dict(armed=bool(self.armed), mode=mode_name(self.mode), control=control,
                      roll=None, pitch=None, target=None, setting="flight" if self.flight else "stand",
                      max_tilt=round(math.degrees(self.max_tilt), 1), stand_thrust=self.stand_thrust,
                      stand_max_thrust=self.stand_max_thrust, centre_thrust=self.centre_thrust,
                      height=None, thrust=None, below_hold=None,
                      pi="in control" if control == "Pi" else "ready" if self.offering else self.waiting)
        if now - self.attitude_time <= ATTITUDE_TIMEOUT:
            status.update(roll=round(math.degrees(self.roll), 1), pitch=round(math.degrees(self.pitch), 1))
        if self.arm_altitude is not None and now - self.altitude_time <= ALTITUDE_TIMEOUT:
            status["height"] = round(self.altitude - self.arm_altitude, 1)
        if control == "Pi":
            status.update(target=[round(math.degrees(angle), 1) for angle in self.tilt],
                          thrust=round(self.thrust, 3))
            if self.stand_levelling:
                status["stand_levelling"] = True
            if self.hold_z is not None:
                status["below_hold"] = round(self.z - self.hold_z, 2)
        return status

    def reset_follow(self):
        """Start each handover without carrying a correction or mode report over from the last."""
        self.held_yaw = self.hold_z = None
        self.stand_started = self.offboard_delay = self.peak_gap = None
        self.stand_levelling = False
        self.last_short = None  # time and shortfall on each axis for the closing rate
        self.tilt = self.boost = (0.0, 0.0)

    def record_handover(self, now, command):
        """One log line per stand handover. Compare the sent angles, including boost, to attitude."""
        if now - self.stand_started < 1.0:
            self.peak_gap = (max(self.peak_gap[0], abs(command[0] - self.roll)),
                             max(self.peak_gap[1], abs(command[1] - self.pitch)))
            return
        delay = "unconfirmed" if self.offboard_delay is None else f"after {self.offboard_delay * 1000:.0f} ms"
        roll, pitch = map(math.degrees, self.peak_gap)
        self.say(f"Stand first second: Offboard report {delay}, peak command error "
                 f"roll {roll:.1f}° pitch {pitch:.1f}°.")
        self.peak_gap = None

    def follow(self, now):
        # Aim at the attitude that centres the locked object, damped by how fast its angle is
        # changing, or at level without one. Never past the tilt limit, changing at most TILT_RATE.
        # The stand levels on the first uncertain frame. Flight keeps its existing brief hold.
        steering = self.camera.steering(confirmed=not self.flight) if self.camera is not None else None
        self.stand_levelling = not self.flight and steering is None
        if steering is None:
            goal = (0.0, 0.0)
        else:
            target, motion = steering
            leads = (FOLLOW_DAMPING, FOLLOW_DAMPING) if self.flight else STAND_LEAD
            goal = tuple(angle + clamp(lead * rate, -MAX_LEAD, MAX_LEAD)
                         for angle, rate, lead in zip(target, motion, leads))
        scale = min(1.0, self.max_tilt / max(math.hypot(*goal), 1e-9))
        step = TILT_RATE * SETPOINT_PERIOD
        # On loss, start from the last command including boost. Clearing a large boost must
        # not make the first step toward level exceed the normal per-axis rate limit.
        before = self.command() if self.stand_levelling else self.tilt
        self.tilt = tuple(angle + clamp(aim * scale - angle, -step, step)
                          for angle, aim in zip(before, goal))
        if not self.lean_boost or steering is None or self.roll is None:
            self.boost = (0.0, 0.0)  # nothing to follow: no correction to carry
            self.last_short = None
            return
        still = math.hypot(*(a - b for a, b in zip(self.tilt, before))) < BOOST_STILL * SETPOINT_PERIOD
        short = (self.tilt[0] - self.roll, self.tilt[1] - self.pitch)
        projected = short
        if self.last_short is not None:
            stamp, previous = self.last_short
            dt = now - stamp
            if 0 < dt <= BOOST_LOOKAHEAD:
                projected = tuple(s + (s - p) * BOOST_LOOKAHEAD / dt for s, p in zip(short, previous))
        self.last_short = (now, short)
        self.boost = tuple(next_boost(b, s, p, still) for b, s, p in zip(self.boost, short, projected))

    def command(self):
        """The roll and pitch sent to PX4: the wanted lean plus the boost, within the tilt limit."""
        wanted = tuple(t + b for t, b in zip(self.tilt, self.boost))
        scale = min(1.0, self.max_tilt / max(math.hypot(*wanted), 1e-9))
        return tuple(a * scale for a in wanted)

    def release(self, reason):
        self.offering = self.ch8_low_seen = False
        self.reset_follow()
        # PX4 enters Offboard on the CH8 edge, before its 1 Hz heartbeat can say so.
        offboard = (self.mode and self.mode[0] == OFFBOARD) or (self.ch8 or 0) > SWITCH_ON
        # Moving CH6 between low and middle selects your own flight mode, which PX4 has already applied.
        mode_switch = self.ch6 is not None and switch_position(self.ch6) not in (self.ch6_home, "high")
        if offboard and self.manual_mode and not mode_switch:
            main, sub = self.manual_mode
            self.wire.command_long_send(self.system, 1, mav.MAV_CMD_DO_SET_MODE, 0,
                                        mav.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, main, sub, 0, 0, 0, 0)
            self.say(f"Pi control off: {reason}. Asked PX4 to return to {mode_name(self.manual_mode)}.")
        else:
            self.say(f"Pi control off: {reason}.")

    def start(self):
        deadline = time.monotonic() + 3
        while self.armed is None:
            if time.monotonic() > deadline:
                raise SetupError("No PX4 quadrotor heartbeat on USB.")
            self.pump()
        # Ask again every 0.5 s: PX4 can drop the first request on a freshly connected USB link.
        deadline, ask = time.monotonic() + 3, 0.0
        while "RC_MAP_OFFB_SW" not in self.params:
            if time.monotonic() > deadline:
                raise SetupError("PX4 did not report RC_MAP_OFFB_SW.")
            if time.monotonic() >= ask:
                self.wire.param_request_read_send(self.system, 1, b"RC_MAP_OFFB_SW", -1)
                ask = time.monotonic() + 0.5
            self.pump()
        if self.params["RC_MAP_OFFB_SW"] != 8:
            raise SetupError(f"PX4 RC_MAP_OFFB_SW is {self.params['RC_MAP_OFFB_SW']}. "
                             "Set it to 8 so CH8 is PX4's Offboard switch.")
        # Fresh switch data for the 0.25 s radio checks, whatever rate another tool left, and the
        # attitude at 100 Hz so the camera can look it up at the moment each frame was taken.
        for message, interval in ((mav.MAVLINK_MSG_ID_RC_CHANNELS, 20000),
                                  (mav.MAVLINK_MSG_ID_ATTITUDE, 10000)):
            self.wire.command_long_send(self.system, 1, mav.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                                        message, interval, 0, 0, 0, 0, 0)
        if self.armed:
            self.say("PX4 is already armed. Disarm with CH5, then arm again to start a session.")
        if self.flight:
            setting = "flight setting: the Pi holds height"
        elif self.centre_thrust is not None:
            setting = (f"stand setting: {self.stand_max_thrust:.0%} steering, {self.centre_thrust:.0%} centred, "
                       f"{self.stand_thrust:.0%} level without a lock")
        elif self.stand_max_thrust == self.stand_thrust:
            setting = f"stand setting: fixed {self.stand_thrust:.0%} thrust"
        else:
            setting = f"stand setting: {self.stand_thrust:.0%} to {self.stand_max_thrust:.0%} thrust as the lean needs"
        setting += f", tilt up to {math.degrees(self.max_tilt):g} degrees"
        self.say(f"Ready ({setting}). Arm with CH5 while CH8 is low and CH6 is low or middle. "
                 "Ctrl-C hands control back and exits.")

    def close(self):
        try:
            if self.offering:
                self.release("Pi script stopped")
            self.port.flush()
        except (OSError, termios.error):
            pass  # the flight controller's USB link is already gone; main() reconnects
        finally:
            try:
                self.port.close()
            except (OSError, termios.error):
                pass


def run(device=DEVICE, stop=None, say=say, camera=None, flight=False, max_tilt=MAX_TILT, thrust=THRUST,
        max_thrust=STAND_MAX_THRUST, lean_boost=True, centre_thrust=None):
    stop = stop or threading.Event()
    link = Takeover(device, say, camera, flight, max_tilt, thrust, max_thrust, lean_boost, centre_thrust)
    try:
        link.start()
        while not stop.is_set():
            link.pump()
            link.step(time.monotonic())
    finally:
        try:
            link.close()
        finally:
            if camera is not None:
                camera.vehicle(None)
                camera.radio(None)
                camera.attitude(None, None)


def main():
    parser = argparse.ArgumentParser(description="CH8 handover to the Pi with the follow camera.")
    parser.add_argument("--max-tilt", type=float, default=math.degrees(MAX_TILT), metavar="DEGREES",
                        help="largest roll and pitch the Pi may ask for while following (default "
                             f"%(default)g; at most {TILT_CAP_DEGREES}, which caps nothing, or "
                             f"{FLIGHT_TILT_CAP_DEGREES} with --flight)")
    parser.add_argument("--thrust", type=float, metavar="PERCENT",
                        help=f"stand setting's base thrust, level without a lock (default {THRUST * 100:g}%%)")
    parser.add_argument("--max-thrust", type=float, metavar="PERCENT",
                        help="stand setting's top thrust, for leaning (default "
                             f"{STAND_MAX_THRUST * 100:g}%%, at most {THRUST_CAP * 100:g}%%); the stand must "
                             "hold the drone down. Equal to --thrust for a fixed thrust")
    parser.add_argument("--centre-thrust", type=float, metavar="PERCENT",
                        help="stand only: ramp to this collective within 3 degrees of a confirmed lock, "
                             "up to 100%%. Use --max-thrust while steering. Requires a stand rated "
                             "for full thrust (default: use lean-based thrust only)")
    parser.add_argument("--no-lean-boost", action="store_true",
                        help="stand setting: don't add extra lean to make up what the jig holds back")
    parser.add_argument("--flight", action="store_true",
                        help="hold height for real flight instead of the stand's fixed thrust")
    parser.add_argument("--no-camera", action="store_true", help="leave the camera free")
    parser.add_argument("--zoom", type=int, choices=(1, 2), default=1,
                        help="software zoom for the tracker and preview: 1 for the original view, "
                             "2 for one step closer (centre crop)")
    parser.add_argument("--port", type=int, default=8004, help="camera preview port")
    args = parser.parse_args()
    if (args.thrust is not None or args.max_thrust is not None) and args.flight:
        parser.error("--thrust and --max-thrust are for the stand setting; --flight holds height itself")
    thrust = THRUST if args.thrust is None else args.thrust / 100
    max_thrust = max(STAND_MAX_THRUST, thrust) if args.max_thrust is None else args.max_thrust / 100
    if not 0.05 <= thrust <= max_thrust <= THRUST_CAP:
        parser.error(f"--thrust and --max-thrust must be between 5 and {THRUST_CAP * 100:g} percent, "
                     "with --thrust no higher than --max-thrust")
    centre = None if args.centre_thrust is None else args.centre_thrust / 100
    if centre is not None and (args.flight or not thrust <= centre <= 1.0):
        parser.error("--centre-thrust is for the stand setting, from --thrust to 100 percent")
    cap = FLIGHT_TILT_CAP_DEGREES if args.flight else TILT_CAP_DEGREES
    if not 0 < args.max_tilt <= cap:
        parser.error(f"--max-tilt must be above 0 and at most {cap} degrees"
                     + (" with --flight" if args.flight else ""))
    stop = threading.Event()
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: stop.set())
    camera = web = None
    if not args.no_camera:
        try:
            from follow_camera.camera import FollowCamera, serve
            camera = FollowCamera(say=say, zoom=args.zoom)
            camera.start()
            web = serve(camera, port=args.port)
            say(f"Follow camera preview on port {args.port} at {args.zoom}× software zoom.")
        except Exception as exc:  # The handover still works without the camera or its page.
            say(f"Follow camera {'preview' if camera else 'off'}: {exc}")
    try:
        problem = None
        while not stop.is_set():
            started = time.monotonic()
            try:
                run(stop=stop, camera=camera, flight=args.flight, max_tilt=math.radians(args.max_tilt),
                    thrust=thrust, max_thrust=max_thrust, lean_boost=not args.no_lean_boost,
                    centre_thrust=centre)
            except (SetupError, OSError, termios.error) as exc:
                # Keep the camera running and retry, logging a repeated failure only once.
                if str(exc) != problem or time.monotonic() - started > 30:
                    say(f"{exc} Retrying every 5 s.")
                problem = str(exc)
                stop.wait(5)
    finally:
        if web is not None:
            web.shutdown()
        if camera is not None:
            camera.close()


if __name__ == "__main__":
    main()
