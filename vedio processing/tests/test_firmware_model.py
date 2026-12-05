"""Tests for control/firmware_model.py: every rule the ESP32 firmware must enforce.
No hardware: a Bench fakes the sensors tick by tick on a virtual 10 ms clock.
"""
import random
import unittest
from collections import deque

from control import protocol as p
from control.esp32_link import Esp32Link
from control.firmware_model import (US_FAR, US_FAULT, Buttons, FirmwareDevice, FirmwareModel, FwParams,
                                    GpsSample, HalInputs)
from control.transport import VirtualUsb

NAMES = ("front", "left", "right", "back")


class Scripted:
    """Heading-controller stand-in: steering decision comes from fn(now_ms)."""
    def __init__(self, fn):
        self.fn = fn

    def reset(self):
        pass

    def update(self, now_ms, target_tenths, yaw_deg, rate_dps):
        return self.fn(now_ms)


class Bench:
    def __init__(self, params=None, controller=None, ready=True, **flags):
        self.model = FirmwareModel(params or FwParams(), controller)
        self.t = 0
        self.cw_rate = 0.0            # true clockwise turn rate fed to the gyro
        self.bias_raw = 0.0           # gyro zero offset
        self.noise = True             # tiny deterministic noise so the 'stuck' check is not triggered
        self.gyro_fail_ticks = 0
        self.hall = 0
        self.auto_hall = True         # wheels turn at pulse_hz whenever forward/back is pressed
        self.pulse_hz = 10.0
        self.forced_hz = None         # wheels turn regardless of buttons (calibration tests)
        self._frac = 0.0
        self.us = {n: US_FAR for n in NAMES}
        self.us_enabled = {n: True for n in NAMES}
        self.us_queue = {n: deque() for n in NAMES}
        self.estop = False
        self.gps = None
        self.log = []                 # (t, Buttons)
        self.tel = []
        self.gps_msgs = []
        self.__dict__.update(flags)
        if ready:
            self.run(1200)

    # -- driving the clock
    def tick(self):
        t, m = self.t, self.model
        raw = -self.cw_rate + self.bias_raw + (0.01 * ((t // 10) % 7 - 3) if self.noise else 0.0)
        if self.gyro_fail_ticks > 0:
            raw, self.gyro_fail_ticks = None, self.gyro_fail_ticks - 1
        hz = self.forced_hz if self.forced_hz is not None else (
            self.pulse_hz if (m.buttons.forward or m.buttons.back) and self.auto_hall else 0.0)
        self._frac += hz * 0.01
        n = int(self._frac)
        self._frac -= n
        self.hall += n
        us = {}
        for name in NAMES:
            reading = None
            if t % 50 == 0 and self.us_enabled[name]:
                reading = self.us_queue[name].popleft() if self.us_queue[name] else self.us[name]
            us[name] = reading
        gps = self.gps if (self.gps is not None and t % 1000 == 0) else None
        hal = HalInputs(raw, self.hall, us["front"], us["left"], us["right"], us["back"], self.estop, gps)
        b = m.step(t, hal)
        self.log.append((t, b))
        for line in p.LineFramer().feed(m.take_tx()):
            msg = p.decode_line(line)
            (self.tel if isinstance(msg, p.Telemetry) else self.gps_msgs).append((t, msg))
        self.t += 10

    def run(self, ms):
        for _ in range(ms // 10):
            self.tick()

    # -- helpers
    def send(self, *msgs):
        for msg in msgs:
            self.model.feed(msg.encode())

    def arm(self):
        self.send(p.Arm())
        self.tick()

    def go(self, seq=0, ttl=400, hdg=0):
        self.send(p.Drive(seq, hdg, 1, ttl))

    def pressed(self, name="forward"):
        return getattr(self.model.buttons, name)

    def last_tel(self):
        return self.tel[-1][1]

    def times_pressed(self, name="forward"):
        return [t for t, b in self.log if getattr(b, name)]


def armed_bench(**kw):
    b = Bench(**kw)
    b.arm()
    assert b.model.state == "IDLE", b.model.state
    return b


# ====================================================================== boot and arming
class BootAndArmTests(unittest.TestCase):
    def test_boots_disarmed_with_nothing_pressed(self):
        b = Bench(ready=False)
        b.run(100)
        self.assertEqual(b.model.state, "DISARMED")
        self.assertTrue(all(not x.any() for _, x in b.log))

    def test_telemetry_rate_is_20_hz(self):
        b = Bench()
        n0 = len(b.tel)
        b.run(1000)
        self.assertIn(len(b.tel) - n0, (19, 20, 21))

    def test_arm_refused_until_gyro_calibrated(self):
        b = Bench(ready=False)
        b.run(500)
        b.arm()
        self.assertEqual(b.model.state, "DISARMED")
        self.assertTrue(b.last_tel().veto & p.VETO_GYRO)
        b.run(700)
        b.arm()
        self.assertEqual(b.model.state, "IDLE")
        self.assertFalse(b.last_tel().veto & p.VETO_GYRO)

    def test_calibration_restarts_while_wheels_roll(self):
        b = Bench(ready=False, forced_hz=10.0)
        b.run(3000)
        self.assertFalse(b.model.calibrated)
        b.forced_hz = None
        b.run(1200)
        self.assertTrue(b.model.calibrated)

    def test_calibration_discards_a_shaken_window(self):
        b = Bench(ready=False)
        for i in range(50):                       # first half second: car shaken +-5 deg/s
            b.cw_rate = 5.0 if i % 2 else -5.0
            b.tick()
        b.cw_rate = 0.0
        b.run(700)
        self.assertFalse(b.model.calibrated)      # first window (shaken) was thrown away
        b.run(1500)
        self.assertTrue(b.model.calibrated)

    def test_broken_gyro_offset_blocks_arming(self):
        b = Bench(bias_raw=25.0)
        b.arm()
        self.assertEqual(b.model.state, "DISARMED")
        self.assertTrue(b.model.gyro_fault)
        self.assertTrue(b.last_tel().veto & p.VETO_GYRO)

    def test_bias_is_removed_and_yaw_integrates_clockwise(self):
        b = Bench(bias_raw=0.5)
        b.run(10_000)
        self.assertLess(abs(b.model.yaw), 0.1)    # 0.5 deg/s offset would be 5 deg without calibration
        b.cw_rate = 10.0
        b.run(3000)
        self.assertAlmostEqual(b.model.yaw, 30.0, delta=0.5)
        self.assertAlmostEqual(b.last_tel().yaw, 300, delta=5)       # 0.1 deg units
        self.assertAlmostEqual(b.last_tel().rate, 100, delta=3)

    def test_commands_ignored_while_disarmed(self):
        b = Bench()
        b.send(p.Drive(0, 0, 1, 400), p.Manual(1, "F"))
        b.run(300)
        self.assertIsNone(b.model._cmd)            # not even remembered
        self.assertEqual(b.model.state, "DISARMED")
        self.assertTrue(all(not x.any() for _, x in b.log))

    def test_arm_then_drive_presses_forward(self):
        b = armed_bench()
        b.go()
        b.tick()
        self.assertTrue(b.pressed("forward"))
        self.assertEqual(b.model.state, "DRIVING")
        b.run(50)
        self.assertEqual(b.last_tel().state, "DRIVING")

    def test_disarm_stops_everything(self):
        b = armed_bench()
        b.go()
        b.run(100)
        b.send(p.Disarm())
        b.tick()
        self.assertFalse(b.model.buttons.any())
        self.assertEqual(b.model.state, "DISARMED")
        b.go(seq=1)
        b.run(100)
        self.assertFalse(b.model.buttons.any())


# ====================================================================== serial handling
class SerialRuleTests(unittest.TestCase):
    def test_duplicate_and_old_sequence_numbers_ignored(self):
        b = armed_bench()
        b.send(p.Drive(5, 0, 1, 2000))
        b.run(20)
        b.send(p.Drive(5, 0, 0, 2000))            # duplicate: would stop the car if accepted
        b.send(p.Drive(4, 0, 0, 2000))            # old
        b.run(20)
        self.assertTrue(b.pressed())
        self.assertEqual(b.model.stale_commands, 2)
        b.send(p.Drive(6, 0, 0, 2000))            # newer, stop
        b.run(20)
        self.assertFalse(b.pressed())

    def test_arm_resets_sequence_so_a_restarted_laptop_works(self):
        b = armed_bench()
        b.send(p.Drive(5000, 0, 1, 400))
        b.run(20)
        b.send(p.Drive(0, 0, 1, 400))             # restarted laptop, no ARM yet
        b.run(20)
        self.assertEqual(b.model.stale_commands, 1)
        b.send(p.Arm())
        b.send(p.Drive(0, 0, 1, 400))
        b.run(20)
        self.assertTrue(b.pressed())

    def test_garbage_and_corrupt_lines_change_nothing(self):
        b = armed_bench()
        good = p.Drive(0, 0, 1, 400).encode()
        b.model.feed(b"\x00\xff junk\n" + good.replace(b"D,0", b"D,9") + b"A" * 300 + b"\n")
        b.run(100)
        self.assertFalse(b.model.buttons.any())
        self.assertGreaterEqual(b.model.rejected_lines, 2)

    def test_telemetry_lines_sent_to_the_esp32_are_ignored(self):
        b = armed_bench()
        b.send(b.last_tel())
        b.run(20)
        self.assertEqual(b.model.state, "IDLE")

    def test_all_output_is_valid_protocol(self):
        b = armed_bench()
        b.go()
        b.run(500)
        wire = b.model.take_tx()
        self.assertEqual(wire, b"")               # Bench already drained it; model emits only valid lines
        self.assertTrue(len(b.tel) > 10 and len(b.gps_msgs) >= 1)


# ====================================================================== TTL and watchdog
class TtlAndWatchdogTests(unittest.TestCase):
    def test_ttl_expiry_releases_the_button(self):
        b = armed_bench()
        t0 = b.t
        b.go(ttl=300)
        b.run(600)
        pressed = b.times_pressed()
        self.assertEqual(pressed[0], t0)
        self.assertEqual(pressed[-1], t0 + 290)    # released at t0 + 300
        self.assertEqual(b.model.state, "IDLE")

    def test_watchdog_releases_after_half_a_second_even_with_a_long_ttl(self):
        b = armed_bench()
        t0 = b.t
        b.go(ttl=2000)
        b.run(1500)
        self.assertEqual(b.times_pressed()[-1], t0 + 490)   # released at t0 + 500

    def test_regular_commands_keep_it_driving(self):
        b = armed_bench()
        for k in range(30):                        # new command every 200 ms for 6 s
            b.go(seq=k, ttl=400)
            b.run(200)
        t = b.times_pressed()
        self.assertEqual(len(t), 600)
        self.assertEqual(b.model.state, "DRIVING")

    def test_stop_command_is_immediate(self):
        b = armed_bench()
        b.go(ttl=2000)
        b.run(100)
        b.send(p.Stop())
        b.tick()
        self.assertFalse(b.pressed())
        self.assertEqual(b.model.state, "IDLE")

    def test_spd_zero_stops(self):
        b = armed_bench()
        b.go(seq=0, ttl=2000)
        b.run(100)
        b.send(p.Drive(1, 0, 0, 2000))
        b.tick()
        self.assertFalse(b.pressed())

    def test_resumes_with_a_fresh_command_after_the_watchdog(self):
        b = armed_bench()
        b.go(seq=0, ttl=2000)
        b.run(800)
        self.assertFalse(b.pressed())
        b.go(seq=1)
        b.tick()
        self.assertTrue(b.pressed())

    def test_zero_ttl_never_presses_for_long(self):
        b = armed_bench()
        b.go(ttl=0)
        b.run(100)
        self.assertFalse(b.pressed())


# ====================================================================== ultrasonic veto
class UltrasonicVetoTests(unittest.TestCase):
    def drive(self, **kw):
        b = armed_bench(**kw)
        return b

    def keep_driving(self, b, ms, seq0=0):
        for k in range(ms // 100):
            b.go(seq=seq0 + k)
            b.run(100)

    def test_obstacle_blocks_forward_and_shows_in_telemetry(self):
        b = self.drive()
        b.us["front"] = 40
        self.keep_driving(b, 1000)
        self.assertFalse(b.pressed())
        self.assertTrue(b.last_tel().veto & p.VETO_FRONT)
        self.assertEqual(b.last_tel().front, 40)

    def test_veto_works_with_the_laptop_silent_after_one_command(self):
        b = self.drive()
        b.go(ttl=2000)
        b.run(100)
        self.assertTrue(b.pressed())
        b.us["front"] = 40                         # person steps in; laptop sends nothing more
        b.run(200)
        self.assertFalse(b.pressed())

    def test_needs_two_consecutive_readings_median_of_three(self):
        b = self.drive()
        b.us_queue["front"].extend([40, US_FAR, US_FAR, US_FAR])          # one spike
        self.keep_driving(b, 500)
        self.assertFalse(b.last_tel().veto & p.VETO_FRONT)
        self.assertGreater(len(b.times_pressed()), 40)

    def test_single_far_dropout_does_not_release_a_real_obstacle(self):
        b = self.drive()
        b.us["front"] = 40
        self.keep_driving(b, 400)
        b.us_queue["front"].extend([US_FAR, 40, 40])
        self.keep_driving(b, 400, seq0=100)
        self.assertFalse(b.pressed())
        self.assertTrue(b.last_tel().veto & p.VETO_FRONT)

    def test_hysteresis(self):
        b = self.drive()
        b.us["front"] = 90
        self.keep_driving(b, 300)
        self.assertTrue(b.last_tel().veto & p.VETO_FRONT)
        b.us["front"] = 105                        # above the stop distance but inside the hysteresis band
        self.keep_driving(b, 400, seq0=100)
        self.assertTrue(b.last_tel().veto & p.VETO_FRONT)
        b.us["front"] = 115
        self.keep_driving(b, 400, seq0=200)
        self.assertFalse(b.last_tel().veto & p.VETO_FRONT)
        self.assertTrue(b.pressed())

    def test_no_response_is_a_fault_not_clear(self):
        b = self.drive()
        b.us["front"] = US_FAULT
        self.keep_driving(b, 500)
        self.assertFalse(b.pressed())
        self.assertEqual(b.last_tel().front, -1)
        self.assertTrue(b.last_tel().veto & p.VETO_FRONT)

    def test_single_no_response_is_tolerated(self):
        b = self.drive()
        b.us_queue["front"].extend([US_FAULT, US_FAR, US_FAR])
        self.keep_driving(b, 500)
        self.assertFalse(b.last_tel().veto & p.VETO_FRONT)

    def test_stale_sensor_blocks_after_half_a_second(self):
        b = self.drive()
        self.keep_driving(b, 300)
        self.assertTrue(b.pressed())
        b.us_enabled["front"] = False              # sensor stops answering
        self.keep_driving(b, 1000, seq0=100)
        self.assertFalse(b.pressed())
        self.assertEqual(b.last_tel().front, -1)

    def test_stuck_front_reading_while_moving_is_a_fault(self):
        b = self.drive()
        b.us["front"] = 300                        # never changes although the car is rolling
        self.keep_driving(b, 4000)
        self.assertFalse(b.pressed())
        self.assertTrue(b.last_tel().veto & p.VETO_FRONT)
        late = [x.forward for tt, x in b.log if tt > b.t - 2500]
        self.assertFalse(any(late), "stuck sensor must stay vetoed, not flap")   # latched until it changes
        b.us["front"] = 250                        # sensor wakes up: reading changes
        self.keep_driving(b, 1000, seq0=1000)
        self.assertTrue(b.pressed())

    def test_changing_or_far_readings_are_not_stuck(self):
        b = self.drive()
        for k in range(30):
            b.us["front"] = 400 - 5 * k            # approaching slowly, always different
            self.keep_driving(b, 100, seq0=k)
        self.assertFalse(b.last_tel().veto & p.VETO_FRONT)
        b2 = self.drive()                          # open space: constant FAR
        self.keep_driving(b2, 3000)
        self.assertTrue(b2.pressed())

    def test_side_obstacle_blocks_steering_into_it_only(self):
        for sign, side, other in ((+1, "right", "left"), (-1, "left", "right")):
            b = self.drive(controller=Scripted(lambda now, s=sign: s))
            b.us[side] = 20
            b.run(300)                              # let the veto establish (median of 3) before driving
            self.keep_driving(b, 500)
            self.assertTrue(b.times_pressed("forward"))
            self.assertFalse(b.times_pressed(side), side)
        b = self.drive(controller=Scripted(lambda now: +1))
        b.us["left"] = 20                          # obstacle on the OTHER side: steering allowed
        b.run(300)
        self.keep_driving(b, 500)
        self.assertTrue(b.times_pressed("right"))

    def test_back_needs_a_clear_back_sensor_and_a_manual_command(self):
        b = self.drive()
        b.send(p.Manual(0, "B"))
        b.tick()
        self.assertTrue(b.pressed("back"))
        b2 = self.drive()
        b2.us["back"] = 30
        b2.send(p.Manual(0, "B"))
        b2.run(200)
        self.assertFalse(b2.pressed("back"))
        b3 = self.drive()                          # a D command never presses back
        self.keep_driving(b3, 1000)
        self.assertFalse(b3.times_pressed("back"))


# ====================================================================== interlocks
class InterlockTests(unittest.TestCase):
    def test_steering_only_while_forward_is_pressed(self):
        b = armed_bench(controller=Scripted(lambda now: +1))
        b.send(p.Drive(0, 0, 0, 400))              # spd 0: no forward, so no steering either
        b.run(100)
        self.assertFalse(b.model.buttons.any())

    def test_manual_steering_buttons_work_alone_on_the_bench(self):
        b = armed_bench()
        b.send(p.Manual(0, "L"))
        b.tick()
        self.assertEqual(b.model.buttons, Buttons(left=True))
        b.send(p.Manual(1, "R"))
        b.tick()
        self.assertEqual(b.model.buttons, Buttons())   # reversal pause: right waits after left
        b.run(150)
        self.assertEqual(b.model.buttons, Buttons(right=True))

    def test_pause_between_steering_reversals(self):
        b = armed_bench(controller=Scripted(lambda now: +1 if now < 2000 else -1))
        for k in range(40):
            b.go(seq=k)
            b.run(100)
        t_right = b.times_pressed("right")
        t_left = b.times_pressed("left")
        self.assertTrue(t_right and t_left)
        gap = min(t_left) - max(t_right) - 10
        self.assertGreaterEqual(gap, b.model.prm.steer_reverse_pause_ms - 10)

    def test_forward_then_back_needs_a_pause(self):
        b = armed_bench()
        b.send(p.Manual(0, "F"))
        b.run(100)
        b.send(p.Manual(1, "B"))
        b.run(400)
        gap = min(b.times_pressed("back")) - max(b.times_pressed("forward")) - 10
        self.assertGreaterEqual(gap, 290)

    def test_no_steering_while_forward_is_held_off_by_the_reversal_pause(self):
        b = armed_bench(controller=Scripted(lambda now: +1))
        b.send(p.Manual(0, "B"))
        b.run(100)
        b.send(p.Drive(1, 0, 1, 2000))             # D with forward wanted while the pause still runs
        b.run(500)
        for t, x in b.log:
            if x.right:
                self.assertTrue(x.forward, f"steering without forward at t={t}")
        self.assertTrue(b.times_pressed("right"))   # and it does steer once forward is allowed

    def test_back_then_forward_needs_a_pause(self):
        b = armed_bench()
        b.send(p.Manual(0, "B"))
        b.run(100)
        b.send(p.Manual(1, "F"))
        b.run(400)
        gap = min(b.times_pressed("forward")) - max(b.times_pressed("back")) - 10
        self.assertGreaterEqual(gap, 290)

    def test_interlock_never_outputs_a_forbidden_combination_whatever_it_is_given(self):
        """Defence in depth: even if upstream logic is wrong, the final stage clamps the output."""
        import itertools
        combos = [Buttons(*c) for c in itertools.product((False, True), repeat=4)]
        for kind_cmd in (None, "D", "M"):
            for prev in combos:
                for want in combos:
                    b = armed_bench()
                    if kind_cmd == "D":
                        b.go(ttl=2000)
                        b.tick()
                    elif kind_cmd == "M":
                        b.send(p.Manual(0, "S"))
                        b.tick()
                    b.model._buttons = prev
                    out = b.model._interlock(b.t, want)
                    self.assertFalse(out.left and out.right, (kind_cmd, prev, want, out))
                    self.assertFalse(out.forward and out.back, (kind_cmd, prev, want, out))

    def test_fuzz_invariants_hold_every_tick(self):
        rng = random.Random(12345)
        steer = Scripted(lambda now: rng.choice((-1, 0, 1)))
        b = Bench(controller=steer)
        seq = 0
        for step in range(6000):
            r = rng.random()
            if r < 0.02:
                b.send(rng.choice((p.Arm(), p.Disarm(), p.Stop())))
            elif r < 0.10:
                b.send(p.Drive(seq, rng.randint(-1800, 1800), rng.choice((0, 1, 1)), rng.choice((0, 100, 400, 2000))))
                seq += 1
            elif r < 0.14:
                b.send(p.Manual(seq, rng.choice(p.MANUAL_DIRS)))
                seq += 1
            elif r < 0.17:
                b.model.feed(bytes(rng.randrange(256) for _ in range(rng.randint(1, 30))))
            if rng.random() < 0.05:
                b.us[rng.choice(NAMES)] = rng.choice((US_FAR, US_FAR, 20, 60, 150, US_FAULT))
            b.estop = rng.random() < 0.002
            b.auto_hall = rng.random() < 0.9
            b.tick()
            m, x = b.model, b.model.buttons
            self.assertFalse(x.left and x.right, f"t={b.t}")
            self.assertFalse(x.forward and x.back, f"t={b.t}")
            if x.any():
                self.assertTrue(m.armed and not m.fault and not b.estop, f"t={b.t} {m.state}")
            us = m._us
            if x.forward:
                self.assertFalse(us["front"].veto, f"t={b.t}")
            if x.back:
                self.assertFalse(us["back"].veto, f"t={b.t}")
            if x.left:
                self.assertFalse(us["left"].veto, f"t={b.t}")
            if x.right:
                self.assertFalse(us["right"].veto, f"t={b.t}")
            if not m.armed:
                self.assertFalse(x.any(), f"t={b.t}")


# ====================================================================== hall sensor
class HallTests(unittest.TestCase):
    def test_no_pulses_while_forward_is_pressed_causes_a_latched_fault(self):
        b = armed_bench(auto_hall=False)
        t0 = b.t
        for k in range(30):
            b.go(seq=k)
            b.run(100)
        presses = b.times_pressed()
        self.assertTrue(1000 <= presses[-1] - presses[0] <= 1050, presses[-1] - presses[0])
        self.assertEqual(b.model.state, "FAULT")
        self.assertTrue(b.last_tel().veto & p.VETO_HALL)
        self.assertFalse(b.pressed())
        b.go(seq=100)                              # commands ignored in FAULT
        b.run(100)
        self.assertFalse(b.pressed())
        b.send(p.Arm())                            # ARM refused in FAULT
        b.tick()
        self.assertEqual(b.model.state, "FAULT")
        b.send(p.Disarm())
        b.tick()
        self.assertEqual(b.model.state, "DISARMED")
        b.auto_hall = True
        b.arm()
        self.assertEqual(b.model.state, "IDLE")

    def test_moving_wheels_never_fault(self):
        b = armed_bench()
        for k in range(50):
            b.go(seq=k)
            b.run(100)
        self.assertEqual(b.model.state, "DRIVING")

    def test_no_fault_when_forward_is_vetoed(self):
        b = armed_bench(auto_hall=False)
        b.us["front"] = 40
        for k in range(30):
            b.go(seq=k)
            b.run(100)
        self.assertEqual(b.model.state, "IDLE")

    def test_hall_check_can_be_disabled_for_a_bench_without_the_sensor(self):
        b = armed_bench(params=FwParams(hall_required=False), auto_hall=False)
        for k in range(30):
            b.go(seq=k)
            b.run(100)
        self.assertEqual(b.model.state, "DRIVING")

    def test_odometry_and_speed(self):
        b = armed_bench()
        prm = b.model.prm
        for k in range(30):
            b.go(seq=k)
            b.run(100)
        self.assertAlmostEqual(b.model.odo_mm, 30 * prm.mm_per_pulse, delta=2 * prm.mm_per_pulse)
        self.assertAlmostEqual(b.last_tel().speed, 10 * prm.mm_per_pulse, delta=250)
        b2 = armed_bench()
        b2.send(p.Manual(0, "B"))
        b2.run(300)
        self.assertLess(b2.model.odo_mm, 0)        # reversing counts down


# ====================================================================== e-stop, gyro faults, GPS
class EstopTests(unittest.TestCase):
    def test_estop_disarms_and_blocks_arming_until_released(self):
        b = armed_bench()
        b.go(ttl=2000)
        b.run(100)
        b.estop = True
        b.tick()
        self.assertFalse(b.model.buttons.any())          # immediately, not at the next telemetry
        self.assertEqual(b.model.state, "DISARMED")
        b.run(60)
        self.assertTrue(b.last_tel().veto & p.VETO_ESTOP)
        b.arm()
        self.assertEqual(b.model.state, "DISARMED")
        b.estop = False
        b.arm()
        self.assertEqual(b.model.state, "IDLE")


class GyroFaultTests(unittest.TestCase):
    def test_dropout_while_driving_faults_and_stops(self):
        b = armed_bench()
        b.go(ttl=2000)
        b.run(100)
        b.gyro_fail_ticks = 5
        b.run(60)
        self.assertEqual(b.model.state, "FAULT")
        self.assertFalse(b.model.buttons.any())
        self.assertTrue(b.last_tel().veto & p.VETO_GYRO)

    def test_short_dropout_is_tolerated(self):
        b = armed_bench()
        b.go(ttl=2000)
        b.run(100)
        b.gyro_fail_ticks = 4
        b.run(100)
        self.assertEqual(b.model.state, "DRIVING")

    def test_dropout_while_disarmed_blocks_arm_until_disarm_and_recalibration(self):
        b = Bench()
        b.gyro_fail_ticks = 5
        b.run(100)
        b.arm()
        self.assertEqual(b.model.state, "DISARMED")
        b.send(p.Disarm())
        b.run(1300)                                # re-calibrates with the working gyro
        b.arm()
        self.assertEqual(b.model.state, "IDLE")

    def test_implausible_rate_faults(self):
        b = armed_bench()
        b.go(ttl=2000)
        b.run(100)
        b.cw_rate = 200.0
        b.run(50)
        self.assertEqual(b.model.state, "FAULT")

    def test_frozen_gyro_faults(self):
        b = Bench(noise=False)
        b.run(300)
        self.assertTrue(b.model.gyro_fault)
        b.arm()
        self.assertEqual(b.model.state, "DISARMED")


class GpsTests(unittest.TestCase):
    def test_fresh_fix_is_forwarded_and_loss_is_reported(self):
        b = Bench()
        b.gps = GpsSample(1, 9, 120, 123456789, 780000000, 703, 520)
        b.run(3000)
        good = [m for _, m in b.gps_msgs if m.fix == 1]
        self.assertTrue(good)
        self.assertEqual((good[-1].sats, good[-1].lat, good[-1].cog), (9, 123456789, 703))
        b.gps = None                               # receiver goes quiet
        n = len(b.gps_msgs)
        b.run(5000)
        late = [m for _, m in b.gps_msgs[n:]]
        self.assertEqual(late[-1].fix, 0)
        self.assertEqual(late[-1].sats, 0)

    def test_no_gps_at_all_reports_no_fix(self):
        b = Bench()
        self.assertTrue(b.gps_msgs and all(m.fix == 0 for _, m in b.gps_msgs))


# ====================================================================== link + model over the virtual cable
class EndToEndTests(unittest.TestCase):
    def rig(self, reboot_on_plug=False):
        self.usb = VirtualUsb()
        self.model = FirmwareModel()
        self.dev = FirmwareDevice(self.model, self.usb, reboot_on_plug)
        self.now = 0
        self.link = Esp32Link(self.usb.connect, clock=lambda: self.now / 1000.0, silence_timeout=2.0,
                              reconnect_delay=(0.1, 0.4))
        self.hall = 0
        self.last_forward_t = None
        self.pressed_log = []

    def advance(self, ms, drive=None):
        for _ in range(ms // 10):
            if drive is not None and self.now % 100 == 0:
                drive()
            if self.model.buttons.forward:
                self.hall += 1 if self.now % 100 == 0 else 0
            noise = 0.01 * ((self.now // 10) % 7 - 3)
            b = self.dev.step(self.now, HalInputs(noise, self.hall, *(US_FAR if self.now % 50 == 0 else None
                                                                      for _ in range(4))))
            self.pressed_log.append((self.now, b.forward))
            self.link.poll()
            self.now += 10

    def test_arm_drive_and_telemetry_round_trip(self):
        self.rig()
        self.advance(1500)
        self.assertEqual(self.link.latest_telemetry()[0].state, "DISARMED")
        self.link.arm()
        self.advance(100)
        self.assertEqual(self.link.latest_telemetry()[0].state, "IDLE")
        self.advance(1000, drive=lambda: self.link.drive_deg(0.0, True, 400))
        self.assertEqual(self.link.latest_telemetry()[0].state, "DRIVING")
        self.assertGreater(self.link.latest_telemetry()[0].odo, 500)

    def test_usb_unplugged_mid_run_stops_within_the_watchdog_time(self):
        self.rig()
        self.advance(1500)
        self.link.arm()
        self.advance(100)
        self.advance(1000, drive=lambda: self.link.drive_deg(0.0, True, 2000))
        t_unplug = self.now
        self.usb.unplug()
        self.advance(1500, drive=lambda: self.link.drive_deg(0.0, True, 2000))   # laptop keeps 'sending'
        last_forward = max(t for t, f in self.pressed_log if f)
        self.assertLessEqual(last_forward - t_unplug, 500)
        self.assertFalse(self.model.buttons.any())
        self.assertGreater(self.link.stats.tx_dropped, 0)

    def test_replug_with_reboot_comes_back_disarmed_and_the_link_does_not_rearm(self):
        self.rig(reboot_on_plug=True)
        self.advance(1500)
        self.link.arm()
        self.advance(300)
        self.assertEqual(self.model.state, "IDLE")
        epoch = self.link.epoch
        self.usb.unplug()
        self.advance(300)
        self.usb.plug()
        self.advance(3000)                              # reboot + recalibration + reconnect
        self.assertGreater(self.link.epoch, epoch)
        self.assertEqual(self.model.state, "DISARMED")
        self.assertEqual(self.link.latest_telemetry()[0].state, "DISARMED")


if __name__ == "__main__":
    unittest.main()
