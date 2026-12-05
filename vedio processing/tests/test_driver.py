"""End-to-end tests of the driving flow WITHOUT hardware:

    camera advice + ultrasonic -> Autopilot -> Driver -> Esp32Link -> in-memory USB -> firmware model -> buttons

The 'servo presses' are the firmware model's buttons. Time is virtual, so the tests are fast and repeatable.
They prove the LOGIC of the flow. They say nothing about the real car, camera or servos.
"""
import unittest

from control import driver as drv
from control.autopilot import Autopilot
from control.driver import Driver
from control.sim_car import SimCar
from decision.direction_engine import FORWARD, LEFT, RIGHT, STOP


class Rig:
    def __init__(self, live=True, **kw):
        self.t = 100.0
        self.car = SimCar(clock=lambda: self.t)
        self.link = self.car.link()
        self.driver = Driver(self.link, Autopilot(), live=live, clock=lambda: self.t, **kw)
        self.seen_buttons = set()

    def run(self, secs, camera=FORWARD, drive_ticks=True):
        for _ in range(int(round(secs / 0.02))):
            self.t += 0.02
            self.car.pump()
            self.link.poll()
            if drive_ticks:
                self.driver.tick(camera() if callable(camera) else camera)
            b = self.car.buttons
            for name in ("forward", "back", "left", "right"):
                if getattr(b, name):
                    self.seen_buttons.add(name)

    def boot_and_arm(self):
        self.run(1.6, camera=STOP)                  # gyro calibrates (1 s of stillness)
        self.driver.request_arm()
        self.run(0.4, camera=STOP)
        assert self.driver.mode == drv.ARMED, self.driver.message


class DryRun(unittest.TestCase):
    def test_dry_run_never_sends_anything(self):
        r = Rig(live=False)
        r.run(1.6, camera=STOP)
        r.driver.request_arm()
        r.driver.request_go()
        r.run(1.0)
        self.assertFalse(r.car.model.armed)
        self.assertEqual(r.link.stats.tx_msgs, 0)
        self.assertIn("DRY RUN", r.driver.last_sent)
        self.assertIsNotNone(r.driver.plan)


class Arming(unittest.TestCase):
    def test_arm_refused_while_gyro_calibrates(self):
        r = Rig()
        r.run(0.3, camera=STOP)
        r.driver.request_arm()
        self.assertEqual(r.driver.mode, drv.DISARMED)
        self.assertIn("gyro", r.driver.message)

    def test_arm_then_go_needs_two_steps(self):
        r = Rig()
        r.run(1.6, camera=STOP)
        r.driver.request_go()
        self.assertEqual(r.driver.mode, drv.DISARMED)         # cannot go before arming
        r.driver.request_arm()
        r.run(0.4, camera=STOP)
        self.assertEqual(r.driver.mode, drv.ARMED)
        self.assertFalse(r.car.buttons.forward)                # armed is not driving
        r.driver.request_go()
        self.assertEqual(r.driver.mode, drv.DRIVING)


class Driving(unittest.TestCase):
    def test_forward_presses_forward_only(self):
        r = Rig()
        r.boot_and_arm()
        r.driver.request_go()
        r.run(2.0, FORWARD)
        self.assertIn("forward", r.seen_buttons)
        self.assertTrue(r.car.model.odo_mm > 300, r.car.model.odo_mm)
        self.assertEqual(r.car.model.state, "DRIVING")
        self.assertLess(abs(r.car.yaw), 8.0)                    # roughly straight
        self.assertNotIn("back", r.seen_buttons)

    def test_camera_left_turns_the_car_left(self):
        r = Rig()
        r.boot_and_arm()
        r.driver.request_go()
        r.run(1.5, LEFT)
        self.assertIn("left", r.seen_buttons)
        self.assertNotIn("right", r.seen_buttons)
        self.assertLess(r.car.yaw, -10.0)

    def test_camera_right_turns_the_car_right(self):
        r = Rig()
        r.boot_and_arm()
        r.driver.request_go()
        r.run(1.5, RIGHT)
        self.assertIn("right", r.seen_buttons)
        self.assertGreater(r.car.yaw, 10.0)

    def test_camera_stop_releases_everything(self):
        r = Rig()
        r.boot_and_arm()
        r.driver.request_go()
        r.run(1.0, FORWARD)
        r.run(0.6, STOP)
        self.assertFalse(r.car.buttons.forward)
        self.assertEqual(r.driver.mode, drv.DRIVING)            # still enabled, just not moving
        r.run(1.0, FORWARD)
        self.assertTrue(r.car.buttons.forward)                  # and it resumes by itself when the way is clear

    def test_pause_stops_but_stays_armed(self):
        r = Rig()
        r.boot_and_arm()
        r.driver.request_go()
        r.run(1.0)
        r.driver.request_pause()
        r.run(0.5, FORWARD)
        self.assertFalse(r.car.buttons.forward)
        self.assertTrue(r.car.model.armed)
        self.assertEqual(r.driver.mode, drv.ARMED)


class UltrasonicInTheLoop(unittest.TestCase):
    def test_obstacle_ahead_makes_the_car_steer_around_it_and_continue(self):
        r = Rig()
        r.boot_and_arm()
        r.driver.request_go()
        r.run(1.0, FORWARD)
        r.car.toggle("front", 150)                              # camera still says FORWARD: only the sonar sees it
        r.run(4.0, FORWARD)
        self.assertTrue({"left", "right"} & r.seen_buttons, "should have steered")
        self.assertIsNone(r.car.obstacle["front"], "turned far enough to go around it")
        self.assertEqual(r.car.model.state, "DRIVING")           # and is driving again
        self.assertNotEqual(r.car.model.state, "FAULT")

    def test_obstacle_very_close_stops_the_car(self):
        r = Rig()
        r.boot_and_arm()
        r.driver.request_go()
        r.run(1.0, FORWARD)
        r.car.toggle("front", 70)
        r.run(1.0, FORWARD)
        self.assertFalse(r.car.buttons.forward)
        self.assertEqual(r.driver.plan.action, STOP)
        self.assertTrue(r.driver.us.front < 100)

    def test_left_side_blocked_is_not_steered_into(self):
        r = Rig()
        r.boot_and_arm()
        r.car.toggle("left", 20)
        r.run(0.6, STOP)                                        # let the sonar (100 ms per reading, median of 3) see it
        r.driver.request_go()
        r.run(2.0, LEFT)
        self.assertNotIn("left", r.seen_buttons)
        self.assertFalse(r.car.buttons.forward)


class Safety(unittest.TestCase):
    def test_emergency_disarms_at_once(self):
        r = Rig()
        r.boot_and_arm()
        r.driver.request_go()
        r.run(1.0)
        self.assertTrue(r.car.buttons.forward)
        r.driver.emergency()
        r.run(0.2, drive_ticks=False)
        self.assertFalse(r.car.model.armed)
        self.assertFalse(r.car.buttons.forward)
        self.assertEqual(r.driver.mode, drv.DISARMED)

    def test_time_limit_stops_and_disarms(self):
        r = Rig(max_drive_s=2.0)
        r.boot_and_arm()
        r.driver.request_go()
        r.run(3.0)
        self.assertEqual(r.driver.mode, drv.DISARMED)
        self.assertFalse(r.car.model.armed)
        self.assertIn("Time limit", r.driver.message)

    def test_frozen_laptop_is_stopped_by_the_esp32_watchdog(self):
        r = Rig()
        r.boot_and_arm()
        r.driver.request_go()
        r.run(1.0)
        self.assertTrue(r.car.buttons.forward)
        r.run(0.8, drive_ticks=False)                           # camera hangs: no more commands
        self.assertFalse(r.car.buttons.forward)

    def test_cable_pulled_stops_the_car_and_the_driver_notices(self):
        r = Rig()
        r.boot_and_arm()
        r.driver.request_go()
        r.run(1.0)
        r.car.usb.unplug()
        r.run(1.0)
        self.assertFalse(r.car.buttons.forward)
        self.assertEqual(r.driver.mode, drv.DISARMED)
        self.assertIn("No telemetry", r.driver.message)

    def test_stop_command_is_sent_not_just_silence(self):
        r = Rig()
        r.boot_and_arm()
        r.driver.request_go()
        r.run(1.0, FORWARD)
        sent_before = r.link.stats.tx_msgs
        r.run(0.5, STOP)
        self.assertGreater(r.link.stats.tx_msgs, sent_before)
        self.assertEqual(r.driver.last_sent[:1], "S")


if __name__ == "__main__":
    unittest.main()
