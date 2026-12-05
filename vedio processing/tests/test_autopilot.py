"""Tests for control/autopilot.py (camera advice + ultrasonic readings -> drive plan). Pure logic, no hardware."""
import unittest

from control import protocol as p
from control.autopilot import Autopilot, AutopilotParams, Ultrasonic
from decision.direction_engine import FORWARD, LEFT, RIGHT, STOP, UNCERTAIN


def us(front=250, left=250, right=250, back=250, veto=0):
    return Ultrasonic(front, left, right, back, veto)


class StopRules(unittest.TestCase):
    def setUp(self):
        self.ap = Autopilot()

    def test_no_sensor_data_stops(self):
        self.assertFalse(self.ap.step(FORWARD, None, 0.0, 0.0).go)
        self.assertFalse(self.ap.step(FORWARD, us(), None, 0.0).go)

    def test_camera_stop_and_uncertain_stop(self):
        for cam in (STOP, UNCERTAIN, None):
            plan = self.ap.step(cam, us(), 0.0, 0.0)
            self.assertFalse(plan.go, cam)
            self.assertEqual(plan.action, STOP)

    def test_firmware_vetoes_stop(self):
        for bit in (p.VETO_FRONT, p.VETO_HALL, p.VETO_ESTOP, p.VETO_GYRO):
            self.assertFalse(self.ap.step(FORWARD, us(veto=bit), 0.0, 0.0).go, bit)

    def test_front_unknown_or_too_close_stops(self):
        self.assertFalse(self.ap.step(FORWARD, us(front=-1), 0.0, 0.0).go)
        self.assertFalse(self.ap.step(FORWARD, us(front=100), 0.0, 0.0).go)
        self.assertFalse(self.ap.step(LEFT, us(front=100), 0.0, 0.0).go)     # cannot turn on the spot

    def test_never_steers_into_a_measured_obstacle(self):
        self.assertFalse(self.ap.step(LEFT, us(left=25), 0.0, 0.0).go)
        self.assertFalse(self.ap.step(RIGHT, us(right=25), 0.0, 0.0).go)
        self.assertFalse(self.ap.step(LEFT, us(left=-1), 0.0, 0.0).go)       # unknown is not clear
        self.assertFalse(self.ap.step(RIGHT, us(veto=p.VETO_RIGHT), 0.0, 0.0).go)


class Headings(unittest.TestCase):
    def setUp(self):
        self.ap = Autopilot()

    def test_forward_holds_the_heading_it_started_with(self):
        first = self.ap.step(FORWARD, us(), 10.0, 0.0)
        self.assertEqual((first.go, first.heading_deg, first.action), (True, 10.0, FORWARD))
        later = self.ap.step(FORWARD, us(), 17.0, 0.1)            # the car drifted 7 deg to the right
        self.assertEqual(later.heading_deg, 10.0)                  # target unchanged: steer back

    def test_left_and_right_aim_ahead_of_the_current_yaw(self):
        self.assertEqual(self.ap.step(LEFT, us(), 40.0, 0.0).heading_deg, 10.0)     # 40 - 30
        self.assertEqual(self.ap.step(RIGHT, us(), 40.0, 0.1).heading_deg, 70.0)    # 40 + 30

    def test_after_a_turn_forward_latches_the_new_heading(self):
        self.ap.step(LEFT, us(), 0.0, 0.0)
        plan = self.ap.step(FORWARD, us(), -22.0, 0.1)
        self.assertEqual(plan.heading_deg, -22.0)

    def test_after_a_stop_forward_latches_fresh(self):
        self.ap.step(FORWARD, us(), 5.0, 0.0)
        self.ap.step(STOP, us(), 5.0, 0.1)
        self.assertEqual(self.ap.step(FORWARD, us(), 33.0, 0.2).heading_deg, 33.0)


class Avoidance(unittest.TestCase):
    def setUp(self):
        self.ap = Autopilot()

    def test_obstacle_ahead_steers_to_the_roomier_side(self):
        plan = self.ap.step(FORWARD, us(front=150, left=200, right=80), 0.0, 0.0)
        self.assertEqual((plan.go, plan.action), (True, LEFT))
        self.assertEqual(plan.heading_deg, -30.0)
        self.assertIn("ultrasonic", plan.reason)

    def test_only_one_side_free(self):
        self.assertEqual(self.ap.step(FORWARD, us(front=150, left=20, right=120), 0.0, 0.0).action, RIGHT)
        ap = Autopilot()
        self.assertEqual(ap.step(FORWARD, us(front=150, left=120, right=20), 0.0, 0.0).action, LEFT)

    def test_both_sides_blocked_stops(self):
        plan = self.ap.step(FORWARD, us(front=150, left=20, right=20), 0.0, 0.0)
        self.assertFalse(plan.go)

    def test_chosen_side_is_kept_briefly(self):
        self.assertEqual(self.ap.step(FORWARD, us(front=150, left=200, right=100), 0.0, 0.0).action, LEFT)
        # next tick the right side looks slightly roomier; the choice must not flip within side_hold_s
        self.assertEqual(self.ap.step(FORWARD, us(front=150, left=100, right=200), 0.0, 0.3).action, LEFT)
        self.assertEqual(self.ap.step(FORWARD, us(front=150, left=100, right=200), 0.0, 1.5).action, RIGHT)

    def test_clear_ahead_goes_forward(self):
        plan = self.ap.step(FORWARD, us(front=200), 0.0, 0.0)
        self.assertEqual(plan.action, FORWARD)

    def test_camera_side_advice_is_followed_when_the_side_is_free(self):
        plan = self.ap.step(RIGHT, us(front=150, right=120), 0.0, 0.0)
        self.assertEqual((plan.go, plan.action), (True, RIGHT))

    def test_custom_parameters(self):
        ap = Autopilot(AutopilotParams(front_avoid_cm=300, turn_step_deg=45.0))
        plan = ap.step(FORWARD, us(front=250, left=250, right=100), 0.0, 0.0)
        self.assertEqual((plan.action, plan.heading_deg), (LEFT, -45.0))


if __name__ == "__main__":
    unittest.main()
