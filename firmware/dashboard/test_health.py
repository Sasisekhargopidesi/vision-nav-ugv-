"""Tests for health.py. Run:  python -m unittest discover -s firmware\\dashboard   (from D:\\autonomus project)"""
import unittest
from types import SimpleNamespace as NS

import health as h


def T(**kw):
    base = dict(ms=0, state="DISARMED", yaw=0, rate=0, odo=0, speed=0, front=100, left=100, right=100, back=100, aux=15, veto=0)
    base.update(kw)
    return NS(**base)


def G(**kw):
    base = dict(ms=0, fix=1, sats=8, hdop=120, lat=170000000, lon=780000000, cog=-1, sog=0)
    base.update(kw)
    return NS(**base)


def status(mon, rid, now):
    return {r["id"]: r for r in mon.sensors(now)}[rid]


def feed_steady(mon, t0, secs, **kw):
    n = int(secs * 20)
    for i in range(n):
        mon.feed_t(T(**kw), t0 + i * 0.05)
    return t0 + secs


class Geometry(unittest.TestCase):
    def test_one_degree_latitude(self):
        self.assertAlmostEqual(h.haversine_m(0, 0, 1, 0), 111195, delta=30)

    def test_bearings(self):
        self.assertAlmostEqual(h.bearing_deg(0, 0, 1, 0), 0, delta=0.01)
        self.assertAlmostEqual(h.bearing_deg(0, 0, 0, 1), 90, delta=0.01)
        self.assertAlmostEqual(h.bearing_deg(0, 0, -1, 0), 180, delta=0.01)
        self.assertAlmostEqual(h.bearing_deg(0, 0, 0, -1), 270, delta=0.01)

    def test_angle_diff_wraps(self):
        self.assertEqual(h.angle_diff(350, 10), -20)
        self.assertEqual(h.angle_diff(10, 350), 20)

    def test_parse_latlon(self):
        self.assertEqual(h.parse_latlon("17.385044, 78.486671"), (17.385044, 78.486671))
        self.assertEqual(h.parse_latlon("17.5 78.5"), (17.5, 78.5))
        for bad in ("17.5", "a, b", "95, 10", "10, 200", ""):
            with self.assertRaises(ValueError):
                h.parse_latlon(bad)


class Sensors(unittest.TestCase):
    def test_no_data_is_fail_and_rest_unknown(self):
        m = h.Monitor()
        rows = {r["id"]: r for r in m.sensors(10.0)}
        self.assertEqual(rows["link"]["status"], "fail")
        self.assertEqual(rows["us_f"]["status"], "unknown")

    def test_link_ok_at_20hz_then_fail_after_silence(self):
        m = h.Monitor()
        end = feed_steady(m, 0.0, 3.0)
        self.assertEqual(status(m, "link", end)["status"], "ok")
        self.assertEqual(status(m, "link", end + 5.0)["status"], "fail")

    def test_slow_link_fails(self):
        m = h.Monitor()
        for i in range(6):
            m.feed_t(T(), i * 0.5)           # 2 Hz
        self.assertEqual(status(m, "link", 2.6)["status"], "fail")

    def test_ultrasonic_needs_movement_to_be_ok(self):
        m = h.Monitor()
        end = feed_steady(m, 0.0, 2.0, front=120)
        self.assertEqual(status(m, "us_f", end)["status"], "action")
        m.feed_t(T(front=40), end + 0.05)
        self.assertEqual(status(m, "us_f", end + 0.05)["status"], "ok")
        self.assertEqual(status(m, "us_l", end + 0.05)["status"], "action")

    def test_ultrasonic_small_jitter_is_not_proof(self):
        m = h.Monitor()
        for i in range(40):
            m.feed_t(T(front=100 + (i % 3)), i * 0.05)
        self.assertEqual(status(m, "us_f", 2.0)["status"], "action")

    def test_ultrasonic_no_echo_fails_after_two_seconds(self):
        m = h.Monitor()
        end = feed_steady(m, 0.0, 1.0, back=-1)
        self.assertEqual(status(m, "us_b", end)["status"], "wait")
        end = feed_steady(m, end, 2.5, back=-1)
        r = status(m, "us_b", end)
        self.assertEqual(r["status"], "fail")
        self.assertIn("No echo", r["detail"])

    def test_reset_checks_clears_evidence(self):
        m = h.Monitor()
        m.feed_t(T(front=20), 0.0)
        m.feed_t(T(front=200), 0.05)
        self.assertEqual(status(m, "us_f", 0.1)["status"], "ok")
        m.reset_checks()
        m.feed_t(T(front=200), 0.1)
        self.assertEqual(status(m, "us_f", 0.1)["status"], "action")

    def test_gyro_states(self):
        m = h.Monitor()
        m.feed_t(T(aux=3), 0.0)                                   # answers, not calibrated
        self.assertEqual(status(m, "mpu", 0.0)["status"], "wait")
        m.feed_t(T(aux=7, yaw=0), 0.05)
        self.assertEqual(status(m, "mpu", 0.05)["status"], "action")
        m.feed_t(T(aux=7, yaw=900), 0.1)                          # 90.0 deg
        self.assertEqual(status(m, "mpu", 0.1)["status"], "ok")

    def test_gyro_missing_and_fault(self):
        m = h.Monitor()
        m.feed_t(T(aux=1), 0.0)
        self.assertEqual(status(m, "mpu", 0.0)["status"], "fail")
        m.feed_t(T(aux=7, veto=64, state="FAULT"), 0.05)
        self.assertEqual(status(m, "mpu", 0.05)["status"], "fail")
        self.assertEqual(status(m, "state", 0.05)["status"], "fail")

    def test_pca_from_aux(self):
        m = h.Monitor()
        m.feed_t(T(aux=15), 0.0)
        self.assertEqual(status(m, "pca", 0.0)["status"], "ok")
        m.feed_t(T(aux=14), 0.05)
        self.assertEqual(status(m, "pca", 0.05)["status"], "fail")
        m.feed_t(T(aux=-1), 0.1)
        self.assertEqual(status(m, "pca", 0.1)["status"], "unknown")

    def test_hall_needs_pulses(self):
        m = h.Monitor()
        m.feed_t(T(odo=0), 0.0)
        self.assertEqual(status(m, "hall", 0.0)["status"], "action")
        m.feed_t(T(odo=105), 0.05)
        self.assertEqual(status(m, "hall", 0.05)["status"], "ok")
        m.feed_t(T(odo=105, veto=16), 0.1)
        self.assertEqual(status(m, "hall", 0.1)["status"], "fail")

    def test_rail_sense(self):
        m = h.Monitor()
        m.feed_t(T(veto=32), 0.0)
        self.assertEqual(status(m, "rail", 0.0)["status"], "action")
        m.feed_t(T(veto=0), 0.05)
        r = status(m, "rail", 0.05)
        self.assertEqual(r["status"], "ok")
        self.assertIn("e-stop press was seen", r["detail"])


class Gps(unittest.TestCase):
    def test_silent_module_fails(self):
        m = h.Monitor()
        m.feed_t(T(aux=7), 0.0)                        # bit3 clear
        m.feed_g(G(fix=0, sats=0, hdop=9999, lat=0, lon=0), 0.0)
        self.assertEqual(status(m, "gps", 0.5)["status"], "fail")

    def test_talking_without_fix_waits(self):
        m = h.Monitor()
        m.feed_t(T(aux=15), 0.0)
        m.feed_g(G(fix=0, sats=3, hdop=9999, lat=0, lon=0), 0.0)
        self.assertEqual(status(m, "gps", 0.5)["status"], "wait")

    def test_fix_ok_and_stale_fail(self):
        m = h.Monitor()
        m.feed_t(T(aux=15), 0.0)
        m.feed_g(G(), 0.0)
        self.assertEqual(status(m, "gps", 0.5)["status"], "ok")
        m.feed_t(T(aux=15), 9.0)
        self.assertEqual(status(m, "gps", 9.5)["status"], "fail")


def north(lat0, metres):
    return lat0 + metres / 111194.9


class Navigation(unittest.TestCase):
    LAT0, LON0 = 17.0, 78.0

    def monitor_with_target_north(self, dist=100.0):
        m = h.Monitor()
        m.feed_t(T(), 0.0)
        m.set_target(north(self.LAT0, dist), self.LON0, 3.0)
        return m

    def walk(self, m, y_of_t, secs=10):
        for s in range(secs + 1):
            m.feed_g(G(lat=int(round(north(self.LAT0, y_of_t(s)) * 1e7)), lon=int(round(self.LON0 * 1e7))), float(s))
        return float(secs)

    def test_no_target(self):
        self.assertEqual(h.Monitor().nav(0.0)["state"], "no_target")

    def test_no_fix(self):
        m = self.monitor_with_target_north()
        m.feed_g(G(fix=0, lat=0, lon=0), 0.0)
        self.assertEqual(m.nav(0.5)["state"], "no_fix")

    def test_toward(self):
        m = self.monitor_with_target_north()
        now = self.walk(m, lambda s: 1.5 * s)
        n = m.nav(now)
        self.assertEqual(n["state"], "toward")
        self.assertAlmostEqual(n["distance_m"], 100 - 15, delta=0.5)
        self.assertGreater(n["closing_mps"], 1.0)

    def test_away(self):
        m = self.monitor_with_target_north()
        now = self.walk(m, lambda s: -1.5 * s)
        self.assertEqual(m.nav(now)["state"], "away")

    def test_sideways(self):
        m = self.monitor_with_target_north()
        for s in range(11):                       # walking east, target is north
            m.feed_g(G(lat=int(self.LAT0 * 1e7), lon=int(round((self.LON0 + s * 1.5 / 106000.0) * 1e7))), float(s))
        self.assertEqual(m.nav(10.0)["state"], "sideways")

    def test_stationary_within_gps_noise(self):
        m = self.monitor_with_target_north()
        now = self.walk(m, lambda s: 0.1 * (s % 2))
        self.assertEqual(m.nav(now)["state"], "stationary")

    def test_collecting_before_enough_data(self):
        m = self.monitor_with_target_north()
        for s in range(2):
            m.feed_g(G(lat=int(round(north(self.LAT0, 1.5 * s) * 1e7)), lon=int(round(self.LON0 * 1e7))), float(s))
        self.assertEqual(m.nav(1.0)["state"], "collecting")

    def test_arrived(self):
        m = self.monitor_with_target_north(dist=2.0)
        m.feed_g(G(lat=int(self.LAT0 * 1e7), lon=int(self.LON0 * 1e7)), 0.0)
        self.assertEqual(m.nav(0.5)["state"], "arrived")

    def test_target_left_of_travel_direction(self):
        m = h.Monitor()
        m.feed_t(T(), 0.0)
        m.set_target(self.LAT0, self.LON0 - 100 / 106000.0, 3.0)      # target to the WEST of the start
        for s in range(11):                                            # walking north: target is on the left
            m.feed_g(G(lat=int(round(north(self.LAT0, 1.5 * s) * 1e7)), lon=int(round(self.LON0 * 1e7))), float(s))
        n = m.nav(10.0)
        self.assertIn(n["state"], ("sideways", "toward"))
        self.assertIn("left", n["message"])

    def test_report_contains_numbers(self):
        m = h.Monitor()
        m.feed_t(T(front=33), 0.0)
        text = m.report(0.0, "now")
        self.assertIn("Ultrasonic FRONT", text)
        self.assertIn("33 cm", text)


if __name__ == "__main__":
    unittest.main()
