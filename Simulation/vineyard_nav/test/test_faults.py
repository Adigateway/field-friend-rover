"""Broken sensors (the simulator's fault modes): the rover must never drive on blind, and must
carry on once the sensor works again.
cd Simulation/vineyard_nav && PYTHONPATH=../vineyard_sim python3 -m unittest discover test"""
import unittest

try:
    import vineyard_sim  # noqa: F401
    from vineyard_nav.evaluate import continue_mission, make_sim, run_mission
except ImportError:
    vineyard_sim = None


@unittest.skipIf(vineyard_sim is None, 'vineyard_sim not on the path (PYTHONPATH=../vineyard_sim)')
class FaultTest(unittest.TestCase):
    """3 rows x 15 m = 2 alleys. The fault starts 15 s in (halfway down alley 1)."""

    def run_with_fault(self, sensor, mode, until=None, resume=True):
        sim = make_sim(11, rows=3, length=15.0)
        step, seen = sim.step, {'problems': set(), 'warnings': set()}

        def faulty_step(dt):
            step(dt)
            if sim.t > 15.0 and 'on' not in seen:
                sim.set_fault(sensor, mode)
                seen['on'] = sim.t
            if 'on' in seen and sim.t > seen['on'] + 1.0 and 'moved_from' not in seen:
                seen['moved_from'] = sim.distance             # after 1 s to brake
            if until and sim.t > until and 'off' not in seen:
                sim.set_fault(sensor, 'ok')
                seen['off'] = sim.t
                seen['moved_while_broken'] = sim.distance - seen['moved_from']
        sim.step = faulty_step

        def tick(sim, runner):
            if runner.sensor_problem:
                seen['problems'].add(runner.sensor_problem)
            seen['warnings'].update(runner.warnings(sim.t))
            if resume and runner.state == 'paused' and sim.faults[sensor] == 'ok':
                runner.resume()                                   # the operator clicks Resume
        r = run_mission(sim, on_tick=tick, max_time=400)
        if r['state'] == 'failed' and until:
            while sim.faults[sensor] != 'ok':
                sim.step(0.02)
            r = continue_mission(sim, r['runner'], on_tick=tick, max_time=400)  # ... or Retry
        return r, seen

    def finished(self, r):
        self.assertEqual(r['state'], 'done', r['reason'])
        self.assertEqual(r['alleys_done'], 2)
        self.assertEqual(r['collisions'], 0, r['last_collision'])

    def test_no_gps_drives_on(self):
        r, seen = self.run_with_fault('gps', 'off')
        self.finished(r)
        self.assertTrue(any('no GPS' in w for w in seen['warnings']))

    def test_gps_jumping_3m_is_ignored(self):
        r, seen = self.run_with_fault('gps', 'jump')
        self.finished(r)
        self.assertLess(r['worst_alley_error'], 0.15)
        self.assertTrue(any('ignoring it' in w for w in seen['warnings']))

    def test_lidar_off_stops_then_continues(self):
        r, seen = self.run_with_fault('lidar', 'off', until=40.0)
        self.finished(r)
        self.assertLess(seen['moved_while_broken'], 0.05)         # stood still for 24 s

    def test_lidar_off_for_good_never_moves_again(self):
        r, _ = self.run_with_fault('lidar', 'off', resume=False)
        self.assertEqual(r['alleys_done'], 0)
        self.assertEqual(r['collisions'], 0)
        self.assertLess(r['distance'], 9.0)        # ~3 m approach + 15 s at 0.3 m/s, then nothing

    def test_lidar_covered_fails_safely_and_retries(self):
        r, _ = self.run_with_fault('lidar', 'blind', until=40.0)
        self.finished(r)

    def test_lidar_half_covered_pauses(self):
        r, seen = self.run_with_fault('lidar', 'half', until=40.0)
        self.finished(r)
        self.assertTrue(any('nothing on the left' in p for p in seen['problems']))

    def test_odometry_off_stops_then_continues(self):
        r, seen = self.run_with_fault('odom', 'off', until=40.0)
        self.finished(r)
        self.assertIn('no odometry', seen['problems'])
        self.assertLess(seen['moved_while_broken'], 0.05)

    def test_odometry_frozen_pauses(self):
        r, seen = self.run_with_fault('odom', 'frozen', until=40.0)
        self.finished(r)
        self.assertTrue(any('odometry not moving' in p for p in seen['problems']))

    def test_slow_motors_still_finish(self):
        r, _ = self.run_with_fault('motors', 'slow')
        self.finished(r)


if __name__ == '__main__':
    unittest.main()
