"""Blocked in an alley: ask the operator, go around with A*, skip the alley, or wait.
cd Simulation/vineyard_nav && PYTHONPATH=../vineyard_sim python3 -m unittest discover test"""
import unittest

try:
    import vineyard_sim  # noqa: F401
    from vineyard_nav.evaluate import alley_frame, make_sim, run_mission
except ImportError:
    vineyard_sim = None


@unittest.skipIf(vineyard_sim is None, 'vineyard_sim not on the path (PYTHONPATH=../vineyard_sim)')
class DetourTest(unittest.TestCase):
    """3 rows x 15 m = 2 alleys; an obstacle 7 m into alley 1."""

    def sim(self, seed, side, r, **kw):
        sim = make_sim(seed, rows=3, length=15.0, **kw)
        (ax, ay), (ux, uy), _ = alley_frame(sim.world, 0)
        self.box = (ax + 7.0 * ux - side * uy, ay + 7.0 * uy + side * ux)
        sim.world.add(*self.box, r, 'obstacle')
        return sim

    def operator(self, answers, log):
        """Answers the questions in turn, like a person clicking in the viewer."""
        def tick(sim, runner):
            m = runner.mission
            if m and m.question and answers:
                q = m.question
                log.append((q['kind'], q['path'] is not None))
                ok, _ = runner.answer(answers.pop(0))
                self.assertTrue(ok)
        return tick

    def events(self, r, text):
        return [e for e in r['events'] if text in e[1]]

    def test_edge_obstacle_operator_says_go_around(self):
        log = []
        r = run_mission(self.sim(1, 0.35, 0.15), on_tick=self.operator(['detour'], log))
        self.assertEqual(log, [('detour', True)])                    # A* found a way, it asked
        self.assertEqual(r['state'], 'done')
        self.assertEqual(r['alleys_done'], 2)
        self.assertIn('detour', r['modes'])
        self.assertEqual(r['collisions'], 0, r['last_collision'])

    def test_edge_obstacle_on_the_other_side_without_rtk(self):
        log = []
        r = run_mission(self.sim(2, -0.4, 0.2, gps='single'), on_tick=self.operator(['detour'], log))
        self.assertEqual(r['state'], 'done')
        self.assertEqual(r['collisions'], 0, r['last_collision'])

    def test_middle_obstacle_skip_and_come_back(self):
        log = []
        sim = self.sim(3, 0.0, 0.3)
        answers = ['skip']
        ask = self.operator(answers, log)

        def tick(sim, runner):
            ask(sim, runner)
            m = runner.mission
            if m and m.phase == 'turn':                              # cleared while it's elsewhere
                sim.world.remove_obstacle_near(*self.box)
        r = run_mission(sim, on_tick=tick)
        import os
        if os.environ.get('VINEYARD_LIDAR') == 'mid70':
            # the Mid-70's sparse scan misses the person's edges, so A* may offer a (very tight)
            # way round; the operator still says skip, and the outcome below must be the same
            self.assertEqual(len(log), 1)
        else:
            self.assertEqual(log, [('skip', False)])                 # no way around: only skip/wait
        self.assertEqual(r['state'], 'done')
        self.assertEqual(r['alleys_done'], 2)                        # the skipped alley, done at the end
        self.assertIn('exit', r['modes'])
        self.assertEqual(r['collisions'], 0, r['last_collision'])

    def test_still_blocked_at_the_end_is_left_out(self):
        log = []
        r = run_mission(self.sim(4, 0.0, 0.3), on_tick=self.operator(['skip', 'skip'], log))
        self.assertEqual(r['state'], 'done')
        self.assertEqual(r['alleys_done'], 1)
        self.assertEqual(r['runner'].mission.skipped, [1])          # the obstacle is in alley 1
        self.assertEqual(r['collisions'], 0, r['last_collision'])

    def test_wait_then_it_goes_away(self):
        log, state = [], {}
        ask = self.operator(['wait'], log)

        def tick(sim, runner):
            ask(sim, runner)
            if log and 'removed' not in state and sim.t > 60:
                sim.world.remove_obstacle_near(*self.box)
                state['removed'] = True
        r = run_mission(self.sim(5, 0.0, 0.3), on_tick=tick)
        self.assertEqual(r['state'], 'done')
        self.assertEqual(r['alleys_done'], 2)
        self.assertEqual(r['collisions'], 0)

    def test_nobody_answers_it_keeps_waiting(self):
        r = run_mission(self.sim(6, 0.0, 0.3), max_time=150)     # far past the 60 s give-up
        self.assertEqual(r['state'], 'running')
        self.assertIsNotNone(r['runner'].mission.question)
        self.assertEqual(r['collisions'], 0)

    def test_detour_off_is_the_old_behaviour(self):
        r = run_mission(self.sim(7, 0.35, 0.15), detour='off', max_time=300)
        self.assertEqual(r['state'], 'failed')                      # blocked > 60 s
        self.assertIn('blocked', r['reason'])
        self.assertEqual(self.events(r, 'Blocked'), [])

    def test_auto_goes_around_by_itself(self):
        r = run_mission(self.sim(8, -0.35, 0.15), detour='auto')
        self.assertEqual(r['state'], 'done')
        self.assertTrue(self.events(r, 'going around'))
        self.assertEqual(r['collisions'], 0)


if __name__ == '__main__':
    unittest.main()
