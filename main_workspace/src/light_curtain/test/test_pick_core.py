import unittest

from light_curtain_nodes.pick_core import (ERROR, IDLE, OK, PICKING, VERIFY, PickChecker,
                                           ReachTracker, Requirement, make_pick_sets, parse_cells)
from light_curtain_nodes.shelf_core import MapResult, ShelfMapper, Visit


def diag(*cells):
    return frozenset(cells)


class PickTest(unittest.TestCase):
    def setUp(self):
        self.p = PickChecker()
        self.p.set_list(parse_cells('R1C1, R1C3 R2C3'))

    def verdict(self, *options, final=True):
        v = Visit(1, list(options), final)
        self.p.add(v)
        return self.p.judge(v).verdict

    def test_parse(self):
        self.assertEqual(parse_cells('r1c1,R2C3'), [(1, 1), (2, 3)])
        with self.assertRaises(ValueError):
            parse_cells('A1')

    def test_single_hand(self):
        self.assertEqual(self.verdict(diag((2, 3))), OK)
        self.assertEqual(self.verdict(diag((1, 2))), ERROR)

    def test_user_example_is_error_not_success(self):
        # Real: R1C2 (wrong) + R2C3. Ghost diagonal: R1C3 + R2C2. Neither fits the list.
        self.assertEqual(self.verdict(diag((1, 2), (2, 3)), diag((1, 3), (2, 2)), final=False), ERROR)

    def test_ghost_in_list_is_verify_not_ok(self):
        self.p.set_list(parse_cells('R1C3 R2C2'))
        # Real: R1C2 + R2C3 (both wrong). Ghost: R1C3 + R2C2 (exactly the list).
        self.assertEqual(self.verdict(diag((1, 2), (2, 3)), diag((1, 3), (2, 2)), final=False), VERIFY)
        self.assertEqual(self.p.status()[0], VERIFY)
        # Resolved on exit: the real diagonal -> ERROR.
        self.assertEqual(self.verdict(diag((1, 2), (2, 3))), ERROR)
        self.assertEqual(self.p.status()[0], ERROR)

    def test_both_options_in_list_still_require_verification(self):
        self.p.set_list(parse_cells('R1C2 R2C3 R1C3 R2C2'))
        self.assertEqual(self.verdict(diag((1, 2), (2, 3)), diag((1, 3), (2, 2)), final=False), VERIFY)
        state, _, done, _, doubt = self.p.status()
        self.assertEqual(state, VERIFY)
        self.assertEqual(done, [])                     # cells not known yet
        self.assertEqual(len(doubt), 4)

    def test_unresolved_final_stays_verify(self):
        self.p.set_list(parse_cells('R1C3 R2C2'))
        self.assertEqual(self.verdict(diag((1, 2), (2, 3)), diag((1, 3), (2, 2)), final=True), VERIFY)

    def test_status_and_new_list(self):
        self.p.add(Visit(1, [diag((1, 1))]))
        self.p.add(Visit(2, [diag((2, 3))]))
        state, judged, done, wrong, _ = self.p.status()
        self.assertEqual((state, done, wrong), (PICKING, [(1, 1), (2, 3)], []))
        self.p.add(Visit(3, [diag((5, 5))]))
        self.assertEqual(self.p.status()[0], ERROR)
        self.assertEqual(self.p.status()[3], [(5, 5)])
        self.p.set_list([])
        self.assertEqual(self.p.status()[0], IDLE)


class SharedColumnTest(unittest.TestCase):
    """User case: hands in R2C3 and R1C2 must never be reported OK as R2C3 + R1C3."""

    def setUp(self):
        from light_curtain_nodes.shelf_core import ShelfMapper
        self.m = ShelfMapper(x_beams=52, y_beams=40, max_hands=2,
                             initial_delay_s=0.057, min_separation_s=0.15)
        self.p = PickChecker()
        self.p.set_list(parse_cells('R1C1 R1C3 R2C3'))

    def at(self, t, x=None, y=None):
        def beams(n, spans):
            out = [False] * n
            for a, b in spans:
                out[a:b + 1] = [True] * (b - a + 1)
            return out
        if x is not None:
            self.m.update_x(beams(52, x), t)
        if y is not None:
            self.m.update_y(beams(40, y), t)
        r = self.m.resolve(t)
        for v in r.visits:
            self.p.add(v)
        return r

    def test_neighbouring_columns_merge_is_verify(self):
        self.at(0.00, x=[(13, 15)], y=[(18, 20)])          # R2C3, cols 16-23 = C3
        self.at(0.16)
        self.assertEqual(self.p.status()[0], PICKING)
        self.at(1.00, x=[(2, 4), (13, 15)], y=[(12, 20)])  # R1C2 hand blocks 12-17: one group 12-20
        for k in range(1, 30):
            self.at(1.0 + 0.02 * k)
        state, judged, *_ = self.p.status()
        self.assertEqual(state, VERIFY)
        self.assertEqual(set(judged[-1].visit.options), {diag((1, 2)), diag((1, 3))})

    def test_same_column_really_is_ok(self):
        self.at(0.00, x=[(13, 15)], y=[(18, 20)])          # R2C3
        self.at(1.00, x=[(2, 4), (13, 15)], y=[(18, 20)])  # R1C3: same column, same beams
        for k in range(1, 30):
            self.at(1.0 + 0.02 * k)
        self.assertEqual(self.p.status()[0], PICKING)

    def test_very_late_column_is_never_ok(self):
        self.at(0.00, x=[(13, 15)], y=[(18, 20)])          # R2C3
        self.at(1.00, x=[(2, 4), (13, 15)], y=[(18, 20)])  # R1C2 hand, GL-V column not shown yet
        for k in range(1, 30):                              # longer than the wait: shared -> R1C3
            self.at(1.0 + 0.02 * k)
        self.at(1.60, y=[(10, 12), (18, 20)])               # its own column C2 appears 600 ms late
        state, judged, *_ = self.p.status()
        self.assertEqual(state, VERIFY)                     # R1C3 or R1C2: not a success
        self.assertEqual(set(judged[-1].visit.options), {diag((1, 2)), diag((1, 3))})

    def test_late_column_within_window_corrects_to_error(self):
        self.at(0.00, x=[(13, 15)], y=[(18, 20)])          # R2C3
        self.at(1.00, x=[(2, 4), (13, 15)], y=[(18, 20)])
        self.at(1.30, y=[(10, 12), (18, 20)])               # GL-V 300 ms late, still before the wait ends
        for k in range(1, 20):
            self.at(1.3 + 0.02 * k)
        self.assertEqual(self.p.status()[0], ERROR)         # R1C2 is not in the list


class QuantityPickTest(unittest.TestCase):
    def setUp(self):
        self.p = PickChecker()
        self.p.set_plan([Requirement((1, 1), 3, 1), Requirement((5, 4), 5, 5)], set_number=1)

    def visit(self, number, cell, final=True):
        self.p.add(Visit(number, [diag(cell)], final=final))
        return self.p.report()

    def test_random_sets_include_both_picking_patterns(self):
        sets = make_pick_sets(5, 4)
        self.assertEqual(len(sets), 10)
        self.assertEqual(sets, make_pick_sets(5, 4))
        self.assertEqual(len({tuple(s) for s in sets}), 10)
        for plan in sets:
            self.assertTrue(any(r.quantity > 1 and r.per_reach == 1 for r in plan))
            self.assertTrue(any(r.quantity > 1 and r.per_reach == r.quantity for r in plan))
            self.assertIn(sum(r.quantity > 1 for r in plan), (2, 3))
            self.assertTrue(any(r.quantity == 1 for r in plan))
            self.assertEqual(len({r.cell for r in plan}), len(plan))

    def test_quantity_progress_and_extra_reach(self):
        self.assertEqual(self.p.report().state, PICKING)
        r = self.visit(1, (1, 1), final=False)
        self.assertEqual(r.progress[0].picked, 0)
        r = self.visit(1, (1, 1))
        self.assertEqual(r.progress[0].picked, 1)
        self.assertEqual(r.done, [])
        r = self.visit(2, (5, 4))
        self.assertEqual(r.progress[1].picked, 5)
        self.assertEqual(r.done, [(5, 4)])
        self.visit(3, (1, 1))
        r = self.visit(4, (1, 1))
        self.assertEqual(r.state, OK)
        self.assertEqual(r.done, [(1, 1), (5, 4)])
        r = self.visit(5, (5, 4), final=False)
        self.assertEqual(r.state, ERROR)
        self.assertEqual(r.wrong, [(5, 4)])
        self.assertEqual(r.progress[1].picked, 5)

    def test_finish_shortage_retains_remaining_and_can_be_corrected(self):
        self.visit(1, (5, 4))
        self.visit(2, (1, 1))
        self.p.finish()
        r = self.p.report()
        self.assertEqual(r.state, ERROR)
        self.assertEqual(r.progress[0].remaining, 2)
        self.visit(3, (1, 1))
        self.assertEqual(self.visit(4, (1, 1)).state, OK)

    def test_ambiguous_and_wrong_reaches_never_credit_quantities(self):
        self.p.add(Visit(1, [diag((1, 1)), diag((5, 4))]))
        self.assertEqual(self.p.report().state, VERIFY)
        self.visit(2, (2, 3))
        r = self.p.report()
        self.assertEqual(r.state, ERROR)
        self.assertEqual([p.picked for p in r.progress], [0, 0])

    def test_old_error_and_progress_survive_history_display_limit(self):
        self.p.keep = 1
        self.visit(1, (2, 3))
        self.visit(2, (5, 4))
        self.visit(3, (1, 1))
        self.visit(4, (1, 1))
        r = self.visit(5, (1, 1))
        self.assertEqual(r.state, ERROR)
        self.assertEqual(r.done, [(1, 1), (5, 4)])

    def test_error_alert_clears_after_withdrawal_but_history_remains(self):
        now = [10.0]
        checker = PickChecker(clock=lambda: now[0])
        checker.set_plan([Requirement((1, 1), 1, 1)])
        checker.add(Visit(1, [diag((1, 1))]))
        checker.add(Visit(2, [diag((1, 1))], final=False))
        now[0] += 5.0
        self.assertEqual(checker.report().state, ERROR)
        self.assertEqual(checker.report().wrong, [(1, 1)])
        checker.add(Visit(2, [diag((1, 1))], final=True))
        now[0] += .5
        self.assertEqual(checker.report().state, ERROR)
        now[0] += .6
        report = checker.report()
        self.assertEqual(report.state, OK)
        self.assertEqual(report.wrong, [])
        self.assertEqual(report.progress[0].picked, 1)
        self.assertEqual(report.judged[-1].verdict, ERROR)

    def test_shortage_alert_expires_without_crediting_missing_reaches(self):
        now = [0.0]
        checker = PickChecker(clock=lambda: now[0])
        checker.set_plan([Requirement((1, 1), 2, 1)])
        checker.finish()
        self.assertTrue(checker.report().shortage_alert)
        self.assertEqual(checker.report().state, ERROR)
        now[0] += 1.1
        report = checker.report()
        self.assertFalse(report.shortage_alert)
        self.assertEqual(report.state, PICKING)
        self.assertEqual(report.progress[0].remaining, 2)
        self.assertEqual(checker.shortage_finishes, 1)


class ReachTest(unittest.TestCase):
    def setUp(self):
        self.mapper = ShelfMapper(cols=4, min_separation_s=.15)
        self.tracker = ReachTracker()
        self.p = PickChecker()
        self.p.set_plan([Requirement((1, 1), 2, 1), Requirement((5, 4), 5, 5)])

    def at(self, t, x=None, y=None):
        def beams(count, spans):
            return [any(a <= i <= b for a, b in spans) for i in range(count)]
        if x is not None:
            self.mapper.update_x(beams(52, x), t)
        if y is not None:
            self.mapper.update_y(beams(40, y), t)
        result = self.mapper.resolve(t)
        options = [o for c in result.hands for o in self.mapper.options_of(c.x, c.y)]
        visit = self.tracker.observe(result, bool(self.mapper.x.blobs or self.mapper.y.blobs), True, options)
        if visit:
            self.p.add(visit)
        return self.p.report()

    def test_hold_and_delayed_clear_count_once(self):
        self.at(0, x=[(2, 4)])
        self.at(.06, y=[(2, 4)])
        self.at(.25)
        self.at(.6)
        r = self.at(1.0, x=[])
        self.assertEqual(r.progress[0].picked, 0)
        self.assertEqual(r.state, PICKING)
        r = self.at(1.36, y=[])
        self.assertEqual(r.progress[0].picked, 1)
        self.assertEqual(len(self.p.visits), 1)
        self.at(2.0, x=[(2, 4)], y=[(2, 4)])
        self.at(2.2)
        r = self.at(2.5, x=[], y=[])
        self.assertEqual(r.progress[0].picked, 2)
        self.assertEqual(r.done, [(1, 1)])

    def test_multiple_hands_invalidate_current_reach(self):
        self.at(0, x=[(2, 4)], y=[(2, 4)])
        self.at(.2)
        r = self.at(.3, x=[(2, 4), (45, 47)])
        self.assertEqual(r.state, ERROR)
        r = self.at(.7, x=[], y=[])
        self.assertEqual(r.progress[0].picked, 0)
        self.assertEqual(len(self.p.visits), 1)

    def test_health_loss_never_credits_reach(self):
        self.at(0, x=[(2, 4)], y=[(2, 4)])
        self.at(.2)
        visit = self.tracker.observe(MapResult(), blocked=False, valid=False)
        self.p.add(visit)
        r = self.at(.7, x=[], y=[])
        self.assertEqual(r.state, ERROR)
        self.assertEqual(r.progress[0].picked, 0)


if __name__ == '__main__':
    unittest.main()
