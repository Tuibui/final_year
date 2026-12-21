"""Shelf mapping and two-hand crossing resolution, without ROS."""

import unittest

from light_curtain_nodes.shelf_core import AxisTracker, Blob, ShelfMapper, find_blobs

X_BEAMS, Y_BEAMS = 52, 40


def beams(count, *spans):
    out = [False] * count
    for first, last in spans:
        for i in range(first, last + 1):
            out[i] = True
    return out


def cells(result):
    return sorted((c.row, c.col) for c in result.hands)


class BlobTest(unittest.TestCase):
    def test_groups_with_small_gap(self):
        blobs = find_blobs(beams(20, (2, 3), (5, 6), (12, 12)), max_gap=1)
        self.assertEqual([(b.first, b.last) for b in blobs], [(2, 6), (12, 12)])

    def test_min_beams_drops_noise(self):
        self.assertEqual(find_blobs(beams(20, (4, 4)), min_beams=2), [])

    def test_new_nearby_blob_does_not_steal_existing_identity(self):
        tracker = AxisTracker()
        old, = tracker.update([Blob(10, 10)], 0.0)
        new, existing = tracker.update([Blob(7, 7), Blob(10, 10)], 0.1)
        self.assertEqual(existing.blob_id, old.blob_id)
        self.assertEqual(existing.appeared, 0.0)
        self.assertEqual(new.appeared, 0.1)


class MapperTest(unittest.TestCase):
    def setUp(self):
        self.m = ShelfMapper(x_beams=X_BEAMS, y_beams=Y_BEAMS, max_hands=2)

    def step(self, t, x_spans, y_spans, x_t=None, y_t=None):
        self.m.update_x(beams(X_BEAMS, *x_spans), t if x_t is None else x_t)
        self.m.update_y(beams(Y_BEAMS, *y_spans), t if y_t is None else y_t)
        return self.m.resolve(t)

    def test_cell_from_equal_split(self):
        r = self.step(0.0, [(12, 14)], [(17, 19)])   # display rows of 10.4 / cols of 8
        self.assertEqual(r.hands, [])
        r = self.m.resolve(0.07)
        self.assertEqual(cells(r), [(2, 3)])
        self.assertFalse(r.ambiguous)

    def test_two_hands_entering_one_after_another_resolves_crossing(self):
        r = self.step(0.0, [(2, 4)], [(2, 4)])          # hand 1: row 1, col 1
        r = self.m.resolve(0.07)
        self.assertEqual(cells(r), [(1, 1)])
        r = self.step(0.5, [(2, 4), (45, 47)], [(2, 4), (34, 36)])   # hand 2: row 5, col 5
        self.assertEqual(cells(r), [(1, 1), (5, 5)])
        self.assertFalse(r.ambiguous)

    def test_other_diagonal_is_not_confused_with_ghosts(self):
        self.step(0.0, [(2, 4)], [(34, 36)])            # row 1, col 5
        r = self.step(0.4, [(2, 4), (45, 47)], [(2, 4), (34, 36)])   # row 5, col 1
        self.assertEqual(cells(r), [(1, 5), (5, 1)])

    def test_simultaneous_crossing_is_ambiguous_with_four_candidates(self):
        r = self.step(0.0, [(2, 4), (45, 47)], [(2, 4), (34, 36)])
        self.assertTrue(r.ambiguous)
        self.assertEqual(r.hands, [])
        self.assertEqual(sorted((c.row, c.col) for c in r.candidates),
                         [(1, 1), (1, 5), (5, 1), (5, 5)])

    def test_ambiguity_clears_when_one_hand_leaves(self):
        self.step(0.0, [(2, 4), (45, 47)], [(2, 4), (34, 36)])
        r = self.step(0.3, [(45, 47)], [(34, 36)])
        self.assertTrue(r.ambiguous)       # the other hand might be leaving too
        r = self.m.resolve(0.55)
        self.assertEqual(cells(r), [(5, 5)])
        (visit,) = r.visits
        self.assertTrue(visit.final)
        self.assertEqual(visit.options, [frozenset({(1, 1), (5, 5)})])

    def test_close_but_ordered_entries_use_timestamps(self):
        # X sees hand 1 at 0.00 and hand 2 at 0.10; Y sees them at 0.02 and 0.12.
        self.m.update_x(beams(X_BEAMS, (2, 4)), 0.00)
        self.m.update_y(beams(Y_BEAMS), 0.00)
        self.m.resolve(0.01)
        self.m.update_y(beams(Y_BEAMS, (34, 36)), 0.02)   # hand 1 = col 5
        self.m.update_x(beams(X_BEAMS, (2, 4), (45, 47)), 0.10)
        self.m.update_y(beams(Y_BEAMS, (2, 4), (34, 36)), 0.12)
        r = self.m.resolve(0.12)
        self.assertEqual(cells(r), [(1, 5), (5, 1)])

    def crossing_with_y_late(self, late):
        # Hand A: row 1 / col 5 enters first, hand B: row 5 / col 1 enters 0.1 s later.
        self.m.update_x(beams(X_BEAMS, (2, 4), (45, 47)), 10.00)
        self.m.x.blobs[1].appeared = 10.10
        self.m.update_y(beams(Y_BEAMS, (2, 4), (34, 36)), 10.00 + late)
        self.m.y.blobs[0].appeared = 10.10 + late    # col 1 belongs to hand B
        return self.m.resolve(10.10 + late)

    def test_unknown_large_delay_is_ambiguous(self):
        r = self.crossing_with_y_late(0.30)
        self.assertTrue(r.ambiguous)

    def test_measured_delay_corrects_pairing_window(self):
        for k in range(5):       # single hands: Y always reports 300 ms after X
            t = k * 2.0
            self.m.update_x(beams(X_BEAMS, (20, 22)), t)
            self.m.update_y(beams(Y_BEAMS, (20, 22)), t + 0.30)
            self.m.resolve(t + 0.30)
            self.m.update_x(beams(X_BEAMS), t + 1.0)
            self.m.update_y(beams(Y_BEAMS), t + 1.0)
            self.m.resolve(t + 1.0)
        self.assertAlmostEqual(self.m.y_minus_x_delay, 0.30)
        r = self.crossing_with_y_late(0.30)
        self.assertFalse(r.ambiguous)
        self.assertEqual(cells(r), [(1, 5), (5, 1)])

    def test_two_hands_same_column(self):
        self.step(0.0, [(2, 4)], [(17, 19)])
        r = self.step(0.5, [(2, 4), (45, 47)], [(17, 19)])
        self.assertEqual(cells(r), [(1, 3)])   # hand 2 waits: Y may still report a new column
        self.assertEqual([(c.row, c.col) for c in r.candidates], [(5, 0)])
        r = self.m.resolve(0.8)
        self.assertEqual(cells(r), [(1, 3), (5, 3)])

    def test_both_hands_same_row_entering_together(self):
        r = self.step(0.0, [(23, 25)], [(2, 4), (34, 36)])
        self.assertEqual(r.hands, [])
        r = self.m.resolve(0.26)
        self.assertEqual(cells(r), [(3, 1), (3, 5)])

    def test_pairing_is_kept_while_hands_stay(self):
        self.step(0.0, [(2, 4)], [(2, 4)])
        self.step(0.5, [(2, 4), (45, 47)], [(2, 4), (34, 36)])
        r = self.step(2.0, [(3, 5), (44, 46)], [(3, 5), (33, 35)])   # hands move slightly
        self.assertEqual(cells(r), [(1, 1), (5, 5)])

    def test_third_hand_is_not_reported(self):
        self.step(0.0, [(2, 4)], [(2, 4)])
        self.step(0.5, [(2, 4), (45, 47)], [(2, 4), (34, 36)])
        r = self.step(1.0, [(2, 4), (23, 25), (45, 47)], [(2, 4), (17, 19), (34, 36)])
        self.assertEqual(len(r.hands), 2)
        self.assertIn('more than 2', r.detail)


class FourColumnsTest(unittest.TestCase):
    def test_five_rows_four_columns(self):
        m = ShelfMapper(rows=5, cols=4, x_beams=X_BEAMS, y_beams=Y_BEAMS)
        self.assertEqual(m.y_edges, [0.0, 10.0, 20.0, 30.0, 40.0])
        expect = {(0, 2): 1, (7, 9): 1, (10, 12): 2, (21, 23): 3, (30, 32): 4, (37, 39): 4}
        for (a, b), col in expect.items():
            self.assertEqual(m.col_of(find_blobs(beams(Y_BEAMS, (a, b)))[0]), col, (a, b))


class SlowGlvTest(unittest.TestCase):
    """GL-V (Y) reports about 105 ms after GL-R (X), as measured on the bench."""
    LAG = 0.105

    def setUp(self):
        self.m = ShelfMapper(x_beams=X_BEAMS, y_beams=Y_BEAMS, max_hands=2)
        self.x, self.y = [], []

    def x_at(self, t, *spans):
        self.x = list(spans)
        self.m.update_x(beams(X_BEAMS, *self.x), t)
        return self.m.resolve(t)

    def y_at(self, t, *spans):
        self.y = list(spans)
        self.m.update_y(beams(Y_BEAMS, *self.y), t)
        return self.m.resolve(t)

    def tick(self, t):
        return self.m.resolve(t)

    def enter(self, t, x_span, y_span, hold_x=(), hold_y=()):
        self.x_at(t, *hold_x, x_span)
        for k in range(1, 5):             # GL-R keeps polling while GL-V is late
            r = self.x_at(t + 0.02 * k, *hold_x, x_span)
            self.assertFalse(r.ambiguous)
        self.y_at(t + self.LAG, *hold_y, y_span)
        return self.tick(t + self.LAG + 0.07)

    def test_second_hand_in_new_row_and_column(self):
        r = self.enter(0.0, (2, 4), (34, 36))                       # R1C5
        self.assertEqual(cells(r), [(1, 5)])
        r = self.enter(1.0, (45, 47), (2, 4), [(2, 4)], [(34, 36)])  # + R5C1
        self.assertEqual(cells(r), [(1, 5), (5, 1)])
        self.assertAlmostEqual(self.m.y_minus_x_delay, self.LAG)

    def test_slow_column_does_not_pair_with_old_hand(self):
        self.enter(0.0, (2, 4), (34, 36))
        self.x_at(1.0, (2, 4), (45, 47))
        for k in range(1, 15):            # GL-V even 300 ms late
            r = self.tick(1.0 + 0.02 * k)
            self.assertEqual(cells(r), [(1, 5)])
        r = self.y_at(1.30, (2, 4), (34, 36))
        self.assertEqual(cells(r), [(1, 5), (5, 1)])

    def test_late_column_after_sharing_is_moved(self):
        self.enter(0.0, (2, 4), (34, 36))
        self.x_at(1.0, (2, 4), (45, 47))
        r = self.tick(1.6)                # waited long enough: assume same column
        self.assertEqual(cells(r), [(1, 5), (5, 5)])
        r = self.y_at(1.25 + 0.4, (2, 4), (34, 36))   # but its own column arrives
        self.m.y.blobs[0].appeared = 1.0 + self.LAG
        r = self.tick(1.66)
        self.assertEqual(cells(r), [(1, 5), (5, 1)])

    def test_hand_leaving_shows_no_ghost(self):
        self.enter(0.0, (2, 4), (34, 36))
        self.enter(1.0, (45, 47), (2, 4), [(2, 4)], [(34, 36)])
        r = self.x_at(2.0, (45, 47))      # hand R1C5 leaves GL-R first
        self.assertEqual(cells(r), [(5, 1)])
        for k in range(1, 5):
            r = self.tick(2.0 + 0.025 * k)
            self.assertEqual(cells(r), [(5, 1)])
            self.assertEqual(r.candidates, [])
        r = self.y_at(2.0 + self.LAG, (2, 4))
        self.assertEqual(cells(r), [(5, 1)])

    def test_hand_moves_to_next_column(self):
        self.enter(0.0, (23, 25), (2, 4))                          # R3C1
        r = self.y_at(1.0, (18, 20))                               # same hand, now C3
        self.assertEqual(cells(r), [(3, 3)])

    def test_simultaneous_entry_stays_ambiguous(self):
        self.enter(0.0, (20, 22), (20, 22))
        self.x_at(0.5)
        self.y_at(0.5 + self.LAG)
        self.x_at(1.0, (2, 4), (45, 47))
        r = self.y_at(1.0 + self.LAG, (2, 4), (34, 36))
        self.assertTrue(r.ambiguous)
        self.assertEqual(len(r.candidates), 4)


class CrossingExitTest(unittest.TestCase):
    """Two hands entered together; GL-V clears ~360 ms after GL-R when a hand leaves."""

    def setUp(self):
        self.m = ShelfMapper(x_beams=X_BEAMS, y_beams=Y_BEAMS, max_hands=2, min_separation_s=0.15,
                             initial_delay_s=0.057)
        self.visits = {}

    def at(self, t, x=None, y=None):
        if x is not None:
            self.m.update_x(beams(X_BEAMS, *x), t)
        if y is not None:
            self.m.update_y(beams(Y_BEAMS, *y), t)
        r = self.m.resolve(t)
        for v in r.visits:
            self.visits[v.visit_id] = v
        return r

    def enter_crossed(self):
        # R1C2 (rows 2-4, cols 10-12) and R2C3 (rows 13-15, cols 18-20), within 30 ms.
        self.at(0.00, x=[(2, 4), (13, 15)])
        r = self.at(0.03, y=[(10, 12), (18, 20)])
        self.assertTrue(r.ambiguous)
        (v,) = self.visits.values()
        self.assertFalse(v.final)
        self.assertEqual(sorted(sorted(o) for o in v.options),
                         [[(1, 2), (2, 3)], [(1, 3), (2, 2)]])
        return v.visit_id

    def test_left_hand_leaves_first(self):
        vid = self.enter_crossed()
        self.at(1.00, x=[(13, 15)])                       # R1C2 leaves GL-R
        r = self.at(1.10)
        self.assertTrue(r.ambiguous)
        self.at(1.36, y=[(18, 20)])                       # ... and GL-V 360 ms later
        r = self.at(1.60)
        self.assertEqual(cells(r), [(2, 3)])
        v = self.visits[vid]
        self.assertTrue(v.final)
        self.assertEqual(v.options, [frozenset({(1, 2), (2, 3)})])
        self.assertEqual(len(self.visits), 1)             # the remaining hand is not a new visit

    def test_both_leave_together_stays_unresolved(self):
        vid = self.enter_crossed()
        self.at(1.00, x=[(13, 15)])
        self.at(1.05, x=[])                               # second hand out 50 ms later
        self.at(1.36, y=[(18, 20)])
        r = self.at(1.42, y=[])
        v = self.visits[vid]
        self.assertTrue(v.final)
        self.assertEqual(len(v.options), 2)
        self.assertEqual(cells(r), [])

    def test_leaving_in_order_both_out(self):
        vid = self.enter_crossed()
        self.at(1.00, x=[(2, 4)])                         # R2C3 leaves first
        self.at(1.30, x=[])                               # R1C2 300 ms later
        self.at(1.36, y=[(10, 12)])
        self.at(1.66, y=[])
        self.at(1.90)
        self.assertEqual(self.visits[vid].options, [frozenset({(1, 2), (2, 3)})])

    def test_new_hand_after_crossing(self):
        self.enter_crossed()
        self.at(1.0, x=[], y=[])
        self.at(1.3)
        self.at(2.0, x=[(45, 47)])
        r = self.at(2.06, y=[(2, 4)])
        r = self.at(2.22)
        self.assertEqual(cells(r), [(5, 1)])
        self.assertEqual(len(self.visits), 2)

    def test_two_rows_then_columns_arrive_separately(self):
        self.at(0.0, x=[(2, 4), (45, 47)])
        r = self.at(0.05, y=[(2, 4)])
        self.assertEqual(r.hands, [])
        self.assertEqual(self.visits, {})
        r = self.at(0.10, y=[(2, 4), (34, 36)])
        self.assertTrue(r.ambiguous)
        self.assertEqual(r.hands, [])
        self.assertEqual(len(r.candidates), 4)
        self.assertEqual(len(self.visits), 1)
        self.at(0.8, x=[(45, 47)])
        self.at(1.16, y=[(2, 4)])
        r = self.at(1.37)
        self.assertEqual(cells(r), [(5, 1)])
        self.assertEqual(next(iter(self.visits.values())).options,
                         [frozenset({(1, 5), (5, 1)})])

    def test_interleaved_close_entries_do_not_confirm_a_ghost(self):
        self.at(0.0, x=[(2, 4)])
        r = self.at(0.05, y=[(2, 4)])
        self.assertEqual(r.hands, [])
        self.assertEqual(self.visits, {})
        self.at(0.07, x=[(2, 4), (45, 47)])
        r = self.at(0.10, y=[(2, 4), (34, 36)])
        self.assertTrue(r.ambiguous)
        self.assertEqual(r.hands, [])
        self.assertEqual(len(self.visits), 1)
        self.assertEqual(self.m.delays, [])

    def test_two_columns_then_rows_arrive_separately(self):
        self.at(0.0, y=[(2, 4), (34, 36)])
        r = self.at(0.05, x=[(2, 4)])
        self.assertEqual(r.hands, [])
        r = self.at(0.10, x=[(2, 4), (45, 47)])
        self.assertTrue(r.ambiguous)
        self.assertEqual(len(r.candidates), 4)

    def test_late_group_after_initial_sharing_reopens_same_visit(self):
        self.at(0.0, x=[(2, 4), (45, 47)], y=[(2, 4)])
        r = self.at(0.40)
        self.assertEqual(cells(r), [(1, 1), (5, 1)])
        (vid,) = self.visits.keys()
        r = self.at(0.60, y=[(2, 4), (34, 36)])
        self.assertTrue(r.ambiguous)
        self.assertEqual(r.hands, [])
        self.assertEqual(len(r.candidates), 4)
        self.assertEqual(list(self.visits), [vid])

    def test_no_ghost_visits_while_slow_axis_clears_crossing(self):
        vid = self.enter_crossed()
        self.at(1.0, x=[])
        r = self.at(1.36, y=[(10, 12)])
        self.assertEqual(r.hands, [])
        self.assertEqual(list(self.visits), [vid])
        r = self.at(1.42, y=[])
        self.assertFalse(r.ambiguous)
        self.assertTrue(self.visits[vid].final)
        self.assertEqual(list(self.visits), [vid])

    def test_quick_single_visit_is_recorded_once(self):
        self.at(0.0, x=[(2, 4)])
        self.at(0.05, y=[(34, 36)])
        r = self.at(0.10, x=[])
        self.assertEqual(r.hands, [])
        self.at(0.46, y=[])
        self.assertEqual(len(self.visits), 1)
        self.assertEqual(next(iter(self.visits.values())).options,
                         [frozenset({(1, 5)})])


class SingleHandRuleTest(unittest.TestCase):
    def setUp(self):
        from light_curtain_nodes.pick_core import PickChecker
        self.m = ShelfMapper(cols=4, min_separation_s=0.15, initial_delay_s=0.057)
        self.picks = PickChecker()
        self.picks.set_list([(1, 1), (5, 4)])

    def at(self, t, x=None, y=None):
        if x is not None:
            self.m.update_x(beams(X_BEAMS, *x), t)
        if y is not None:
            self.m.update_y(beams(Y_BEAMS, *y), t)
        result = self.m.resolve(t)
        for visit in result.visits:
            self.picks.add(visit)
        return result

    def test_multiple_groups_on_one_axis_immediately_error(self):
        result = self.at(0.0, x=[(2, 4), (45, 47)], y=[])
        self.assertTrue(result.multiple_hands)
        self.assertEqual(result.hands, [])
        self.assertEqual(result.candidates, [])
        self.assertEqual(self.picks.status()[0], 'ERROR')
        result = self.at(0.06, y=[(2, 4), (34, 36)])
        self.assertTrue(result.multiple_hands)
        self.assertEqual(result.visits, [])

    def test_two_hands_same_row_are_error(self):
        result = self.at(0, x=[(2, 4)], y=[(2, 4), (34, 36)])
        self.assertTrue(result.multiple_hands)
        self.assertEqual(self.picks.status()[0], 'ERROR')

    def test_second_hand_invalidates_confirmed_pick(self):
        self.at(0, x=[(2, 4)], y=[(2, 4)])
        self.at(0.16)
        self.assertEqual(self.picks.status()[2], [(1, 1)])
        result = self.at(0.5, x=[(2, 4), (45, 47)])
        self.assertTrue(result.multiple_hands)
        self.assertEqual(self.picks.status()[0], 'ERROR')
        self.assertEqual(self.picks.status()[2], [])
        self.assertEqual(len(self.picks.visits), 1)

    def test_error_clears_only_after_both_axes_clear(self):
        self.at(0, x=[(2, 4), (45, 47)], y=[(2, 4), (34, 36)])
        self.assertTrue(self.at(0.3, x=[(45, 47)], y=[(34, 36)]).multiple_hands)
        self.assertTrue(self.at(0.6, x=[]).multiple_hands)
        self.assertFalse(self.at(0.9, y=[]).multiple_hands)
        self.at(1.2, x=[(45, 47)], y=[(34, 36)])
        result = self.at(1.36)
        self.assertEqual(cells(result), [(5, 4)])
        self.assertFalse(result.multiple_hands)

    def test_reset_during_error_requires_clear_frames(self):
        self.at(0, x=[(2, 4), (45, 47)], y=[(2, 4), (34, 36)])
        self.m.reset()
        result = self.at(1, x=[(45, 47)], y=[(34, 36)])
        self.assertTrue(result.multiple_hands)


if __name__ == '__main__':
    unittest.main()
