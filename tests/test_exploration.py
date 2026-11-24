"""Synthetic unit tests: these are NOT Gazebo/robot experimental results."""
import math
from pathlib import Path
import sys
from types import SimpleNamespace, MethodType
import unittest
from unittest.mock import Mock
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'scripts'))
from frontier_geometry import candidates, point_is_clear, map_counts, path_is_clear, recovery_candidates
from frontier_explorer import Explorer
from save_exploration_map import audit


class GeometryTests(unittest.TestCase):
    def office(self):
        a = np.full((60,100),-1)
        a[10:50,5:70] = 0
        return a

    def test_targets_free_clear_and_shifted_origin(self):
        a = self.office()
        targets,reason = candidates(a,.05,(-2,-1,0),(-1,0))
        self.assertTrue(targets,reason)
        for t in targets:
            self.assertTrue(point_is_clear(a,.05,(-2,-1,0),(t['x'],t['y'])))
            self.assertGreaterEqual(t['clearance_lower_bound_m'],.19+.12)
            x,y = math.floor((t['x']+2)/.05),math.floor((t['y']+1)/.05)
            self.assertEqual(a[y,x],0)

    def test_long_frontier_retains_alternative_viewpoints(self):
        targets,_ = candidates(self.office(),.05,(-2,-1,0),(-1,0))
        self.assertGreater(len(targets),1)
        self.assertTrue(any(math.hypot(t['x']-targets[0]['x'],t['y']-targets[0]['y']) >= .35
                            for t in targets[1:]))

    def test_unknown_and_obstacle_starts_rejected(self):
        for value in [-1,100]:
            a = np.full((40,40),value)
            targets,reason = candidates(a,.05,(0,0,0),(.8,.8))
            self.assertFalse(targets)
            self.assertEqual(reason,'robot_not_in_cleared_free_cell')

    def test_disconnected_region_not_selected(self):
        a = np.full((60,100),100)
        a[5:55,5:40] = 0
        a[5:55,60:95] = 0
        a[5:55,94:] = -1  # Only the disconnected room has unknown neighbors.
        targets,_ = candidates(a,.05,(0,0,0),(1,1))
        self.assertFalse(targets)

    def test_narrow_gap_blocks_far_frontier(self):
        a = np.full((60,120),100)
        a[5:55,5:45] = 0
        a[28:32,45:65] = 0  # .20 m passage < padded diameter .28 m.
        a[5:55,65:105] = 0
        a[5:55,104:] = -1
        targets,_ = candidates(a,.05,(0,0,0),(1,1))
        self.assertFalse(targets)

    def test_rotated_origin_fails_explicitly(self):
        with self.assertRaises(ValueError):
            candidates(self.office(),.05,(0,0,.1),(1,1))

    def test_actual_point_boundary_and_occupied_square(self):
        a = np.zeros((40,40),int)
        a[20,20] = 100
        self.assertFalse(point_is_clear(a,.05,(0,0,0),(.1,1)))
        self.assertFalse(point_is_clear(a,.05,(0,0,0),(1.1,1.1)))
        self.assertTrue(point_is_clear(a,.05,(0,0,0),(.5,.5)))

    def test_counts_and_area(self):
        self.assertEqual(map_counts([-1,0,100,50],.05),
                         dict(free=1,occupied=1,unknown=1,intermediate=1,observed_area_m2=3*.05**2))

    def furnished_room(self):
        # Free room with an observed furniture outline whose interior is unknown
        # (0.25 m^2 pocket), plus a real unexplored region beyond the east edge.
        a = np.full((60,100),100)
        a[5:55,5:95] = 0
        a[20:32,20:32] = 100
        a[21:31,21:31] = -1
        a[21:29,20] = 0            # 0.40 m outline gap exposes the pocket to free cells.
        return a

    def test_enclosed_pocket_frontier_ignored(self):
        a = self.furnished_room()
        targets,reason = candidates(a,.05,(0,0,0),(3.5,1.5))
        self.assertFalse(targets, reason)
        targets,_ = candidates(a,.05,(0,0,0),(3.5,1.5),min_enclosed_unknown=0)
        self.assertTrue(targets)   # Filter disabled: the old behavior returns.

    def test_edge_touching_unknown_still_explored(self):
        a = self.furnished_room()
        a[25:35,94:] = 0
        a[25:35,99] = -1           # Unknown at the grid edge stays a frontier.
        targets,_ = candidates(a,.05,(0,0,0),(3.5,1.5))
        self.assertTrue(targets)
        self.assertTrue(all(t['x'] > 3.5 for t in targets))

    def test_large_enclosed_unknown_still_explored(self):
        a = self.furnished_room()
        a[10:30,62:80] = -1        # 0.90 m^2 enclosed unknown region.
        self.assertTrue(candidates(a,.05,(0,0,0),(0.6,2.0),min_enclosed_unknown=.5)[0])
        self.assertFalse(candidates(a,.05,(0,0,0),(0.6,2.0),min_enclosed_unknown=1.0)[0])

    def test_saved_navigation_map_preserves_unknown(self):
        result = audit(ROOT/'maps/office_navigation.yaml')
        self.assertEqual((result['free'],result['occupied'],result['unknown']),(3572,230,6518))
        with self.assertRaises(RuntimeError):
            audit(ROOT/'maps/office_first_map.yaml')


class ActionSafetyTests(unittest.TestCase):
    def harness(self):
        n = SimpleNamespace(state='STOPPED', nav_goal_handle=None,cancel_requested=False)
        n.event = Mock()
        n.stop = Mock()
        n.reject = Mock()
        n.cancel_response = Mock()
        n.cancel_active = MethodType(Explorer.cancel_active,n)
        return n

    def test_stop_during_pending_acceptance_cancels_late_goal(self):
        n = self.harness()
        handle = Mock(accepted=True)
        future = Mock()
        future.result.return_value = handle
        callback = Mock()
        Explorer.accepted(n,future,'nav',callback)
        handle.cancel_goal_async.assert_called_once()
        handle.get_result_async.return_value.add_done_callback.assert_called_once_with(callback)
        self.assertEqual(n.state,'STOPPED')

    def test_cancellation_not_repeated(self):
        n = self.harness()
        n.nav_goal_handle = Mock()
        n.cancel_active()
        n.cancel_active()
        n.nav_goal_handle.cancel_goal_async.assert_called_once()

    def test_rejected_goal_never_gets_result_or_motion(self):
        n = self.harness()
        n.state = 'PLAN_SENDING'
        handle = Mock(accepted=False)
        future = Mock()
        future.result.return_value = handle
        Explorer.accepted(n,future,'plan',Mock())
        n.reject.assert_called_once_with('plan_rejected',planning=True)
        handle.get_result_async.assert_not_called()


class RecoveryTests(unittest.TestCase):
    def test_exact_connector_recovers_raster_margin(self):
        a=np.zeros((60,60),int)
        a[:,0]=100
        robot=(.251,1.5,0.)
        targets,reason=candidates(a,.05,(0,0,0),robot)
        self.assertEqual(reason,'robot_not_in_cleared_free_cell')
        self.assertTrue(targets)
        self.assertTrue(all(t['recovery'] for t in targets))
        for t in targets:
            self.assertTrue(path_is_clear(a,.05,(0,0,0),[robot,(t['x'],t['y'])]))

    def test_no_recovery_inside_clearance(self):
        a=np.zeros((60,60),int); a[:,0]=100
        self.assertFalse(recovery_candidates(a,.05,(0,0,0),(.20,1.5,0.)))

    def test_segment_crossing_wall_rejected(self):
        a=np.zeros((60,60),int); a[:,30]=100
        self.assertFalse(path_is_clear(a,.05,(0,0,0),[(1,1),(2,1)]))

    def test_failures_retry_then_exclude(self):
        n=SimpleNamespace(target={'x':1.,'y':2.},failures=[],blacklist=[],now=lambda:10.)
        for _ in range(3):
            Explorer.exclude_failed_target(n)
        self.assertEqual([v[2] for v in n.blacklist],[40.,40.,float('inf')])

    def test_exit_waits_for_pending_acceptance_and_terminal(self):
        import time
        n=SimpleNamespace(state='STOPPED',pending_acceptance=True,nav_goal_handle=None,
                          stop_wall=time.monotonic(),event=Mock())
        self.assertFalse(Explorer.exit_ready(n))
        n.pending_acceptance=False
        self.assertTrue(Explorer.exit_ready(n))
        n.nav_goal_handle=Mock()
        self.assertFalse(Explorer.exit_ready(n))
        n.stop_wall-=11
        self.assertTrue(Explorer.exit_ready(n))
        self.assertTrue(n.shutdown_unconfirmed)

    def test_coverage_bounds(self):
        from evaluate_coverage import evaluate
        r=evaluate(ROOT/'worlds/office.world',ROOT/'maps/office_autonomous_20261103_02/office_explored.yaml')
        self.assertGreater(r['reachable_area_m2'],0)
        self.assertLessEqual(r['reachable_observed_fraction'],1)
        self.assertAlmostEqual(sum(r['reachable_class_area_m2'].values()),r['reachable_area_m2'])


class RecorderTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        import importlib.util
        spec=importlib.util.spec_from_file_location('record_trial',ROOT/'docs/test_results/nav003/record_trial.py')
        cls.module=importlib.util.module_from_spec(spec)
        spec.loader.exec_module(cls.module)

    def test_pose_queries_past_common_time(self):
        from rclpy.time import Time
        n=SimpleNamespace(buffer=Mock(),now=lambda:10.,get_clock=Mock())
        n.get_clock.return_value.now.return_value=Time(seconds=10.)
        n.buffer.lookup_transform.return_value=SimpleNamespace(
            header=SimpleNamespace(stamp=SimpleNamespace(sec=9,nanosec=900000000)),
            transform=SimpleNamespace(translation=SimpleNamespace(x=1.,y=2.),
                rotation=SimpleNamespace(x=0.,y=0.,z=0.,w=1.)))
        pose=self.module.Recorder.pose(n)
        self.assertEqual(n.buffer.lookup_transform.call_args.args[2].nanoseconds,9900000000)
        self.assertEqual(pose['stamp_sim_s'],9.9)

    def test_pose_retry_is_bounded(self):
        from unittest.mock import patch
        n=SimpleNamespace(pose=Mock(side_effect=RuntimeError('missing TF')))
        with patch.object(self.module.rclpy,'spin_once'),patch.object(self.module.rclpy,'ok',return_value=True):
            with self.assertRaises(RuntimeError):
                self.module.Recorder.wait_pose(n,wall_limit=0)


class TimeoutTests(unittest.TestCase):
    def test_action_timeout_cancels_before_new_selection(self):
        n=SimpleNamespace(now=lambda:30.,state='NAV',last_sim=29.,start_sim=1.,
            args=SimpleNamespace(max_sim_seconds=900),deadline=20.,event=Mock(),
            cancel_active=Mock(),stop=Mock())
        Explorer.step(n)
        self.assertEqual(n.state,'CANCELING')
        n.cancel_active.assert_called_once()
        n.stop.assert_not_called()
        self.assertIsNone(n.deadline)

    def test_late_acceptance_during_timeout_is_canceled(self):
        n=SimpleNamespace(state='CANCELING',cancel_requested=False,nav_goal_handle=None,
            event=Mock(),stop=Mock(),reject=Mock(),cancel_response=Mock())
        n.cancel_active=MethodType(Explorer.cancel_active,n)
        handle=Mock(accepted=True); future=Mock(); future.result.return_value=handle
        Explorer.accepted(n,future,'nav',Mock())
        handle.cancel_goal_async.assert_called_once()
        self.assertEqual(n.state,'CANCELING')


class LaunchPoseTests(unittest.TestCase):
    def test_whole_number_pose_stays_double(self):
        import importlib.util
        from launch import LaunchContext
        spec=importlib.util.spec_from_file_location('navigation_launch',ROOT/'launch/navigation.launch.py')
        module=importlib.util.module_from_spec(spec); spec.loader.exec_module(module)
        ctx=LaunchContext(); ctx.launch_configurations['initial_x']='0'
        self.assertEqual(module.FloatLaunchValue('initial_x').perform(ctx),'0.0')
        ctx.launch_configurations['initial_x']='nan'
        with self.assertRaises(ValueError):
            module.FloatLaunchValue('initial_x').perform(ctx)


class FinalSampleTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        RecorderTests.setUpClass()
        cls.module = RecorderTests.module

    def test_final_sample_not_before_action_result(self):
        from unittest.mock import patch
        n=SimpleNamespace(pose=Mock(side_effect=[{'stamp_sim_s':9.9},{'stamp_sim_s':10.1}]))
        with patch.object(self.module.rclpy,'spin_once'),patch.object(self.module.rclpy,'ok',return_value=True):
            result=self.module.Recorder.wait_pose(n,not_before=10.)
        self.assertEqual(result['stamp_sim_s'],10.1)


if __name__ == '__main__':
    unittest.main()
