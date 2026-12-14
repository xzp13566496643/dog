"""测试完整 ASA 查询，从小型 Mesh 建图到搜索、运动复核和地形标注。"""

import json
import math
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch
import numpy as np

from build import build_map
from planner import Planner, NoPath, PlanningCancelled
from geometry import MotionChecker
from paper_pipeline import Config


def plane(x0, y0, x1, y1, z=0.):
    """创建指定平面范围和高度的四边形 Mesh。"""
    return (np.array([[x0,y0,z],[x1,y0,z],[x1,y1,z],[x0,y1,z]], dtype=float),
            np.array([[0,1,2],[0,2,3]], dtype=np.int64))


def make(directory, blocks):
    """将测试 Mesh 写入临时目录并构建对应的导航地图。"""
    arrays = {'keys': np.asarray(list(blocks), dtype=np.int32)}
    for i, (v, t) in enumerate(blocks.values()):
        arrays['v'+str(i)], arrays['t'+str(i)] = v, t
    np.savez_compressed(directory/'mesh.npz', **arrays)
    config = Config(tile_cells=8, max_step=.20, max_slope_deg=40.,
                    surface_normal_filter=True, stair_riser_filter=True)
    build_map(directory/'mesh.npz', config, directory)
    return Planner(directory)


class GlobalPlannerTests(unittest.TestCase):
    def test_corner_prefers_room_away_from_inner_boundary(self):
        # L-shaped floor: shortest paths hug the inside elbow at (1, 1).
        """验证转角路径会适当远离内侧边界。"""
        blocks={(0,0,0):plane(-3,-1,1,1), (1,0,0):plane(-1,1,1,4)}
        with tempfile.TemporaryDirectory() as path:
            centered=make(Path(path),blocks)
            shortest=Planner(Path(path),clearance_weight=0.)
            old=shortest.query([-2.,0.,.01,0.],[0.,3.,.01],timeout=30.)
            new=centered.query([-2.,0.,.01,0.],[0.,3.,.01],timeout=30.)
            before=centered.clearance.describe(old['poses'])
            self.assertGreater(new['clearance_preference']['p10_m'],before['p10_m']+.08)
            self.assertLess(new['length_m'],old['length_m']+1.)
            self.assertEqual(new['motion_segments_verified'],len(new['poses'])-1)

    def test_start_entry_accounts_for_height_not_just_xy(self):
        """验证起点入口匹配同时考虑平面距离和楼层高度。"""
        from types import SimpleNamespace
        planner=Planner.__new__(Planner)
        planner.positions=[np.array([.027,0,.13]),np.array([.045,0,0.])]
        planner.base_positions=2;planner.angles=[{0:0.},{0:.1}];planner.owners=[(0,),(1,2)]
        planner.checker=SimpleNamespace(motions=lambda pairs:[True]*len(pairs))
        with patch.object(planner,'project',side_effect=NoPath('no exact support')),patch.object(planner,'check_cancelled'):
            entry,region,metadata=planner.resolve_start([0.,0.,0.,.04],snap=True)
        np.testing.assert_allclose(entry,[.045,0.,0.,.1])
        self.assertEqual(region,1)
        self.assertEqual(metadata['regions'],[1,2])
        self.assertAlmostEqual(metadata['distance_m'],.045)

    def test_off_map_start_uses_checked_entry_without_certifying_connection(self):
        """验证地图外起点只连到经检查的入口，不把未知连接误标为已验证。"""
        with tempfile.TemporaryDirectory() as path:
            planner=make(Path(path),{(0,0,0):plane(-3,-2,3,2)})
            actual=[-3.05,0,.01,0.]
            with self.assertRaises(NoPath):planner.query(actual,[1.,0,.01])
            result=planner.query(actual,[1.,0,.01],snap_start=True)
            entry=result['start_connection']
            self.assertTrue(entry['local_connection_required'])
            self.assertEqual(entry['actual'],actual)
            self.assertLessEqual(entry['distance_m'],.75)
            np.testing.assert_allclose(result['poses'][0],entry['entry'])
            self.assertTrue(planner.checker.motion(entry['entry'],entry['entry']))
            self.assertGreater(entry['entry'][0],actual[0])
            self.assertEqual(len(planner.positions),planner.base_positions)
            for outside in ([-4.,0,.01,0.],[0.,0,1.5,0.],[0.,0,.24,0.]):
                with self.assertRaises(NoPath):planner.query(outside,[1.,0,.01],snap_start=True)

    def test_free_floor_asa_exact_endpoints_and_goal_yaw(self):
        """验证平地查询保留准确起终点和指定终点朝向。"""
        with tempfile.TemporaryDirectory() as path:
            planner = make(Path(path), {(0,0,0):plane(-3,-2,3,2)})
            result = planner.query([-1.5,0,.01,0.], [1.5,0,.01], goal_yaw=math.pi/2)
            self.assertTrue(result['success'])
            self.assertAlmostEqual(result['poses'][-1][3], math.pi/2)
            self.assertLess(result['length_m'], 3.2)
            self.assertEqual(result['motion_segments_verified'],len(result['poses'])-1)
            self.assertIsInstance(result['yaw_refinement'],dict)
            # Query vertices and their validation cache may not leak to a later query.
            self.assertEqual(len(planner.positions), planner.base_positions)
            calls=[]
            def cancelled():
                """提供可由测试控制的取消条件，触发规划中止。"""
                calls.append(True)
                return len(calls)>1
            with self.assertRaises(PlanningCancelled):
                planner.query([-1.5,0,.01,0.], [1.5,0,.01], cancelled=cancelled)
            self.assertEqual(len(planner.positions),planner.base_positions)
            self.assertTrue(all(k[0]<planner.base_positions for k in planner.search.pose_cache))
            self.assertTrue(planner.query([-1.5,0,.01,0.], [1.5,0,.01])['success'])
            cached=Planner(Path(path));cached.prepare()
            self.assertGreater(sum(cached.search.saved_counts),0)
            again=cached.query([-1.5,0,.01,0.], [1.5,0,.01], goal_yaw=math.pi/2)
            self.assertAlmostEqual(again['initial']['cost'],result['initial']['cost'])
            # A cache from a different map/checker fingerprint must be ignored.
            np.savez(cached.search.cache_path,key='different-map',nodes=np.array([[0,0,0]]),edges=np.empty((0,5)))
            fresh=Planner(Path(path));fresh.prepare()
            self.assertFalse(fresh.search.pose_cache)
            self.assertFalse(fresh.edge_cache)

    def test_overlapping_floors_do_not_connect_without_stairs(self):
        """验证没有楼梯的重叠楼层不会被搜索连在一起。"""
        with tempfile.TemporaryDirectory() as path:
            planner = make(Path(path), {(0,0,0):plane(-2,-2,2,2), (0,0,5):plane(-2,-2,2,2,3.)})
            with self.assertRaises(NoPath):
                planner.query([0,0,.01,0.],[0,0,3.01],timeout=15.)
            with self.assertRaises(NoPath):
                planner.project([0,0,1.5])

    def test_body_width_corridor_keeps_actual_heading_without_full_bin_proof(self):
        """验证刚够机身宽的走廊在缺少整槽证明时仍能保留实际可行朝向。"""
        from test_physical_clearance import corridor
        with tempfile.TemporaryDirectory() as path:
            planner=make(Path(path),corridor())
            self.assertFalse(any(p['proven_yaw_mask'] for p in planner.polygons))
            route=planner.query([-1.,.05,.01,0.],[1.,.05,.01],goal_yaw=0.)
            self.assertTrue(route['success'])
            self.assertGreater(route['metric_certified_segments'],0)
            self.assertEqual(route['voxel_certified_segments'],0)
            for p in route['poses']:
                self.assertAlmostEqual(p[1],.05,places=7)
                self.assertAlmostEqual(math.sin(p[3]),0.,places=7)
            with self.assertRaises(NoPath):
                with patch.object(planner, 'astar', side_effect=AssertionError('invalid start reached search')):
                    planner.query([-1.,.05,.01,math.pi/2],[1.,.05,.01])
            self.assertEqual(len(planner.positions),planner.base_positions)
            snapped=planner.query([-1.,.05,.01,math.pi/2],[1.,.05,.01],snap_start=True)
            self.assertTrue(snapped['start_connection']['local_connection_required'])
            self.assertAlmostEqual(math.sin(snapped['poses'][0][3]),0.,places=7)
            self.assertTrue(planner.query([-1.,.05,.01,0.],[1.,.05,.01])['success'])

    def test_changed_mesh_invalidates_saved_graph(self):
        """验证替换源 Mesh 后，旧导航图的完整性检查会失败。"""
        with tempfile.TemporaryDirectory() as path:
            directory=Path(path)
            make(directory,{(0,0,0):plane(-2,-2,2,2)})
            with (directory/'mesh.npz').open('ab') as f:f.write(b'changed')
            with self.assertRaisesRegex(ValueError,'Mesh'):
                Planner(directory)

    def test_free_goal_heading_in_rotated_body_width_corridor(self):
        """验证旋转狭窄走廊里的自由目标朝向仍可找到通路。"""
        from test_physical_clearance import corridor
        angle=math.radians(17.3)
        with tempfile.TemporaryDirectory() as path:
            planner=make(Path(path),corridor(angle=angle,offset=.023))
            a=[-math.cos(angle),-math.sin(angle)+.023,.01,angle]
            b=[math.cos(angle),math.sin(angle)+.023,.01]
            result=planner.query(a,b)
            self.assertTrue(result['success'])
            for p in result['poses']:
                self.assertAlmostEqual(math.sin(p[3]-angle),0.,places=6)

    def test_missing_floor_cannot_be_shortened_across(self):
        """验证缺少连续地面时不会被拉直步骤越过。"""
        blocks={(0,0,0):plane(-3,-2,-.2,2), (1,0,0):plane(.2,-2,3,2)}
        c=Config(max_step=.2,max_slope_deg=40.)
        checker=MotionChecker(blocks,c)
        self.assertFalse(checker.motion([-1,0,.01,0.],[1,0,.01,0.]))

    def test_multifloor_stairs_and_return_above_start(self):
        """验证多层楼梯查询能穿越不同楼层并回到高处。"""
        blocks={(0,0,0):plane(-2,-3,0,3)}
        for i in range(20):
            blocks[(i+1,0,0)]=plane(i*.35,-1.2,(i+1)*.35,1.2,(i+1)*.15)
        blocks[(30,0,0)]=plane(7,-3,9,3,3.)
        blocks[(31,0,0)]=plane(-2,1.3,7,3,3.)
        with tempfile.TemporaryDirectory() as path:
            planner=make(Path(path),blocks)
            result=planner.query([-1,2,.01,0.],[-1,2,3.01],timeout=90.)
            self.assertTrue(result['success'])
            self.assertGreater(result['height_range_m'][1]-result['height_range_m'][0],2.9)
            self.assertGreater(max(p[0] for p in result['poses']),6.9)
            self.assertGreater(result['length_m'],15.)
            self.assertIn('stair_up',[m['terrain'] for m in result['navigation_modes']])
            self.assertEqual(result['navigation_modes'][0]['terrain'],'flat')
            self.assertEqual(result['navigation_modes'][-1]['terrain'],'flat')


if __name__=='__main__':unittest.main()
