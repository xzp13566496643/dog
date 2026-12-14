#!/usr/bin/env python3
"""ASA 的 ROS 接口。接收实时位姿和目标，调用规划器并发布路线、显示标记和诊断，不输出速度。

Static bag map, 3D RViz goal picking, and checked global paths. No control.
"""
import argparse
from bisect import bisect_left, bisect_right
from concurrent.futures import ThreadPoolExecutor
import colorsys
from datetime import datetime
import json
import math
from pathlib import Path
import sys
import time

sys.path.insert(0, str(Path(__file__).resolve().parent))
from planner import Planner, NoPath
from geometry import read_mesh
from navigation_modes import arc_lengths, envelope
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.clock import Clock, ClockType
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from geometry_msgs.msg import Point, PointStamped, PoseStamped, TransformStamped
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster
from nav_msgs.msg import Path as RosPath, Odometry
from std_msgs.msg import ColorRGBA, String, Empty
from std_srvs.srv import Trigger
from visualization_msgs.msg import Marker, MarkerArray


ROUTE_COLORS = {
    'flat': (1., .95, .05),          # 黄色
    'stair_up': (.05, .9, 1.),       # 青色
    'stair_down': (1., .25, .85),    # 紫红色
}


def terrain_route_segments(poses, modes):
    """按地形区间的 XY 累计里程切开显示线段，同时保留原路径的高度。"""
    distance = arc_lengths(poses)
    starts = [mode['start_m'] for mode in modes]
    boundaries = sorted(set(starts) | {mode['end_m'] for mode in modes})

    def terrain_at(meters):
        index = bisect_right(starts, meters) - 1
        if index >= 0 and meters <= modes[index]['end_m']:
            return modes[index]['terrain']
        return 'flat'

    for a, b, start, end in zip(poses[:-1, :3], poses[1:, :3], distance, distance[1:]):
        if end == start:
            if not np.array_equal(a, b):
                yield a, b, terrain_at(start)
            continue
        first = bisect_right(boundaries, start)
        last = bisect_left(boundaries, end)
        cuts = [start, *boundaries[first:last], end]
        direction = (b - a) / (end - start)
        for left, right in zip(cuts, cuts[1:]):
            yield (a + (left - start) * direction, a + (right - start) * direction,
                   terrain_at((left + right) / 2.))


def point(xyz):
    """把三维坐标转换为 ROS Point。"""
    return Point(x=float(xyz[0]), y=float(xyz[1]), z=float(xyz[2]))


class GlobalPlannerNode(Node):
    def __init__(self, directory, robot_start=False, runtime_directory=None, frame=None):
        """加载地图和规划器，预建搜索图，并注册目标、位姿、状态和显示接口。"""
        super().__init__('se2_global_planner')
        self.robot_start = robot_start
        self.robot_pose = None
        self.robot_height = None
        self.robot_pose_at = self.robot_height_at = 0.
        self.directory = Path(directory)
        self.runtime_directory = Path(runtime_directory) if runtime_directory else self.directory/'runtime'
        self.planner = Planner(directory)
        self.planner.runtime_directory = self.runtime_directory
        self.frame = frame or self.planner.document['frame']
        self.static_tf = StaticTransformBroadcaster(self)
        origin = TransformStamped()
        origin.header.frame_id = self.frame
        origin.header.stamp = self.get_clock().now().to_msg()
        origin.child_frame_id = 'se2_global_origin'
        origin.transform.rotation.w = 1.
        self.static_tf.sendTransform(origin)
        self.pool = ThreadPoolExecutor(max_workers=1)
        self.future, self.pending = None, None
        self.generation = 0
        self.pick_start = False
        # A map reconstructed from an already-saved PCD has no recording
        # trajectory. In live robot-start mode the authoritative start arrives
        # from odometry and measured body height, so do not require or invent a
        # historical bag endpoint during node construction.
        self.start = None if robot_start else self.planner.default_start()
        retained = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                              reliability=ReliabilityPolicy.RELIABLE)
        self.mesh_pub = self.create_publisher(MarkerArray, '/se2_global/mesh', retained)
        self.field_pub = self.create_publisher(MarkerArray, '/se2_global/traversability', retained)
        self.poly_pub = self.create_publisher(MarkerArray, '/se2_global/polygons', retained)
        self.marker_pub = self.create_publisher(MarkerArray, '/se2_global/path_markers', retained)
        self.pose_pub = self.create_publisher(MarkerArray, '/se2_global/query_markers', retained)
        self.path_pub = self.create_publisher(RosPath, '/se2_global/path', retained)
        self.navigation_pub = self.create_publisher(String, '/se2_global/navigation_route', retained)
        self.status_pub = self.create_publisher(String, '/se2_global/status', retained)
        if robot_start:
            from rclpy.qos import qos_profile_sensor_data
            self.create_subscription(Odometry, '/nvblox_lio/odom', self.body_pose, qos_profile_sensor_data)
            self.create_subscription(String, '/nvblox_robot/motion_status/raw', self.body_height, 10)
        self.create_subscription(PointStamped, '/clicked_point', self.clicked, 10)
        self.create_subscription(PointStamped, '/se2_global/start', self.start_clicked, 10)
        self.create_subscription(PoseStamped, '/se2_global/goal_pose', self.pose_goal, 10)
        self.create_subscription(Empty, '/se2_global/cancel', self.cancel_query, 10)
        self.create_service(Trigger, '/se2_global/pick_start', self.pick_start_service)
        self.create_service(Trigger, '/se2_global/reset_start', self.reset_start_service)
        # Query completion must be serviced while a bag's /clock is paused.
        self.poll_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(.1, self.poll, clock=self.poll_clock)
        self.status('preparing', '正在预计算固定地图搜索图，完成后可点选目标。')
        prepared = time.monotonic()
        self.planner.prepare()
        self.get_logger().info(f'固定地图搜索图已准备：{time.monotonic()-prepared:.2f} s；后续查询复用。')
        self.publish_map()
        self.publish_query()
        if robot_start:
            self.status('ready', '就绪：规划时使用实时机器人起点；请点击目标楼层的绿色或橙色地面。')
        else:
            self.status('ready', '就绪：在 RViz 选择 Publish Point，点击目标楼层的绿色或橙色地面。')

    def marker(self, identifier, kind, ns):
        """创建带规划坐标系与时间戳的基础 RViz 标记。"""
        m = Marker()
        m.header.frame_id = self.frame
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns, m.id, m.type, m.action = ns, identifier, kind, Marker.ADD
        m.pose.orientation.w = 1.
        m.scale.x = m.scale.y = m.scale.z = 1.
        return m

    def status(self, state, message, **extra):
        """发布当前规划状态，并写最新状态和历史事件日志。"""
        doc = dict(state=state, message=message, map=str(self.directory), frame=self.frame,
                   start=None if self.start is None else self.start.tolist(),
                   generation=self.generation, control_outputs='none', **extra)
        self.status_pub.publish(String(data=json.dumps(doc, ensure_ascii=False)))
        self.get_logger().info(message)
        target = self.runtime_directory
        target.mkdir(exist_ok=True)
        tmp = target / 'status.tmp'
        tmp.write_text(json.dumps(doc, ensure_ascii=False, indent=2))
        tmp.replace(target / 'status.json')
        # Preserve failed goals and measured starts across subsequent clicks.
        with (target / 'status.jsonl').open('a') as log:
            log.write(json.dumps(dict(time_ns=time.time_ns(),**doc),ensure_ascii=False)+'\n')

    def publish_map(self):
        """把源 Mesh、可通行格和导航多边形发布为 RViz 标记。"""
        blocks, _ = read_mesh(self.directory / self.planner.document['source_mesh'])
        zs = np.concatenate([v[:, 2] for v, _ in blocks.values()])
        zlo, zhi = float(zs.min()), float(zs.max())
        markers = []
        for i, (vertices, triangles) in enumerate(blocks.values()):
            m = self.marker(i, Marker.TRIANGLE_LIST, 'reconstruction')
            m.points = [point(p) for p in vertices[triangles].reshape(-1, 3)]
            rgb = colorsys.hsv_to_rgb(.72*(1-(float(vertices[:, 2].mean())-zlo)/max(.01,zhi-zlo)), .65, .85)
            m.color = ColorRGBA(r=rgb[0], g=rgb[1], b=rgb[2], a=.55)
            markers.append(m)
        self.mesh_pub.publish(MarkerArray(markers=markers))
        from angular_display import orange_color
        field = np.load(self.directory / 'field.npz', allow_pickle=False)
        m = self.marker(0, Marker.CUBE_LIST, 'static_traversability')
        m.scale.x = m.scale.y = self.planner.config.resolution*.95
        m.scale.z = .018
        full = (1 << self.planner.bins)-1
        for cell, comfortable, states in zip(field['cells'], field['comfortable'], field['states']):
            xyz = [(cell[0]+.5)*self.planner.config.resolution,
                   (cell[1]+.5)*self.planner.config.resolution,
                   cell[2]*self.planner.config.vertical_resolution+.025]
            m.points.append(point(xyz))
            fraction = min(1., float(np.nansum(np.maximum(0., states[:,5]-states[:,4])))/(2*math.pi))
            rgba = (.12,.86,.32,.95) if int(comfortable) == full else orange_color(fraction)
            m.colors.append(ColorRGBA(r=rgba[0],g=rgba[1],b=rgba[2],a=rgba[3]))
        field.close()
        self.field_pub.publish(MarkerArray(markers=[m]))
        edges = self.marker(0, Marker.LINE_LIST, 'navmesh_edges')
        edges.scale.x = .008
        edges.color = ColorRGBA(r=.3,g=.75,b=1.,a=.6)
        for p in self.planner.polygons:
            vertices = np.asarray(p['vertices'])
            for a,b in zip(vertices,np.roll(vertices,-1,axis=0)):
                edges.points.extend([point(a+[0,0,.045]),point(b+[0,0,.045])])
        self.poly_pub.publish(MarkerArray(markers=[edges]))

    def publish_query(self, goal=None):
        """发布当前规划起点、目标及其显示标记。"""
        start_marker = self.marker(0, Marker.SPHERE, 'start')
        markers = [start_marker]
        if self.start is None:
            start_marker.action = Marker.DELETE
        else:
            start_marker.pose.position = point(self.start[:3]+[0,0,.12])
            start_marker.scale.x = start_marker.scale.y = start_marker.scale.z = .22
            start_marker.color = ColorRGBA(r=.1,g=.9,b=1.,a=1.)
        if goal is not None:
            m=self.marker(1,Marker.SPHERE,'goal')
            m.pose.position=point(np.asarray(goal)+[0,0,.12])
            m.scale.x=m.scale.y=m.scale.z=.22
            m.color=ColorRGBA(r=1.,g=.15,b=.55,a=1.)
            markers.append(m)
        else:
            m=self.marker(1,Marker.SPHERE,'goal');m.action=Marker.DELETE;markers.append(m)
        self.pose_pub.publish(MarkerArray(markers=markers))

    def clear_path(self):
        """清空已发布的路线和对应标记，通知下游停止使用旧路径。"""
        m=self.marker(0,Marker.LINE_LIST,'route');m.action=Marker.DELETEALL
        self.marker_pub.publish(MarkerArray(markers=[m]))
        path=RosPath();path.header.frame_id=self.frame;path.header.stamp=self.get_clock().now().to_msg()
        self.path_pub.publish(path)
        self.navigation_pub.publish(String(data=json.dumps(envelope([], [],
            (path.header.stamp.sec, path.header.stamp.nanosec), self.frame))))

    def cancel_query(self,msg):
        """使当前和待处理的查询失效，并发布已取消状态。"""
        self.generation+=1;self.pending=None;self.clear_path()
        self.status('cancelled','导航目标已取消。')

    def valid_frame(self,msg):
        """验证消息是否使用规划坐标系，不匹配时拒绝并清空旧路线。"""
        if msg.header.frame_id != self.frame:
            self.generation+=1;self.pending=None;self.clear_path()
            self.status('invalid_query',f'选点坐标系必须为 {self.frame}，收到 {msg.header.frame_id}。')
            return False
        return True

    def clicked(self,msg):
        """处理 RViz 点选，根据当前模式设置起点或提交目标。"""
        if self.pick_start:
            self.pick_start=False
            self.start_clicked(msg)
        elif self.valid_frame(msg):
            self.enqueue([msg.point.x,msg.point.y,msg.point.z])

    def start_clicked(self,msg):
        """将点选位置投影到通行区域并更新手动起点。"""
        if not self.valid_frame(msg):return
        try:
            xyz,_=self.planner.project([msg.point.x,msg.point.y,msg.point.z])
            if self.start is None:
                self.start=np.r_[xyz,0.]
            else:
                self.start[:3]=xyz
            self.generation+=1;self.pending=None
            self.clear_path();self.publish_query()
            self.status('ready','起点已更新，请使用 Publish Point 点击目标。')
        except NoPath as exc:self.status('invalid_start',str(exc))

    def pose_goal(self,msg):
        """读取带四元数的目标，转换成目标位置和偏航角并提交。"""
        if not self.valid_frame(msg):return
        p,q=msg.pose.position,msg.pose.orientation
        values=np.asarray([q.x,q.y,q.z,q.w])
        norm=float(np.linalg.norm(values))
        if not np.isfinite(values).all() or norm<1e-8:
            self.generation+=1;self.pending=None;self.clear_path()
            self.status('invalid_query','目标朝向四元数无效。')
            return
        q.x,q.y,q.z,q.w=map(float,values/norm)
        yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
        self.enqueue([p.x,p.y,p.z],yaw)

    def source_time(self):
        # A paused bag retains a valid planning start; motion-control watchdogs
        # separately use wall time and remain stopped while playback is paused.
        """根据是否使用仿真时间选择反馈新鲜度检查的时钟。"""
        return (self.get_clock().now().nanoseconds/1e9
                if self.get_parameter('use_sim_time').value else time.monotonic())

    def body_pose(self, msg):
        """提取有效的机器人位姿和偏航角，更新实时规划起点缓存。"""
        if msg.header.frame_id != self.frame or msg.child_frame_id != 'base_link_dog': return
        p,q=msg.pose.pose.position,msg.pose.pose.orientation
        value=np.asarray([p.x,p.y,p.z,math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))])
        if np.isfinite(value).all():
            self.robot_pose=value;self.robot_pose_at=self.source_time()

    def body_height(self, msg):
        """从运动状态报文提取合法的机身高度。"""
        try:
            height=float(json.loads(msg.data)['PatrolDevice']['Items']['MotionStatus']['Height'])
            if .2 < height < 1.:
                self.robot_height=height;self.robot_height_at=self.source_time()
        except (ValueError,KeyError,TypeError): pass

    def enqueue(self,goal,yaw=None):
        """验证实时起点和目标，将新规划请求放入等待队列。"""
        if self.robot_start:
            now=self.source_time()
            if self.robot_pose is None or self.robot_height is None or now-self.robot_pose_at>.3 or now-self.robot_height_at>.6:
                self.generation+=1;self.pending=None;self.clear_path()
                self.status('invalid_start','等待当前机身定位和实测机身高度；不使用旧的 bag 终点。')
                return
            self.start=self.robot_pose.copy();self.start[2]-=self.robot_height
        if not np.isfinite(goal).all():
            self.generation+=1;self.pending=None;self.clear_path()
            self.status('invalid_query','目标坐标必须为有限值。')
            return
        self.generation+=1
        self.pending=(self.generation,self.start.copy(),np.asarray(goal),yaw)
        self.clear_path();self.publish_query(goal)
        self.status('planning','正在规划跨楼层全局路径…',goal=list(map(float,goal)))

    def pick_start_service(self,request,response):
        """让下一次 RViz 点选用于设置规划起点。"""
        self.pick_start=True
        response.success=True;response.message='下一次 Publish Point 点击将设置起点。'
        self.status('pick_start',response.message)
        return response

    def reset_start_service(self,request,response):
        """把独立预览起点恢复为记录轨迹的末端。"""
        try:
            self.start=self.planner.default_start()
            response.success=True;response.message='起点已恢复为 bag 录制终点。'
        except NoPath as exc:
            self.start=None
            response.success=False;response.message=str(exc)
        self.generation+=1;self.pending=None
        self.clear_path();self.publish_query()
        self.status('ready' if response.success else 'invalid_start',response.message)
        return response

    def poll(self):
        """收取已完成的查询结果，忽略已过期请求，并向后台提交下一次查询。"""
        if self.future is not None and self.future.done():
            generation=self.future_generation
            try:
                result=self.future.result()
                if generation==self.generation:
                    self.publish_path(result)
            except Exception as exc:
                if generation==self.generation:
                    self.clear_path();self.status('no_path',str(exc),
                        seconds=time.monotonic()-self.future_started, goal=self.future_goal.tolist())
            self.future=None
        if self.future is None and self.pending is not None:
            generation,start,goal,yaw=self.pending;self.pending=None
            self.future_generation=generation
            self.future_started=time.monotonic();self.future_goal=goal
            self.future=self.pool.submit(self.planner.query,start,goal,yaw,90.,
                lambda generation=generation: self.generation != generation,snap_start=self.robot_start)

    def publish_path(self,result):
        """发布路径和带地形标记的路线，同时更新图形标记和查询结果文件。"""
        poses=np.asarray(result['poses'])
        path=RosPath();path.header.frame_id=self.frame;path.header.stamp=self.get_clock().now().to_msg()
        for row in poses:
            p=PoseStamped();p.header=path.header;p.pose.position=point(row[:3])
            p.pose.orientation.z=math.sin(row[3]/2);p.pose.orientation.w=math.cos(row[3]/2)
            path.poses.append(p)
        self.path_pub.publish(path)
        self.navigation_pub.publish(String(data=json.dumps(envelope(result['poses'], result['navigation_modes'],
            (path.header.stamp.sec, path.header.stamp.nanosec), self.frame), allow_nan=False)))
        line = self.marker(0, Marker.LINE_LIST, 'route')
        line.scale.x = .065
        line.color.a = 1.
        offset = np.array([0., 0., .08])
        for a, b, terrain in terrain_route_segments(poses, result['navigation_modes']):
            r, g, blue = ROUTE_COLORS.get(terrain, ROUTE_COLORS['flat'])
            color = ColorRGBA(r=r, g=g, b=blue, a=1.)
            line.points.extend((point(a + offset), point(b + offset)))
            line.colors.extend((color, color))
        markers=[line];last=None
        for i,p in enumerate(poses):
            if last is not None and np.linalg.norm(p[:3]-last[:3])<.45 and abs(p[3]-last[3])<.35:continue
            m=self.marker(i+1,Marker.ARROW,'heading');m.pose.position=point(p[:3]+[0,0,.12])
            m.pose.orientation.z=math.sin(p[3]/2);m.pose.orientation.w=math.cos(p[3]/2)
            m.scale.x=.30;m.scale.y=.055;m.scale.z=.06
            m.color=ColorRGBA(r=1.,g=.7,b=.0,a=1.)
            markers.append(m);last=p
        self.marker_pub.publish(MarkerArray(markers=markers))
        folder=self.runtime_directory/'queries';folder.mkdir(parents=True, exist_ok=True)
        (folder/(datetime.now().strftime('%Y%m%d_%H%M%S_%f')+'.json')).write_text(json.dumps(result,indent=2))
        self.status('success',f"路径 {result['length_m']:.1f} m，高度范围 {result['height_range_m'][0]:.2f}–{result['height_range_m'][1]:.2f} m，规划 {result['seconds']:.2f} s。",
                    result={k:v for k,v in result.items() if k!='poses'})


def main():
    """解析命令行、初始化 ROS 并运行全局规划节点。"""
    parser=argparse.ArgumentParser();parser.add_argument('map',type=Path);parser.add_argument('--robot-start',action='store_true');parser.add_argument('--runtime',type=Path);parser.add_argument('--frame');args,ros=parser.parse_known_args()
    rclpy.init(args=ros);node=GlobalPlannerNode(args.map,args.robot_start,args.runtime,args.frame)
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:
        node.pool.shutdown(wait=True,cancel_futures=True)
        if rclpy.ok():
            node.destroy_node()
            rclpy.shutdown()


if __name__=='__main__':main()
