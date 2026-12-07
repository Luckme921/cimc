"""Replay an installed algorithm node on private local topics and an in-memory ABB bridge."""
import csv
import json
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import tempfile
import time
import uuid

import numpy as np
import rclpy
from geometry_msgs.msg import PoseArray
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
import yaml

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT/'src/cimc/test'))
from test_gooseneck_tcp_contract import InMemoryBridge, load_opencv_matrix


def main():
    source = '/home/mini/scut_weld_data/pointclouds/live_20260924_095031_427.ply'
    binary = ROOT/'install/weld_seam_perception/lib/weld_seam_perception/weld_seam_node'
    prefix = '/test_dual_' + uuid.uuid4().hex
    ok_regions = ['left,-120,-5,-inf,inf,-inf,inf', 'right,5,120,-inf,inf,-inf,inf']
    with tempfile.TemporaryDirectory() as folder:
        os.environ.update(ROS_LOCALHOST_ONLY='1', ROS_DOMAIN_ID='223', ROS_LOG_DIR=folder)
        rclpy.init()
        node = rclpy.create_node(prefix[1:])
        cfg = yaml.safe_load((ROOT/'src/weld_seam_perception/config/weld_seam.yaml').read_text())
        params = cfg['weld_seam_node']['ros__parameters']
        params.update(output_directory=folder, auto_process=True)
        settings = dict(x.split('=', 1) for x in params['algorithm_overrides'])
        settings.update({'path.mode': 'spot_weld', 'pipeline.algorithm': 'corrugated'})
        params['algorithm_overrides'] = [f'{k}={v}' for k,v in settings.items()]
        config = Path(folder)/'test.yaml'
        try:
            for i,(regions,limit,success) in enumerate([
                    (ok_regions,100,True), (ok_regions,5,False),
                    ([ok_regions[0],'empty,9999,10000,-inf,inf,-inf,inf'],100,False),
                    (ok_regions[::-1],100,True)]):
                base = prefix + f'/case_{i}'
                params.update(input_ply_topic=base+'/input', dual_spot_regions=regions,
                              dual_spot_max_points=limit, output_prefix=f'test_{i}')
                config.write_text(yaml.safe_dump(cfg))
                qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
                pub = node.create_publisher(String, base+'/input', qos)
                poses, statuses = [], []
                subs = [node.create_subscription(PoseArray, base+'/poses',poses.append,qos),
                        node.create_subscription(String,base+'/status',lambda m:statuses.append(json.loads(m.data)),10)]
                cmd = [str(binary),'--ros-args','--params-file',str(config)]
                for name,dest in [('poses_camera_frame','poses'),('status','status'),('result_csv','csv'),
                                  ('result_visualization','ply'),('extract_latest','extract')]:
                    cmd.extend(['-r',f'/weld_seam/{name}:={base}/{dest}'])
                with (Path(folder)/'node.log').open('w+') as log:
                    proc = subprocess.Popen(cmd,stdout=log,stderr=subprocess.STDOUT)
                    try:
                        deadline=time.monotonic()+18
                        while not (pub.get_subscription_count() and node.count_publishers(base+'/status')) and time.monotonic()<deadline:
                            rclpy.spin_once(node,timeout_sec=.1)
                            if proc.poll() is not None: break
                        assert pub.get_subscription_count(), 'isolated discovery failed'
                        pub.publish(String(data=source))
                        while (not statuses or (success and not poses)) and time.monotonic()<deadline:
                            rclpy.spin_once(node,timeout_sec=.1)
                        assert statuses and (statuses[0]['status']==0)==success, statuses
                        for _ in range(6): rclpy.spin_once(node,timeout_sec=.05)
                        assert len(poses)==int(success)
                        if success:
                            with open(statuses[0]['csv'],newline='') as stream:
                                rows=list(csv.DictReader(stream))
                            expected_regions = [record.split(',')[0] for record in regions for _ in range(3)]
                            assert [r['roi_region'] for r in rows] == expected_regions
                            assert [r['weld_enabled'] for r in rows]==['0','1','0']*2
                            assert [int(r['order']) for r in rows]==list(range(6))
                            assert len(poses[0].poses)==6
                            for r,p in zip(rows,poses[0].poses):
                                np.testing.assert_allclose([p.position.x,p.position.y,p.position.z],
                                                           [float(r[k])/1000 for k in ('x','y','z')])
                            h=yaml.safe_load((ROOT/'src/cimc/config/handeye_bridge.yaml').read_text())['handeye_abb_bridge_node']['ros__parameters']
                            matrix=load_opencv_matrix(h['matrix_file'],h['matrix_key'])
                            if h['matrix_translation_unit']=='mm': matrix[:3,3]*=.001
                            bridge=InMemoryBridge(matrix if h['matrix_direction']=='tcp_from_camera' else np.linalg.inv(matrix))
                            bridge._poses_callback(poses[0])
                            assert len(bridge.tx_pub.messages)==1
                            tx, rx = socket.socketpair()
                            with tx, rx, rx.makefile('r', encoding='ascii') as reader:
                                tx.sendall(bridge.tx_pub.messages[0].data.encode('ascii'))
                                tx.shutdown(socket.SHUT_WR)
                                lines=reader.read().splitlines()
                            assert lines[0]=='TRAJECTORY_BEGIN:6' and lines[-1]=='TRAJECTORY_END'
                            assert len(lines)==8
                            for j,line in enumerate(lines[1:-1],1):
                                label,text=line.split(':')
                                assert label==f'P{j}' and len(line)<=78
                                dest=bridge.pose_pub.messages[0].poses[j-1]
                                np.testing.assert_allclose([float(x) for x in text.split(',')],
                                    [dest.position.x*1000,dest.position.y*1000,dest.position.z*1000,
                                     dest.orientation.w,dest.orientation.x,dest.orientation.y,dest.orientation.z],
                                    rtol=0,atol=.00000051)
                        print(f'case {i}: {statuses[0]["message"]}; arrays={len(poses)}')
                    finally:
                        if proc.poll() is None:
                            proc.send_signal(signal.SIGINT)
                        proc.wait(timeout=10)
                        if not statuses:
                            log.seek(0)
                            print(log.read()[-1500:])
                for sub in subs: node.destroy_subscription(sub)
                node.destroy_publisher(pub)
        finally:
            node.destroy_node()
            rclpy.shutdown()


if __name__=='__main__':
    main()
