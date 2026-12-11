"""Read-only scan-time TF/point-cloud adapter for the search memory."""
import numpy as np
from scipy.spatial.transform import Rotation
from rclpy.duration import Duration
from rclpy.time import Time
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import read_points_numpy
from tf2_ros import Buffer, TransformListener, TransformException


def rigid(transform):
    p,q = transform.transform.translation,transform.transform.rotation
    return Rotation.from_quat([q.x,q.y,q.z,q.w]).as_matrix(),np.array([p.x,p.y,p.z])


class SearchGeometry:
    def __init__(self, node, model):
        self.node,self.model = node,model
        self.pending = None
        self.detail = 'waiting for measured scan geometry'
        self.body = None
        self.tf = Buffer(cache_time=Duration(seconds=3.))
        self.listener = TransformListener(self.tf,node)
        self.subscription = node.create_subscription(PointCloud2,'/cloud_registered',self.scan,qos_profile_sensor_data)
        self.timer = node.create_timer(.2,self.update)

    def scan(self, message):
        self.pending = message

    def fresh(self):
        age=(self.node.get_clock().now().nanoseconds-self.model.stamp_ns)*1e-9
        # Match update()/the live map: up to 50 ms clock lead is already an
        # admitted scan, not a reason to cancel a healthy exploration route.
        return self.body is not None and -.05<=age<=.5

    def update(self):
        message=self.pending
        if message is None:return
        stamp=Time.from_msg(message.header.stamp);ns=stamp.nanoseconds
        age=(self.node.get_clock().now().nanoseconds-ns)*1e-9
        if ns<=self.model.stamp_ns:self.pending=None;return
        if not -.05<=age<=.5:self.detail='scan is stale';return
        try:
            rb,pb=rigid(self.tf.lookup_transform('odom','base_link',stamp))
            _,origin=rigid(self.tf.lookup_transform('odom','livox_frame',stamp))
            points=read_points_numpy(message,field_names=('x','y','z'),skip_nans=True).reshape(-1,3)
            if message.header.frame_id!='odom':
                r,t=rigid(self.tf.lookup_transform('odom',message.header.frame_id,stamp))
                points=points@r.T+t
            # Match the source's full body box; do not let self returns become
            # permanent task shadows. Collision margins remain planner-owned.
            relative=(points-pb)@rb
            x,y,below,above=self.model.settings['body_box']
            inside=(abs(relative[:,0])<=x)&(abs(relative[:,1])<=y)&(relative[:,2]>=-below)&(relative[:,2]<=above)
            if self.node.height is not None:self.model.height=self.node.height
            self.model.update(ns,origin,points[~inside],pb)
            self.body=pb;self.pending=None;self.detail='measured scan-time geometry ready'
        except (TransformException,ValueError) as error:
            self.detail=str(error)
