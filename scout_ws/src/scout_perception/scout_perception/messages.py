"""ROS world-axis conversions for an HT grid with native [-x,-y] memory."""
from array import array
import numpy as np
from scipy.spatial.transform import Rotation
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2, PointField
from geometry_msgs.msg import TransformStamped
from std_msgs.msg import Float32MultiArray, MultiArrayDimension
from grid_map_msgs.msg import GridMap


def odom_tf(header, base):
    odom = Odometry(header=header, child_frame_id='base_footprint')
    p = odom.pose.pose
    p.position.x,p.position.y,p.position.z = map(float,base[:3,3])
    q = p.orientation
    q.x,q.y,q.z,q.w = map(float,Rotation.from_matrix(base[:3,:3]).as_quat())
    tf = TransformStamped(header=header, child_frame_id=odom.child_frame_id)
    tf.transform.translation.x,tf.transform.translation.y,tf.transform.translation.z = map(float,base[:3,3])
    tf.transform.rotation = q
    return odom,tf


def grid(header, packet):
    out = GridMap(header=header)
    out.info.resolution = .04
    out.info.length_x = out.info.length_y = 241*.04
    out.info.pose.orientation.w = 1.
    out.info.pose.position.x, out.info.pose.position.y = map(float,packet['xy'][:2])
    layers = [(name,packet[name]) for name in ('h','ph','me','v','ob','hard','fresh')]
    if 'expired' in packet:
        layers.append(('expired',packet['expired']))
    # RViz and downstream consumers must not paint nearest-filled context as measured.
    approved = packet['v'] & packet['ph'] & ~packet['ob']
    # One 8-direction mask pass. The packet retains finite unmasked model scores.
    scores = np.where(approved[None, :, :], packet['s'], np.float32(np.nan))
    layers.extend((f's{k}', a) for k, a in enumerate(scores))
    if 'plane_valid' in packet:
        layers.extend((name,packet[name]) for name in ('slope_x','slope_y','residual','plane_valid'))
    out.layers = [name for name,_ in layers]
    out.basic_layers = ['h']
    for _,a in layers:
        layer = Float32MultiArray()
        layer.layout.dim = [MultiArrayDimension(label='column_index',size=241,stride=241**2),
                            MultiArrayDimension(label='row_index',size=241,stride=241)]
        data = array('f')
        data.frombytes(memoryview(np.ascontiguousarray(a.T,dtype='<f4')).cast('B'))
        layer.data = data
        out.data.append(layer)
    return out


def cloud(header, data):
    data = np.ascontiguousarray(data,dtype='<f4')
    names = ('x','y','z','intensity')[:data.shape[1]]
    fields = [PointField(name=n,offset=4*i,datatype=PointField.FLOAT32,count=1)
              for i,n in enumerate(names)]
    payload = array('B')
    payload.frombytes(memoryview(data.ravel()).cast('B'))
    return PointCloud2(header=header,height=1,width=len(data),fields=fields,
                       is_bigendian=False,point_step=data.shape[1]*4,row_step=data.nbytes,
                       is_dense=True,data=payload)


def elevation(header, packet):
    h = packet['h']
    i,j = np.where(np.isfinite(h))
    cx,cy,r = packet['xy']
    z = h[i,j]
    return cloud(header,np.column_stack((cx+(120-i)*r,cy+(120-j)*r,z,z)))


def origins(msg):
    by_name = {f.name:f for f in msg.fields}
    fields = [by_name['origin_'+key] for key in 'xyz']
    if msg.height != 1 or msg.is_bigendian or any(f.datatype!=7 for f in fields):
        raise ValueError('Unexpected beam origin format')
    return np.column_stack([np.ndarray((msg.width,),dtype='<f4',buffer=msg.data,
                                       offset=f.offset,strides=(msg.point_step,)) for f in fields])
