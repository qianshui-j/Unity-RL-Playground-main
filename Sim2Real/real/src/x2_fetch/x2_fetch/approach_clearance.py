"""Fail-closed swept-footprint checks over a measured live occupancy layer."""
from dataclasses import dataclass
import math
import numpy as np


def yaw_of(q):
    values = (q.x,q.y,q.z,q.w)
    if not all(math.isfinite(v) for v in values) or abs(sum(v*v for v in values)-1) > .02:
        raise ValueError('栅格方向四元数无效')
    if abs(q.x)+abs(q.y) > .01:
        raise ValueError('不支持倾斜的二维栅格')
    return math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))


@dataclass(frozen=True)
class LiveGrid:
    stamp: float
    resolution: float
    origin_x: float
    origin_y: float
    yaw: float
    cells: np.ndarray  # [y,x], increasing coordinates from lower-left origin

    @classmethod
    def from_message(cls, msg, profile):
        g = profile.grid
        if msg.header.frame_id != g['frame']:
            raise ValueError('障碍图坐标系不匹配')
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec/1e9
        r = float(msg.info.resolution)
        if not math.isfinite(r) or not .005 <= r <= .10:
            raise ValueError('障碍图分辨率无效')
        if g['type'] == 'occupancy':
            nx,ny = int(msg.info.width),int(msg.info.height)
            origin = msg.info.origin
            yaw = yaw_of(origin.orientation)
            cells = np.asarray(msg.data,dtype=float).reshape(ny,nx).copy()
            cells[cells < 0] = np.nan
            ox,oy = origin.position.x,origin.position.y
        else:
            nx,ny = round(msg.info.length_x/r),round(msg.info.length_y/r)
            if abs(nx*r-msg.info.length_x)>1e-5 or abs(ny*r-msg.info.length_y)>1e-5:
                raise ValueError('GridMap 长度与分辨率不一致')
            layer = msg.data[msg.layers.index(g['layer'])]
            dims = layer.layout.dim
            # grid_map's Eigen column-major Float32MultiArray: columns then rows.
            if (len(dims)!=2 or dims[0].label!='column_index' or dims[1].label!='row_index'
                    or dims[0].size!=ny or dims[1].size!=nx
                    or dims[0].stride!=nx*ny or dims[1].stride!=nx
                    or layer.layout.data_offset!=0):
                raise ValueError('不支持的 GridMap 数据布局')
            if not 0 <= msg.outer_start_index < nx or not 0 <= msg.inner_start_index < ny:
                raise ValueError('GridMap 环形索引无效')
            matrix = np.asarray(layer.data,dtype=float).reshape((nx,ny),order='F')
            matrix = np.roll(matrix,(-msg.outer_start_index,-msg.inner_start_index),axis=(0,1))
            cells = matrix[::-1,::-1].T.copy()
            yaw = yaw_of(msg.info.pose.orientation)
            c,s = math.cos(yaw),math.sin(yaw)
            ox = msg.info.pose.position.x-c*nx*r/2+s*ny*r/2
            oy = msg.info.pose.position.y-s*nx*r/2-c*ny*r/2
        if nx<=0 or ny<=0 or nx*ny>4_000_000 or not all(math.isfinite(v) for v in (stamp,ox,oy)):
            raise ValueError('障碍图几何无效')
        cells.setflags(write=False)
        return cls(stamp,r,ox,oy,yaw,cells)

    def require_clear(self, pose, dx, dy, profile, now):
        if not 0 <= now-self.stamp <= profile.grid_max_age:
            raise RuntimeError('CLEARANCE_STALE: 障碍图过期，已停止微调')
        if not all(math.isfinite(v) for v in (pose.x,pose.y,pose.yaw,dx,dy)):
            raise RuntimeError('CLEARANCE_INVALID: 运动范围无效')
        front,rear,half = profile.footprint
        # Enclose the whole swept rectangle, enlarged for grid cell intersection
        # and bounded heading drift. Conservative for diagonal motion.
        pad = self.resolution/math.sqrt(2)+profile.odom_noise
        pad += math.hypot(max(front,rear),half)*math.sin(profile.yaw_tolerance)
        xl,xh = -rear+min(0,dx)-pad,front+max(0,dx)+pad
        yl,yh = -half+min(0,dy)-pad,half+max(0,dy)+pad
        c,s = math.cos(pose.yaw),math.sin(pose.yaw)
        gc,gs = math.cos(self.yaw),math.sin(self.yaw)
        corners = [(pose.x+c*x-s*y,pose.y+s*x+c*y) for x in (xl,xh) for y in (yl,yh)]
        local = [(gc*(x-self.origin_x)+gs*(y-self.origin_y),
                  -gs*(x-self.origin_x)+gc*(y-self.origin_y)) for x,y in corners]
        xmin,xmax = min(x for x,y in local),max(x for x,y in local)
        ymin,ymax = min(y for x,y in local),max(y for x,y in local)
        h,w = self.cells.shape
        if xmin<0 or ymin<0 or xmax>=w*self.resolution or ymax>=h*self.resolution:
            raise RuntimeError('CLEARANCE_UNKNOWN: 移动或停车区域超出障碍图覆盖')
        xs = np.arange(int(xmin/self.resolution),int(xmax/self.resolution)+1)
        ys = np.arange(int(ymin/self.resolution),int(ymax/self.resolution)+1)
        xx,yy = np.meshgrid((xs+.5)*self.resolution,(ys+.5)*self.resolution)
        mx,my = self.origin_x+gc*xx-gs*yy,self.origin_y+gs*xx+gc*yy
        bx,by = c*(mx-pose.x)+s*(my-pose.y),-s*(mx-pose.x)+c*(my-pose.y)
        inside = (bx>=xl)&(bx<=xh)&(by>=yl)&(by<=yh)
        cells = self.cells[np.ix_(ys,xs)][inside]
        if not cells.size or not np.isfinite(cells).all():
            raise RuntimeError('CLEARANCE_UNKNOWN: 移动或停车区域含未知/无效观测')
        if ((cells<profile.free_min)|(cells>profile.free_max)).any():
            raise RuntimeError('CLEARANCE_BLOCKED: 局部接近通道受阻')
