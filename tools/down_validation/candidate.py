"""Offline Down-v8 to Walk-4400 integration. No motor, USB or network interface."""
import numpy as np
import onnxruntime as ort

class DualPolicy:
    def __init__(self, down, walk, *, profile='down'):
        so = ort.SessionOptions()
        so.intra_op_num_threads = 1
        so.inter_op_num_threads = 1
        self.models = {k:ort.InferenceSession(str(path), so, providers=['CPUExecutionProvider'])
                       for k,path in [(profile,down),('walk',walk)]}
        for net in self.models.values():
            assert {v.name: v.shape for v in net.get_inputs()} == {'obs':[1,25],'obs_history':[1,125]}
            assert net.get_outputs()[0].shape == [1,6]
        self.reset()

    def reset(self):
        self.last = np.zeros(6, np.float32)
        self.hist = None

    def infer(self, mode, sensor, command):
        obs = np.clip(np.r_[sensor[:6],np.array(command)*[2,.25,5],sensor[6:],self.last],
                      -100,100).astype(np.float32)
        assert obs.shape == (25,) and np.isfinite(obs).all()
        if self.hist is None:
            self.hist = np.tile(obs,5)
        else:
            self.hist = np.r_[self.hist[25:],obs]
        y = self.models[mode].run(None,{'obs':obs[None,:],'obs_history':self.hist[None,:]})[0][0]
        if not np.isfinite(y).all():
            raise ValueError('nonfinite action')
        self.last = np.clip(y,-100,100)
        return obs, self.hist.copy(), y

class Handoff:
    """Only the simulator supplies the edge, floor, contact and velocity evidence."""
    def __init__(self,height,speed):
        self.height,self.speed = height,speed
        self.first = self.mid = self.second = self.floor = self.walk = None
        self.ticks = self.soft = 0
        self.stop = ''
        self.v = 0.

    def command(self,k):
        if self.stop:
            raise ValueError('terminal episode')
        if self.walk is not None:
            u = min(1.,(k-self.walk)/50)
            h = self.height - max(0.,self.height-.30)*u*u*(3-2*u)
            return 'walk',(0.,0.,h)
        if k>=50:
            self.v = self.speed if self.first is None else max(.30,self.v-.01)
        return 'down',(self.v,0.,self.height)

    def observe(self,n,*,past_first,past_second,in_lane,mid_support,floor_zone,
                floor_support,bottom,fallen,angles,velocity,yaw_rate,accel):
        if past_first and self.first is None:
            self.first=n
        if past_first and mid_support and not past_second and self.mid is None:
            self.mid=n
        if past_second and self.second is None:
            self.second=n
        if bottom or fallen or not in_lane:
            self.stop='bottom' if bottom else ('fall' if fallen else 'lane_exit')
            self.ticks=self.soft=0
            return
        if self.walk is not None:
            return
        if not past_first or not past_second or not floor_zone:
            self.ticks=self.soft=0
            return
        if floor_support and self.floor is None:
            self.floor=n
        if max(abs(float(a)) for a in angles)>5.:
            self.ticks=self.soft=0
            return
        vx,vy,vz=velocity
        if (floor_support and abs(vx-self.v)<=.25 and abs(vy)<=.18 and abs(vz)<=.25
            and abs(yaw_rate)<=.25 and accel<=4.):
            self.soft=0
            self.ticks+=1
            if self.ticks==50:
                self.walk=n
        else:
            self.soft+=1
            if self.soft>2:
                self.ticks=0
