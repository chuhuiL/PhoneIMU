import sys, math, numpy as np
sys.path.insert(0,'.')
import matplotlib; matplotlib.use('Agg')
import imu_server as S
from head_pose_eskf import HeadPoseESKF2
from synth import make_traj, sensors_from_traj

def Rx(a): c,s=np.cos(a),np.sin(a); return np.array([[1,0,0],[0,c,-s],[0,s,c]])
def Ry(a): c,s=np.cos(a),np.sin(a); return np.array([[c,0,s],[0,1,0],[-s,0,c]])
def Rz(a): c,s=np.cos(a),np.sin(a); return np.array([[c,-s,0],[s,c,0],[0,0,1]])
def make_traj2(fs=100):
    R_WH0 = np.array([[1,0,0],[0,0,1],[0,1,0]], float).T
    rows=[]; t=0.0
    def phase(dur,f):
        nonlocal t
        for i in range(int(dur*fs)): rows.append((t,*f(i/fs))); t+=1.0/fs
    phase(3.0, lambda u:(0,0,0))
    phase(5.0, lambda u:(np.deg2rad(25)*np.sin(2*np.pi*0.5*u), np.deg2rad(45)*np.sin(2*np.pi*0.3*u), 0))
    phase(2.0, lambda u:(np.deg2rad(-min(80,80*u/1.0)), 0, 0))
    phase(2.0, lambda u:(np.deg2rad(-80), np.deg2rad(20)*np.sin(2*np.pi*0.5*u), 0))
    return [(tt, R_WH0@(Ry(sh)@Rx(no)@Rz(ti)), no, sh, ti) for (tt,no,sh,ti) in rows]

T = S.CoordinateTransformer()
def run(data):
    f = HeadPoseESKF2(); out=[]
    for d in data:
        acc=dict(zip('xyz',d['acc'])); gyro=dict(zip('xyz',d['gyro'])); mag=dict(zip('xyz',d['mag']))
        pa,pg,pm = T.transform_sensor_data(acc,gyro,mag)
        f.update(pa,pg,pm,d['t'])
        nod,shake,tilt = f.get_head_angles_degrees()
        out.append((d['t'],nod,shake,tilt,*d['gt']))
    return np.array(out)

def stats(O,t0,t1,label):
    m=(O[:,0]>=t0)&(O[:,0]<t1); s=O[m]
    e=[s[:,i]-s[:,i+3] for i in (1,2,3)]
    mj = max(np.abs(np.diff(s[:,i])).max() for i in (1,2,3))
    print(f"  {label:18} 误差RMS nod={np.sqrt((e[0]**2).mean()):5.2f}° shake={np.sqrt((e[1]**2).mean()):5.2f}° tilt={np.sqrt((e[2]**2).mean()):5.2f}° | 峰值={max(np.abs(x).max() for x in e):5.2f}° | 单帧跳变max={mj:.1f}°")

print("===== HeadPose-ESKF2 单轴五相位 =====")
O = run(sensors_from_traj(make_traj()))
for a in [(1.5,3.0,"A 静止"),(3,7,"B 点头±30°"),(7,11,"C 摇头±60°"),(11,14,"D 歪头±30°"),(15.8,17,"E 低头70°保持")]: stats(O,*a[:2],a[2])
print("===== 组合运动+奇异区 =====")
O2 = run(sensors_from_traj(make_traj2()))
for a in [(4,8,"B 点头+摇头同时"),(9.7,10,"C 仰头80°末端"),(10,12,"D 仰头80°+摇头")]: stats(O2,*a[:2],a[2])
