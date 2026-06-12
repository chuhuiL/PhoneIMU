"""按 imu_server.py handle_client 的 HEAD 模式逐行复现管线, 测三种滤波器"""
import sys, math, numpy as np
sys.path.insert(0, '/tmp/PhoneIMU/server')
import importlib.machinery, importlib.util, types
# 跳过 matplotlib GUI 部分: 只 import 到 FILTERS 定义即可 —— 直接整体 import(matplotlib Agg)
import matplotlib; matplotlib.use('Agg')
import imu_server as S
from synth import make_traj, sensors_from_traj

rows = make_traj(); data = sensors_from_traj(rows)
T = S.CoordinateTransformer()

def run(filter_name):
    f = S.create_filter(filter_name)
    out = []
    for d in data:
        acc = dict(zip('xyz', d['acc'])); gyro = dict(zip('xyz', d['gyro'])); mag = dict(zip('xyz', d['mag']))
        pa, pg, pm = T.transform_sensor_data(acc, gyro, mag)
        f.update(pa, pg, pm, d['t'])
        r, p, y = f.get_orientation_degrees()
        hr, hp, hy = T.transform_orientation(math.radians(r), math.radians(p), math.radians(y))
        out.append((d['t'], math.degrees(hr), math.degrees(hp), math.degrees(hy), *d['gt']))
    return np.array(out)

def report(name, O):
    print(f"\n===== {name} (HEAD mode 输出 vs 真值) =====")
    phases = [("A 静止(直立)", 1.0, 3.0, None), ("B 点头±30°", 3.0, 7.0, 'nod'),
              ("C 摇头±60°", 7.0, 11.0, 'shake'), ("D 歪头±30°", 11.0, 14.0, 'tilt'),
              ("E 低头70°保持", 15.8, 17.0, None)]
    for label, t0, t1,主 in phases:
        m = (O[:,0]>=t0)&(O[:,0]<t1)
        R,P,Y = O[m,1],O[m,2],O[m,3]
        gt_n, gt_s, gt_t = O[m,4],O[m,5],O[m,6]
        rng = lambda v: v.max()-v.min()
        print(f"  {label:14} 输出摆幅 R(歪头)={rng(R):6.1f}° P(点头)={rng(P):6.1f}° Y(摇头)={rng(Y):6.1f}°  | 真值摆幅 nod={rng(gt_n):5.1f}° shake={rng(gt_s):5.1f}° tilt={rng(gt_t):5.1f}°")
        # 跳变检测
        for nm, v in (('R',R),('P',P),('Y',Y)):
            dj = np.abs(np.diff(v)); 
            if len(dj) and dj.max() > 30: print(f"      ⚠ {nm} 通道出现 {dj.max():.0f}° 单帧跳变")

for fn in ['mahony', 'eskf', 'complementary']:
    try: report(fn, run(fn))
    except Exception as e: print(f"\n===== {fn} 运行异常: {e}")
