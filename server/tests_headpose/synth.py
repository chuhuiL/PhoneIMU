"""合成头戴场景 IMU 数据(手机坐标系) + 真值头部角度"""
import numpy as np

G = 9.81
M_WORLD = np.array([22.0, 0.0, -42.0])  # 北向水平分量+磁倾角(类似北半球室内)
# 他们代码里的安装矩阵: head = R_HP @ phone  (head_x=p_y, head_y=-p_x, head_z=p_z)
R_HP = np.array([[0,1,0],[-1,0,0],[0,0,1]], float)

def Rx(a): c,s=np.cos(a),np.sin(a); return np.array([[1,0,0],[0,c,-s],[0,s,c]])
def Ry(a): c,s=np.cos(a),np.sin(a); return np.array([[c,0,s],[0,1,0],[-s,0,c]])
def Rz(a): c,s=np.cos(a),np.sin(a); return np.array([[c,-s,0],[s,0,0],[0,0,1]])  # unused

def make_traj(fs=100):
    """世界系: z=上. 直立看正前: headX(右耳)→世界x, headY(上)→世界z, headZ(前)→世界y
       R_WH0 列 = head 轴在世界系的表达"""
    R_WH0 = np.array([[1,0,0],[0,0,1],[0,1,0]], float).T  # cols: X→(1,0,0), Y→(0,0,1), Z→(0,1,0)
    # 检查右手系: det 应为 +1
    if np.linalg.det(R_WH0) < 0:
        R_WH0[:,0] = -R_WH0[:,0]
    seg = []
    t = 0.0; dt = 1.0/fs
    def phase(dur, f):
        nonlocal t
        n = int(dur*fs)
        for i in range(n):
            seg.append((t, f(i/fs)))
            t += dt
    # 真值定义: nod=绕headX, shake=绕headY, tilt=绕headZ (相对直立参考, 内旋顺序 Y-X-Z)
    phase(3.0, lambda u: (0.0, 0.0, 0.0))                                  # A 静止
    phase(4.0, lambda u: (np.deg2rad(30)*np.sin(2*np.pi*0.5*u), 0.0, 0.0)) # B 点头±30°
    phase(4.0, lambda u: (0.0, np.deg2rad(60)*np.sin(2*np.pi*0.4*u), 0.0)) # C 摇头±60°
    phase(3.0, lambda u: (0.0, 0.0, np.deg2rad(30)*np.sin(2*np.pi*0.5*u))) # D 歪头±30°
    phase(3.0, lambda u: (np.deg2rad(min(70, 70*u/1.5)), 0.0, 0.0))        # E 低头70°保持
    rows = []
    for (tt,(nod, shake, tilt)) in seg:
        # 内旋 Y(shake)→X(nod)→Z(tilt), 轴为 head 自身轴
        R_rel = Ry(shake) @ Rx(nod) @ np.array([[np.cos(tilt),-np.sin(tilt),0],[np.sin(tilt),np.cos(tilt),0],[0,0,1]])
        R_WH = R_WH0 @ R_rel
        rows.append((tt, R_WH, nod, shake, tilt))
    return rows

def sensors_from_traj(rows, noise=True, seed=7):
    rng = np.random.default_rng(seed)
    out = []
    prev_R = None; prev_t = None
    for (t, R_WH, nod, shake, tilt) in rows:
        R_WP = R_WH @ R_HP          # phone→world
        acc_w = np.array([0,0,G])    # 静态: 仅重力反作用(忽略线加速度)
        acc_p = R_WP.T @ acc_w
        mag_p = R_WP.T @ M_WORLD
        if prev_R is None:
            gyro_p = np.zeros(3)
        else:
            dRot = prev_R.T @ R_WP   # 增量旋转(体坐标系)
            ang = np.arccos(np.clip((np.trace(dRot)-1)/2, -1, 1))
            if ang < 1e-9: gyro_p = np.zeros(3)
            else:
                axis = np.array([dRot[2,1]-dRot[1,2], dRot[0,2]-dRot[2,0], dRot[1,0]-dRot[0,1]])/(2*np.sin(ang))
                gyro_p = axis * ang / (t - prev_t)
        prev_R, prev_t = R_WP, t
        if noise:
            acc_p = acc_p + rng.normal(0, 0.05, 3)
            gyro_p = gyro_p + rng.normal(0, 0.002, 3) + np.array([0.01,-0.008,0.005])  # 噪声+零偏
            mag_p = mag_p + rng.normal(0, 0.4, 3)
        out.append(dict(t=t, acc=acc_p, gyro=gyro_p, mag=mag_p, gt=(np.rad2deg(nod), np.rad2deg(shake), np.rad2deg(tilt))))
    return out

if __name__ == "__main__":
    rows = make_traj()
    data = sensors_from_traj(rows)
    print("samples:", len(data))
    print("直立时手机系加速度(应显示安装方向):", np.round(data[150]['acc'],2))
