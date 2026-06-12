#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
head_pose_eskf.py — 头戴场景姿态算法(修正版)

保留 imu_server.py 中 ESKFFilter 的全部估计内核(RK4 四元数积分、
陀螺零偏在线估计、加计/磁强度自适应门控、磁力计 yaw-only 标量更新),
只替换输出端:

原管线问题(实测):
  filter 欧拉角 → transform_orientation 线性重映射
  1) 组合运动(边点头边摇头)时欧拉分支切换 → 90° 单帧跳变
  2) 仰头80° 实际只报 -10°(70° 误差) —— 线性角度重映射只在恒等姿态邻域成立
  3) yaw ±180° 回绕 → 模型瞬转
  4) (mahony/complementary) 3D 磁修正被磁倾角污染 → 摇头串扰 30°+

本算法:
  q_WH(ESKF四元数, head系) → q_rel = q_ref⁻¹ ⊗ q_WH (相对"看正前"参考)
  → 按头部语义内旋 Y(shake)→X(nod)→Z(tilt) 提取角度
  → 同时输出 q_rel 供四元数直接渲染(无任何欧拉中转, 无跳变)

约定(head 系: x=右耳, y=头顶, z=面朝前):
  nod   点头, 绕 x, 低头为正
  shake 摇头, 绕 y, 右转为正
  tilt  歪头, 绕 z, 右耳向上(头向左歪)为正
奇异点仅 nod=±90°(完全俯视/仰视, 人体极限边缘), 渲染路径不受影响。
"""
import math
import numpy as np

from imu_server import ESKFFilter


def _quat_conj(q):
    return np.array([q[0], -q[1], -q[2], -q[3]])


def _quat_mult(a, b):
    w1, x1, y1, z1 = a
    w2, x2, y2, z2 = b
    return np.array([
        w1*w2 - x1*x2 - y1*y2 - z1*z2,
        w1*x2 + x1*w2 + y1*z2 - z1*y2,
        w1*y2 - x1*z2 + y1*w2 + z1*x2,
        w1*z2 + x1*y2 - y1*x2 + z1*w2,
    ])


def _quat_to_R(q):
    w, x, y, z = q
    return np.array([
        [1-2*(y*y+z*z), 2*(x*y-w*z),   2*(x*z+w*y)],
        [2*(x*y+w*z),   1-2*(x*x+z*z), 2*(y*z-w*x)],
        [2*(x*z-w*y),   2*(y*z+w*x),   1-2*(x*x+y*y)],
    ])


class HeadPoseESKF(ESKFFilter):
    """ESKF 内核 + 四元数头部姿态输出(替代欧拉线性重映射)。

    用法(与原 OrientationFilter 接口兼容):
        f = HeadPoseESKF()
        f.update(head_acc, head_gyro, head_mag, t)   # 输入仍是轴交换后的 head 系数据
        nod, shake, tilt = f.get_head_angles_degrees()
        q = f.get_relative_quaternion()              # [w,x,y,z] 供渲染
        f.recalibrate()                              # 重新把当前姿态设为"看正前"
    """

    name = "HeadPose-ESKF"

    def __init__(self, **kw):
        super().__init__(**kw)
        self.q_ref = None          # 参考姿态(看正前), ESKF 初始化完成时自动设定
        self.nod = self.shake = self.tilt = 0.0
        self._shake_unwrapped = 0.0
        self._prev_shake = None

    def reset(self):
        super().reset()
        self.q_ref = None
        self.nod = self.shake = self.tilt = 0.0
        self._shake_unwrapped = 0.0
        self._prev_shake = None

    def recalibrate(self):
        """佩戴者看正前方时调用: 当前姿态成为零位。"""
        if self.initialized:
            self.q_ref = self.q.copy()
            self._shake_unwrapped = 0.0
            self._prev_shake = None

    def update(self, acc, gyro, mag, timestamp):
        was_init = self.initialized
        super().update(acc, gyro, mag, timestamp)   # ESKF 内核原样运行

        if not self.initialized:
            return
        if self.q_ref is None and not was_init:
            # ESKF 静止初始化刚完成 → 自动校准(此刻应正看前方)
            self.q_ref = self.q.copy()
            print(f"[HeadPose] 参考姿态已校准(看正前)")

        if self.q_ref is None:
            self.q_ref = self.q.copy()

        # 相对参考的头部旋转(全部在四元数域, 无欧拉中转)
        q_rel = _quat_mult(_quat_conj(self.q_ref), self.q)
        q_rel /= np.linalg.norm(q_rel)
        self._q_rel = q_rel

        # 内旋 Y(shake)→X(nod)→Z(tilt) 分解: R = Ry·Rx·Rz
        R = _quat_to_R(q_rel)
        sin_nod = -R[1, 2]
        sin_nod = max(-1.0, min(1.0, sin_nod))
        self.nod = math.asin(sin_nod)
        if abs(sin_nod) < 0.9999:
            self.shake = math.atan2(R[0, 2], R[2, 2])
            self.tilt = math.atan2(R[1, 0], R[1, 1])
        else:
            # nod=±90° 奇异: shake/tilt 不可分, 保持上一值(渲染走四元数不受影响)
            pass

        # shake 连续化(消 ±180° 回绕跳变)
        if self._prev_shake is not None:
            d = self.shake - self._prev_shake
            if d > math.pi:
                d -= 2 * math.pi
            elif d < -math.pi:
                d += 2 * math.pi
            self._shake_unwrapped += d
        else:
            self._shake_unwrapped = self.shake
        self._prev_shake = self.shake

        # 兼容旧接口: roll/pitch/yaw ← tilt/nod/shake (head 语义)
        self.roll, self.pitch, self.yaw = self.tilt, self.nod, self.shake

    # ---- 新输出接口 ----
    def get_head_angles_degrees(self):
        """(nod 点头, shake 摇头, tilt 歪头) in degrees, shake 为连续角。"""
        return (math.degrees(self.nod),
                math.degrees(self._shake_unwrapped),
                math.degrees(self.tilt))

    def get_relative_quaternion(self):
        """相对参考姿态的四元数 [w,x,y,z](head→参考系), 供 3D 渲染直接使用。"""
        return getattr(self, '_q_rel', np.array([1.0, 0, 0, 0])).copy()


class HeadPoseESKF2(HeadPoseESKF):
    """在 HeadPoseESKF 基础上修复 ESKF 磁更新的定义不一致:
    原: y = heading_meas - euler_yaw   (两种 yaw 定义, 仅平放姿态等价)
    现: y = mag_heading_ref - heading_meas (同一罗盘航向定义闭环, 任意姿态自洽)
    做法: 调父类 update 前暂时置 mag_heading_ref=None 跳过父类磁更新,
          之后执行修正版标量更新(结构与父类一致: 世界z轴雅可比+自适应门控)。
    """
    name = "HeadPose-ESKF2"

    def update(self, acc, gyro, mag, timestamp):
        if not self.initialized:
            HeadPoseESKF.update(self, acc, gyro, mag, timestamp)
            return

        saved_ref = self.mag_heading_ref
        self.mag_heading_ref = None
        HeadPoseESKF.update(self, acc, gyro, mag, timestamp)
        self.mag_heading_ref = saved_ref

        if self.mag_heading_ref is None:
            return
        mag_vec = np.array([mag['x'], mag['y'], mag['z']])
        mag_norm = np.linalg.norm(mag_vec)
        if mag_norm < 1e-6:
            return

        if self.mag_ref_norm is not None:
            err = abs(mag_norm / self.mag_ref_norm - 1.0)
        else:
            err = 0.0
        if err < self.mag_gate:
            r_scale = 1.0
        elif err < self.mag_gate * 3:
            r_scale = 1.0 + 30.0 * (err - self.mag_gate)
        else:
            return

        R = self._quat_to_rotation_matrix(self.q)
        m_world = R @ (mag_vec / mag_norm)
        horiz = math.hypot(m_world[0], m_world[1])
        if horiz < 0.15:
            return
        heading_meas = math.atan2(-m_world[1], m_world[0])

        y = heading_meas - self.mag_heading_ref
        y = (y + math.pi) % (2 * math.pi) - math.pi

        h = np.zeros(6); h[0:3] = R.T @ np.array([0.0, 0.0, 1.0])
        H = h.reshape(1, 6)
        Rm = np.array([[self.R_mag_yaw * r_scale]])
        S = H @ self.P @ H.T + Rm
        K = (self.P @ H.T) / S[0, 0]
        dx = (K @ np.array([y])).flatten()

        dq = self._rotvec_to_quat(dx[0:3])
        self.q = self._quat_mult(self.q, dq)
        self.q /= np.linalg.norm(self.q)
        self.bias_gyro = np.clip(self.bias_gyro + dx[3:6], -0.5, 0.5)
        self.P = (np.eye(6) - K @ H) @ self.P
        self.P = (self.P + self.P.T) / 2

        self.mag_heading_ref += self.mag_ref_adapt_rate * y
        self.mag_heading_ref = (self.mag_heading_ref + math.pi) % (2*math.pi) - math.pi
        self.mag_ref_norm += 0.001 * (mag_norm - self.mag_ref_norm)

        # 用修正后的 q 重算输出端
        q_rel = _quat_mult(_quat_conj(self.q_ref), self.q)
        q_rel /= np.linalg.norm(q_rel)
        self._q_rel = q_rel
        Rr = _quat_to_R(q_rel)
        s = max(-1.0, min(1.0, -Rr[1, 2]))
        self.nod = math.asin(s)
        if abs(s) < 0.9999:
            self.shake = math.atan2(Rr[0, 2], Rr[2, 2])
            self.tilt = math.atan2(Rr[1, 0], Rr[1, 1])


class World3DESKF(HeadPoseESKF2):
    """3D 定姿模式(PHONE mode 用, 不做任何轴交换/安装假设):

    摆放协议(精确定义世界系):
      手机【平放桌面, 屏幕朝上, 顶边指向你的正前方】静止 ~1 秒完成初始化,
      该时刻即定义世界系:  X=手机右(你的右手边)  Y=手机顶边(正前)  Z=垂直桌面朝上
    之后任意拿起/旋转, 输出均为相对该世界系的姿态:
      roll  = 绕X (顶边抬起为正)
      pitch = 绕Y (左边抬起为正)
      yaw   = 绕Z (俯视逆时针为正)
    平放恰为 ESKF 设计零位 → 初始化无奇异; 内部全四元数, 任意翻转稳定。
    注意: 仅 pitch≈±90°(长边竖直)时三个显示角数值会退化(姿态本身仍正确)。
    """
    name = "World3D"

    def update(self, acc, gyro, mag, timestamp):
        super().update(acc, gyro, mag, timestamp)
        if not self.initialized or self.q_ref is None:
            return
        # 直接用相对四元数的 ZYX 欧拉(roll绕X, pitch绕Y, yaw绕Z)
        q_rel = getattr(self, '_q_rel', None)
        if q_rel is not None:
            self.roll, self.pitch, self.yaw = self._quaternion_to_euler(np.asarray(q_rel))
