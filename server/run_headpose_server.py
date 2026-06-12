#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""一键启动: 原 imu_server.py + HeadPoseESKF2, 零改动接入。
   兼容层把 (tilt,nod,shake) 预反演写入 roll/pitch/yaw 字段,
   使原 transform_orientation 线性重映射恰好输出正确头部角度。"""
import json
import sys
from pathlib import Path

import numpy as np

import imu_server as S
from head_pose_eskf import HeadPoseESKF2, World3DESKF

# ---- 安装标定: 存在 mounting_calib.json 则替换硬编码轴交换 ----
_CAL = Path(__file__).resolve().parent / "mounting_calib.json"
if _CAL.exists():
    _R_HP = np.array(json.loads(_CAL.read_text(encoding="utf-8"))["R_HP"], float)

    def _calibrated_transform(acc, gyro, mag):
        def m(v):
            a = _R_HP @ np.array([v["x"], v["y"], v["z"]], float)
            return {"x": float(a[0]), "y": float(a[1]), "z": float(a[2])}
        return m(acc), m(gyro), m(mag)

    S.CoordinateTransformer.transform_sensor_data = staticmethod(_calibrated_transform)
    print(f"[标定] 已加载 {_CAL.name} — 使用实测安装映射(替代默认轴交换)")
else:
    print("[标定] 未找到 mounting_calib.json — 使用默认安装假设(屏幕朝外,USB朝右)")
    print("       如轴向不对, 先运行 calibrate.bat 做 16 秒标定")


class HeadPoseCompat(HeadPoseESKF2):
    name = "HeadPose-ESKF2"

    def update(self, acc, gyro, mag, timestamp):
        super().update(acc, gyro, mag, timestamp)
        if self.initialized:
            # 原管线: head_roll=pitch, head_pitch=-roll, head_yaw=yaw
            # 预反演 → 最终显示 head_roll=tilt(歪头), head_pitch=nod(点头), head_yaw=shake(摇头)
            self.pitch = self.tilt
            self.roll = -self.nod
            self.yaw = self.shake


S.FILTERS['headpose'] = HeadPoseCompat
S.FILTERS['world3d'] = World3DESKF

print()
print("  [world3d 摆放协议] 手机平放桌面+屏幕朝上+顶边指向正前, 静止1秒")
print("  定义世界系: X=手机右  Y=顶边(正前)  Z=朝上 | GUI 请切到 PHONE 模式")
print()

if __name__ == "__main__":
    if '--filter' not in sys.argv:
        sys.argv += ['--filter', 'headpose']
    S.main()
