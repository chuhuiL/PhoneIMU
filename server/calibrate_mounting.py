#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
calibrate_mounting.py — 引导式安装轴向标定

不假设手机怎么戴。按真实佩戴方式做三个动作, 从数据解出
手机系→头部系的完整旋转 R_HP(含符号), 存入 mounting_calib.json,
run_headpose_server.py 启动时自动加载并替换硬编码轴交换。

原理:
  ① 静止看正前  → 加速度计均值方向 = 头部"上"(+Y_head) 在手机系中的表达
  ② 连续点头(先向下) → 陀螺主轴(PCA) = 头部"右"(+X_head); 起始段符号定向
     (低头 = 绕 +X_head 正旋: y→z, z→-y)
  ③ 连续摇头(先向右) → 陀螺主轴应与 ①的 Y 重合 → 用作一致性校验+符号校验
     (右转 = 绕 +Y_head 正旋: z→x)
  X 对 Y 正交化, Z = X×Y(右手系, Z=面朝前)。

用法: python calibrate_mounting.py   (端口 8765, 手机 App 连接后自动开始)
"""
import asyncio
import json
import math
import time
from pathlib import Path

import numpy as np

try:
    import websockets
except ImportError:
    raise SystemExit("pip install websockets")

PORT = 8765
OUT = Path(__file__).resolve().parent / "mounting_calib.json"

PHASES = [
    (1, 4.0, "保持完全静止, 看正前方(按你的真实佩戴/手持方式)"),
    (2, 6.0, "连续【点头】—— 注意: 第一下先向【下】! 自然幅度往复"),
    (3, 6.0, "连续【摇头】—— 注意: 第一下先向【右】! 自然幅度往复"),
]


# ---------------- 解算 ----------------

def principal_axis(gyro_arr, fs=100.0, onset_thresh=0.5, onset_win=0.35):
    """振荡旋转的主轴(单位向量, 符号由起始运动方向确定) + 纯度(0~1)"""
    G = np.asarray(gyro_arr, float)
    w = np.linalg.norm(G, axis=1)
    above = np.nonzero(w > onset_thresh)[0]
    idx = above[0] if len(above) else int(np.argmax(w))
    n = max(3, int(onset_win * fs))
    onset_mean = G[idx:idx + n].mean(axis=0)

    C = G.T @ G
    evals, evecs = np.linalg.eigh(C)
    e = evecs[:, -1]
    if float(np.dot(e, onset_mean)) < 0:
        e = -e
    purity = float(evals[-1] / max(evals.sum(), 1e-12))
    return e, purity


def solve_mounting(acc_still, gyro_nod, gyro_shake, fs=100.0):
    """返回 (R_HP, report dict)。head_vec = R_HP @ phone_vec"""
    acc_still = np.asarray(acc_still, float)
    a_mean = acc_still.mean(axis=0)
    if np.linalg.norm(a_mean) < 5.0:
        raise ValueError(f"静止段加速度异常 |a|={np.linalg.norm(a_mean):.2f} m/s²")
    Y = a_mean / np.linalg.norm(a_mean)                 # 头上方

    Xr, pur_nod = principal_axis(gyro_nod, fs)          # 头右方(点头轴)
    X = Xr - float(Xr @ Y) * Y                          # 对 Y 正交化
    nx = np.linalg.norm(X)
    if nx < 0.5:
        raise ValueError("点头轴与重力方向过于接近, 动作可能做错(应绕水平轴点头)")
    X /= nx
    Z = np.cross(X, Y)                                  # 头前方(右手系)
    R_HP = np.vstack([X, Y, Z])                         # 行 = head 基向量(手机系表达)

    # 摇头校验
    Sx, pur_shk = principal_axis(gyro_shake, fs)
    cosang = float(np.clip(Sx @ Y, -1, 1))
    shake_misalign = math.degrees(math.acos(abs(cosang)))
    shake_sign_ok = cosang > 0                          # 先向右 ⇒ +Y

    # 点头轴垂直重力程度(理想 90°)
    nod_tilt = math.degrees(math.asin(abs(float(Xr @ Y))))

    report = dict(
        nod_axis_purity=round(pur_nod, 3),
        shake_axis_purity=round(pur_shk, 3),
        nod_axis_offplane_deg=round(nod_tilt, 1),
        shake_vs_up_misalign_deg=round(shake_misalign, 1),
        shake_sign_ok=bool(shake_sign_ok),
    )
    return R_HP, report


AXIS_NAMES = ['x', 'y', 'z']

def describe(R_HP):
    lines = []
    for i, head_name in enumerate(['右耳方向(X)', '头顶方向(Y)', '面朝前(Z)']):
        row = R_HP[i]
        j = int(np.argmax(np.abs(row)))
        sgn = '+' if row[j] > 0 else '-'
        dom = abs(row[j])
        extra = "" if dom > 0.92 else f"  (斜装, 完整系数 {np.round(row,2).tolist()})"
        lines.append(f"  头部{head_name:10} ≈ 手机 {sgn}{AXIS_NAMES[j]} 轴 ({dom*100:.0f}%){extra}")
    return "\n".join(lines)


# ---------------- 引导流程 ----------------

class Guide:
    def __init__(self):
        self.connected = asyncio.Event()
        self.collecting = 0          # 0=不采集, 1/2/3=当前相位
        self.buf = {1: [], 2: [], 3: []}
        self.fs_cnt = 0
        self.fs_t0 = None

    async def handler(self, ws):
        print(f"\n[连接] 手机已接入: {ws.remote_address}")
        self.connected.set()
        try:
            async for msg in ws:
                try:
                    d = json.loads(msg)
                except json.JSONDecodeError:
                    continue
                if d.get('type') != 'imu_data':
                    continue
                if self.fs_t0 is None:
                    self.fs_t0 = time.time()
                self.fs_cnt += 1
                if self.collecting:
                    a = d['accelerometer']; g = d['gyroscope']
                    self.buf[self.collecting].append(
                        ([a['x'], a['y'], a['z']], [g['x'], g['y'], g['z']]))
        except websockets.exceptions.ConnectionClosed:
            print("\n[断开] 手机连接断开")

    async def countdown(self, n, prefix=""):
        for i in range(n, 0, -1):
            print(f"   {prefix}{i} ...", flush=True)
            await asyncio.sleep(1.0)

    async def run(self):
        async with websockets.serve(self.handler, "0.0.0.0", PORT):
            print("=" * 62)
            print("   安装轴向标定  |  端口", PORT)
            print("   手机打开 IMU Transfer → CONNECT → START")
            print("=" * 62, flush=True)
            await self.connected.wait()
            await asyncio.sleep(1.0)

            for pid, dur, desc in PHASES:
                print(f"\n>>> 第 {pid}/3 步: {desc}")
                await self.countdown(3, "准备 ")
                print(f"   【开始】({dur:.0f} 秒)", flush=True)
                self.buf[pid] = []
                self.collecting = pid
                t0 = time.time()
                while time.time() - t0 < dur:
                    await asyncio.sleep(0.25)
                    print(f"   ...{dur - (time.time()-t0):.0f}s ", end='\r', flush=True)
                self.collecting = 0
                n = len(self.buf[pid])
                print(f"\n   完成 ✓ 采集 {n} 帧")
                if n < dur * 30:
                    print("   ⚠ 帧数偏少, 检查手机连接")

                # 静止段质检: 动了就重来
                if pid == 1:
                    g = np.array([b[1] for b in self.buf[1]], float)
                    if np.linalg.norm(g, axis=1).max() > 0.35:
                        print("   ⚠ 静止段检测到运动, 本步重做!")
                        await asyncio.sleep(1.0)
                        return await self._redo_phase1_then_continue()

            self.finish()

    async def _redo_phase1_then_continue(self):
        # 简化: 整个流程重跑
        print("\n========== 重新开始 ==========")
        return await self.run_phases_again()

    async def run_phases_again(self):
        for pid, dur, desc in PHASES:
            print(f"\n>>> 第 {pid}/3 步: {desc}")
            await self.countdown(3, "准备 ")
            print(f"   【开始】({dur:.0f} 秒)", flush=True)
            self.buf[pid] = []
            self.collecting = pid
            t0 = time.time()
            while time.time() - t0 < dur:
                await asyncio.sleep(0.25)
            self.collecting = 0
            print(f"   完成 ✓ 采集 {len(self.buf[pid])} 帧")
        self.finish()

    def finish(self):
        fs = self.fs_cnt / max(time.time() - self.fs_t0, 1e-6)
        acc1 = [b[0] for b in self.buf[1]]
        gyr1 = np.array([b[1] for b in self.buf[1]], float)
        bias = gyr1.mean(axis=0)
        gyr2 = np.array([b[1] for b in self.buf[2]], float) - bias
        gyr3 = np.array([b[1] for b in self.buf[3]], float) - bias

        R_HP, rep = solve_mounting(acc1, gyr2, gyr3, fs=min(fs, 200.0))

        print("\n" + "=" * 62)
        print("标定结果  head_vec = R_HP @ phone_vec")
        print(np.round(R_HP, 4))
        print(describe(R_HP))
        print(f"\n质量: 点头轴纯度={rep['nod_axis_purity']:.2f} (>0.85 好)"
              f" | 摇头轴纯度={rep['shake_axis_purity']:.2f}")
        print(f"      摇头轴 vs 头顶方向偏差={rep['shake_vs_up_misalign_deg']}° (<15° 好)"
              f" | 摇头符号{'✓' if rep['shake_sign_ok'] else '✗ (第一下没向右? 建议重标)'}")
        if rep['shake_vs_up_misalign_deg'] > 20:
            print("⚠ 一致性偏差较大: 动作可能不标准, 建议重新标定")
        OUT.write_text(json.dumps(dict(
            R_HP=R_HP.tolist(), report=rep,
            created=time.strftime('%Y-%m-%d %H:%M:%S'),
        ), ensure_ascii=False, indent=2), encoding='utf-8')
        print(f"\n已保存 → {OUT.name}")
        print("现在可关闭本窗口, 重新启动 run_headpose.bat(会自动加载标定)")
        print("=" * 62)


if __name__ == "__main__":
    try:
        asyncio.run(Guide().run())
    except KeyboardInterrupt:
        pass
