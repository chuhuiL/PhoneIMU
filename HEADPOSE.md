# HeadPose / World3D — 四元数姿态管线(评测与修正)

针对 [chuhuiL/PhoneIMU](https://github.com/chuhuiL/PhoneIMU) 的头戴场景(手机绑头、屏幕朝外、模拟智能眼镜),实测了原算法管线,定位失效点,并交付修正算法 `HeadPoseESKF2`。

## 一、原管线实测结果(合成头戴轨迹,100Hz,含噪声+陀螺零偏)

管线 = `transform_sensor_data` 轴交换 → 滤波器 → 欧拉角 → `transform_orientation` 线性重映射:

| 测试 | mahony(默认) | eskf | complementary |
|---|---|---|---|
| 静止(直立) | 正常 | 正常 | **yaw 漂 48°** |
| 单轴点头/摇头/歪头 | **摇头时点头通道串入 32°** | 摆幅正常 | 串扰遍地 |
| 点头+摇头**同时** | — | **P 通道 90° 单帧跳变** | — |
| 仰头 80° | — | **只报 -10°(误差 70°)** | 失效 |

### 根因(按严重度)

1. **`transform_orientation` 线性角度重映射在数学上不成立**。欧拉角不能在大角度下线性换轴——它只在恒等姿态邻域近似成立。头戴时基线姿态距滤波器零位(平放 z 朝上)已偏 90°,组合运动触发欧拉分支切换 → 90° 跳变;仰头 80° 时内部欧拉翻分支 → 70° 错报。**这是"在你场景不 work"的主因。**
2. **ESKF 磁更新定义不一致**:`y_heading = heading_meas − current_yaw` 把"罗盘航向"(由旋转矩阵算)与"ZYX 欧拉 yaw"直接相减,两者只在平放姿态等价;头戴姿态下相差约 90°,磁更新会把整个姿态绕世界 z 拉偏一个常量(实测 ≈90°)。只看摆幅看不出来,但绝对朝向是错的。
3. **mahony/madgwick 的 3D 磁修正被磁倾角污染**:室内磁场竖直分量大,3D 矢量修正把误差注入 roll/pitch → 摇头时点头通道串扰 32°。eskf 的 yaw-only 标量更新天然免疫,这是它单轴表现好的原因。
4. yaw ±180° 回绕 → 渲染瞬转。

## 二、修正算法 `head_pose_eskf.py`

**保留你的 ESKF 内核全部**(RK4 四元数积分、零偏在线估计、自适应门控)——内核是好的。只动两处:

- `HeadPoseESKF`(修复 #1 #4):输出端废弃欧拉中转。`q_rel = q_ref⁻¹ ⊗ q_WH`(相对"看正前"校准参考),按头部语义内旋 **Y(shake)→X(nod)→Z(tilt)** 从 q_rel 直接分解;同时提供 `get_relative_quaternion()` 给渲染(全程无欧拉、无跳变)。奇异点仅 nod=±90°(完全俯/仰视,人体极限边缘),且渲染路径不受影响。
- `HeadPoseESKF2`(再修复 #2,**推荐使用**):磁更新改为同一罗盘航向定义闭环 `y = heading_meas − mag_heading_ref`,雅可比 H = Rᵀẑ(注意航向对世界 z 微扰导数为 −1,符号已校),保留强度门控与参考慢自适应,新增磁场近竖直时跳过(水平分量 <0.15 不可观)。

### 修正后实测(同一套轨迹)

| 测试 | nod RMS | shake RMS | tilt RMS | 峰值误差 |
|---|---|---|---|---|
| 静止 | 0.04° | 0.03° | 0.02° | 0.09° |
| 点头±30° | 0.09° | 0.03° | 0.02° | 0.10° |
| 摇头±60° | 0.08° | 0.06° | 0.06° | 0.11° |
| 歪头±30° | 0.10° | 0.05° | 0.02° | 0.12° |
| 低头70°保持 | 0.13° | 0.02° | 0.01° | 0.15° |
| **点头+摇头同时** | 0.08° | 0.05° | 0.04° | **0.11°**(原 90° 跳变) |
| **仰头80°** | 0.12° | 0.08° | 0.03° | **0.12°**(原误差 70°) |
| 仰头80°+摇头 | 0.12° | 0.29° | 0.19° | 0.42° |

无任何单帧跳变(此前报告的 34° 跳变是合成轨迹相位边界不连续的测试伪影,滤波器单帧内精确跟随了真值阶跃)。

## 三、接入 imu_server.py(3 处小改)

```python
# 1. import
from head_pose_eskf import HeadPoseESKF2

# 2. 注册
FILTERS['headpose'] = HeadPoseESKF2

# 3. handle_client 中 HEAD 模式下跳过 transform_orientation:
if hasattr(self.filter, 'get_head_angles_degrees'):
    pitch, yaw, roll = self.filter.get_head_angles_degrees()  # nod, shake, tilt
    # 渲染建议直接用 self.filter.get_relative_quaternion()
else:
    ...原有 transform_orientation 路径...
```

启动:`python imu_server.py --filter headpose`(HEAD 模式)。佩戴好、看正前方静止约 0.5s 完成自动校准;按需调 `f.recalibrate()` 重新归零。

## 四、使用注意

- 数据流仍走你原来的 `transform_sensor_data` 轴交换(算法输入 = head 系 9 轴),手机 App 端零改动。
- shake 输出做了连续化(unwrap),不会 ±180° 瞬跳;转身一整圈会累计 360°。
- 磁场被门控长时间拒绝(强磁干扰环境)时 shake 退化为陀螺积分,会缓慢漂移——属传感器物理极限,门控放行后自动收敛。
- `server/tests_headpose/` 内含合成数据生成器与全部评测脚本(`synth.py` / `run_theirs.py` 复现原管线问题 / `eval_fixed.py` 验证修正),将 `imu_server.py` 拷到同目录即可运行。


## 五、World3D 模式(任意摆放 3D 定姿,推荐)

不做任何安装假设,用**规定摆放**精确定义世界系:

1. `run_world3d.bat`(或 `python run_headpose_server.py --filter world3d`),GUI 切到 **PHONE** 模式
2. 手机**平放桌面、屏幕朝上、顶边指向正前**,App 连接后静止 1.5s 完成初始化+定零
3. 该时刻定义:X=手机右,Y=顶边(正前),Z=朝上;之后任意旋转输出相对此系
   (顶边抬起→Roll+,左边抬起→Pitch+,俯视逆时针→Yaw+;实测单轴串扰 ≤0.1°)
4. 重新定零:放回桌面,GUI 切 HEAD 再切回 PHONE(触发重初始化)

## 六、头戴安装标定(headpose 模式用)

`calibrate.bat` → 16 秒三步动作(静止看正前 4s → 点头·先向下 6s → 摇头·先向右 6s),
从数据解出手机系→头部系完整旋转 R_HP(随机安装仿真 50/50 恢复 <3°),
生成 `mounting_calib.json`,`run_headpose.bat` 启动时自动加载替换硬编码轴交换。
该文件与具体安装相关,不入库。

## 启动方式汇总

| 脚本 | 模式 | 用途 |
|---|---|---|
| `run_world3d.bat` | PHONE + world3d | 平放定零,任意 3D 姿态(推荐先用这个验证) |
| `run_headpose.bat` | HEAD + headpose | 头戴语义 nod/shake/tilt(配合标定) |
| `calibrate.bat` | — | 头戴安装轴向标定 |
