# Vision Gripper Simulation

Panda 双指夹爪的悬浮目标抓取仿真环境，基于 **MuJoCo 3.3.0 / robosuite 1.5.2 / LIBERO**。包含独立启动入口、目标悬浮及接触交互驱动、可见目标/手指 mask、13个训练视角和5个新视角配置。

这是自定义任务，不是原生 LIBERO benchmark。入口只验证仿真启动、物理步进和渲染，不加载策略、不运行训练、不报告抓取成功率。

## 启动

要求 Linux、Python **3.11**、可用的 NVIDIA EGL/OpenGL 渲染环境。NumPy固定 **1.26.4**。

```bash
python3.11 -m venv .venv
.venv/bin/python -m pip install -r environment/requirements-sim.txt
.venv/bin/python -m pip install torch==2.6.0 torchvision==0.21.0 --index-url https://download.pytorch.org/whl/cu126
SIM_PYTHON="$PWD/.venv/bin/python" MUJOCO_EGL_DEVICE_ID=0 ./start.sh --steps 40
```

已有兼容环境可直接指定`SIM_PYTHON=/absolute/path/to/python`。原服务器默认解释器为`/home/Dts/.conda/envs/Dts/bin/python`。依赖源码和资源从本仓库加载，不需要原训练项目。

检查版本：
```bash
SIM_PYTHON="$PWD/.venv/bin/python" ./scripts/python scripts/check_environment.py
```

新视角预览：
```bash
SIM_PYTHON="$PWD/.venv/bin/python" MUJOCO_EGL_DEVICE_ID=0 ./start.sh --view N11 --steps 40
```

`--view`支持V0..V7,N03,N04,N08,N09,N10,N11,N12,N14,N16,N19。`--no-video`可关闭视频。默认输出到本仓库`outputs/scene-时间戳/`，不会覆盖已有结果。

输出包括`preview.mp4`、首末帧、RGB/两类mask、`initial-state.npy`、完整场景配置、`model-portable.xml`及其`assets/`。启动时会实际重新编译portable XML，检查相对资源路径。

## 组成

| 路径 | 作用 |
| --- | --- |
| `start.sh` | 一键启动 |
| `scripts/` | 环境检查、路径配置、场景运行和导出 |
| `examples/suspended-grasp.json` | 来自真实测试场景的目标、机器人、干扰物和悬浮参数 |
| `examples/views-18.json` | 18个相机安装视角、内参和手眼外参 |
| `vision_arm/sim.py` | 仿真基础接口、Panda/OSC控制约定 |
| `vision_arm/data_generation/` | 场景、悬浮、交互、mask和验收组件 |
| `vision_arm/act_sam/waypoint_acceptance.py` | 无辅助稳定抓持0.4秒的验收逻辑 |
| `configs/scenes/` | BDDL场景定义 |
| `third_party/LIBERO/` | LIBERO源码及本任务需要的场景/纹理资源 |
| `vendor/robosuite/` | robosuite源码、Panda/夹爪及所需模型资源 |
| `environment/` | 实测版本和依赖清单 |
| `docs/COMPONENTS.md` | 悬浮、物理、控制、mask细节 |
| `docs/INSTALL.md` | 安装、迁移及版本要求 |
| `docs/TRAINING_DATA_FORMAT.md` | 训练数据导出字段、坐标与20步监督标签约定 |
| `examples/training-manifest-format.json` | 导出manifest模板（占位值需替换） |
| `docs/VERIFICATION.md` | 发布副本实际启动验证 |
| `MANIFEST.sha256` | 静态文件校验清单 |

## 目标悬浮和控制

示例目标为Box，`target_size=[0.018,0.018,0.018]`是半尺寸，边长约3.6cm。目标参考位置静止，另有运动干扰物。修改`examples/suspended-grasp.json`副本后，用`--config`选择。

`suspension_driver.py`在每个MuJoCo子步施加受限力/力矩，`interaction.py`管理接触、捕获确认、辅助渐退和释放。`gravity_assistance=false`不意味着目标从reset起没有悬浮外力；抓持验收要求辅助真正退出。完整任务验收是连续无辅助稳定抓持0.4秒，不要求搬运。XML本身不包含这套Python状态机，完整复现需要本仓库代码。

Panda控制频率20Hz，物理步长0.002秒，base系OSC_POSE achieved模式。启动示例执行打开夹爪、零位姿增量，不能视为主动抓取。图像256×256；RGB、目标mask及两根手指mask在同一仿真状态渲染。手指mask不包含手掌/腕部。

## 为什么精简

完整工作副本约1.2GB：robosuite约530MB、LIBERO约428MB、重复导出结果约173MB。发布版排除其它机器人mesh、无关LIBERO物体/场景资源、基准数据、测试视频和重复XML资源、缓存、训练代码及工作区记录；保留实际运行依赖。原服务器完整目录未删除。

资源筛选依据实际启动的文件访问，以及编译后MuJoCo模型引用的mesh/texture。保留全部必要Python模块以支持上游的提前导入。**精简版支持本文Panda/悬浮场景，不承诺其它机器人或全部LIBERO任务可用。** 修改为未打包的物体/场景时需要补充对应资源和重新验证。

## 复现与许可

当前服务器已验证启动、mask、物理步进；同配置重复运行初始状态和首帧一致，portable XML换目录重新编译通过。其它机器安装依赖后需重跑smoke，不保证跨GPU/引擎版本逐像素、逐浮点一致。MuJoCo状态不包含悬浮状态机和控制器全部内部状态，中途恢复不能只依赖qpos/qvel。

保留第三方许可，见`THIRD_PARTY_NOTICES.md`。本仓库不包含训练数据、checkpoint、完整Conda环境或NVIDIA驱动。
