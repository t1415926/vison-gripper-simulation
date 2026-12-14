# 安装和迁移

## 当前服务器

无需安装或修改现有环境。使用根目录README启动命令即可。`SIM_PYTHON`默认指向已验证的Dts解释器。启动器从本包加载LIBERO和robosuite，不需要pip安装这两份源码。

## 其它Linux主机

1. 完整复制本目录（尤其vendor和third_party，不要只复制scripts）。不必携带outputs下历史测试结果，但应保留空outputs目录。建议先检查`sha256sum -c MANIFEST.sha256`。
2. 配置可用NVIDIA驱动/EGL/OpenGL库。该包不安装驱动、不修改服务器服务。`nvidia-smi`可用不等于EGL已配置，运行smoke才是验证。
3. 新建Python3.11环境，安装匹配依赖：

```bash
python3.11 -m venv /your/path/sim-venv
/your/path/sim-venv/bin/python -m pip install -r environment/requirements-sim.txt
# 按PyTorch官方对应CUDA轮子源安装；下面对应当前cu126版本：
/your/path/sim-venv/bin/python -m pip install torch==2.6.0 torchvision==0.21.0 --index-url https://download.pytorch.org/whl/cu126
SIM_PYTHON=/your/path/sim-venv/bin/python MUJOCO_EGL_DEVICE_ID=0 ./scripts/python scripts/run_scene.py --steps 40
```

`environment/requirements-policy.txt`记录来源环境的精确torch构建版本；不支持该CUDA构建的主机需选择兼容轮子并重新验证。MuJoCo物理仿真不要求Torch用GPU，渲染入口默认仍要求EGL。

4. 本发布版只保留模拟依赖清单和关键版本记录，不携带完整Conda环境、pip冻结清单或训练依赖快照。
5. `scripts/python`自动重新生成本目录`.local/libero/config.yaml`，适应新路径，无需修改全局LIBERO配置。

不需要可选的robosuite_models、mink全身IK来启动当前Panda/OSC场景。缺少它们时robosuite会发提示；若以后改机器人或控制器，则需重新检查依赖。没有X显示时部分pynput可选功能可能不可用，此入口不使用键盘监听。

安装命令仅供其它环境重建，本次整理未对现有服务器环境执行pip/conda安装。
