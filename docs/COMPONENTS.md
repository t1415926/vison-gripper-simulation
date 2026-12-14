# 组件、目标悬浮和复现边界

## 物理场景

`GraspScene`统一拥有reset/step；每个进程一个独立环境。`cube_scene.py`用LIBERO OffScreenRenderEnv创建Panda＋两指夹爪，并由`suspended_assets.py`配置目标与干扰物。当前悬浮场景移除桌面视觉与碰撞geom，保留背景/地面。Panda7维归一化控制接口的前6维是末端位姿增量，最后一维是夹爪指令。动作不是关节角，也不是直接以米为单位的位置。

`validate_openpi_controller()`保证base系OSC_POSE、achieved模式等约定。控制频率20Hz，MuJoCo步长0.002s。后续waypoint执行器需把观测时刻相机系绝对位姿转成base系，并补偿label夹爪frame与OSC site之间固定变换；不能直接把waypoint数值当7维归一化控制量。

## 本包示例配置

`examples/suspended-grasp.json`保留真实案例的配置。字段单位以实现为准，位置/长度为米，速度m/s，欧拉角字段`*_deg`为度，旋转`origin_orientation`是四元数，顺序由现有解析/驱动定义，不要直接替换为欧拉角。

- `suite=custom_cube`, `task_name=cube_tabletop`, `robot=Panda`：项目自定义悬浮抓取，不是原生LIBERO benchmark成绩。
- `suspension.enabled=true`：加载目标悬浮驱动。
- `target_asset=box`, `target_size=[0.018,0.018,0.018]`：Box半尺寸，示例边长约3.6cm；不同形状必须遵循对应asset语义。
- `origin_position` / `origin_orientation`：目标参考位姿；`reference_frame=robot_base`。
- `motion_type=hover`, `speed_mps=0`：当前目标参考位置静止；可扩展配置注册的运动类型。
- `position_kp/kd`、`orientation_kp/kd`：跟踪刚度/阻尼。
- `max_tracking_force_n=1.5`、`max_gravity_force_n=3`、`max_torque_nm=0.06`：有界驱动力/力矩；`force_rate_nps`等限制变化速率。
- `gravity_assistance=false`：保持原任务配置。物体接触前的悬浮依赖驱动；不应理解为“从reset起完全没有任何外力”。最终验收要求抓持阶段的辅助确实退出，残余力/力矩小于阈值。
- `capture_confirm_s=0.15`、`fade_s=0.05`、`contact_recovery_s`、`release_hysteresis_s`：接触、捕获确认、辅助渐退及恢复时序；实现见`interaction.py`和`suspension_driver.py`。
- `release_behavior=fall`：释放/失去支撑后允许物体掉落，不能用悬浮外力代替抓稳。
- `workspace_lower/upper`和`safety_margin_m`：任务工作空间和安全边界。
- `spatial`：机器人初始位置/朝向/seed、干扰物类型位置与运动。本例干扰物为紫色柱体，`distractor_motion=linear_pingpong_3d`。
- `evaluation_hold_s=0.4`：连续稳定无辅助抓持时间。
- 配置中`transport_distance_m`为继承的旧参数。当前`HoldOnlyAcceptance`不以搬运为成功门槛。完整策略评测会触发`StationaryGraspHold`，抓取后锁定当前已达到的末端位姿；此包启动smoke只发打开夹爪的idle指令，不触发主动抓取。

不要用只保存`qpos/qvel`的方式假定能恢复悬浮交互状态：驱动的阶段、计时器、接触历史、控制器内部目标属于Python状态。严格复现应从相同reset配置/种子开始，并重放已记录动作；任意中途恢复需额外序列化这些状态。

## 渲染与mask

固定状态下依次渲染RGB和segmentation，不推进物理。MuJoCo segmentation同时检查对象类型mjOBJ_GEOM和geom ID。

夹爪mask仅包含`gripper0_right_finger1_visual`、`gripper0_right_finger2_visual`的可见像素；不包括hand、腕支架或整条机械臂。实际ID由每次编译后的名称查询，不能把旧ID写死。目标mask取当前目标的visual geom集合。遮挡自然保留。

视角通过腕部相机安装偏移和旋转实现，和机器人一起运动。`views-18.json`中K/T_CG为标定；新版本策略可能不消费它们，但执行层仍需当前相机到base变换。启动示例额外保存两张mask和相机标定供检查。

## 可移植XML

每次启动生成`model.xml`和`model-portable.xml`。前者是引擎原始模型，可能含本机绝对资源路径；后者把mesh/纹理复制到该运行目录`assets/`，改为相对路径，并移除原compiler meshdir/texturedir前缀。启动器实际用MuJoCo重新编译它，确认资源可解析。`asset-manifest.json`记录来源和SHA256。

XML和初始MuJoCo状态能重建物理模型，但不会自动带上Python悬浮驱动、控制器状态机和验收代码，完整环境必须使用本包启动入口。

## 复现范围

已实测服务器上的启动、渲染、mask、物理步进和portable XML编译。依赖使用现有解释器，源码/资源从本包加载，不访问原项目源码。没有验证其它OS/GPU驱动下的逐像素/浮点完全一致。重放和闭环运行应分别比较初始状态、位姿、接触/力、动作和最终验收，不能仅比较seed。
