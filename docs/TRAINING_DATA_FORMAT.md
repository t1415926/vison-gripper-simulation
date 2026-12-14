# 训练数据导出格式（visual-gripper-waypoint-labels-v2）

本说明对照实际13视角训练HDF5、manifest及Dataset读取逻辑核实。仓库不上传训练轨迹、checkpoint或人工筛选结果。`start.sh`生成的预览NPZ/视频仅用于检查环境，**不是完整训练数据导出器**；它没有示范未来轨迹，不能把idle动作当成功示范。

## 1. 文件组织

每条源轨迹、每个相机视角对应一个episode。推荐将RGB、mask和标签合并写入同一HDF5，也支持保留旧观测文件并增加独立sidecar：

```text
export/
  episodes/train/<source-id>-v0.h5
  episodes/val/<source-id>-v0.h5
  episodes/test/<source-id>-v0.h5
  sidecars/...                         # 可选，新增mask或标签不修改旧文件
  training-manifest.json
  normalization.json
  provenance/scene-config.json
  provenance/views.json
```

设该轨迹有 **T次控制转移**、**T+1帧状态观测**；H=W=256是当前训练尺寸，future horizon=20，控制频率20Hz（未来20步约1秒）。不同图像尺寸必须连同K、mask、manifest一起更新，不可以只改RGB大小。

## 2. 观测字段

| HDF5路径 | shape | dtype | 含义/单位 |
| --- | --- | --- | --- |
| `observations/wrist_rgb` | `[T+1,H,W,3]` | uint8 | RGB通道顺序，0..255，左上角为图像原点 |
| `observations/wrist_mask` | `[T+1,H,W]` | uint8 | 目标可见区域，二值0/1 |
| `observations/wrist_mask_valid` | `[T+1]` | bool | 本次mask采集是否有效，不代表mask非空 |
| `observations/wrist_gripper_mask` | `[T+1,H,W]` | uint8 | 两根手指visual geom可见像素的并集，0/1 |
| `observations/wrist_gripper_mask_valid` | `[T+1]` | bool | 夹爪mask采集有效性 |
| `observations/T_base_cam` | `[T+1,4,4]` | float32 | 相机到机器人base的齐次变换，平移米 |
| `observations/gripper_qpos` | `[T+1,2]` | float32 | 两指仿真关节读数，米；不是左右指尖间物理开口宽度 |
| `observations/sim_time` | `[T+1]` | float64 | 状态时刻，秒 |
| `observations/wrist_sim_time` | `[T+1]` | float64 | RGB/mask对应时刻，必须与sim_time逐帧一致 |
| `actions/control` | `[T,7]` | float32 | 原始归一化base系OSC位姿增量＋夹爪命令，用于闭合标签和来源核验，不是waypoint位姿标签 |

三个图像必须来自同一次物理状态、同一个相机配置。渲染RGB和segmentation之间不能step模拟器。mask有效但全零可表示实体被完全遮挡/离开画面；无效采集必须报错或隔离，不能静默补零。缺失文件也不能当有效空mask。

夹爪只取 `gripper0_right_finger1_visual`、`gripper0_right_finger2_visual`，通过mjOBJ_GEOM类型和实际geom ID联合筛选；ID由名称解析，不假设每个模型都是71/74。不要包括hand、腕部或整臂。目标与夹爪mask独立保存，不能预先合并。

## 3. 几何及监督字段

`T_A_B`表示把B系坐标转换到A系，使用列向量：`p_A=T_A_B @ [p_B,1]`。相机空间采用 **MuJoCo/OpenGL**：x向右、y向上、沿-z看前方；图像像素v向下。不能把它当OpenCV的y向下/z向前相机空间。

| HDF5路径 | shape | dtype | 含义 |
| --- | --- | --- | --- |
| `geometry/K` | `[3,3]` | float32 | 当前视角固定内参；像素中心坐标0..W-1/0..H-1，主点通常((W-1)/2,(H-1)/2) |
| `geometry/T_CG` | `[4,4]` | float32 | 刚性夹爪参考系G到相机C的手眼变换，本数据集每view固定 |
| `geometry/T_base_cam` | `[T+1,4,4]` | float32 | 必须与observations同名外参一致 |
| `geometry/T_base_gripper` | `[T+1,4,4]` | float32 | 实际达到的夹爪参考位姿，不是控制器期望位姿 |
| `labels/current_gripper_qpos` | `[T+1,2]` | float32 | 与observations/gripper_qpos逐帧一致 |
| `labels/current_gripper_pose_camera` | `[T+1,6]` | float32 | 当前G相对当前C：xyz米＋旋转向量rotvec弧度 |
| `labels/waypoint_camera` | `[T,20,6]` | float32 | 未来真实夹爪位姿，xyz米＋rotvec弧度，整个chunk锚定观测时刻相机系 |
| `labels/waypoint_valid` | `[T,20]` | bool | 未来有效步标记，末尾不足20步时屏蔽padding |
| `labels/closure_command` | `[T]` | float32 | 原始actions/control[:,6]，正数表示close；不是当前qpos，不是一次性闭合事件 |
| `labels/closure_command_valid` | `[T]` | bool | 原始闭合命令是否有效 |

**夹爪参考系G的既有约定**：平移来自eef site，旋转来自旧eef BODY orientation；OSC控制site可能不同，执行时需应用固定`T_GS`。新导出不要擅自改成纯site旋转而沿用相同版本名，否则旧标签/控制器将不兼容。

对anchor t和未来k=1..20：

```python
T_Ct_Gfuture = np.linalg.inv(T_base_cam[t]) @ T_base_gripper[t+k]
waypoint[t,k-1,:3] = T_Ct_Gfuture[:3,3]
waypoint[t,k-1,3:] = scipy.spatial.transform.Rotation.from_matrix(T_Ct_Gfuture[:3,:3]).as_rotvec()
waypoint_valid[t,k-1] = (t+k <= T)
# future第k步由第t+k-1个控制命令推进：
closure_target[t,k-1] = float(closure_command[t+k-1] > 0)
```

所有20步都用`t`的外参，不能分别用`t+k`相机系，也不是相邻动作的delta，不逐步累乘。末尾有效步数`min(20,T-t)`，有效mask必须是连续前缀。padding数值建议零填充，但所有损失、后验attention及统计必须用valid屏蔽。

既有HDF5位姿为6维rotvec。CVAE/6D旋转版本在读取后将旋转矩阵的前两列拼接成6维连续表示；不需为它复制一份HDF5。后验输入可为`[normalized xyz, rotation6D, close_binary]`共10维；未来标签只供训练后验，不进入部署视觉memory。

## 4. 必要属性与sidecar

文件属性至少应记录：

```python
f.attrs['storage_complete'] = True  # 仅所有内容和校验通过后置True
f.attrs['dataset_version'] = 'visual-gripper-waypoint-labels-v2'
f.attrs['camera_convention'] = 'mujoco_opengl'
f.attrs['source_episode_id'] = '<stable-source-id>'
f.attrs['view_id'] = 'V0'
f.attrs['geom_names_json'] = '["gripper0_right_finger1_visual", "gripper0_right_finger2_visual"]'
f.attrs['geom_ids_json'] = '[<actual-id1>, <actual-id2>]'
f.attrs['mask_semantics'] = 'visible union of two finger visual geoms; occlusion retained'
```

还应保留body名称/ID、渲染尺寸和fovy、采集配置摘要、源轨迹摘要、MuJoCo/robosuite版本、seed和重放误差统计。每帧记录state/time及camera关系；不要仅靠seed声称历史轨迹恢复准确。

若观测、夹爪mask、label分三个文件，每个文件都必须有匹配的source_episode_id、view_id和storage_complete。夹爪sidecar需有自己的`observations/T_base_cam`，逐帧核验与源图像及标签一致。合并文件模式下manifest三个path可以指同一个HDF5。

## 5. Manifest与划分

可读例子见`examples/training-manifest-format.json`。它是**字段模板，含占位路径，不是可训练数据集**。实际manifest至少提供：

- `dataset_version`, `manifest_version`, `camera_convention`, `pixel_convention`, `image_hw`, `control_hz`。
- `calibration_by_view`：每个view的K/T_CG。
- `visual_waypoint_provenance.view_ids`和`views_per_source`：声明完整视角集合。
- `multiview_provenance.views`：相机安装偏移、pitch/yaw；建议明确字段，不省略角度符号约定。
- `episodes`：每个source/view一条，含episode_id、source_episode_id、view_id、split、initial_state、transitions、path、gripper_mask_sidecar、visual_waypoint_labels。sidecar索引保留sha256/size；源path也记录文件来源摘要。
- `split_provenance`、`gripper_mask_provenance`、`visual_waypoint_provenance`：分组规则、mask语义、标签坐标与生成来源。

同一源轨迹所有视角必须处于同一split，initial_state分组一致。近邻帧不能随机分到train/val；同一物理轨迹的新视角也不能绕过源轨迹分组进入其它split。生成新版本继承固定划分，不重复随机拆分。

模板用相对路径便于发布；**当前训练Dataset直接打开path，并不会自动按manifest所在目录解析**。启动训练前先用导入工具把所有path解析为实际绝对路径，再计算最终manifest SHA256、训练统计和checkpoint provenance；不要在保存统计后悄悄改manifest路径。

相机内外参在数据中必须保留，供坐标转换、对齐审计和执行使用。是否进入策略取决于模型：Geometry版输入K/T_CG；UV-only版不消费K/T_CG/射线编码。qpos即使保留在文件，也可以将当前状态监督权重设0，它不是默认策略输入。

## 6. 归一化

只使用train split拟合。xyz统计按训练anchor的每一个有效future occurrence计算，即同一未来状态被不同anchor包含时按实际出现次数计数；不能仅对每条轨迹去重后统计，也不能混入val/test。当前qpos按训练观测样本统计，与future occurrence口径不同。

`normalization.json`至少记录`fit_split='train'`、最终manifest_sha256、horizon=20、waypoint mean/std（旧格式6维）、SO(3)旋转均值、current_qpos mean/std/count、闭合正样本数/有效数。xyz/qpos std采用既有实现1e-3下界。旋转损失使用矩阵距离，不按rotvec分量std缩放；mean旋转用于输出偏置初始化。CVAE KL、闭合BCE不使用动作mean/std。

## 7. 导出验收清单

1. 每个观测/几何数组恰好T+1帧，控制/waypoint anchor恰好T帧；尺寸、dtype、数值有限性正确。
2. RGB、目标mask、手指mask、sim_time、T_base_cam逐帧同源；缺失/无效mask显式失败，记录合法空mask率与面积。
3. qpos标签与仿真观测一致；K正确，T_CG与inv(T_base_cam[t])@T_base_gripper[t]一致，容差明确记录。
4. waypoint相机→base回环与未来真实G位姿一致，比较旋转矩阵而非直接比较rotvec跨±pi分量。
5. future k对应状态t+k，closure对应control[t+k-1]；尾部padding不进入统计/后验/损失。
6. 所有视角source分组、initial_state与split一致；唯一episode ID；sha256与storage_complete正确。
7. 保存scene配置、model及资产、初始物理状态、控制器/悬浮驱动来源版本，记录重放误差；仿真真值mask不能宣称可直接用于实机。

当前预览程序不执行上述完整训练导出；扩展采集器时必须遵守这份格式并补充校验，不能把预览`first-observation.npz`重命名为训练数据。
