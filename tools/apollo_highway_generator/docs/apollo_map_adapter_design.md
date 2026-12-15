# Apollo HD Map 适配与验证

## 当前接入边界

原有 Town04 联调由 CARLA 加载 `Town04`，Apollo 读取对应的 `carla_town04` HD Map 文件；Bridge 传车辆状态和传感器消息，不实时转换地图。截至 2026-12-08 本次核对，工作站 Bridge 的 `town` 和 Orin 的 `--map_dir` 配置均已指向 `Straight`。Bridge 的 `main.py` 启动时调用 `client.load_world(settings.yaml 中的 town)`；因此预先向同一 CARLA 服务端加载新 XODR，会在 Bridge 启动时被替换。本项目只在独立 CARLA 实例和 Orin 独立地图目录分别验证新地图，没有改动上述运行配置。

Apollo 源码证据：

- `modules/common_msgs/map_msgs/map.proto`：`Map`、`Header`、`Projection`。
- `modules/common_msgs/map_msgs/map_lane.proto`：`Lane`、`LaneBoundary`、`LaneSampleAssociation`。
- `modules/common_msgs/map_msgs/map_road.proto`：`Road`、`RoadSection`。
- `modules/map/tools/bin_map_generator.cc`：`base_map.txt` → `base_map.bin`。
- `modules/map/tools/sim_map_generator.cc`：从 base map 生成轻量可视化地图。
- `modules/map/data/README.md`：routing map、sim map 的生成与 `--map_dir` 使用说明。

## RoadModel 到 Apollo protobuf 的字段映射

下表基于当前 Apollo 10.0 protobuf 定义与已实现的 `ApolloMapExporter`。

| RoadModel 数据 | Apollo 10.0 protobuf 目标 | 适配规则 |
| --- | --- | --- |
| `name`, `coordinate_frame` | `Map.header` | 名称写入 `district`；不设置 `projection.proj`，因为没有真实经纬度。Apollo C++ HDMap 查询已在独立地图目录验证。GNSS 与定位仍需另行验证。 |
| `road_id` | `Road.id.id`, `RoadSection.id.id` | 稳定字符串 ID，例如 `road_1`、`road_1_section_0`；三条 lane 的 `RoadSection.lane_id` 指向对应 lane。 |
| `length_m`, `start_x_m`, `end_x_m` | `Lane.length`, `Lane.central_curve` | 每条车道的中心曲线从 X 起点到终点，长度取道路长度。 |
| `lanes[].logical_id`, `opendrive_lane_id` | `Lane.id.id` | 建立确定映射，如 `road_1_lane_0_-1`。Apollo ID 是字符串，不能直接把负整数当 protobuf `Id`。 |
| `lanes[].lane_type` | `Lane.type` | Driving 对应 `Lane.CITY_DRIVING`；道路整体为 `Road.HIGHWAY`。 |
| `lanes[].center_*_xyz_m` | `Lane.central_curve.segment.line_segment.point` | 使用 OpenDRIVE 局部右手系数值；Bridge 发布的 Apollo 位置与该曲线必须对齐。CARLA Waypoint 的 Y 在实测中与 XODR 相反。 |
| `left_boundary_*_xyz_m`, `right_boundary_*_xyz_m` | `Lane.left_boundary.curve`, `Lane.right_boundary.curve` | 每条边界有显式起终点；两条相邻车道的共同边界必须坐标一致。 |
| `inner_marking`, `outer_marking` | `LaneBoundary.boundary_type.types` | 实线映射 `SOLID_WHITE`，虚线映射 `DOTTED_WHITE`；需按 Apollo 左右边界及 CARLA Y 符号关系核对。 |
| `width_m` | `Lane.left_sample`, `Lane.right_sample` | 以中心线为基准，两侧各为 1.875 m。至少有起止采样点，实际应按 Apollo 地图工具要求验证。 |
| `speed_limit_kph` | `Lane.speed_limit` | 单位换成 m/s，即 `speed_limit_kph / 3.6`。 |
| `direction` | `Lane.direction` | 本版三条车道均为 `FORWARD`。 |
| `left_neighbor_id`, `right_neighbor_id` | `Lane.left_neighbor_forward_lane_id`, `right_neighbor_forward_lane_id` | L2 指向 L1 与 L3；两侧车道各指向 L2。 |
| `predecessor_id`, `successor_id` | `Lane.predecessor_id`, `successor_id` | 本版无跨 road 或跨 section 接续，不生成虚假连接。 |

Apollo exporter 已生成 `RoadSection.boundary` 的四边形和 `Lane.left_road_sample`、`right_road_sample`。Apollo C++ `map_xysl` 已查询三条车道，`topo_creator` 已生成三节点、四条变道边的路由图。Routing 服务端到端请求和 Planning 行驶尚未测试。

## 已实现的文件生成路径

1. `ApolloMapExporter` 在 Apollo 容器中导入 Apollo 自己生成的 `map_pb2`，从 `RoadModel` 写出 `base_map.txt/bin`。因此无需把普通 CARLA XODR 改名传给 Apollo 扩展 XML 解析器。
2. `bin_map_generator` 从 `base_map.txt` 重新生成 `base_map.bin`；实际生成的二进制与 Python protobuf 直接序列化的文件 SHA-256 一致。
3. `topo_creator` 与 `sim_map_generator` 生成 `routing_map.bin` 和 `sim_map.bin`；`apollo_map_validate.py` 校验三条车道、几何、宽度、邻接、四条变道边和 L1 到 L3 的图可达性。
4. `map_xysl --map_dir=<独立目录>` 使用 Apollo C++ HDMap 查询 `(500,0)`，得到中间车道 `s=500`、`l=0`、方向 0、左右宽度各 1.875 m。两侧车道也分别查询通过。

`map_xysl` 当前源码的输出函数有一个显示问题：它在打印“Right Boundary”时仍遍历 `left_boundary()`，因此终端中两侧标线可能看似相同。实际 `base_map.bin` 的左右边界类型已由 protobuf 校验器分别检查；无需修改 Apollo 原有代码。

## CARLA 与 Apollo 坐标核对

CARLA 0.9.15 实际加载报告中的 `Waypoint` 与 Apollo `base_map.bin` 的车道中心如下。现有 Bridge 的 `carla_location_to_cyber_point` 把 CARLA 的 Y 取反，所以三条车道在 Apollo 坐标中对齐：

| 车道 | CARLA Waypoint Y | Bridge 转换后 / Apollo 地图 Y |
| --- | ---: | ---: |
| L1 / -1 | -3.75 m | +3.75 m |
| L2 / -2 | 0 m | 0 m |
| L3 / -3 | +3.75 m | -3.75 m |

该核对证明静态地图与 Bridge 的平面坐标变换一致；尚未证明 Apollo 定位模块、规划模块在新 World 上完整运行。

## 下一步仍需联调

1. 在隔离运行环境中选择新 Apollo `--map_dir`，验证 Routing 的真实起终点请求和 Planning 对轨迹的生成；这一步会涉及运行配置，不能把正在运行的进程直接切到新地图。
2. 解决工作站 Bridge 启动时强制 `load_world(settings.town)` 的行为，再让同一个 CARLA World 与 Apollo HD Map 对齐。新 XODR 没有真实地理参考，定位/GNSS 链路应先明确采用局部坐标方案。
