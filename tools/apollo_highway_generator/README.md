# ApolloHighway_1km

独立生成 CARLA 0.9.15 可加载的 1 km、单向三车道 OpenDRIVE 地图；在 Apollo 10.0 容器中还可从同一 `RoadModel` 生成 HD Map 文件。`docs/apollo_map_adapter_design.md` 记录字段映射和验证边界。

## 生成

在本目录执行（仅需 Python 标准库，Python 3.7+）：

```bash
python3 -m apollo_highway_generator.cli \
  --config configs/highway_1km.json \
  --output output/highway_1km
python3 -m unittest discover -s tests -v
```

生成目录包含 `ApolloHighway_1km.xodr`、`road_model.json`、`manifest.json` 和 `validation_report.json`。默认只进行离线检查，不连接 CARLA。

## 坐标与车道

OpenDRIVE 局部坐标中，道路沿 X 正方向，从 `X=0` 到 `X=1000 m`。道路中心是 `Y=0`；参考线在左侧边界 `Y=+5.625 m`。三条同向车道都在参考线右侧：

| 逻辑车道 | OpenDRIVE ID | 中心 Y | 用途 |
| --- | ---: | ---: | --- |
| L1 | -1 | +3.75 m | 左侧 |
| L2 | -2 | 0 m | 中间 |
| L3 | -3 | -3.75 m | 右侧 |

相邻车道间为虚线；两侧外边界为实线。`geoReference` 故意省略，因为这张地图没有真实地理基准。CARLA 使用左手系，运行检查以 CARLA Waypoint 实际坐标和方向为准。

## CARLA 独立实例验证

`generate_opendrive_world()` 会替换所连接服务端的当前 World。只在独立端口的 CARLA 服务端运行以下命令，**不要连接现有 Bridge 使用的 2000 端口**：

```bash
python3 tools/carla_smoke_test.py --xodr output/highway_1km/ApolloHighway_1km.xodr
python3 tools/carla_smoke_test.py --xodr output/highway_1km/ApolloHighway_1km.xodr \
  --apply --host 127.0.0.1 --port 2100 --report output/highway_1km/carla_validation_report.json
```

第一个命令只作离线检查；第二个命令会加载新 World，但不会调用 `world.tick()`。需先启动专用 CARLA 0.9.15 服务端并确保 Python 环境安装了相同版本的 `carla` 包。

2026-12-08 已在工作站专用 2100 端口完成实际加载验证，结果见 [`output/highway_1km/carla_world_report.json`](output/highway_1km/carla_world_report.json)：CARLA 0.9.15 识别三条 Driving 车道，201 个位置/车道的检查通过，中间车道允许双向变道。专用测试实例随后关闭，测试未连接 2000 端口。因本图没有真实地理参考，CARLA 会提示使用默认 georeference；该提示不影响本次道路解析与 World 加载结果，也不代表 GNSS 地理定位已经验证。

后续核对时，工作站 Bridge 的 `town` 和 Orin 的 `--map_dir` 配置均已指向 `Straight`；本项目没有改动这些运行配置。使用本项目的新地图需要另行安排隔离联调。

## Apollo HD Map

在 Apollo 10.0 容器中，以**新目录**运行：

```bash
bash /apollo_workspace/tools/apollo_highway_generator/tools/generate_apollo_maps.sh \
  /apollo/data/map_data/apollo_highway_1km_test
```

脚本从已编译的 Apollo protobuf 自动定位 Python 模块，生成 `base_map.txt/bin`，再调用 Apollo 自带的 `bin_map_generator`、`topo_creator` 和 `sim_map_generator`，最后检查三条车道、四条变道边及地图文件内容。输出目录必须是此前不存在的 `/apollo/data/map_data/apollo_highway_*` 路径。运行不会切换全局 `--map_dir`，也不会启动 Routing、Planning 或 Bridge。

[`output/highway_1km/apollo_validation_report.json`](output/highway_1km/apollo_validation_report.json) 是本次 Orin 独立目录验证报告；它证明 Apollo 地图文件和路由图可读、可检查，尚不等于 Apollo 自动驾驶链路已在新地图上运行。

## 设计依据

- [CARLA 0.9.15 OpenDRIVE standalone mode](https://carla.readthedocs.io/en/0.9.15/adv_opendrive/)
- [CARLA 0.9.15 地图与 Waypoint API](https://carla.readthedocs.io/en/0.9.15/core_map/)
- [ASAM OpenDRIVE 车道方向与编号](https://publications.pages.asam.net/standards/ASAM_OpenDRIVE/ASAM_OpenDRIVE_Specification/v1.8.1/specification/11_lanes/11_02_lane_groups.html)（所用 1.4 规则在该版本中仍标注为 1.4）

