#!/bin/bash

# ==========================================
# 打印带颜色的信息，方便观察执行过程
# ==========================================
print_info() { echo -e "\e[32m[INFO] $1\e[0m"; }
print_warn() { echo -e "\e[33m[WARN] $1\e[0m"; }

# ==========================================
# 步骤 1：从车辆标定目录同步 sensor_meta（持久化源头）
# ==========================================
print_info "开始处理 Step 1: sensor_meta.pb.txt"
VEHICLE_SENSOR_META="/apollo_workspace/modules/calibration/data/mkz_example/sensor_meta.pb.txt"
FILE1="/apollo_workspace/modules/perception/data/conf/sensor_meta.pb.txt"
LINK1="/apollo/modules/perception/data/conf/sensor_meta.pb.txt"
PERCEPTION_PARAMS_SRC="/apollo_workspace/modules/calibration/data/mkz_example/perception_params"
PERCEPTION_PARAMS_DST="/apollo_workspace/modules/perception/data/params"
LINK_PARAMS="/apollo/modules/perception/data/params"

if [ ! -f "$VEHICLE_SENSOR_META" ]; then
    print_warn "车辆标定源文件不存在: $VEHICLE_SENSOR_META"
else
    mkdir -p "$(dirname "$FILE1")"
    cp -f "$VEHICLE_SENSOR_META" "$FILE1"
    print_info "已从车辆标定目录复制 sensor_meta: $VEHICLE_SENSOR_META -> $FILE1"
fi

rm -f "$LINK1"
ln -s "$FILE1" "$LINK1"
print_info "软链接已建立: $LINK1 -> $FILE1"

if [ -d "$PERCEPTION_PARAMS_SRC" ]; then
    mkdir -p "$PERCEPTION_PARAMS_DST"
    cp -f "$PERCEPTION_PARAMS_SRC"/* "$PERCEPTION_PARAMS_DST/"
    rm -f "$LINK_PARAMS"
    ln -s "$PERCEPTION_PARAMS_DST" "$LINK_PARAMS"
    print_info "已同步相机内参目录: $PERCEPTION_PARAMS_SRC -> $PERCEPTION_PARAMS_DST"
fi


# ==========================================
# 步骤 2：处理 radar_front_extrinsics.yaml
# ==========================================
print_info "开始处理 Step 2: radar_front_extrinsics.yaml"
FILE2="/apollo_workspace/modules/perception/data/params/radar_front_extrinsics.yaml"
LINK2="/apollo/modules/perception/data/params/radar_front_extrinsics.yaml"

mkdir -p "$(dirname "$FILE2")"

# 直接使用单尖括号 (>) 覆盖或创建新文件，写入内容
cat <<EOF > "$FILE2"
child_frame_id: radar_front
transform:
  translation:
    x: 3.5
    y: 0.0
    z: 0.6
  rotation:
    x: 0.0
    y: 0.0
    z: 0.0
    w: 1.0
header:
  seq: 0
  stamp:
    secs: 0
    nsecs: 0
  frame_id: novatel
EOF

rm -f "$LINK2"
ln -s "$FILE2" "$LINK2"
print_info "软链接已建立: $LINK2 -> $FILE2"


# ==========================================
# 步骤 3：处理 velodyne64_novatel_extrinsics.yaml
# ==========================================
print_info "开始处理 Step 3: velodyne64_novatel_extrinsics.yaml"
FILE3_SRC="/apollo_workspace/modules/drivers/lidar/velodyne/params/velodyne64_novatel_extrinsics_example.yaml"
FILE3_DST="/apollo_workspace/modules/drivers/lidar/velodyne/params/velodyne64_novatel_extrinsics.yaml"
LINK3="/apollo/modules/drivers/lidar/velodyne/params/velodyne64_novatel_extrinsics.yaml"

mkdir -p "$(dirname "$FILE3_DST")"

# 检查源样例文件是否存在，存在则复制，否则创建一个空的（防止报错）
if [ -f "$FILE3_SRC" ]; then
    cp "$FILE3_SRC" "$FILE3_DST"
    print_info "已成功复制 $FILE3_SRC 到 $FILE3_DST"
else
    print_warn "源文件 $FILE3_SRC 不存在，仅创建空的 $FILE3_DST"
    touch "$FILE3_DST"
fi

rm -f "$LINK3"
ln -s "$FILE3_DST" "$LINK3"
print_info "软链接已建立: $LINK3 -> $FILE3_DST"


# ==========================================
# 步骤 4：处理 static_transform_conf.pb.txt
# ==========================================
print_info "开始处理 Step 4: static_transform_conf.pb.txt"
FILE4="/apollo_workspace/modules/transform/conf/static_transform_conf.pb.txt"
LINK4="/apollo/modules/transform/conf/static_transform_conf.pb.txt"

mkdir -p "$(dirname "$FILE4")"

# 覆盖并写入新内容
cat <<EOF > "$FILE4"
extrinsic_file {
    frame_id: "novatel"
    child_frame_id: "velodyne64"
    file_path: "modules/drivers/lidar/velodyne/params/velodyne64_novatel_extrinsics.yaml"
    enable: true
}
extrinsic_file {
    frame_id: "localization"
    child_frame_id: "novatel"
    file_path: "modules/localization/msf/params/novatel_localization_extrinsics.yaml"
    enable: true
}
extrinsic_file {
    frame_id: "localization"
    child_frame_id: "imu"
    file_path: "modules/localization/msf/params/imu_localization_extrinsics.yaml"
    enable: true
}
extrinsic_file {
    frame_id: "velodyne64"
    child_frame_id: "front_6mm"
    file_path: "modules/perception/data/params/front_6mm_extrinsics.yaml"
    enable: true
}
extrinsic_file {
    frame_id: "velodyne64"
    child_frame_id: "front_12mm"
    file_path: "modules/perception/data/params/front_12mm_extrinsics.yaml"
    enable: true
}
extrinsic_file {
    frame_id: "novatel"
    child_frame_id: "radar_front"
    file_path: "modules/perception/data/params/radar_front_extrinsics.yaml"
    enable: true
}
EOF

rm -f "$LINK4"
ln -s "$FILE4" "$LINK4"
print_info "软链接已建立: $LINK4 -> $FILE4"


# ==========================================
# 步骤 5：重启 static_transform 以加载新 TF
# ==========================================
print_info "开始处理 Step 5: 重启 static_transform"
if pgrep -f "static_transform.dag" > /dev/null 2>&1; then
    pkill -f "static_transform.dag" 2>/dev/null || true
    sleep 2
    print_info "已停止旧的 static_transform"
fi

nohup cyber_launch start modules/transform/launch/static_transform.launch > /dev/null 2>&1 &
sleep 3
if pgrep -f "static_transform.dag" > /dev/null 2>&1; then
    print_info "static_transform 已重启，可继续启动 localization / perception"
else
    print_warn "static_transform 启动失败，请手动执行："
    print_warn "  cyber_launch start modules/transform/launch/static_transform.launch"
fi

print_info "所有操作执行完毕！"
