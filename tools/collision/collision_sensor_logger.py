#!/usr/bin/env python
#
# Collision logging support for CARLA ego vehicle.
#

import csv
import json
import math
import os
import time
from datetime import datetime
from threading import Lock


class CollisionSensorLogger:
    """
    Attach a CARLA collision sensor to the ego vehicle and persist collision events.
    """

    JSON_FIELDS = [
        "event_type",
        "collision_seq",
        "wall_time_unix_ns",
        "wall_time_iso",
        "carla_frame",
        "carla_timestamp_sec",
        "map_name",
        "ego_actor_id",
        "ego_type_id",
        "ego_role_name",
        "other_actor_id",
        "other_type_id",
        "other_role_name",
        "other_semantic_tags",
        "normal_impulse_x",
        "normal_impulse_y",
        "normal_impulse_z",
        "normal_impulse_norm",
        "ego_location_x",
        "ego_location_y",
        "ego_location_z",
        "ego_rotation_roll",
        "ego_rotation_pitch",
        "ego_rotation_yaw",
        "ego_velocity_x",
        "ego_velocity_y",
        "ego_velocity_z",
        "ego_speed_mps",
        "other_location_x",
        "other_location_y",
        "other_location_z",
    ]

    def __init__(self, world, config, logger, node=None):
        self.world = world
        self.config = config or {}
        self.log = logger
        self.node = node
        self.enabled = self._config_value("enable_collision_logger", True)
        self.publish_cyber = self._config_value("collision_publish_cyber", True)
        self.topic = self._config_value("collision_topic", "/apollo/carla/collision")
        self.min_impulse = float(self._config_value("collision_min_impulse", 0.0))
        self.dedup_same_frame_same_other_actor = self._config_value(
            "dedup_same_frame_same_other_actor", False
        )
        self.configured_log_dir = self._config_value(
            "collision_log_dir", "/apollo/data/collision_log"
        )
        self.json_name_template = self._config_value(
            "collision_log_jsonl", "carla_collision_events_{wall_time_iso}.jsonl"
        )
        self.csv_name_template = self._config_value(
            "collision_log_csv", "carla_collision_events_{wall_time_iso}.csv"
        )

        self.sensor = None
        self.ego_vehicle = None
        self.collision_seq = 0
        self._last_dedup_key = None
        self._lock = Lock()
        self.json_file = None
        self.csv_file = None
        self.csv_writer = None
        self.cyber_writer = None
        self.cyber_message_type = None

        self.log_dir = None
        self.json_path = None
        self.csv_path = None

        if not self.enabled:
            self._log_info("Collision logger disabled by config.")
            return

        self._log_info(
            "Collision logger file output will be created on first collision: "
            "dir={}, jsonl={}, csv={}".format(
                self.configured_log_dir,
                self.json_name_template,
                self.csv_name_template,
            )
        )
        self._open_cyber_writer()

    def _config_value(self, key, default=None):
        nested = self.config.get("collision_logger", {})
        if key in self.config:
            return self.config.get(key)
        short_key = key.replace("collision_", "", 1)
        if short_key in nested:
            return nested.get(short_key)
        if key == "enable_collision_logger" and "enable" in nested:
            return nested.get("enable")
        return default

    def _log_info(self, message):
        if self.log:
            self.log.info(message)

    def _log_warning(self, message):
        if self.log:
            self.log.warning(message)

    def _log_error(self, message):
        if self.log:
            self.log.error(message)

    def _ensure_log_files(self, wall_time_iso):
        if self.json_file:
            return

        json_name = self._resolve_log_name(self.json_name_template, wall_time_iso)
        csv_name = self._resolve_log_name(self.csv_name_template, wall_time_iso)

        try:
            self._prepare_log_files(self.configured_log_dir, json_name, csv_name)
        except OSError as err:
            self._close_log_files()
            fallback_dir = os.path.join(os.getcwd(), "data", "log")
            self._log_warning(
                "Cannot open collision log dir {}: {}. Falling back to {}".format(
                    self.configured_log_dir, err, fallback_dir
                )
            )
            self._prepare_log_files(fallback_dir, json_name, csv_name)

        self._log_info(
            "Collision logger file output: jsonl={}, csv={}".format(
                self.json_path, self.csv_path
            )
        )

    def _resolve_log_name(self, template, wall_time_iso):
        if not template:
            return ""
        wall_time_iso_filename = self._format_wall_time_for_filename(wall_time_iso)
        return template.format(
            wall_time_iso=wall_time_iso_filename,
            first_wall_time_iso=wall_time_iso_filename,
        )

    @staticmethod
    def _format_wall_time_for_filename(value):
        try:
            return datetime.fromisoformat(str(value)).strftime("%Y%m%d%H%M%S")
        except ValueError:
            digits = "".join(char for char in str(value) if char.isdigit())
            return digits[:14] if len(digits) >= 14 else digits

    def _prepare_log_files(self, log_dir, json_name, csv_name):
        os.makedirs(log_dir, exist_ok=True)
        self.log_dir = log_dir
        self.json_path = os.path.join(log_dir, json_name)
        self.csv_path = os.path.join(log_dir, csv_name) if csv_name else None

        self.json_file = open(self.json_path, "a", encoding="utf-8")

        if self.csv_path:
            csv_exists = os.path.exists(self.csv_path) and os.path.getsize(self.csv_path) > 0
            self.csv_file = open(self.csv_path, "a", encoding="utf-8", newline="")
            self.csv_writer = csv.DictWriter(self.csv_file, fieldnames=self.JSON_FIELDS)
            if not csv_exists:
                self.csv_writer.writeheader()
                self.csv_file.flush()

    def _close_log_files(self):
        for file_obj in (self.json_file, self.csv_file):
            if file_obj:
                try:
                    file_obj.close()
                except Exception:  # pylint: disable=broad-except
                    pass
        self.json_file = None
        self.csv_file = None
        self.csv_writer = None

    def _open_cyber_writer(self):
        if not self.publish_cyber or not self.node:
            return
        try:
            from google.protobuf.wrappers_pb2 import StringValue

            self.cyber_message_type = StringValue
            self.cyber_writer = self.node.new_writer(self.topic, StringValue, qos_depth=10)
            self._log_info(
                "Collision events will be published to Cyber topic {} as StringValue JSON.".format(
                    self.topic
                )
            )
        except Exception as err:  # pylint: disable=broad-except
            self.cyber_writer = None
            self.cyber_message_type = None
            self._log_warning(
                "Cyber collision topic {} is unavailable: {}. File logs remain enabled.".format(
                    self.topic, err
                )
            )

    def attach_to(self, ego_vehicle):
        if not self.enabled or ego_vehicle is None:
            return

        ego_id = self._safe_get(ego_vehicle, "id")
        if (
            self.sensor is not None
            and self.ego_vehicle is not None
            and self._safe_get(self.ego_vehicle, "id") == ego_id
        ):
            return

        self.detach()
        try:
            import carla

            blueprint = self.world.get_blueprint_library().find("sensor.other.collision")
            try:
                blueprint.set_attribute("role_name", "carla_collision_logger")
            except Exception:  # pylint: disable=broad-except
                pass

            try:
                self.sensor = self.world.spawn_actor(
                    blueprint,
                    carla.Transform(),
                    attach_to=ego_vehicle,
                    attachment_type=carla.AttachmentType.Rigid,
                )
            except TypeError:
                self.sensor = self.world.spawn_actor(
                    blueprint, carla.Transform(), attach_to=ego_vehicle
                )
            self.ego_vehicle = ego_vehicle
            self.sensor.listen(self._on_collision)
            self._log_info(
                "Collision sensor attached to ego vehicle id={}, type_id={}, log_path={}".format(
                    self._safe_get(ego_vehicle, "id"),
                    self._safe_get(ego_vehicle, "type_id", ""),
                    self.json_path or "pending_first_collision",
                )
            )
        except Exception as err:  # pylint: disable=broad-except
            self.sensor = None
            self.ego_vehicle = None
            self._log_error("Failed to attach CARLA collision sensor: {}".format(err))

    def detach_from_ego(self, ego_actor_id):
        if self.ego_vehicle is None:
            return
        if self._safe_get(self.ego_vehicle, "id") == ego_actor_id:
            self.detach()

    def detach(self):
        sensor = self.sensor
        self.sensor = None
        self.ego_vehicle = None
        if sensor is None:
            return
        try:
            if self._safe_get(sensor, "is_listening", False):
                sensor.stop()
        except Exception as err:  # pylint: disable=broad-except
            self._log_warning("Failed to stop collision sensor: {}".format(err))
        try:
            sensor.destroy()
        except Exception as err:  # pylint: disable=broad-except
            self._log_warning("Failed to destroy collision sensor: {}".format(err))

    def is_sensor_actor_id(self, actor_id):
        return self.sensor is not None and self._safe_get(self.sensor, "id") == actor_id

    def destroy(self):
        self.detach()
        with self._lock:
            for file_obj in (self.json_file, self.csv_file):
                if file_obj:
                    try:
                        file_obj.flush()
                    except Exception:  # pylint: disable=broad-except
                        pass
            self._close_log_files()

    def _on_collision(self, event):
        try:
            record = self.build_event_record(event)
            if record["normal_impulse_norm"] < self.min_impulse:
                return

            dedup_key = (
                record["carla_frame"],
                record["other_actor_id"],
            )
            if self.dedup_same_frame_same_other_actor and dedup_key == self._last_dedup_key:
                return
            self._last_dedup_key = dedup_key

            json_line = json.dumps(record, ensure_ascii=False, separators=(",", ":"))
            with self._lock:
                self._ensure_log_files(record["wall_time_iso"])
                if self.json_file:
                    self.json_file.write(json_line + "\n")
                    self.json_file.flush()
                if self.csv_writer and self.csv_file:
                    self.csv_writer.writerow(record)
                    self.csv_file.flush()

            self._publish_cyber(json_line)
            self._log_error(self._format_error_log(record))
        except Exception as err:  # pylint: disable=broad-except
            self._log_error("CARLA_COLLISION logger callback failed: {}".format(err))

    def build_event_record(self, event):
        wall_time_unix_ns = time.time_ns()
        wall_time_iso = datetime.now().astimezone().isoformat()

        actor = self._safe_get(event, "actor")
        other_actor = self._safe_get(event, "other_actor")
        impulse = self._safe_get(event, "normal_impulse")
        ix = self._safe_get(impulse, "x", 0.0)
        iy = self._safe_get(impulse, "y", 0.0)
        iz = self._safe_get(impulse, "z", 0.0)
        impulse_norm = math.sqrt(ix * ix + iy * iy + iz * iz)

        ego_transform = self._safe_call(actor, "get_transform")
        ego_location = self._safe_get(ego_transform, "location")
        ego_rotation = self._safe_get(ego_transform, "rotation")
        ego_velocity = self._safe_call(actor, "get_velocity")
        evx = self._safe_get(ego_velocity, "x", 0.0)
        evy = self._safe_get(ego_velocity, "y", 0.0)
        evz = self._safe_get(ego_velocity, "z", 0.0)
        ego_speed = math.sqrt(evx * evx + evy * evy + evz * evz)

        other_transform = self._safe_call(other_actor, "get_transform")
        other_location = self._safe_get(other_transform, "location")

        with self._lock:
            self.collision_seq += 1
            collision_seq = self.collision_seq

        return {
            "event_type": "CARLA_COLLISION",
            "collision_seq": collision_seq,
            "wall_time_unix_ns": wall_time_unix_ns,
            "wall_time_iso": wall_time_iso,
            "carla_frame": self._safe_get(event, "frame"),
            "carla_timestamp_sec": self._safe_get(event, "timestamp"),
            "map_name": self._get_map_name(),
            "ego_actor_id": self._safe_get(actor, "id"),
            "ego_type_id": self._safe_get(actor, "type_id", ""),
            "ego_role_name": self._actor_attribute(actor, "role_name", ""),
            "other_actor_id": self._safe_get(other_actor, "id"),
            "other_type_id": self._safe_get(other_actor, "type_id", ""),
            "other_role_name": self._actor_attribute(other_actor, "role_name", ""),
            "other_semantic_tags": self._semantic_tags(other_actor),
            "normal_impulse_x": ix,
            "normal_impulse_y": iy,
            "normal_impulse_z": iz,
            "normal_impulse_norm": impulse_norm,
            "ego_location_x": self._safe_get(ego_location, "x"),
            "ego_location_y": self._safe_get(ego_location, "y"),
            "ego_location_z": self._safe_get(ego_location, "z"),
            "ego_rotation_roll": self._safe_get(ego_rotation, "roll"),
            "ego_rotation_pitch": self._safe_get(ego_rotation, "pitch"),
            "ego_rotation_yaw": self._safe_get(ego_rotation, "yaw"),
            "ego_velocity_x": evx,
            "ego_velocity_y": evy,
            "ego_velocity_z": evz,
            "ego_speed_mps": ego_speed,
            "other_location_x": self._safe_get(other_location, "x"),
            "other_location_y": self._safe_get(other_location, "y"),
            "other_location_z": self._safe_get(other_location, "z"),
        }

    def _publish_cyber(self, json_line):
        if not self.cyber_writer or not self.cyber_message_type:
            return
        try:
            self.cyber_writer.write(self.cyber_message_type(value=json_line))
        except Exception as err:  # pylint: disable=broad-except
            self._log_warning("Failed to publish collision event to Cyber: {}".format(err))

    def _format_error_log(self, record):
        return (
            "CARLA_COLLISION seq={collision_seq} frame={carla_frame} "
            "carla_time={carla_timestamp_sec} ego_id={ego_actor_id} "
            "other_id={other_actor_id} other_type={other_type_id} "
            "impulse_norm={normal_impulse_norm:.6f} ego_x={ego_location_x} "
            "ego_y={ego_location_y} speed={ego_speed_mps:.6f}"
        ).format(**record)

    def _get_map_name(self):
        try:
            return self.world.get_map().name
        except Exception:  # pylint: disable=broad-except
            return ""

    @staticmethod
    def _safe_get(obj, attr, default=None):
        if obj is None:
            return default
        try:
            return getattr(obj, attr)
        except Exception:  # pylint: disable=broad-except
            return default

    @staticmethod
    def _safe_call(obj, method, default=None):
        if obj is None:
            return default
        try:
            return getattr(obj, method)()
        except Exception:  # pylint: disable=broad-except
            return default

    @staticmethod
    def _actor_attribute(actor, name, default=""):
        if actor is None:
            return default
        try:
            attributes = actor.attributes
            return attributes.get(name, default)
        except Exception:  # pylint: disable=broad-except
            return default

    @staticmethod
    def _semantic_tags(actor):
        if actor is None:
            return []
        try:
            return list(actor.semantic_tags)
        except Exception:  # pylint: disable=broad-except
            return []
