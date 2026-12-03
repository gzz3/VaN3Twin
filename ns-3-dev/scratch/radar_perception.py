#!/usr/bin/env python3
"""
Radar-only perception gRPC server for CARLA.

Phase 1 goal:
  1. CARLA world ticks every 50 ms
  2. Each managed vehicle has one radar sensor
  3. Latest detections are stored in a shared buffer keyed by vehicle id
  4. ns-3 can fetch one vehicle's radar data on demand
"""

import argparse
import math
import os
import random
from collections import defaultdict
import sys
import threading
from concurrent import futures

import carla
import grpc

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "src", "carla", "proto"))
import carla_pb2
import carla_pb2_grpc


class RadarSensor:
    """Wrap one CARLA radar sensor and cache its latest frame."""

    def __init__(self, world, vehicle, config):
        self.vehicle = vehicle
        self.sensor = None
        self.detections = []

        blueprint = world.get_blueprint_library().find("sensor.other.radar")
        blueprint.set_attribute("horizontal_fov", str(config.get("horizontal_fov", 30)))
        blueprint.set_attribute("vertical_fov", str(config.get("vertical_fov", 20)))
        blueprint.set_attribute("range", str(config.get("range", 100)))

        transform = carla.Transform(carla.Location(x=0.5, z=1.5))
        self.sensor = world.spawn_actor(blueprint, transform, attach_to=vehicle)
        self.sensor.listen(self._on_radar_event)

    def _on_radar_event(self, event):
        latest = []
        for det in event:
            latest.append(
                {
                    "velocity": det.velocity,
                    "azimuth": det.azimuth,
                    "altitude": det.altitude,
                    "depth": det.depth,
                }
            )
        self.detections = latest

    def destroy(self):
        if not self.sensor:
            return
        try:
            if self.sensor.is_alive:
                self.sensor.stop()
                self.sensor.destroy()
        except RuntimeError as exc:
            print(f"[CARLA-CLEANUP-WARN] radarDestroy={exc}")
        finally:
            self.sensor = None


class RadarPerceptionManager:
    """Manage vehicle-radar pairs and keep a shared latest-data buffer."""

    CONTROLLED_MULTILANE_ROAD_ID = 40
    CONTROLLED_MULTILANE_SECTION_ID = 0
    CONTROLLED_MULTILANE_LANE_IDS = [-7, -6, -5, -4, -3]

    def __init__(self, world, radar_config):
        self.world = world
        self.radar_config = radar_config
        self.vehicles = {}
        self.radars = {}
        self.buffer = {}
        self.tick_count = 0
        self.spawned_vehicle_ids = set()
        self.first_vehicle_transform = None
        self.spectator_follow_every_tick = False

    @staticmethod
    def _format_location(location):
        return "x={:.2f}, y={:.2f}, z={:.2f}".format(location.x, location.y, location.z)

    @staticmethod
    def _waypoint_section_id(waypoint):
        return getattr(waypoint, "section_id", 0)

    @staticmethod
    def _copy_spawn_transform_from_waypoint(waypoint):
        transform = waypoint.transform
        return carla.Transform(
            carla.Location(
                x=transform.location.x,
                y=transform.location.y,
                z=transform.location.z + 0.30,
            ),
            transform.rotation,
        )

    def build_multilane_spawn_transforms(self, num_vehicles, spacing_m=80.0):
        """Build spawn transforms on a fixed multi-lane Town06 road candidate."""
        carla_map = self.world.get_map()
        sample_distance_m = 2.0
        lane_waypoints = {lane_id: [] for lane_id in self.CONTROLLED_MULTILANE_LANE_IDS}

        for waypoint in carla_map.generate_waypoints(sample_distance_m):
            if waypoint.lane_type != carla.LaneType.Driving:
                continue
            if waypoint.is_junction:
                continue
            if waypoint.road_id != self.CONTROLLED_MULTILANE_ROAD_ID:
                continue
            if self._waypoint_section_id(waypoint) != self.CONTROLLED_MULTILANE_SECTION_ID:
                continue
            if waypoint.lane_id not in lane_waypoints:
                continue
            lane_waypoints[waypoint.lane_id].append(waypoint)

        available_lane_ids = [
            lane_id
            for lane_id in self.CONTROLLED_MULTILANE_LANE_IDS
            if lane_waypoints[lane_id]
        ]
        if len(available_lane_ids) < 2:
            print(
                "[CARLA-SPAWN-WARN] mode=waypoint-multilane result=fallback reason=not-enough-lanes foundLanes={}".format(
                    len(available_lane_ids)
                )
            )
            return []

        for lane_id in available_lane_ids:
            lane_waypoints[lane_id].sort(key=lambda waypoint: waypoint.s)

        lane_count = len(available_lane_ids)
        capacity = 0
        for lane_id in available_lane_ids:
            samples = lane_waypoints[lane_id]
            if not samples:
                continue
            lane_length_m = max(0.0, samples[-1].s - samples[0].s)
            capacity += int(math.floor(lane_length_m / spacing_m))

        print(
            "[CARLA-SPAWN-MODE] mode=waypoint-multilane roadId={} sectionId={} lanes={} spacingM={:.1f} capacityApprox={} requested={}".format(
                self.CONTROLLED_MULTILANE_ROAD_ID,
                self.CONTROLLED_MULTILANE_SECTION_ID,
                ",".join(str(lane_id) for lane_id in available_lane_ids),
                spacing_m,
                capacity,
                num_vehicles,
            )
        )

        transforms = []
        start_margin_m = 8.0
        lane_stagger_m = 20.0  # 相邻车道首辆车的纵向错位
        for index in range(num_vehicles):
            lane_index = index % lane_count
            index_in_lane = index // lane_count
            lane_id = available_lane_ids[lane_index]
            samples = lane_waypoints[lane_id]

            target_s = (
                samples[0].s
                + start_margin_m
                + lane_index * lane_stagger_m
                + index_in_lane * spacing_m
            )
            selected = None
            for waypoint in samples:
                if waypoint.s >= target_s:
                    selected = waypoint
                    break
            if selected is None:
                # 沿该车道的后继路段补足剩余距离；有岔路时不猜测分支。
                successors = samples[-1].next(target_s - samples[-1].s)
                if len(successors) == 1:
                    selected = successors[0]
            if selected is None:
                print(
                    "[CARLA-SPAWN-WARN] mode=waypoint-multilane result=partial reason=lane-too-short laneId={} generated={} requested={}".format(
                        lane_id,
                        len(transforms),
                        num_vehicles,
                    )
                )
                break

            transforms.append(self._copy_spawn_transform_from_waypoint(selected))

        return transforms

    def build_waypoint_spawn_transforms(self, num_vehicles, spacing_m=80.0):
        """Build spawn transforms by walking along a CARLA driving lane."""
        carla_map = self.world.get_map()
        spawn_points = carla_map.get_spawn_points()
        if not spawn_points:
            return []

        multilane_transforms = self.build_multilane_spawn_transforms(num_vehicles, spacing_m)
        if len(multilane_transforms) >= num_vehicles:
            return multilane_transforms[:num_vehicles]

        if carla_map.name.split("/")[-1] == "Town06":
            raise RuntimeError(
                "Town06 multi-lane layout could place only {} of {} vehicles; "
                "check lane length and successor branches.".format(
                    len(multilane_transforms), num_vehicles
                )
            )

        if multilane_transforms:
            print(
                "[CARLA-SPAWN-WARN] mode=waypoint-multilane result=fallback reason=partial availableTransforms={}".format(
                    len(multilane_transforms)
                )
            )

        base_transform = spawn_points[0]
        base_waypoint = carla_map.get_waypoint(
            base_transform.location,
            project_to_road=True,
            lane_type=carla.LaneType.Driving,
        )
        if base_waypoint is None:
            print("[CARLA-SPAWN-MODE] mode=straight-fallback reason=no-driving-waypoint")
            return [
                carla.Transform(
                    carla.Location(
                        x=base_transform.location.x
                        + index * spacing_m * math.cos(math.radians(base_transform.rotation.yaw)),
                        y=base_transform.location.y
                        + index * spacing_m * math.sin(math.radians(base_transform.rotation.yaw)),
                        z=base_transform.location.z,
                    ),
                    base_transform.rotation,
                )
                for index in range(num_vehicles)
            ]

        print(
            "[CARLA-SPAWN-MODE] mode=waypoint-single-lane spacingM={:.1f}".format(
                spacing_m
            )
        )
        print(
            "[CARLA-SPAWN-BASE] location=({}) yawDeg={:.2f} roadId={} laneId={}".format(
                self._format_location(base_waypoint.transform.location),
                base_waypoint.transform.rotation.yaw,
                base_waypoint.road_id,
                base_waypoint.lane_id,
            )
        )

        transforms = []
        current_waypoint = base_waypoint
        used_locations = []
        for _ in range(num_vehicles):
            transform = current_waypoint.transform
            transforms.append(self._copy_spawn_transform_from_waypoint(current_waypoint))
            used_locations.append(transform.location)

            next_waypoints = current_waypoint.next(spacing_m)
            if not next_waypoints:
                break
            current_waypoint = next_waypoints[0]

        if len(transforms) < num_vehicles:
            print(
                "[CARLA-SPAWN-WARN] waypoint path produced {} of {} vehicles; filling from CARLA spawn points".format(
                    len(transforms),
                    num_vehicles,
                )
            )
            for spawn_transform in spawn_points:
                if len(transforms) >= num_vehicles:
                    break
                too_close = any(
                    spawn_transform.location.distance(location) < spacing_m * 0.5
                    for location in used_locations
                )
                if too_close:
                    continue
                transforms.append(spawn_transform)
                used_locations.append(spawn_transform.location)

        return transforms[:num_vehicles]

    def attach_to_existing_vehicles(self):
        actors = self.world.get_actors().filter("vehicle.*")
        for vehicle in actors:
            vid = vehicle.id
            self.vehicles[vid] = vehicle
            self.radars[vid] = RadarSensor(self.world, vehicle, self.radar_config)
            print(f"Attached radar to vehicle {vid}")

    def uniform_spawn_groups(self, num_vehicles, seed):
        """Yield shuffled alternatives per planned position, then spare positions."""
        rng = random.Random(seed)
        lanes = defaultdict(list)
        for wp in self.world.get_map().generate_waypoints(2.0):
            if wp.lane_type == carla.LaneType.Driving and not wp.is_junction:
                lanes[(wp.road_id, wp.section_id, wp.lane_id)].append(wp)

        segments = []
        for key in sorted(lanes):
            segment = []
            for wp in sorted(lanes[key], key=lambda w: w.s):
                if segment and wp.s - segment[-1].s > 3.0:
                    segments.append(segment)
                    segment = []
                segment.append(wp)
            if segment:
                segments.append(segment)

        # One position per 10 m, with alternative waypoints in the same cell.
        cells = []
        weights = []
        for segment in segments:
            row = defaultdict(list)
            for wp in segment:
                row[int((wp.s - segment[0].s) / 10.0)].append(wp)
            cells.append(list(row.values()))
            weights.append(segment[-1].s - segment[0].s + 2.0)
        capacity = sum(map(len, cells))
        if capacity < num_vehicles:
            raise RuntimeError(f"Requested {num_vehicles} vehicles, only {capacity} candidate cells")
        total = sum(weights)
        ideal = [num_vehicles * weight / total for weight in weights]
        counts = [min(int(q), len(row)) for q, row in zip(ideal, cells)]
        tie = [rng.random() for _ in cells]
        for _ in range(num_vehicles - sum(counts)):
            k = max((i for i, row in enumerate(cells) if counts[i] < len(row)),
                    key=lambda i: (ideal[i] - counts[i], tie[i]))
            counts[k] += 1

        planned, spare = [], []
        for row, count in zip(cells, counts):
            chosen = {rng.randrange(j * len(row) // count, (j + 1) * len(row) // count)
                      for j in range(count)}
            for j, cell in enumerate(row):
                rng.shuffle(cell)
                (planned if j in chosen else spare).append(cell)
        rng.shuffle(planned)
        rng.shuffle(spare)
        return planned + spare

    def spawn_vehicles(self, num_vehicles, autopilot=False, traffic_manager=None,
                       spawn_mode="multilane", spawn_seed=42):
        vehicle_blueprints = self.world.get_blueprint_library().filter("vehicle.*")
        if not vehicle_blueprints:
            raise RuntimeError("No vehicle blueprints available")
        uniform = spawn_mode == "uniform-road"
        if uniform:
            groups = self.uniform_spawn_groups(num_vehicles, spawn_seed)
        else:
            groups = [[t] for t in self.build_waypoint_spawn_transforms(num_vehicles)]
        print(f"[CARLA-LAYOUT] mode={spawn_mode} seed={spawn_seed} requested={num_vehicles}")
        occupied = defaultdict(list)
        for group in groups:
            index = len(self.vehicles)
            if index == num_vehicles:
                break
            blueprint = vehicle_blueprints[index % len(vehicle_blueprints)]
            for item in group:
                if uniform:
                    key = (item.road_id, item.lane_id)
                    if any(abs(item.s - s) < 10.0 for s in occupied[key]):
                        continue
                    spawn_transform = self._copy_spawn_transform_from_waypoint(item)
                else:
                    spawn_transform = item
                vehicle = self.world.try_spawn_actor(blueprint, spawn_transform)
                if vehicle is not None:
                    if uniform:
                        occupied[key].append(item.s)
                    break
            else:
                continue

            vid = vehicle.id
            self.vehicles[vid] = vehicle
            self.spawned_vehicle_ids.add(vid)
            if autopilot:
                try:
                    vehicle.set_autopilot(True, traffic_manager.get_port())
                except TypeError:
                    vehicle.set_autopilot(True)
                if traffic_manager is not None:
                    try:
                        traffic_manager.auto_lane_change(vehicle, False)
                        traffic_manager.vehicle_percentage_speed_difference(vehicle, 0.0)
                    except RuntimeError as exc:
                        print(f"[CARLA-AUTOPILOT] vehicleIndex={index} configWarning={exc}")
            else:
                vehicle.set_autopilot(False)

            if self.first_vehicle_transform is None:
                self.first_vehicle_transform = spawn_transform
            self.radars[vid] = RadarSensor(self.world, vehicle, self.radar_config)
            spawn_waypoint = self.world.get_map().get_waypoint(
                spawn_transform.location,
                project_to_road=True,
                lane_type=carla.LaneType.Driving,
            )
            road_id = spawn_waypoint.road_id if spawn_waypoint else "unknown"
            lane_id = spawn_waypoint.lane_id if spawn_waypoint else "unknown"
            print(
                "[CARLA-VEHICLE] id={} index={} roadId={} laneId={} location=({}) yawDeg={:.2f} autopilot={} radar=attached".format(
                    vid,
                    index,
                    road_id,
                    lane_id,
                    self._format_location(spawn_transform.location),
                    spawn_transform.rotation.yaw,
                    1 if autopilot else 0,
                )
            )

    def focus_spectator_on_first_vehicle(self, use_current_transform=False, log=True):
        if not self.vehicles:
            if log:
                print("[CARLA-SPECTATOR] result=skip reason=no-managed-vehicles")
            return

        first_vehicle_id = next(iter(self.vehicles))
        vehicle = self.vehicles.get(first_vehicle_id)
        if vehicle is None:
            if log:
                print("[CARLA-SPECTATOR] result=skip reason=missing-follow-vehicle")
            return
        try:
            if not vehicle.is_alive:
                if log:
                    print("[CARLA-SPECTATOR] result=skip reason=dead-follow-vehicle")
                return
        except RuntimeError as exc:
            if log:
                print(f"[CARLA-SPECTATOR] result=skip reason=invalid-follow-vehicle error={exc}")
            return

        vehicle_transform = None
        if use_current_transform:
            try:
                vehicle_transform = vehicle.get_transform()
            except RuntimeError as exc:
                if log:
                    print(f"[CARLA-SPECTATOR] result=skip reason=get-transform-failed error={exc}")
                return
        if vehicle_transform is None:
            vehicle_transform = self.first_vehicle_transform
        if vehicle_transform is None:
            try:
                vehicle_transform = vehicle.get_transform()
            except RuntimeError as exc:
                if log:
                    print(f"[CARLA-SPECTATOR] result=skip reason=get-transform-failed error={exc}")
                return
        yaw_rad = math.radians(vehicle_transform.rotation.yaw)

        spectator_location = carla.Location(
            x=vehicle_transform.location.x - 12.0 * math.cos(yaw_rad),
            y=vehicle_transform.location.y - 12.0 * math.sin(yaw_rad),
            z=vehicle_transform.location.z + 8.0,
        )
        spectator_rotation = carla.Rotation(
            pitch=-25.0,
            yaw=vehicle_transform.rotation.yaw,
            roll=0.0,
        )
        try:
            self.world.get_spectator().set_transform(
                carla.Transform(spectator_location, spectator_rotation)
            )
        except RuntimeError as exc:
            if log:
                print(f"[CARLA-SPECTATOR] result=skip reason=set-transform-failed error={exc}")
            return
        if log:
            print(
                "[CARLA-SPECTATOR] result=ok followVehicleId={} location=({})".format(
                    first_vehicle_id,
                    self._format_location(spectator_location),
                )
            )

    def on_tick(self):
        self.tick_count += 1
        timestamp_ms = int(self.tick_count * 50)
        if self.spectator_follow_every_tick:
            self.focus_spectator_on_first_vehicle(use_current_transform=True, log=False)
        new_buffer = {}
        for vid, radar in list(self.radars.items()):
            new_buffer[vid] = {
                "timestamp": timestamp_ms,
                "detections": list(radar.detections),
            }
        self.buffer = new_buffer

    def get_radar_data(self, vehicle_id):
        return self.buffer.get(vehicle_id, {"timestamp": 0, "detections": []})

    def get_all_radar_data(self):
        return dict(self.buffer)

    def print_summary(self):
        print(f"\n--- Tick {self.tick_count} | Radar Summary ---")
        for vid, entry in self.buffer.items():
            dets = entry["detections"]
            print(f"Vehicle {vid}: {len(dets)} detections @ {entry['timestamp']} ms")
            for det in dets[:3]:
                print(
                    "  dist={:.1f}m vel={:.1f}m/s azi={:.1f}deg alt={:.1f}deg".format(
                        det["depth"],
                        det["velocity"],
                        math.degrees(det["azimuth"]),
                        math.degrees(det["altitude"]),
                    )
                )

    def destroy_all(self):
        self.spectator_follow_every_tick = False
        for radar in list(self.radars.values()):
            radar.destroy()
        for vid in list(self.spawned_vehicle_ids):
            vehicle = self.vehicles.get(vid)
            if not vehicle:
                continue
            try:
                if vehicle.is_alive:
                    vehicle.destroy()
            except RuntimeError as exc:
                print(f"[CARLA-CLEANUP-WARN] vehicleId={vid} vehicleDestroy={exc}")
        self.radars.clear()
        self.vehicles.clear()
        self.buffer.clear()
        self.spawned_vehicle_ids.clear()
        self.first_vehicle_transform = None


class CarlaAdapterServicer(carla_pb2_grpc.CarlaAdapterServicer):
    def __init__(self, manager, world, stop_event):
        self.manager = manager
        self.world = world
        self.stop_event = stop_event
        self.steps = 0

    def ExecuteOneTimeStep(self, request, context):
        if self.stop_event.is_set():
            return carla_pb2.Boolean(value=False)

        self.world.tick()
        self.manager.on_tick()
        self.steps += 1

        if self.steps % 20 == 0:
            self.manager.print_summary()

        return carla_pb2.Boolean(value=True)

    def GetManagedActorsIds(self, request, context):
        return carla_pb2.ActorIds(actorId=list(self.manager.vehicles.keys()))

    def GetManagedCAVsIds(self, request, context):
        return carla_pb2.ActorIds(actorId=list(self.manager.vehicles.keys()))

    def GetManagedActorById(self, request, context):
        vehicle_id = request.num
        vehicle = self.manager.vehicles.get(vehicle_id)
        if vehicle is None:
            context.set_code(grpc.StatusCode.NOT_FOUND)
            context.set_details(f"Vehicle {vehicle_id} not found")
            return carla_pb2.Vehicle()

        try:
            if not vehicle.is_alive:
                context.set_code(grpc.StatusCode.NOT_FOUND)
                context.set_details(f"Vehicle {vehicle_id} is not alive")
                return carla_pb2.Vehicle()
            location = vehicle.get_location()
            velocity = vehicle.get_velocity()
            transform = vehicle.get_transform()
        except RuntimeError as exc:
            context.set_code(grpc.StatusCode.NOT_FOUND)
            context.set_details(f"Vehicle {vehicle_id} is invalid: {exc}")
            return carla_pb2.Vehicle()

        return carla_pb2.Vehicle(
            id=vehicle.id,
            speed=carla_pb2.Vector(x=velocity.x, y=velocity.y, z=velocity.z),
            location=carla_pb2.Vector(x=location.x, y=location.y, z=location.z),
            transform=carla_pb2.Transform(
                location=carla_pb2.Vector(
                    x=transform.location.x, y=transform.location.y, z=transform.location.z
                ),
                rotation=carla_pb2.Rotation(
                    pitch=transform.rotation.pitch,
                    yaw=transform.rotation.yaw,
                    roll=transform.rotation.roll,
                ),
            ),
        )

    def GetRadarData(self, request, context):
        vehicle_id = request.num
        entry = self.manager.get_radar_data(vehicle_id)
        detections = [
            carla_pb2.RadarDetection(
                velocity=det["velocity"],
                azimuth=det["azimuth"],
                altitude=det["altitude"],
                depth=det["depth"],
            )
            for det in entry["detections"]
        ]
        return carla_pb2.RadarData(
            vehicleId=vehicle_id,
            timestamp=entry["timestamp"],
            detections=detections,
        )

    def GetAllRadarData(self, request, context):
        all_data = []
        for vid, entry in self.manager.get_all_radar_data().items():
            detections = [
                carla_pb2.RadarDetection(
                    velocity=det["velocity"],
                    azimuth=det["azimuth"],
                    altitude=det["altitude"],
                    depth=det["depth"],
                )
                for det in entry["detections"]
            ]
            all_data.append(
                carla_pb2.RadarData(
                    vehicleId=vid,
                    timestamp=entry["timestamp"],
                    detections=detections,
                )
            )
        return carla_pb2.AllRadarData(allData=all_data)

    def Finish(self, request, context):
        self.stop_event.set()
        return carla_pb2.google_dot_protobuf_dot_empty__pb2.Empty()


def main():
    parser = argparse.ArgumentParser(description="Radar-only perception gRPC server for CARLA")
    parser.add_argument("--host", default="localhost", help="CARLA server host")
    parser.add_argument("--port", type=int, default=2000, help="CARLA server port")
    parser.add_argument("--grpc-port", type=int, default=1337, help="gRPC server port")
    parser.add_argument("--town", default="", help="Optional CARLA town to load, e.g. Town06")
    parser.add_argument("--num-vehicles", type=int, default=4, help="Vehicles to spawn if the world is empty")
    parser.add_argument(
        "--autopilot",
        action="store_true",
        help="Enable CARLA Traffic Manager autopilot for spawned vehicles",
    )
    parser.add_argument(
        "--traffic-manager-port",
        type=int,
        default=8000,
        help="CARLA Traffic Manager port used when --autopilot is enabled",
    )
    parser.add_argument(
        "--spectator-follow-every-tick",
        action="store_true",
        default=True,
        help="Continuously move the CARLA spectator camera behind the first managed vehicle. This is enabled by default.",
    )
    parser.add_argument(
        "--no-spectator-follow",
        action="store_true",
        help="Disable CARLA spectator camera following",
    )
    parser.add_argument("--spawn-mode", choices=("multilane", "uniform-road"), default="multilane")
    parser.add_argument("--spawn-seed", type=int, default=42)
    args = parser.parse_args()
    if args.num_vehicles <= 0:
        parser.error("--num-vehicles must be positive")

    print(f"Connecting to CARLA at {args.host}:{args.port}...")
    client = carla.Client(args.host, args.port)
    client.set_timeout(10.0)
    world = client.load_world(args.town) if args.town else client.get_world()
    print(f"[CARLA-MAP] name={world.get_map().name}")

    settings = world.get_settings()
    settings.synchronous_mode = True
    settings.fixed_delta_seconds = 0.05
    world.apply_settings(settings)
    print("Synchronous mode enabled with 50 ms ticks")

    traffic_manager = None
    if args.autopilot:
        traffic_manager = client.get_trafficmanager(args.traffic_manager_port)
        traffic_manager.set_synchronous_mode(True)
        traffic_manager.set_global_distance_to_leading_vehicle(10.0)
        print(
            "[CARLA-AUTOPILOT] enabled=1 trafficManagerPort={}".format(
                args.traffic_manager_port
            )
        )
    else:
        print("[CARLA-AUTOPILOT] enabled=0")

    manager = RadarPerceptionManager(
        world,
        radar_config={"horizontal_fov": 30, "vertical_fov": 20, "range": 100},
    )
    manager.spectator_follow_every_tick = (
        args.spectator_follow_every_tick and not args.no_spectator_follow
    )
    # Legacy behavior: if the world already has vehicles, attach radar to them.
    #
    # manager.attach_to_existing_vehicles()
    # if not manager.vehicles:
    #     print(f"No existing vehicles found, spawning {args.num_vehicles} vehicles...")
    #     manager.spawn_vehicles(args.num_vehicles)

    print(
        "Spawning {} waypoint-spaced vehicle(s)... mode={}".format(
            args.num_vehicles,
            "dynamic-autopilot" if args.autopilot else "static",
        )
    )
    try:
        manager.spawn_vehicles(args.num_vehicles, args.autopilot, traffic_manager,
                               args.spawn_mode, args.spawn_seed)
        if len(manager.radars) != args.num_vehicles:
            raise RuntimeError(f"Requested {args.num_vehicles} vehicle/radar pairs, created {len(manager.radars)}")
    except (Exception, KeyboardInterrupt):
        manager.destroy_all()
        if traffic_manager is not None:
            traffic_manager.set_synchronous_mode(False)
        settings.synchronous_mode = False
        world.apply_settings(settings)
        raise

    # Warm up the CARLA world once after spawning actors.  Without this first
    # synchronous tick, a client that immediately queries newly spawned vehicles
    # may occasionally observe the default transform (0, 0, 0) before CARLA has
    # published the actor state.
    world.tick()
    print("[CARLA-WARMUP] result=ok ticks=1")

    if not args.no_spectator_follow:
        manager.focus_spectator_on_first_vehicle()

    stop_event = threading.Event()
    server = grpc.server(futures.ThreadPoolExecutor(max_workers=4))
    carla_pb2_grpc.add_CarlaAdapterServicer_to_server(
        CarlaAdapterServicer(manager, world, stop_event), server
    )
    server.add_insecure_port(f"[::]:{args.grpc_port}")
    server.start()

    print(f"gRPC server started on port {args.grpc_port}")
    print(f"Managed vehicles: {list(manager.vehicles.keys())}")
    print("Waiting for ns-3 to call ExecuteOneTimeStep...")

    try:
        stop_event.wait()
    except KeyboardInterrupt:
        print("Interrupted by user")
    finally:
        server.stop(grace=5)
        manager.destroy_all()
        if traffic_manager is not None:
            traffic_manager.set_synchronous_mode(False)
        settings = world.get_settings()
        settings.synchronous_mode = False
        world.apply_settings(settings)
        print("Cleanup done")


if __name__ == "__main__":
    main()
