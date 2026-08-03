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
        if self.sensor and self.sensor.is_alive:
            self.sensor.destroy()


class RadarPerceptionManager:
    """Manage vehicle-radar pairs and keep a shared latest-data buffer."""

    def __init__(self, world, radar_config):
        self.world = world
        self.radar_config = radar_config
        self.vehicles = {}
        self.radars = {}
        self.buffer = {}
        self.tick_count = 0

    def attach_to_existing_vehicles(self):
        actors = self.world.get_actors().filter("vehicle.*")
        for vehicle in actors:
            vid = vehicle.id
            self.vehicles[vid] = vehicle
            self.radars[vid] = RadarSensor(self.world, vehicle, self.radar_config)
            print(f"Attached radar to vehicle {vid}")

    def spawn_vehicles(self, num_vehicles):
        blueprint_library = self.world.get_blueprint_library()
        vehicle_blueprints = blueprint_library.filter("vehicle.*")
        spawn_points = self.world.get_map().get_spawn_points()

        if not vehicle_blueprints or not spawn_points:
            print("No vehicle blueprints or spawn points available")
            return

        # Legacy behavior: spawn vehicles on CARLA-provided spawn points
        # and let autopilot control their motion.
        #
        # for index in range(min(num_vehicles, len(spawn_points))):
        #     blueprint = vehicle_blueprints[index % len(vehicle_blueprints)]
        #     vehicle = self.world.try_spawn_actor(blueprint, spawn_points[index])
        #     if vehicle is None:
        #         print(f"Failed to spawn vehicle at spawn point {index}")
        #         continue
        #
        #     vehicle.set_autopilot(True)
        #     vid = vehicle.id
        #     self.vehicles[vid] = vehicle
        #     self.radars[vid] = RadarSensor(self.world, vehicle, self.radar_config)
        #     print(f"Spawned vehicle {vid} and attached radar")

        base_transform = spawn_points[0]
        yaw_rad = math.radians(base_transform.rotation.yaw)
        dx = 50.0 * math.cos(yaw_rad)
        dy = 50.0 * math.sin(yaw_rad)

        fixed_transforms = [
            carla.Transform(
                carla.Location(
                    x=base_transform.location.x,
                    y=base_transform.location.y,
                    z=base_transform.location.z,
                ),
                base_transform.rotation,
            ),
            carla.Transform(
                carla.Location(
                    x=base_transform.location.x + dx,
                    y=base_transform.location.y + dy,
                    z=base_transform.location.z,
                ),
                base_transform.rotation,
            ),
        ]

        for index in range(min(num_vehicles, len(fixed_transforms))):
            blueprint = vehicle_blueprints[index % len(vehicle_blueprints)]
            vehicle = self.world.try_spawn_actor(blueprint, fixed_transforms[index])
            if vehicle is None:
                print(f"Failed to spawn fixed vehicle {index}")
                continue

            vehicle.set_autopilot(False)
            vid = vehicle.id
            self.vehicles[vid] = vehicle
            self.radars[vid] = RadarSensor(self.world, vehicle, self.radar_config)
            print(f"Spawned fixed vehicle {vid} and attached radar at {fixed_transforms[index].location}")

    def on_tick(self):
        self.tick_count += 1
        timestamp_ms = int(self.tick_count * 50)
        new_buffer = {}
        for vid, radar in self.radars.items():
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
        for radar in self.radars.values():
            radar.destroy()
        self.radars.clear()
        self.vehicles.clear()
        self.buffer.clear()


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

        location = vehicle.get_location()
        velocity = vehicle.get_velocity()
        transform = vehicle.get_transform()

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
    args = parser.parse_args()

    print(f"Connecting to CARLA at {args.host}:{args.port}...")
    client = carla.Client(args.host, args.port)
    client.set_timeout(10.0)
    world = client.load_world(args.town) if args.town else client.get_world()

    settings = world.get_settings()
    settings.synchronous_mode = True
    settings.fixed_delta_seconds = 0.05
    world.apply_settings(settings)
    print("Synchronous mode enabled with 50 ms ticks")

    manager = RadarPerceptionManager(
        world,
        radar_config={"horizontal_fov": 30, "vertical_fov": 20, "range": 100},
    )
    # Legacy behavior: if the world already has vehicles, attach radar to them.
    #
    # manager.attach_to_existing_vehicles()
    # if not manager.vehicles:
    #     print(f"No existing vehicles found, spawning {args.num_vehicles} vehicles...")
    #     manager.spawn_vehicles(args.num_vehicles)

    print(f"Spawning {args.num_vehicles} fixed vehicle(s) with 50 m spacing...")
    manager.spawn_vehicles(args.num_vehicles)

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
        settings = world.get_settings()
        settings.synchronous_mode = False
        world.apply_settings(settings)
        print("Cleanup done")


if __name__ == "__main__":
    main()
