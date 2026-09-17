#!/usr/bin/env python3
"""
Inspect a CARLA map and print compact lane/road candidates for V2X scenarios.

This script does not spawn vehicles and does not start the radar gRPC server.
It is a read-only helper used before building multi-lane perception scenarios.
"""

import argparse
import collections
import math

import carla


def format_location(location):
    return "({:.1f},{:.1f},{:.1f})".format(location.x, location.y, location.z)


def lane_direction_sign(lane_id):
    if lane_id > 0:
        return "+"
    if lane_id < 0:
        return "-"
    return "0"


def safe_section_id(waypoint):
    return getattr(waypoint, "section_id", 0)


def collect_spawn_point_summary(carla_map):
    summary = collections.Counter()
    for transform in carla_map.get_spawn_points():
        waypoint = carla_map.get_waypoint(
            transform.location,
            project_to_road=True,
            lane_type=carla.LaneType.Driving,
        )
        if waypoint is None:
            summary[("none", 0, 0)] += 1
            continue
        key = (waypoint.road_id, safe_section_id(waypoint), waypoint.lane_id)
        summary[key] += 1
    return summary


def collect_lane_stats(carla_map, sample_distance_m, include_junctions):
    lane_samples = collections.defaultdict(list)
    waypoints = carla_map.generate_waypoints(sample_distance_m)

    for waypoint in waypoints:
        if waypoint.lane_type != carla.LaneType.Driving:
            continue
        if waypoint.is_junction and not include_junctions:
            continue

        key = (waypoint.road_id, safe_section_id(waypoint), waypoint.lane_id)
        lane_samples[key].append(waypoint)

    lane_stats = []
    for (road_id, section_id, lane_id), samples in lane_samples.items():
        samples.sort(key=lambda wp: wp.s)
        length_m = max(0.0, len(samples) * sample_distance_m)
        junction_count = sum(1 for wp in samples if wp.is_junction)
        junction_ratio = junction_count / len(samples) if samples else 0.0
        lane_widths = [wp.lane_width for wp in samples]
        mean_lane_width = sum(lane_widths) / len(lane_widths) if lane_widths else 0.0
        first = samples[0].transform.location
        last = samples[-1].transform.location

        lane_stats.append(
            {
                "road_id": road_id,
                "section_id": section_id,
                "lane_id": lane_id,
                "direction": lane_direction_sign(lane_id),
                "samples": len(samples),
                "length_m": length_m,
                "junction_ratio": junction_ratio,
                "lane_width_m": mean_lane_width,
                "start": first,
                "end": last,
            }
        )

    return lane_stats


def build_road_candidates(lane_stats, vehicle_spacing_m):
    grouped = collections.defaultdict(list)
    for lane in lane_stats:
        key = (lane["road_id"], lane["section_id"], lane["direction"])
        grouped[key].append(lane)

    candidates = []
    for (road_id, section_id, direction), lanes in grouped.items():
        lanes.sort(key=lambda lane: lane["lane_id"])
        lane_lengths = [lane["length_m"] for lane in lanes]
        usable_capacity = sum(
            int(math.floor(length / vehicle_spacing_m)) for length in lane_lengths
        )
        min_length = min(lane_lengths) if lane_lengths else 0.0
        max_length = max(lane_lengths) if lane_lengths else 0.0
        avg_length = sum(lane_lengths) / len(lane_lengths) if lane_lengths else 0.0
        avg_width = (
            sum(lane["lane_width_m"] for lane in lanes) / len(lanes) if lanes else 0.0
        )
        avg_junction_ratio = (
            sum(lane["junction_ratio"] for lane in lanes) / len(lanes) if lanes else 0.0
        )

        candidates.append(
            {
                "road_id": road_id,
                "section_id": section_id,
                "direction": direction,
                "lane_count": len(lanes),
                "lane_ids": [lane["lane_id"] for lane in lanes],
                "min_length_m": min_length,
                "avg_length_m": avg_length,
                "max_length_m": max_length,
                "avg_width_m": avg_width,
                "avg_junction_ratio": avg_junction_ratio,
                "capacity": usable_capacity,
                "start": lanes[0]["start"] if lanes else None,
                "end": lanes[0]["end"] if lanes else None,
            }
        )

    candidates.sort(
        key=lambda item: (
            item["capacity"],
            item["lane_count"],
            item["min_length_m"],
            item["avg_length_m"],
        ),
        reverse=True,
    )
    return candidates


def print_spawn_point_summary(spawn_summary, top_n):
    total = sum(spawn_summary.values())
    print("[SPAWN-SUMMARY] total={} groups={}".format(total, len(spawn_summary)))
    for (road_id, section_id, lane_id), count in spawn_summary.most_common(top_n):
        print(
            "[SPAWN-GROUP] roadId={} sectionId={} laneId={} count={}".format(
                road_id, section_id, lane_id, count
            )
        )


def print_candidate_summary(candidates, top_n, vehicle_spacing_m):
    print(
        "[ROAD-CANDIDATES] groups={} vehicleSpacingM={:.1f} showingTop={}".format(
            len(candidates), vehicle_spacing_m, min(top_n, len(candidates))
        )
    )
    for index, candidate in enumerate(candidates[:top_n]):
        print(
            "[ROAD-CANDIDATE] rank={} roadId={} sectionId={} dir={} lanes={} laneIds={} "
            "lengthMin/Avg/MaxM={:.1f}/{:.1f}/{:.1f} laneWidthAvgM={:.1f} "
            "capacityApprox={} junctionRatioAvg={:.3f} sampleStart={} sampleEnd={}".format(
                index + 1,
                candidate["road_id"],
                candidate["section_id"],
                candidate["direction"],
                candidate["lane_count"],
                ",".join(str(lane_id) for lane_id in candidate["lane_ids"]),
                candidate["min_length_m"],
                candidate["avg_length_m"],
                candidate["max_length_m"],
                candidate["avg_width_m"],
                candidate["capacity"],
                candidate["avg_junction_ratio"],
                format_location(candidate["start"]),
                format_location(candidate["end"]),
            )
        )


def main():
    parser = argparse.ArgumentParser(
        description="Inspect CARLA map lanes and estimate multi-lane spawn capacity"
    )
    parser.add_argument("--host", default="localhost", help="CARLA server host")
    parser.add_argument("--port", type=int, default=2000, help="CARLA server port")
    parser.add_argument("--town", default="Town06", help="CARLA town/map name")
    parser.add_argument(
        "--sample-distance",
        type=float,
        default=5.0,
        help="Waypoint sampling distance in meters",
    )
    parser.add_argument(
        "--vehicle-spacing",
        type=float,
        default=40.0,
        help="Spacing used for rough vehicle capacity estimation",
    )
    parser.add_argument("--top", type=int, default=12, help="Number of groups to print")
    parser.add_argument(
        "--include-junctions",
        action="store_true",
        help="Include junction waypoints in lane length estimates",
    )
    args = parser.parse_args()

    print("[CARLA-CONNECT] host={} port={}".format(args.host, args.port))
    client = carla.Client(args.host, args.port)
    client.set_timeout(10.0)
    world = client.load_world(args.town) if args.town else client.get_world()
    carla_map = world.get_map()

    lane_stats = collect_lane_stats(
        carla_map,
        sample_distance_m=args.sample_distance,
        include_junctions=args.include_junctions,
    )
    candidates = build_road_candidates(
        lane_stats,
        vehicle_spacing_m=args.vehicle_spacing,
    )
    spawn_summary = collect_spawn_point_summary(carla_map)

    total_lane_length = sum(lane["length_m"] for lane in lane_stats)
    total_capacity = sum(
        int(math.floor(lane["length_m"] / args.vehicle_spacing)) for lane in lane_stats
    )
    max_lanes = max((candidate["lane_count"] for candidate in candidates), default=0)

    print(
        "[MAP-SUMMARY] name={} sampleDistanceM={:.1f} includeJunctions={} "
        "drivingLaneGroups={} totalLaneLengthApproxM={:.1f} totalCapacityApprox={} "
        "maxSameDirectionLanes={}".format(
            carla_map.name,
            args.sample_distance,
            1 if args.include_junctions else 0,
            len(lane_stats),
            total_lane_length,
            total_capacity,
            max_lanes,
        )
    )

    print_spawn_point_summary(spawn_summary, args.top)
    print_candidate_summary(candidates, args.top, args.vehicle_spacing)

    if candidates:
        best = candidates[0]
        print(
            "[RECOMMENDATION] use roadId={} sectionId={} dir={} lanes={} "
            "capacityApprox={} for the first multi-lane controlled test".format(
                best["road_id"],
                best["section_id"],
                best["direction"],
                ",".join(str(lane_id) for lane_id in best["lane_ids"]),
                best["capacity"],
            )
        )


if __name__ == "__main__":
    main()
