"""
Convert LAS scan sessions to a single MCAP file for Foxglove visualization.

Usage:
    python las_to_mcap.py

Output: lidar_scans.mcap (in the same folder as this script)
Open that file in Foxglove Studio, add a 3D panel, and set the topic to /pointcloud.
"""

import struct
from pathlib import Path

import laspy
import numpy as np
from google.protobuf.timestamp_pb2 import Timestamp
from mcap_protobuf.writer import Writer
from foxglove_schemas_protobuf.PointCloud_pb2 import PointCloud
from foxglove_schemas_protobuf.PackedElementField_pb2 import PackedElementField
from foxglove_schemas_protobuf.Pose_pb2 import Pose
from foxglove_schemas_protobuf.Vector3_pb2 import Vector3
from foxglove_schemas_protobuf.Quaternion_pb2 import Quaternion

SCANS_DIR = Path(__file__).parent / "build/Debug/lidar_scans"
OUTPUT_FILE = Path(__file__).parent / "lidar_scans.mcap"

FLOAT32 = PackedElementField.NumericType.Value("FLOAT32")

FIELDS = [
    PackedElementField(name="x",         offset=0,  type=FLOAT32),
    PackedElementField(name="y",         offset=4,  type=FLOAT32),
    PackedElementField(name="z",         offset=8,  type=FLOAT32),
    PackedElementField(name="intensity", offset=12, type=FLOAT32),
]
POINT_STRIDE = 16  # 4 × float32

IDENTITY_POSE = Pose(
    position=Vector3(x=0.0, y=0.0, z=0.0),
    orientation=Quaternion(x=0.0, y=0.0, z=0.0, w=1.0),
)


def pack_points(las: laspy.LasData) -> bytes:
    xs = np.asarray(las.x, dtype=np.float32)
    ys = np.asarray(las.y, dtype=np.float32)
    zs = np.asarray(las.z, dtype=np.float32)
    intensity = np.asarray(las.intensity, dtype=np.float32) / 65535.0

    packed = np.empty((len(xs), 4), dtype=np.float32)
    packed[:, 0] = xs
    packed[:, 1] = ys
    packed[:, 2] = zs
    packed[:, 3] = intensity
    return packed.tobytes()


def main():
    las_files = sorted(SCANS_DIR.glob("session_*.las"))
    if not las_files:
        print(f"No LAS files found in {SCANS_DIR}")
        return

    print(f"Found {len(las_files)} LAS files -> {OUTPUT_FILE}")

    with open(OUTPUT_FILE, "wb") as f, Writer(f) as writer:
        for i, las_file in enumerate(las_files):
            print(f"  [{i+1}/{len(las_files)}] {las_file.name} ...", end=" ", flush=True)
            las = laspy.read(las_file)

            data = pack_points(las)
            timestamp_ns = i * 1_000_000_000  # 1 second apart per session

            msg = PointCloud(
                timestamp=Timestamp(seconds=i, nanos=0),
                frame_id="lidar",
                pose=IDENTITY_POSE,
                point_stride=POINT_STRIDE,
                fields=FIELDS,
                data=data,
            )

            writer.write_message(
                topic="/pointcloud",
                message=msg,
                log_time=timestamp_ns,
                publish_time=timestamp_ns,
            )
            print(f"{len(las.x):,} points")

    print("Done.")


if __name__ == "__main__":
    main()
