"""Write a single-sensor Driver 2 configuration from the installed template."""

import argparse
import ipaddress
import json
from pathlib import Path


def configure(template, host, lidar):
    if host == lidar:
        raise ValueError("The host NIC and LiDAR require different IPv4 addresses")
    config = json.loads(template.read_text(encoding="utf-8"))
    network = config["MID360"]["host_net_info"]
    for key in ("cmd_data_ip", "push_msg_ip", "point_data_ip", "imu_data_ip"):
        network[key] = str(host)
    sensor = dict(config["lidar_configs"][0], ip=str(lidar))
    # Carry physical points in the native LiDAR frame. FAST-LIO2 applies its
    # separately configured transform into the built-in IMU frame.
    assert all(value == 0 for value in sensor["extrinsic_parameter"].values())
    config["lidar_configs"] = [sensor]
    return config


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--template", type=Path, required=True)
    parser.add_argument("--host-ip", type=ipaddress.IPv4Address, required=True)
    parser.add_argument("--lidar-ip", type=ipaddress.IPv4Address, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    config = configure(args.template, args.host_ip, args.lidar_ip)
    with args.output.open("x", encoding="utf-8") as stream:
        stream.write(json.dumps(config, indent=2) + "\n")


if __name__ == "__main__":
    main()
