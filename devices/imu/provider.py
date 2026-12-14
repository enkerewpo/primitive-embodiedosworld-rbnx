"""Inertial measurement unit."""
from robonix_api import Err, Ok

from devices.runtime import WAIT, await_topic, device, read

provider = device("imu")


@provider.on_init
def initialize(config):
    try:
        c = read(config, topic="/imu/data", wait_s=WAIT)
        await_topic(provider, c["topic"], "Imu", c["wait_s"])
    except ValueError as error:
        return Err(str(error))
    provider.declare_ros2_topic("robonix/primitive/imu/imu", c["topic"])
    return Ok()


if __name__ == "__main__":
    provider.run()
