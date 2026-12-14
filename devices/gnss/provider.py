"""Satellite receiver. Only outdoor scenes with a `gnss` origin have one."""
from robonix_api import Err, Ok

from devices.runtime import WAIT, await_topic, device, read

provider = device("gnss")


@provider.on_init
def initialize(config):
    try:
        c = read(config, topic="/gnss/fix", wait_s=WAIT)
        await_topic(provider, c["topic"], "NavSatFix", c["wait_s"])
    except ValueError as error:
        return Err(str(error))
    provider.declare_ros2_topic("robonix/primitive/gnss/fix", c["topic"])
    return Ok()


if __name__ == "__main__":
    provider.run()
