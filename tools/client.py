"""Call the capabilities of a running deployment by contract. A request is a dictionary, and the answer has the fields
of the contract."""
import json
import math
import time

from robonix_api import ATLAS


def connect(contract, provider=None):
    contract = f"robonix/{contract}"
    for transport in ("mcp", "grpc"):
        for found in ATLAS.find_capability(contract_id=contract, transport=transport):
            if provider in (None, found.provider_id):
                return ATLAS.connect_channel(consumer_id="client", provider_id=found.provider_id,
                                             contract_id=contract, transport=transport)
    raise RuntimeError(f"Nothing offers {contract}")


def call(contract, request=None, provider=None, timeout=60):
    channel = connect(contract, provider)
    try:
        return channel.call(request or {}, timeout=timeout)
    finally:
        channel.close()


def arm(operation, timeout=180, **request):
    """Call the arm manipulation service. A motion returns when it has ended."""
    def ask(name, body):
        answer = call(f"service/arm_manipulation/{name}", {"request_json": json.dumps(body)})
        if not answer.ok:
            raise RuntimeError(f"{name}: {answer.message}")
        return json.loads(answer.result_json)

    result = ask(operation, request)
    end = time.monotonic()+timeout
    while "operation_id" in result and result["state"] in ("PENDING", "RUNNING"):
        if time.monotonic() > end:
            raise TimeoutError(operation)
        time.sleep(.2)
        result = ask("status", {"operation_id": result["operation_id"]})
    return result


def navigate(x, y, yaw, timeout=300):
    """Drive to a place in the map frame. Returns the final state and what the service says about it."""
    goal = dict(header=dict(stamp=dict(sec=0, nanosec=0), frame_id="map"), pose=dict(
        position=dict(x=x, y=y, z=0.), orientation=dict(x=0., y=0., z=math.sin(yaw/2), w=math.cos(yaw/2))))
    channel = connect("service/navigation/navigate")
    try:
        started = channel.call({"goal": goal}, timeout=60)
        if not started.accepted:
            return "REJECTED", started.detail
        end = time.monotonic()+timeout
        while True:
            status = channel.status()
            if status.state not in ("PENDING", "RUNNING"):
                return status.state, status.detail
            if time.monotonic() > end:
                channel.cancel()
                return "TIMEOUT", status.detail
            time.sleep(.5)
    finally:
        channel.close()
