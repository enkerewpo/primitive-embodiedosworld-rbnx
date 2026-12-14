"""Give a plan to the Executor and print what each step answers. No language model takes part.

tools/run_plan.py <plan.json> [output.json]

The plan is written as Pilot writes it: a tree of "sequence", "parallel" and "do". A "file" among the arguments of a
step stands for the code in that file, next to the plan.
"""
import base64
import json
from pathlib import Path
import sys
import time
import uuid

import client

KINDS = dict(sequence=0, parallel=1, do=2)
STATES = "PENDING RUNNING SUCCEEDED FAILED CANCELED TIMEOUT PAUSED VERIFYING".split()
path = Path(sys.argv[1])
nodes = []


def add(tree):
    index = len(nodes)
    node = dict(node_kind=KINDS[tree["op"]], op_id=str(index), description=tree.get("description", ""))
    nodes.append(node)
    if tree["op"] == "do":
        provider, name = tree["cap"].split(".")
        arguments = dict(tree["args"])
        if "file" in arguments:
            arguments["code"] = (path.parent/arguments.pop("file")).read_text(encoding="utf-8")
        node["call"] = dict(call_id=str(index), provider_id=provider, args_json=json.dumps(arguments),
                            contract_id=f"robonix/system/{provider}/builtin/{name}")
    else:
        node["children"] = [add(child) for child in tree["children"]]
    return index


root = add(json.loads(path.read_text(encoding="utf-8")))
plan = dict(plan_id=str(uuid.uuid4()), session_id=str(uuid.uuid4()), round=0, nodes=nodes, root_index=root)
rows, begin, failed = [], time.monotonic(), True
channel = client.connect("system/executor/execute")
for event in channel.call(plan, timeout=600):
    if event.event_kind == 2:
        failed = event.plan_complete.any_failed
        break
    state = event.node_state
    if event.event_kind != 1 or not nodes[state.node_index].get("call"):
        continue
    output = state.leaf_result.output
    if output.startswith("{"):
        output = json.loads(output)
        if output.get("image_base64") and len(sys.argv) > 2:
            Path(sys.argv[2]).with_suffix(f".{len(rows)}.png").write_bytes(base64.b64decode(output["image_base64"]))
        output = output.get("stdout", "")
    row = dict(seconds=round(time.monotonic()-begin, 1), step=state.description, state=STATES[state.state],
               output=output.strip(), error=state.leaf_result.error)
    rows.append(row)
    print(f"{row['seconds']:6} s  {row['state']:10} {row['step']}", flush=True)
    for text in filter(None, (row["output"], row["error"])):
        print("          "+text[:1500].replace("\n", "\n          "), flush=True)
channel.close()
if len(sys.argv) > 2:
    Path(sys.argv[2]).write_text(json.dumps(rows, indent=1)+"\n", encoding="utf-8")
sys.exit(failed)
