"""Drive to several places and keep a picture from each. The last place is the start."""
from io import BytesIO
import math

from PIL import Image

import client

PLACES = {"hall": (3, 5.2, 0), "reading room": (-5.2, 2.6, math.pi), "lobby": (0, 0, 0)}
pictures = {}


def sheet():
    width, height = pictures["hall"].size
    page = Image.new("RGB", (width, height*len(pictures)))
    for i, picture in enumerate(pictures.values()):
        page.paste(picture, (0, i*height))
    display(page.resize((page.width//2, page.height//2)))


for name, place in PLACES.items():
    state, detail = client.navigate(*place)
    if state != "SUCCEEDED":
        raise RuntimeError(f"{name}: {state}, {detail}")
    pictures[name] = Image.open(BytesIO(client.call("primitive/camera/snapshot", provider="head_camera").image.data))
    here = client.call("service/map/get_pose")
    print(f"{name}: picture taken at x {here.x:.2f}, y {here.y:.2f}", flush=True)
