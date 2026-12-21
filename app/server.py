"""The app: choose an area, press fly, and watch PX4 survey the flooded neighbourhood.

Run inside the PX4 container, from /workspace: python3 -m app.server
Then open http://localhost:8000
"""

import json
import math
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import numpy as np

from app.flight import HIGHEST, LOWEST, check_request, fly
from app.png import to_png
from config import CELL, WORLD_SIZE
from drone.flight.px4 import start
from drone.mission.route import plan_route
from simulation.world import Kind, build_world

HOST = "0.0.0.0"  # every address of the container. Docker passes it on to the Mac's own address only.
PORT = 8000
SEED = 7
COLOR_STEP = 2  # the page gets every 2nd cell of the colors
HEIGHT_STEP = 5  # and every 5th cell of the heights
ROOF_POINTS = 33  # along each side of a roof
FOLDER = Path(__file__).parent / "page"
FILES = {
    "/": ("index.html", "text/html; charset=utf-8"),
    "/style.css": ("style.css", "text/css; charset=utf-8"),
    "/main.js": ("main.js", "text/javascript; charset=utf-8"),
    "/scene.js": ("scene.js", "text/javascript; charset=utf-8"),
}


def describe(world):
    """What the page needs to draw the world: its size, the heights of the land without houses (up = positive), and the
    houses."""
    is_house = np.isin(world.kind, (Kind.HOUSE, Kind.FLOODED_HOUSE))
    land = np.where(is_house, np.maximum(world.ground, 0), world.surface)[::HEIGHT_STEP, ::HEIGHT_STEP]
    return {
        "size": WORLD_SIZE,
        "cell": CELL * HEIGHT_STEP,
        "count": len(land),
        "heights": land.round(2).ravel().tolist(),
        "houses": [roof(world, house) for house in world.houses],
        "lowest": LOWEST,
        "highest": HIGHEST,
    }


def roof(world, house):
    """Points on the roof of a house, in rows along the street: x, y and z of each, in m."""
    along = np.linspace(-1, 1, ROOF_POINTS) * (house.width / 2 - 2 * CELL)
    left = np.linspace(-1, 1, ROOF_POINTS) * (house.depth / 2 - 2 * CELL)
    along, left = np.meshgrid(along, left)
    x = house.x + along * math.cos(house.angle) + left * math.sin(house.angle)
    y = house.y + along * math.sin(house.angle) - left * math.cos(house.angle)
    height = world.surface[np.rint(x / CELL).astype(int), np.rint(y / CELL).astype(int)]
    return np.stack([x, y, -height], axis=-1).round(2).tolist()


class Handler(BaseHTTPRequestHandler):
    """Answers the page. The world, the drone and the pictures of the last flight are shared by all answers."""

    world = None
    drone = None
    pictures = None
    flying = threading.Lock()  # one flight at a time

    def do_GET(self):
        """Send a file of the page, the world, or a picture."""
        picture = self.pictures.get(self.path.removeprefix("/pictures/").split("?")[0])
        if self.path in FILES:
            name, kind = FILES[self.path]
            self.answer(200, kind, (FOLDER / name).read_bytes())
        elif self.path == "/world":
            self.answer(200, "application/json", json.dumps(describe(self.world)).encode())
        elif picture is not None:
            self.answer(200, "image/png", picture)
        else:
            self.answer(404, "text/plain", b"Not found")

    def do_POST(self):
        """Plan a route, or fly it and send every step as one line of JSON."""
        try:
            request = json.loads(self.rfile.read(int(self.headers.get("Content-Length", 0))))
            area, height = check_request(request)
        except ValueError as problem:
            self.answer(400, "application/json", json.dumps({"problem": str(problem)}).encode())
            return
        if self.path == "/plan":
            route = [place.tolist() for place in plan_route(area, height)]
            self.answer(200, "application/json", json.dumps(route).encode())
        elif self.path == "/fly":
            self.send_flight(area, height)
        else:
            self.answer(404, "text/plain", b"Not found")

    def send_flight(self, area, height):
        """Fly, and send every step as soon as it is known. Stopping the page lands the drone."""
        if not self.flying.acquire(blocking=False):
            self.answer(409, "application/json", json.dumps({"problem": "The drone is already flying."}).encode())
            return
        self.send_response(200)
        self.send_header("Content-Type", "application/x-ndjson")
        self.end_headers()
        pictures = {"world": self.pictures["world"]}
        Handler.pictures = pictures
        flight = fly(self.world, area, height, self.drone, pictures)
        try:
            for event in flight:
                self.wfile.write(json.dumps(event).encode() + b"\n")
        except (BrokenPipeError, ConnectionResetError):
            pass  # the page stopped the flight
        except TimeoutError as problem:
            self.wfile.write(json.dumps({"type": "problem", "message": str(problem)}).encode() + b"\n")
        finally:
            flight.close()  # lands the drone if the flight did not end by itself
            self.flying.release()

    def answer(self, status, kind, body):
        """Send one complete answer."""
        self.send_response(status)
        self.send_header("Content-Type", kind)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def log_message(self, *_):
        """Keep the terminal quiet."""


def main():
    """Connect to PX4, build the world and wait for the page."""
    Handler.drone = start()
    print("Building the neighbourhood ...")
    Handler.world = build_world(SEED)
    Handler.pictures = {"world": to_png(Handler.world.color[::-COLOR_STEP, ::COLOR_STEP])}
    print(f"Open http://localhost:{PORT} (stop with Ctrl+C)")
    try:
        ThreadingHTTPServer((HOST, PORT), Handler).serve_forever()
    except KeyboardInterrupt:
        print("Stopped")
    finally:
        Handler.drone.stop()


if __name__ == "__main__":
    main()
