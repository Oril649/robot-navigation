"""Turns a recording from the demo program into a GIF.

Left: the true room and the true robot. Right: what the robot knows.
Usage: make_gif.py recording.txt output.gif
"""
import math
import sys

from PIL import Image, ImageDraw, ImageFont

SCALE = 34          # pixels per metre
ROOM = 10.0         # metres
MARGIN = 12
HEADER = 30
PANEL = int(ROOM * SCALE)
EVERY = 4           # draw one of every 4 steps (0.4 s of simulated time)
FRAME_MS = 80
ROBOT_RADIUS = 0.20

WHITE = (255, 255, 255)
BACKGROUND = (241, 245, 249)
INK = (30, 41, 59)
WALL = (51, 65, 85)
UNKNOWN = (203, 213, 225)
BEAM = (252, 231, 243)
LASER = (244, 114, 182)
ROBOT = (37, 99, 235)
TRAIL = (147, 197, 253)
PATH = (234, 88, 12)
GOAL = (22, 163, 74)


def pairs(values):
    numbers = [float(v) for v in values]
    return list(zip(numbers[0::2], numbers[1::2]))


def read_recording(filename):
    room = {"boxes": [], "pillars": []}
    steps = []
    with open(filename) as file:
        for line in file:
            key, _, rest = line.rstrip("\n").partition(" ")
            if key == "map":
                steps[-1]["map"] = rest
                continue
            values = rest.split()
            if key == "grid":
                room["grid"] = [float(v) for v in values]
            elif key == "box":
                room["boxes"].append([float(v) for v in values])
            elif key == "pillar":
                room["pillars"].append([float(v) for v in values])
            elif key == "goal":
                room["goal"] = pairs(values)[0]
            elif key == "step":
                n = [float(v) for v in values]
                steps.append({"time": n[0], "true": n[1:4], "estimate": n[4:7]})
            elif key in ("scan", "path"):
                steps[-1][key] = pairs(values)
    return room, steps


class Panel:
    """A square picture of the room. Metres in, pixels out, y pointing up."""

    def __init__(self, background):
        self.image = Image.new("RGB", (PANEL, PANEL), background)
        self.draw = ImageDraw.Draw(self.image)

    @staticmethod
    def pixel(x, y):
        return x * SCALE, PANEL - y * SCALE

    def circle(self, x, y, radius, color):
        px, py = self.pixel(x, y)
        r = radius * SCALE
        self.draw.ellipse([px - r, py - r, px + r, py + r], fill=color)

    def line(self, points, color, width):
        if len(points) > 1:
            self.draw.line([self.pixel(*p) for p in points], fill=color, width=width, joint="curve")

    def robot(self, pose):
        x, y, theta = pose
        self.circle(x, y, ROBOT_RADIUS, ROBOT)
        nose = (x + ROBOT_RADIUS * math.cos(theta), y + ROBOT_RADIUS * math.sin(theta))
        self.line([(x, y), nose], WHITE, 2)


def to_room_frame(pose, points):
    x, y, theta = pose
    c, s = math.cos(theta), math.sin(theta)
    return [(x + c * px - s * py, y + s * px + c * py) for px, py in points]


def draw_truth(room, steps, index):
    panel = Panel(WHITE)
    step = steps[index]
    for point in to_room_frame(step["true"], step["scan"]):
        panel.line([tuple(step["true"][:2]), point], BEAM, 1)
    for x0, y0, x1, y1 in room["boxes"]:
        panel.draw.rectangle([*panel.pixel(x0, y1), *panel.pixel(x1, y0)], fill=WALL)
    for x, y, radius in room["pillars"]:
        panel.circle(x, y, radius, WALL)
    panel.circle(*room["goal"], 0.15, GOAL)
    panel.line([tuple(s["true"][:2]) for s in steps[: index + 1]], TRAIL, 3)
    panel.robot(step["true"])
    return panel.image


def draw_belief(room, steps, index):
    step = steps[index]
    width, height, resolution, origin_x, origin_y = room["grid"]
    width, height = int(width), int(height)
    colors = {".": UNKNOWN, " ": WHITE, "#": WALL}
    cells = Image.new("RGB", (width, height))
    cells.putdata([colors[c] for c in step["map"]])
    cells = cells.transpose(Image.Transpose.FLIP_TOP_BOTTOM)
    # Cut off the border around the room, then enlarge to the panel size.
    left = round(-origin_x / resolution)
    top = height - round((ROOM - origin_y) / resolution)
    side = round(ROOM / resolution)
    cells = cells.crop((left, top, left + side, top + side))

    panel = Panel(WHITE)
    panel.image.paste(cells.resize((PANEL, PANEL), Image.Resampling.NEAREST))
    for x, y in to_room_frame(step["estimate"], step["scan"]):
        panel.circle(x, y, 0.04, LASER)
    panel.line([tuple(step["estimate"][:2])] + step["path"][1:], PATH, 3)
    panel.circle(*room["goal"], 0.15, GOAL)
    panel.robot(step["estimate"])
    return panel.image


def draw_frame(room, steps, index, font):
    step = steps[index]
    frame = Image.new("RGB", (2 * PANEL + 3 * MARGIN, PANEL + HEADER + MARGIN), BACKGROUND)
    draw = ImageDraw.Draw(frame)
    right = 2 * MARGIN + PANEL
    error = 100 * math.dist(step["true"][:2], step["estimate"][:2])
    draw.text((MARGIN, 7), f"True room   {step['time']:.1f} s", INK, font)
    draw.text((right, 7), f"What the robot knows   position error {error:.0f} cm", INK, font)
    frame.paste(draw_truth(room, steps, index), (MARGIN, HEADER))
    frame.paste(draw_belief(room, steps, index), (right, HEADER))
    return frame.quantize(48, dither=Image.Dither.NONE)


def main():
    if len(sys.argv) != 3:
        sys.exit(__doc__)
    room, steps = read_recording(sys.argv[1])
    font = ImageFont.load_default(size=14)
    indices = list(range(0, len(steps), EVERY))
    if indices[-1] != len(steps) - 1:
        indices.append(len(steps) - 1)

    frames = [draw_frame(room, steps, i, font) for i in indices]
    durations = [FRAME_MS] * (len(frames) - 1) + [2000]  # hold the last picture
    frames[0].save(sys.argv[2], save_all=True, append_images=frames[1:], duration=durations,
                   loop=0, optimize=True)
    print(f"Wrote {sys.argv[2]} ({len(frames)} frames)")


if __name__ == "__main__":
    main()
