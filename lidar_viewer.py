#!/usr/bin/env python3

import math
import socket
import sys
import time

try:
    import tkinter as tk
except ImportError:
    sys.exit("tkinter is missing. On Ubuntu / Debian install it with:  sudo apt install python3-tk")

PORT = int(sys.argv[1]) if len(sys.argv) > 1 else 5005

# ---------------------------------------------------------------- what is drawn
VIEW_LEFT, VIEW_RIGHT = -400, 450       # area of the cell shown, in cm around the scanner
VIEW_BOTTOM, VIEW_TOP = -300, 350
RING_STEP_CM = 100                      # distance rings every metre
POINT_RADIUS_PX = 3
REFRESH_MS = 16                         # redraw about 60 times a second
NO_DATA_AFTER_S = 1.0                   # no packets for this long -> "waiting"

# ---------------------------------------------------------------- colours
BACKGROUND = "#1c1c1c"
PANEL = "#242424"
RING = "#303030"
TEXT = "#d0d0d0"
LABEL = "#7a7a7a"
RED = "#ff5f5f"
ORANGE = "#ff8700"
CYAN = "#00afd7"
DANGER_ZONE_LINE = "#af8700"
DANGER_ZONE_FILL = "#2a2412"
GREEN = "#00d787"
BEAM = "#00875f"
BADGE_RED = "#d70000"
BADGE_GREEN = "#00af5f"
PERSON = "#e8e8e8"
STALE = "#5f5f5f"                       
WALL = "#4e4e4e"                       

FONT = ("Helvetica", 11)
FONT_BOLD = ("Helvetica", 11, "bold")
FONT_TITLE = ("Helvetica", 14, "bold")
FONT_VALUE = ("Courier", 12, "bold")

STOP_REASONS = {1: "person in danger zone", 2: "invalid scan"}

def parse(packet):
    """'LIDAR name=value ... scan=d0,d1,...'  ->  dict, or None if it is not ours"""
    words = packet.decode(errors="replace").split()
    if not words or words[0] != "LIDAR":
        return None
    data = {}
    try:
        for word in words[1:]:
            name, _, value = word.partition("=")
            if name == "scan":
                data[name] = [int(x) for x in value.split(",")]
            else:
                data[name] = int(value)
    except ValueError:
        return None
    return data


def reading_colour(distance_cm, danger_zone_cm):
    if distance_cm < danger_zone_cm:
        return RED
    if distance_cm < 2 * danger_zone_cm:
        return ORANGE
    return CYAN


class Viewer:
    def __init__(self, root):
        self.root = root
        root.title("LiDAR safety scanner  (UDP port %d)" % PORT)
        root.configure(bg=BACKGROUND)
        root.geometry("1180x720")

        # UDP socket: we only listen, the exercise sends
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("127.0.0.1", PORT))
        self.sock.setblocking(False)

        self.data = None                    # last packet
        self.data_time = 0.0                # when it arrived
        self.drawn_scan = None              # scan number currently drawn
        self.room_drawn = False             # the room comes with the packets: drawn once the first one arrives
        self.valid_scan = None              # readings of the last scan with no missing readings
        self.head_deg = 0.0                 # laser direction in the last packet
        self.speed_deg_s = 0.0              # how fast the head turns (estimated from the packets)
        self.person_velocity = (0.0, 0.0)   # how fast the person walks [cm/s] (estimated)
        self.lidar_scan_seen = None         # last scan number looked at
        self.lidar_in_danger_zone = False   # a reading inside the danger zone in the last scan
        self.lidar_intrusions = 0           # times that went from no to yes (since the viewer started)

        left = tk.Frame(root, bg=BACKGROUND)
        left.pack(side="left", fill="both", expand=True)
        self.build_legend(left)
        self.canvas = tk.Canvas(left, bg=BACKGROUND, highlightthickness=0)
        self.canvas.pack(side="top", fill="both", expand=True)
        self.canvas.bind("<Configure>", lambda event: self.draw_background())
        self.build_panel()

        root.protocol("WM_DELETE_WINDOW", self.close)
        self.refresh()

    # ------------------------------------------------------------ panel
    def build_panel(self):
        panel = tk.Frame(self.root, bg=PANEL, width=330, padx=18, pady=16)
        panel.pack(side="right", fill="y")
        panel.pack_propagate(False)

        tk.Label(panel, text="LiDAR SAFETY SCANNER", font=FONT_TITLE, fg=TEXT, bg=PANEL).pack(anchor="w")
        self.connection = tk.Label(panel, text="", font=FONT, fg=LABEL, bg=PANEL)
        self.connection.pack(anchor="w", pady=(0, 8))

        self.robot = tk.Label(panel, text="", font=("Helvetica", 16, "bold"), fg="white",
                              bg=PANEL, pady=8)
        self.robot.pack(fill="x")
        self.robot_reason = tk.Label(panel, text="", font=FONT, fg=RED, bg=PANEL)
        self.robot_reason.pack(anchor="w", pady=(4, 6))

        self.values = {}
        for name, title in (("scan", "scan"), ("speed", "speed"), ("nearest", "nearest object"),
                            ("missing", "missing readings")):
            self.values[name] = self.add_row(panel, title)

        tk.Label(panel, text="map accuracy", font=FONT, fg=LABEL, bg=PANEL).pack(anchor="w", pady=(8, 2))
        self.bar = tk.Canvas(panel, height=16, bg=PANEL, highlightthickness=0)
        self.bar.pack(fill="x")
        self.accuracy = tk.Label(panel, text="", font=FONT_VALUE, fg=TEXT, bg=PANEL)
        self.accuracy.pack(anchor="w", pady=(2, 6))

        tk.Label(panel, text="LiDAR View", font=FONT_BOLD, fg=TEXT, bg=PANEL).pack(anchor="w", pady=(4, 0))
        tk.Label(panel, text="from the scanner's readings", font=FONT, fg=LABEL, bg=PANEL).pack(anchor="w")
        for name, title in (("lidar_in_danger_zone", "person in danger zone"), ("lidar_intrusions", "intrusions")):
            self.values[name] = self.add_row(panel, title)

        tk.Label(panel, text="Real World View", font=FONT_BOLD, fg=TEXT, bg=PANEL).pack(anchor="w", pady=(10, 0))
        tk.Label(panel, text="the simulation's truth", font=FONT, fg=LABEL, bg=PANEL).pack(anchor="w")
        for name, title in (("in_danger_zone", "person in danger zone"), ("intrusions", "intrusions"),
                            ("violations", "safety violations")):
            self.values[name] = self.add_row(panel, title)

    def add_row(self, panel, title):
        row = tk.Frame(panel, bg=PANEL)
        row.pack(fill="x", pady=1)
        tk.Label(row, text=title, font=FONT, fg=LABEL, bg=PANEL).pack(side="left")
        value = tk.Label(row, text="-", font=FONT_VALUE, fg=TEXT, bg=PANEL)
        value.pack(side="right")
        return value

    def build_legend(self, parent):
        """two rows under the map"""
        legend = tk.Canvas(parent, height=58, bg=BACKGROUND, highlightthickness=0)
        legend.pack(side="bottom", fill="x", padx=16, pady=(0, 8))

        x, y = 4, 14                                   
        legend.create_oval(x, y - 6, x + 12, y + 6, fill=GREEN, outline="")
        legend.create_text(x + 22, y, text="scanner + robot arm", anchor="w", font=FONT, fill=TEXT)
        x = 200
        legend.create_oval(x, y - 8, x + 16, y + 8, fill=DANGER_ZONE_FILL, outline=DANGER_ZONE_LINE, dash=(3, 2))
        legend.create_text(x + 24, y, text="danger zone", anchor="w", font=FONT, fill=TEXT)
        x = 370
        for i, colour in enumerate((RED, ORANGE, CYAN)):
            legend.create_oval(x + 7 * i, y - 3, x + 6 + 7 * i, y + 3, fill=colour, outline="")
        legend.create_text(x + 28, y, text="readings: inside / close / far",
                           anchor="w", font=FONT, fill=TEXT)

        x, y = 4, 42                                    
        legend.create_line(x, y, x + 16, y, fill=BEAM, width=3)
        legend.create_text(x + 22, y, text="laser beam", anchor="w", font=FONT, fill=TEXT)
        x = 200
        legend.create_oval(x, y - 9, x + 18, y + 9, outline=PERSON, width=2, dash=(4, 2))
        legend.create_text(x + 24, y, text="person's real position", anchor="w", font=FONT, fill=TEXT)
        x = 370
        for i in range(3):
            legend.create_oval(x + 7 * i, y - 3, x + 6 + 7 * i, y + 3, fill=STALE, outline="")
        legend.create_text(x + 28, y, text="previous valid scan",
                           anchor="w", font=FONT, fill=TEXT)
        x = 580
        legend.create_rectangle(x, y - 7, x + 18, y + 7, outline=WALL, width=2, dash=(6, 4))
        legend.create_text(x + 26, y, text="room walls + pillar", anchor="w", font=FONT, fill=TEXT)

    # ------------------------------------------------------------ map geometry
    def to_screen(self, x_cm, y_cm):
        """cm around the scanner -> pixels on the canvas (y grows upwards in the cell)"""
        width, height = self.canvas.winfo_width(), self.canvas.winfo_height()
        scale = 0.94 * min(width / (VIEW_RIGHT - VIEW_LEFT), height / (VIEW_TOP - VIEW_BOTTOM))
        middle_x = (VIEW_LEFT + VIEW_RIGHT) / 2
        middle_y = (VIEW_BOTTOM + VIEW_TOP) / 2
        return width / 2 + (x_cm - middle_x) * scale, height / 2 - (y_cm - middle_y) * scale

    def circle(self, radius_cm, **options):
        x0, y0 = self.to_screen(-radius_cm, radius_cm)
        x1, y1 = self.to_screen(radius_cm, -radius_cm)
        return self.canvas.create_oval(x0, y0, x1, y1, **options)

    def draw_background(self):
        """distance rings, room and the danger zone: redrawn only when the window changes size
        (and once when the first packet brings the room)"""
        c = self.canvas
        c.delete("all")
        for radius in range(RING_STEP_CM, 700, RING_STEP_CM):
            self.circle(radius, outline=RING)
            x, y = self.to_screen(radius * 0.707, radius * 0.707)
            c.create_text(x + 4, y - 4, text="%d m" % (radius // 100), fill=RING, anchor="sw", font=FONT)
        self.room_drawn = self.data is not None and "room_left" in self.data
        if self.room_drawn:
            d = self.data
            x0, y0 = self.to_screen(d["room_left"], d["room_top"])
            x1, y1 = self.to_screen(d["room_right"], d["room_bottom"])
            c.create_rectangle(x0, y0, x1, y1, outline=WALL, width=2, dash=(6, 4))
            x0, y0 = self.to_screen(d["pillar_x"] - d["pillar_r"], d["pillar_y"] + d["pillar_r"])
            x1, y1 = self.to_screen(d["pillar_x"] + d["pillar_r"], d["pillar_y"] - d["pillar_r"])
            c.create_oval(x0, y0, x1, y1, outline=WALL, width=2, dash=(6, 4))
        danger_zone = self.data["danger_zone_cm"] if self.data else 100
        self.circle(danger_zone, fill=DANGER_ZONE_FILL, outline=DANGER_ZONE_LINE, dash=(4, 3), width=2, tags="danger_zone")
        self.drawn_scan = None          

    # ------------------------------------------------------------ periodic update
    def receive(self):
        """read every packet waiting, keep the newest one"""
        while True:
            try:
                packet = self.sock.recv(65536)
            except BlockingIOError:
                return
            data = parse(packet)
            if not data:
                continue
            now = time.time()
            head = data["head_step"] * data["deg_per_step"]
            if self.data is not None and now - self.data_time < 0.5:
                turned = (head - self.head_deg) % 360
                elapsed = now - self.data_time
                if elapsed > 0.001:
                    self.speed_deg_s = 0.8 * self.speed_deg_s + 0.2 * turned / elapsed
                    vx = (data["person_x"] - self.data["person_x"]) / elapsed
                    vy = (data["person_y"] - self.data["person_y"]) / elapsed
                    self.person_velocity = (0.7 * self.person_velocity[0] + 0.3 * vx,
                                            0.7 * self.person_velocity[1] + 0.3 * vy)
            self.head_deg = head
            self.data, self.data_time = data, now
            self.update_lidar_view(data)

    def update_lidar_view(self, data):
        """person in danger zone / intrusions as the LiDAR sees them: from the readings of each scan"""
        number = data["scan_number"]
        if self.lidar_scan_seen is not None and number < self.lidar_scan_seen:
            self.lidar_intrusions = 0               
            self.lidar_in_danger_zone = False
        if number == self.lidar_scan_seen or number == 0:
            return
        self.lidar_scan_seen = number
        in_danger_zone = any(0 <= distance < data["danger_zone_cm"] for distance in data["scan"])
        if in_danger_zone and not self.lidar_in_danger_zone:
            self.lidar_intrusions += 1
        self.lidar_in_danger_zone = in_danger_zone

    def refresh(self):
        self.receive()
        connected = self.data is not None and time.time() - self.data_time < NO_DATA_AFTER_S
        if connected:
            self.draw_map()
            self.update_panel()
        else:
            self.draw_waiting()
        self.root.after(REFRESH_MS, self.refresh)

    def draw_map(self):
        if not self.room_drawn and "room_left" in self.data:
            self.draw_background()
        c, d = self.canvas, self.data
        c.delete("waiting")

        if d["scan_number"] != self.drawn_scan:
            c.delete("scan")
            stale = d["missing"] > 0
            if not stale:
                self.valid_scan = d["scan"]
            for step, distance in enumerate(self.valid_scan or []):
                if distance < 0:                # no reading
                    continue
                angle = math.radians(step * d["deg_per_step"])
                x, y = self.to_screen(distance * math.sin(angle), distance * math.cos(angle))
                r = POINT_RADIUS_PX
                c.create_oval(x - r, y - r, x + r, y + r, outline="",
                              fill=STALE if stale else reading_colour(distance, d["danger_zone_cm"]),
                              tags="scan")
            self.drawn_scan = d["scan_number"]

        c.delete("beam")
        since = min(time.time() - self.data_time, 0.06)
        head = (self.head_deg + self.speed_deg_s * since) % 360
        length = d["beam_cm"]
        angle = math.radians(head)
        x0, y0 = self.to_screen(0, 0)
        x1, y1 = self.to_screen(length * math.sin(angle), length * math.cos(angle))
        c.create_line(x0, y0, x1, y1, fill=BEAM, width=3, tags="beam")
        c.tag_raise("scan")

        c.delete("person")
        x = d["person_x"] + self.person_velocity[0] * since
        y = d["person_y"] + self.person_velocity[1] * since
        r = d["person_r"]
        x0, y0 = self.to_screen(x - r, y + r)
        x1, y1 = self.to_screen(x + r, y - r)
        c.create_oval(x0, y0, x1, y1, outline=PERSON, width=2, dash=(5, 3), tags="person")

        c.delete("scanner")
        x, y = self.to_screen(0, 0)
        c.create_oval(x - 9, y - 9, x + 9, y + 9, fill=RED if d["stop"] else GREEN,
                      outline=BACKGROUND, width=2, tags="scanner")

    def draw_waiting(self):
        c = self.canvas
        c.delete("scan", "beam", "person", "scanner", "waiting")
        self.drawn_scan = None
        self.valid_scan = None          
        x, y = self.to_screen(25, 230)
        c.create_text(x, y, text="waiting for the LiDAR program (UDP port %d)\n\n"
                                 "start it in another terminal:   sudo ./lidar" % PORT,
                      fill=TEXT, font=("Helvetica", 14), justify="center", tags="waiting")
        self.connection.config(text="no data")
        self.robot.config(text="", bg=PANEL)
        self.robot_reason.config(text="")

    def update_panel(self):
        d = self.data
        self.connection.config(text="receiving")
        if d["stop"]:
            self.robot.config(text="ROBOT ARM  STOPPED", bg=BADGE_RED, fg="white")
            self.robot_reason.config(text=STOP_REASONS.get(d.get("stop_reason"), "stopped"))
        else:
            self.robot.config(text="ROBOT ARM  RUNNING", bg=BADGE_GREEN, fg="black")
            self.robot_reason.config(text="")

        self.values["scan"].config(text="#%d" % d["scan_number"])
        self.values["speed"].config(text="%d RPM" % d["rpm"])
        self.values["nearest"].config(text="%d cm at %d°" % (d["nearest_cm"], d["nearest_deg"])
                                      if d["nearest_deg"] >= 0 else "-")
        self.values["missing"].config(text="%d" % d["missing"], fg=RED if d["missing"] else TEXT)
        self.values["in_danger_zone"].config(text="YES" if d["in_danger_zone"] else "no",
                                       fg=RED if d["in_danger_zone"] else TEXT)
        self.values["intrusions"].config(text="%d" % d["intrusions"])
        self.values["lidar_in_danger_zone"].config(text="YES" if self.lidar_in_danger_zone else "no",
                                             fg=RED if self.lidar_in_danger_zone else TEXT)
        self.values["lidar_intrusions"].config(text="%d" % self.lidar_intrusions)
        self.values["violations"].config(text="%d" % d["violations"],
                                          fg=RED if d["violations"] else GREEN)

        self.bar.delete("all")
        width = self.bar.winfo_width()
        self.bar.create_rectangle(0, 2, width, 14, fill=RING, outline="")
        self.bar.create_rectangle(0, 2, width * d["acc_avg"] / 100, 14, fill=GREEN, outline="")
        self.accuracy.config(text="average %3d%%   last %3d%%" % (d["acc_avg"], d["acc_last"]))

    def close(self):
        self.sock.close()
        self.root.destroy()


def main():
    root = tk.Tk()
    try:
        viewer = Viewer(root)
    except OSError as error:
        root.destroy()
        sys.exit("Cannot listen on UDP port %d: %s (is another viewer already running?)" % (PORT, error))
    try:
        root.mainloop()
    except KeyboardInterrupt:         
        viewer.close()


if __name__ == "__main__":
    main()
