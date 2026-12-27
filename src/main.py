import math
import threading
import time
import pygame

try:
    import dronecan
    HAS_DRONECAN = True
except ImportError:
    HAS_DRONECAN = False

WIDTH, HEIGHT = 1100, 760
FPS = 60

TRACK_WIDTH = 118
CAR_RADIUS = 24

GRASS = (35, 115, 58)
ROAD = (68, 70, 75)
WHITE = (245, 245, 245)
BLACK = (15, 15, 18)
KERB_RED = (220, 35, 40)

GRAVITY_MPS2 = 9.80665

# Camera follows the player
CAMERA_SMOOTHING = 5.0


# ==================================================
# UTILITIES
# ==================================================

def clamp(value, low, high):
    return max(low, min(high, value))


def distance(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


def dot(a, b):
    return a[0] * b[0] + a[1] * b[1]


def normalize(v):
    length = math.hypot(v[0], v[1])
    if length == 0:
        return 0.0, 0.0
    return v[0] / length, v[1] / length


def angle_difference(target, current):
    return (target - current + 180) % 360 - 180


def world_to_screen(point, camera):
    return (
        int(point[0] - camera[0]),
        int(point[1] - camera[1])
    )


# ==================================================
# DRONECAN ACCELEROMETER CONTROLLER (PLAYER 1)
# ==================================================

class IMUController:
    """Reads DroneCAN RawIMU accelerometer_latest in a background thread."""

    def __init__(self, can_iface="slcan0", node_id=127, target_nid=42, bitrate=1000000, timeout_s=2.5):
        self.can_iface = can_iface
        self.node_id = node_id
        self.target_nid = target_nid
        self.bitrate = bitrate
        self.timeout_s = timeout_s

        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread = None

        # Seeded from observed stationary RawIMU baseline
        self.bias = [0.39, 0.08, 9.49]
        self.raw_acc = [0.39, 0.08, 9.49]
        self.smooth_acc = [0.39, 0.08, 9.49]
        self.last_rx_time = 0.0
        self.frame_count = 0
        self.connected = False
        self.error = None

        # Tilt mapping parameters (degrees)
        self.steer_deadzone_deg = 4.0
        self.steer_max_deg = 32.0
        self.pitch_deadzone_deg = 3.5
        self.pitch_max_deg = 14.0
        self.roll_ema_alpha = 0.30
        self.pitch_ema_alpha = 0.85

        # Mount axis signs (toggle steer sign at runtime with 'I' if left/right are swapped)
        self.steer_sign = -1.0
        self.pitch_sign = -1.0

    def start(self):
        if not HAS_DRONECAN:
            self.error = "dronecan module not installed"
            return
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def stop(self):
        self._stop.set()
        if self._thread and self._thread.is_alive():
            self._thread.join(timeout=1.0)

    def _on_raw_imu(self, event):
        if self.target_nid is not None and event.transfer.source_node_id != self.target_nid:
            return

        acc = event.message.accelerometer_latest
        ax, ay, az = float(acc[0]), float(acc[1]), float(acc[2])

        # Reject extreme shock/glitch spikes beyond ~2.5g for control mapping
        mag = math.hypot(ax, ay, az)
        if mag > 25.0 or mag < 1.0:
            return

        now = time.monotonic()
        with self._lock:
            self.raw_acc = [ax, ay, az]
            ar = self.roll_ema_alpha
            ap = self.pitch_ema_alpha
            self.smooth_acc = [
                ap * ax + (1.0 - ap) * self.smooth_acc[0],
                ar * ay + (1.0 - ar) * self.smooth_acc[1],
                ap * az + (1.0 - ap) * self.smooth_acc[2],
            ]
            self.last_rx_time = now
            self.frame_count += 1
            self.connected = True
            self.error = None

    def _run(self):
        try:
            node = dronecan.make_node(
                self.can_iface,
                node_id=self.node_id,
                bitrate=self.bitrate,
            )
            node.add_handler(dronecan.uavcan.equipment.ahrs.RawIMU, self._on_raw_imu)
            while not self._stop.is_set():
                try:
                    node.spin(0.05)
                except Exception:
                    time.sleep(0.05)
        except Exception as exc:
            with self._lock:
                self.error = str(exc)
                self.connected = False

    def tare(self):
        with self._lock:
            self.bias = list(self.raw_acc)
            self.smooth_acc = list(self.raw_acc)

    def toggle_steer_sign(self):
        with self._lock:
            self.steer_sign *= -1.0
            return self.steer_sign

    def is_fresh(self):
        with self._lock:
            return self.connected and (time.monotonic() - self.last_rx_time) <= self.timeout_s

    def status_text(self):
        with self._lock:
            if self.error:
                return f"ERR: {self.error}"
            if not self.connected:
                return "WAITING FOR CAN"
            age = time.monotonic() - self.last_rx_time
            state = "LIVE" if age <= self.timeout_s else f"STALE ({age:.1f}s)"
            return f"{state} | frames={self.frame_count} | sign={self.steer_sign:+.0f}"

    @staticmethod
    def _norm_axis(angle_deg, deadzone, max_deg, expo=1.0):
        mag = abs(angle_deg)
        if mag <= deadzone:
            return 0.0
        sign = 1.0 if angle_deg > 0 else -1.0
        t = clamp((mag - deadzone) / max(1e-6, max_deg - deadzone), 0.0, 1.0)
        return sign * (t ** expo)

    def get_controls(self, handbrake=False):
        with self._lock:
            ax, ay, az = self.smooth_acc
            bx, by, bz = self.bias
            steer_sign = self.steer_sign
            pitch_sign = self.pitch_sign

        # Keep vertical gravity reference anchored around ~1g so tare offsets do not skew angles
        cx = ax - bx
        cy = ay - by
        cz = (az - bz) + GRAVITY_MPS2
        if abs(cz) < 1e-3:
            cz = GRAVITY_MPS2

        roll_deg = math.degrees(math.atan2(cy, cz)) * steer_sign
        pitch_deg = math.degrees(math.atan2(-cx, math.hypot(cy, cz))) * pitch_sign

        steer = clamp(
            self._norm_axis(roll_deg, self.steer_deadzone_deg, self.steer_max_deg, expo=1.45),
            -1.0,
            1.0,
        )
        throttle_norm = self._norm_axis(
            pitch_deg, self.pitch_deadzone_deg, self.pitch_max_deg, expo=0.75
        )
        brake_norm = self._norm_axis(
            pitch_deg, self.pitch_deadzone_deg, self.pitch_max_deg, expo=0.85
        )

        throttle = clamp(throttle_norm, 0.0, 1.0) if throttle_norm > 0 else 0.0
        brake = clamp(-brake_norm, 0.0, 1.0) if brake_norm < 0 else 0.0

        return {
            "throttle": throttle,
            "brake": brake,
            "steer": steer,
            "handbrake": handbrake,
        }, roll_deg, pitch_deg


# ==================================================
# TRACK GEOMETRY
# ==================================================

# 2D centreline traced from the Monaco circuit map (Start -> 1 -> ... -> 19 -> Start).
MAP_TRACE_POINTS = [
    # Start/Finish straight -> Sainte-Devote (Turn 1)
    (210, 560), (250, 480), (295, 405), (345, 345), (372, 338), (388, 365),
    # Beau Rivage -> Massenet -> Casino (Turns 2 - 4)
    (430, 435), (485, 515), (545, 585), (605, 625), (655, 610),
    (675, 555), (690, 495), (730, 475),
    # Casino -> Mirabeau -> Fairmont Hairpin (Turns 5 - 7)
    (795, 475), (865, 475), (910, 485), (920, 525), (895, 565),
    (855, 585), (835, 615), (845, 645), (870, 640),
    # Portier -> Harbour / Tunnel (Turns 8 - 9)
    (895, 605), (925, 610), (940, 645), (915, 680),
    (845, 725), (765, 765), (685, 765), (615, 725),
    # Nouvelle Chicane -> Tabac (Turns 10 - 12)
    (555, 665), (515, 625), (495, 635), (482, 622), (455, 595),
    (405, 545), (365, 495), (345, 465),
    # Swimming Pool Chicane (Turns 13 - 16)
    (305, 485), (275, 515), (275, 555), (245, 585), (215, 585), (205, 615),
    # La Rascasse -> Anthony Noghes (Turns 17 - 19)
    (185, 675), (165, 745), (145, 785), (120, 775), (115, 735),
    (130, 675), (155, 625), (185, 585),
]

MAP_SCALE = 4.5
CONTROL_POINTS = [
    (2200 + (x - 530) * MAP_SCALE,
     1800 + (y - 560) * MAP_SCALE)
    for x, y in MAP_TRACE_POINTS
]


def catmull_rom(p0, p1, p2, p3, t):
    t2 = t * t
    t3 = t2 * t

    x = 0.5 * (
        2 * p1[0]
        + (-p0[0] + p2[0]) * t
        + (2 * p0[0] - 5 * p1[0] + 4 * p2[0] - p3[0]) * t2
        + (-p0[0] + 3 * p1[0] - 3 * p2[0] + p3[0]) * t3
    )

    y = 0.5 * (
        2 * p1[1]
        + (-p0[1] + p2[1]) * t
        + (2 * p0[1] - 5 * p1[1] + 4 * p2[1] - p3[1]) * t2
        + (-p0[1] + 3 * p1[1] - 3 * p2[1] + p3[1]) * t3
    )

    return x, y


def build_track(points, samples=18):
    result = []
    count = len(points)

    for i in range(count):
        p0 = points[(i - 1) % count]
        p1 = points[i]
        p2 = points[(i + 1) % count]
        p3 = points[(i + 2) % count]

        for j in range(samples):
            t = j / samples
            result.append(catmull_rom(p0, p1, p2, p3, t))

    return result


TRACK = build_track(CONTROL_POINTS, samples=18)
TRACK_SOURCE = "Monaco 2D circuit map (corners 1-19)"


def get_tangent(index):
    a = TRACK[(index - 1) % len(TRACK)]
    b = TRACK[(index + 1) % len(TRACK)]
    return normalize((b[0] - a[0], b[1] - a[1]))


def get_track_angle(index):
    tangent = get_tangent(index)
    return math.degrees(math.atan2(tangent[0], -tangent[1]))


# ==================================================
# TRACK DISTANCE AND COLLISION
# ==================================================

def point_segment_distance(px, py, a, b):
    dx = b[0] - a[0]
    dy = b[1] - a[1]
    length_sq = dx * dx + dy * dy

    if length_sq == 0:
        return math.hypot(px - a[0], py - a[1])

    t = ((px - a[0]) * dx + (py - a[1]) * dy) / length_sq
    t = clamp(t, 0, 1)

    cx = a[0] + dx * t
    cy = a[1] + dy * t
    return math.hypot(px - cx, py - cy)


def find_nearest_track_index(x, y):
    best_index = 0
    best_distance = float("inf")

    for i, point in enumerate(TRACK):
        d = math.hypot(x - point[0], y - point[1])
        if d < best_distance:
            best_distance = d
            best_index = i

    return best_index, best_distance


def track_distance(x, y):
    index, _ = find_nearest_track_index(x, y)
    a = TRACK[index]
    b = TRACK[(index + 1) % len(TRACK)]
    return point_segment_distance(x, y, a, b)


def on_track(x, y):
    return track_distance(x, y) <= TRACK_WIDTH / 2


# ==================================================
# CHECKPOINT SYSTEM
# ==================================================

CHECKPOINT_INDICES = [
    0,
    len(TRACK) // 4,
    len(TRACK) // 2,
    3 * len(TRACK) // 4
]


def checkpoint_geometry(index):
    center = TRACK[index]
    tangent = get_tangent(index)
    normal = (-tangent[1], tangent[0])
    half_width = TRACK_WIDTH / 2

    a = (center[0] - normal[0] * half_width, center[1] - normal[1] * half_width)
    b = (center[0] + normal[0] * half_width, center[1] + normal[1] * half_width)
    return center, tangent, normal, a, b


CHECKPOINTS = [checkpoint_geometry(i) for i in CHECKPOINT_INDICES]


# ==================================================
# TRACK DRAWING
# ==================================================

def draw_band(screen, pts, color, thickness):
    radius = max(1, thickness // 2)
    pygame.draw.lines(screen, color, True, pts, thickness)
    for p in pts:
        pygame.draw.circle(screen, color, p, radius)


def draw_track(screen, camera):
    screen.fill(GRASS)
    pts = [world_to_screen(p, camera) for p in TRACK]

    draw_band(screen, pts, (20, 22, 24), TRACK_WIDTH + 22)
    draw_band(screen, pts, WHITE, TRACK_WIDTH + 12)
    draw_band(screen, pts, ROAD, TRACK_WIDTH)

    half = TRACK_WIDTH / 2 - 4
    n = len(TRACK)
    for i in range(0, n, 4):
        a = TRACK[i]
        b = TRACK[(i + 4) % n]
        tang_a = get_tangent(i)
        tang_b = get_tangent((i + 4) % n)
        norm_a = (-tang_a[1], tang_a[0])
        norm_b = (-tang_b[1], tang_b[0])
        color = KERB_RED if (i // 4) % 2 == 0 else WHITE
        for side in (-1, 1):
            p1 = (a[0] + norm_a[0] * half * side, a[1] + norm_a[1] * half * side)
            p2 = (b[0] + norm_b[0] * half * side, b[1] + norm_b[1] * half * side)
            pygame.draw.line(
                screen,
                color,
                world_to_screen(p1, camera),
                world_to_screen(p2, camera),
                7
            )

    cp = CHECKPOINTS[0]
    pygame.draw.line(
        screen,
        WHITE,
        world_to_screen(cp[3], camera),
        world_to_screen(cp[4], camera),
        5
    )


# ==================================================
# F1 CAR GRAPHICS
# ==================================================

def create_f1_car(color, accent, number):
    surface = pygame.Surface((100, 150), pygame.SRCALPHA)

    pygame.draw.ellipse(surface, (0, 0, 0, 90), (12, 10, 76, 132))

    tyres = [(9, 34), (69, 34), (9, 99), (69, 99)]
    for tx, ty in tyres:
        pygame.draw.rect(surface, BLACK, (tx, ty, 22, 35), border_radius=7)
        pygame.draw.rect(surface, (55, 55, 58), (tx + 3, ty + 4, 16, 27), border_radius=5)

    pygame.draw.polygon(surface, BLACK, [(10, 116), (90, 116), (96, 130), (4, 130)])
    pygame.draw.rect(surface, accent, (5, 119, 90, 5))

    pygame.draw.polygon(
        surface,
        BLACK,
        [
            (50, 5), (58, 17), (62, 38), (72, 55), (72, 103),
            (65, 121), (35, 121), (28, 103), (28, 55), (38, 38), (42, 17)
        ]
    )
    pygame.draw.polygon(
        surface,
        color,
        [
            (50, 8), (56, 22), (59, 42), (66, 58), (65, 101),
            (59, 116), (41, 116), (35, 101), (34, 58), (41, 42), (44, 22)
        ]
    )

    pygame.draw.polygon(surface, accent, [(50, 5), (55, 20), (50, 38), (45, 20)])

    pygame.draw.polygon(
        surface,
        BLACK,
        [(22, 31), (78, 31), (94, 43), (87, 48), (13, 48), (6, 43)]
    )
    pygame.draw.polygon(surface, accent, [(9, 40), (91, 40), (86, 45), (14, 45)])

    pygame.draw.polygon(surface, accent, [(32, 58), (39, 56), (40, 89), (34, 96)])
    pygame.draw.polygon(surface, accent, [(68, 58), (61, 56), (60, 89), (66, 96)])

    pygame.draw.polygon(surface, color, [(50, 38), (58, 53), (56, 80), (50, 91), (44, 80), (42, 53)])

    pygame.draw.ellipse(surface, BLACK, (39, 52, 22, 34))
    pygame.draw.ellipse(surface, (25, 30, 38), (42, 55, 16, 27))
    pygame.draw.circle(surface, accent, (50, 66), 7)

    number_font = pygame.font.SysFont("dejavusans", 14, bold=True)
    number_text = number_font.render(str(number), True, WHITE)
    surface.blit(number_text, number_text.get_rect(center=(50, 103)))

    return surface


# ==================================================
# VEHICLE DYNAMICS
# ==================================================

class Car:

    def __init__(self, x, y, angle, color, accent, controls, label, number, is_ai=False):
        self.x = float(x)
        self.y = float(y)
        self.prev_x = self.x
        self.prev_y = self.y
        self.angle = float(angle)

        self.vx = 0.0
        self.vy = 0.0

        self.color = color
        self.accent = accent
        self.controls = controls
        self.label = label
        self.is_ai = is_ai

        self.laps = 0
        self.next_checkpoint = 1

        self.off_track = False
        self.drifting = False

        self.car_image = create_f1_car(color, accent, number)

    @property
    def speed(self):
        return math.hypot(self.vx, self.vy)

    def update(self, controls, dt):
        self.prev_x = self.x
        self.prev_y = self.y

        throttle = controls["throttle"]
        brake = controls["brake"]
        steer = controls["steer"]
        handbrake = controls["handbrake"]

        radians = math.radians(self.angle)
        forward = (math.sin(radians), -math.cos(radians))
        right = (math.cos(radians), math.sin(radians))

        longitudinal = dot((self.vx, self.vy), forward)
        lateral = dot((self.vx, self.vy), right)

        # Engine
        longitudinal += throttle * 340 * dt
        if throttle > 0.15 and longitudinal < 35.0:
            longitudinal = max(longitudinal, 35.0)

        if brake:
            if longitudinal > 0:
                longitudinal -= 390 * dt
            else:
                longitudinal -= 170 * dt

        # Speed limits
        longitudinal = clamp(longitudinal, -90, 420)
        longitudinal *= 0.992 ** (dt * 60)

        if handbrake:
            lateral *= 0.985 ** (dt * 60)
            self.drifting = abs(lateral) > 20
        else:
            lateral *= 0.80 ** (dt * 60)
            self.drifting = abs(lateral) > 30

        # Steering depends on speed (fixed operator precedence: multiplication, not subtraction)
        steering_strength = 0.30 + min(abs(longitudinal), 240) / 240
        steering_rate = 88 * steering_strength

        if handbrake:
            steering_rate *= 0.75

        direction = 1.0 if longitudinal >= 0 else -1.0
        self.angle += steer * steering_rate * dt * direction

        radians = math.radians(self.angle)
        forward = (math.sin(radians), -math.cos(radians))
        right = (math.cos(radians), math.sin(radians))

        self.vx = forward[0] * longitudinal + right[0] * lateral
        self.vy = forward[1] * longitudinal + right[1] * lateral

        self.off_track = track_distance(self.x, self.y) > TRACK_WIDTH / 2 - CAR_RADIUS

        if self.off_track:
            self.vx *= 0.94 ** (dt * 60)
            self.vy *= 0.94 ** (dt * 60)
            self.angle += steer * 20 * dt

        self.x += self.vx * dt
        self.y += self.vy * dt

        self.update_checkpoints()

    def update_checkpoints(self):
        cp = CHECKPOINTS[self.next_checkpoint]
        center, tangent, normal, a, b = cp

        previous = dot((self.prev_x - center[0], self.prev_y - center[1]), tangent)
        current = dot((self.x - center[0], self.y - center[1]), tangent)

        if previous <= 0 and current > 0:
            movement = (self.x - self.prev_x, self.y - self.prev_y)
            if dot(movement, tangent) <= 0:
                return

            denominator = current - previous
            if denominator == 0:
                return

            t = -previous / denominator
            cross_x = self.prev_x + (self.x - self.prev_x) * t
            cross_y = self.prev_y + (self.y - self.prev_y) * t

            lateral_distance = abs(dot((cross_x - center[0], cross_y - center[1]), normal))
            if lateral_distance <= TRACK_WIDTH / 2:
                self.next_checkpoint += 1
                if self.next_checkpoint >= len(CHECKPOINTS):
                    self.next_checkpoint = 0
                    self.laps += 1

    def draw(self, screen, camera, font):
        screen_position = world_to_screen((self.x, self.y), camera)
        car_art = pygame.transform.smoothscale(self.car_image, (52, 78))
        rotated = pygame.transform.rotate(car_art, -self.angle)
        rect = rotated.get_rect(center=screen_position)
        screen.blit(rotated, rect)

        if self.drifting:
            pygame.draw.circle(
                screen,
                (160, 160, 160),
                (screen_position[0] - 20, screen_position[1] + 20),
                5
            )

        label = font.render(self.label, True, WHITE)
        screen.blit(label, label.get_rect(center=(screen_position[0], screen_position[1] - 85)))


# ==================================================
# PLAYER SETUP
# ==================================================

def create_players():
    start_index = min(8, len(TRACK) - 1)
    center = TRACK[start_index]
    tangent = get_tangent(start_index)
    normal = (-tangent[1], tangent[0])
    start_heading = get_track_angle(start_index)

    lane_offset = TRACK_WIDTH * 0.22
    player_pos = (center[0] - normal[0] * lane_offset, center[1] - normal[1] * lane_offset)
    p2_pos = (center[0] + normal[0] * lane_offset, center[1] + normal[1] * lane_offset)

    player = Car(
        player_pos[0], player_pos[1], start_heading,
        (210, 25, 35), (255, 190, 35), None, "PLAYER 1", 1
    )
    player2 = Car(
        p2_pos[0], p2_pos[1], start_heading,
        (25, 75, 200), (240, 240, 240), None, "PLAYER 2", 2,
        is_ai=False
    )
    return player, player2


# ==================================================
# CAMERA
# ==================================================

def update_camera(camera, player, dt):
    target_x = player.x - WIDTH / 2
    target_y = player.y - HEIGHT / 2
    smoothing = min(1.0, CAMERA_SMOOTHING * dt)

    camera[0] += (target_x - camera[0]) * smoothing
    camera[1] += (target_y - camera[1]) * smoothing


# ==================================================
# HUD
# ==================================================

def draw_hud(screen, player, player2, small, input_mode, imu_status, roll_deg, pitch_deg, steer_val):
    hud = [
        "MOTION F1 | MONACO GRAND PRIX CIRCUIT",
        f"TRACK DATA: {TRACK_SOURCE}",
        "M: IMU/KB Toggle   T: Tare IMU   I: Invert Steer   WASD: P1 Fallback   SPACE: P1 Drift   Arrows: P2   R: Reset   F11: Fullscreen",
        f"P1 INPUT: {input_mode} ({imu_status})   Roll: {roll_deg:+5.1f} deg   Pitch: {pitch_deg:+5.1f} deg   Steer: {steer_val:+.2f}",
        f"P1 Speed: {player.speed:5.1f}   Lap: {player.laps}   Checkpoint: {player.next_checkpoint}",
        f"P2 Speed: {player2.speed:5.1f}   Lap: {player2.laps}   Checkpoint: {player2.next_checkpoint}",
        "DRIFT ACTIVE" if player.drifting else "NORMAL GRIP",
        "OFF TRACK" if player.off_track else "TRACK GRIP"
    ]

    for i, line in enumerate(hud):
        text = small.render(line, True, WHITE)
        screen.blit(text, (18, 16 + i * 23))


# ==================================================
# MAIN GAME
# ==================================================

def main():
    pygame.init()
    pygame.display.set_caption("MOTION F1 | 2-Player Racing Simulator")

    global WIDTH, HEIGHT
    screen = pygame.display.set_mode((0, 0), pygame.FULLSCREEN)
    WIDTH, HEIGHT = screen.get_size()

    clock = pygame.time.Clock()
    font = pygame.font.SysFont("dejavusans", 20, bold=True)
    small = pygame.font.SysFont("dejavusans", 16)

    player, player2 = create_players()
    camera = [player.x - WIDTH / 2, player.y - HEIGHT / 2]

    imu = IMUController(can_iface="slcan0", node_id=127, target_nid=42)
    imu.start()
    use_imu = True

    running = True
    while running:
        dt = min(clock.tick(FPS) / 1000.0, 0.04)

        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                running = False

            if event.type == pygame.KEYDOWN:
                if event.key == pygame.K_ESCAPE:
                    running = False
                elif event.key == pygame.K_F11:
                    if pygame.display.get_surface().get_flags() & pygame.FULLSCREEN:
                        screen = pygame.display.set_mode((1280, 800), pygame.RESIZABLE)
                    else:
                        screen = pygame.display.set_mode((0, 0), pygame.FULLSCREEN)
                    WIDTH, HEIGHT = screen.get_size()
                elif event.key == pygame.K_r:
                    player, player2 = create_players()
                    camera = [player.x - WIDTH / 2, player.y - HEIGHT / 2]
                elif event.key == pygame.K_m:
                    use_imu = not use_imu
                elif event.key == pygame.K_t:
                    imu.tare()
                elif event.key == pygame.K_i:
                    imu.toggle_steer_sign()

        keys = pygame.key.get_pressed()
        handbrake = keys[pygame.K_SPACE]

        roll_deg = 0.0
        pitch_deg = 0.0

        if use_imu and imu.is_fresh():
            player_controls, roll_deg, pitch_deg = imu.get_controls(handbrake=handbrake)
            input_mode = "IMU"
        else:
            player_controls = {
                "throttle": 1.0 if keys[pygame.K_w] else 0.0,
                "brake": 1.0 if keys[pygame.K_s] else 0.0,
                "steer": (
                    -1.0 if keys[pygame.K_a]
                    else 1.0 if keys[pygame.K_d]
                    else 0.0
                ),
                "handbrake": handbrake
            }
            input_mode = "KEYBOARD"

        player2_controls = {
            "throttle": 1.0 if keys[pygame.K_UP] else 0.0,
            "brake": 1.0 if keys[pygame.K_DOWN] else 0.0,
            "steer": (
                -1.0 if keys[pygame.K_LEFT]
                else 1.0 if keys[pygame.K_RIGHT]
                else 0.0
            ),
            "handbrake": keys[pygame.K_RSHIFT]
        }

        player.update(player_controls, dt)
        player2.update(player2_controls, dt)
        update_camera(camera, player, dt)

        draw_track(screen, camera)
        player.draw(screen, camera, font)
        player2.draw(screen, camera, font)
        draw_hud(
            screen,
            player,
            player2,
            small,
            input_mode,
            imu.status_text(),
            roll_deg,
            pitch_deg,
            player_controls["steer"],
        )

        pygame.display.flip()

    imu.stop()
    pygame.quit()


if __name__ == "__main__":
    main()
