import pygame
import math
import sys

# --- PID Controller ---
class PID:
    def __init__(self, kp, ki, kd, dt=0.05):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.dt = dt
        self.prev_error = 0
        self.integral = 0

    def compute(self, target, current):
        error = target - current
        self.integral += error * self.dt
        derivative = (error - self.prev_error) / self.dt
        self.prev_error = error
        return self.kp * error + self.ki * self.integral + self.kd * derivative

    def reset(self):
        self.prev_error = 0
        self.integral = 0


# --- Stanley Controller ---
class Stanley:
    def __init__(self, k=1.5):
        self.k = k

    def compute(self, car_x, car_y, car_yaw, speed, waypoints):
        if len(waypoints) < 2:
            return 0.0

        # find closest waypoint
        min_dist = float('inf')
        closest_idx = 0
        for i, (wx, wy) in enumerate(waypoints):
            dist = math.sqrt((car_x - wx)**2 + (car_y - wy)**2)
            if dist < min_dist:
                min_dist = dist
                closest_idx = i

        target_idx = min(closest_idx + 1, len(waypoints) - 1)
        wx, wy     = waypoints[target_idx]
        prev_wx, prev_wy = waypoints[closest_idx]

        # heading error
        path_angle    = math.atan2(wy - prev_wy, wx - prev_wx)
        heading_error = path_angle - car_yaw
        heading_error = (heading_error + math.pi) % (2 * math.pi) - math.pi

        # cross track error
        dx  = car_x - prev_wx
        dy  = car_y - prev_wy
        cte = dx * math.sin(path_angle) - dy * math.cos(path_angle)

        speed   = max(speed, 0.1)
        steering = heading_error + math.atan2(self.k * cte, speed)
        return steering


# --- Vehicle ---
class Vehicle:
    def __init__(self, x, y, yaw=0.0):
        self.x     = x
        self.y     = y
        self.yaw   = yaw
        self.speed = 0.0
        self.width  = 20
        self.length = 36

    def update(self, throttle, steering, dt=0.05):
        # clamp steering
        max_steer = math.radians(35)
        steering  = max(min(steering, max_steer), -max_steer)

        self.speed += throttle * dt
        self.speed  = max(0.0, min(self.speed, 150.0))

        self.x   += self.speed * math.cos(self.yaw) * dt
        self.y   += self.speed * math.sin(self.yaw) * dt
        self.yaw += self.speed * math.tan(steering) / self.length * dt * 10

    def draw(self, screen):
        corners = [
            (-self.length / 2, -self.width / 2),
            ( self.length / 2, -self.width / 2),
            ( self.length / 2,  self.width / 2),
            (-self.length / 2,  self.width / 2),
        ]
        rotated = []
        for cx, cy in corners:
            rx = cx * math.cos(self.yaw) - cy * math.sin(self.yaw) + self.x
            ry = cx * math.sin(self.yaw) + cy * math.cos(self.yaw) + self.y
            rotated.append((rx, ry))

        pygame.draw.polygon(screen, CAR_COLOR, rotated)
        pygame.draw.polygon(screen, ACCENT, rotated, 2)

        # direction arrow
        arrow_len = self.length * 0.7
        ax = self.x + arrow_len * math.cos(self.yaw)
        ay = self.y + arrow_len * math.sin(self.yaw)
        pygame.draw.line(screen, ACCENT, (self.x, self.y), (ax, ay), 2)

    def reset(self, x, y, yaw=0.0):
        self.x     = x
        self.y     = y
        self.yaw   = yaw
        self.speed = 0.0


# --- S-curve path ---
def generate_s_path():
    points = []
    for i in range(120):
        t  = i * 7
        x  = 100 + t
        y  = 300 + 120 * math.sin(t / 120.0 * math.pi * 2)
        points.append((x, y))
    return points


# --- Colors ---
BG         = (15, 17, 22)
GRID_COLOR = (25, 30, 40)
PATH_COLOR = (50, 180, 120)
DOT_COLOR  = (80, 220, 150)
CAR_COLOR  = (230, 180, 50)
ACCENT     = (255, 220, 80)
TRACE_COLOR= (80, 120, 200)
UI_BG      = (20, 24, 32)
UI_BORDER  = (40, 50, 65)
TEXT_COLOR = (200, 210, 220)
DIM_TEXT   = (80, 100, 120)
RED        = (220, 70, 70)
GREEN      = (70, 200, 120)
CYAN       = (70, 200, 220)


# --- Main ---
def main():
    pygame.init()
    W, H   = 1100, 650
    screen = pygame.display.set_mode((W, H))
    pygame.display.set_caption("ADAS Simulator — 2D Top View")
    clock  = pygame.time.Clock()

    font_big  = pygame.font.SysFont("monospace", 15, bold=True)
    font_sm   = pygame.font.SysFont("monospace", 12)
    font_tiny = pygame.font.SysFont("monospace", 11)

    # state
    MODE        = "MENU"   # MENU | CUSTOM | PREDEFINED
    waypoints   = []
    vehicle     = Vehicle(150, 300)
    pid         = PID(kp=1.2, ki=0.05, kd=0.1)
    stanley     = Stanley(k=1.5)
    running_sim = False
    trace       = []
    target_speed = 60.0

    def start_sim(wps, start_x, start_y, start_yaw):
        nonlocal running_sim, trace
        vehicle.reset(start_x, start_y, start_yaw)
        pid.reset()
        trace       = []
        running_sim = True

    s_path = generate_s_path()

    while True:
        dt = clock.tick(60) / 1000.0
        screen.fill(BG)

        # --- grid ---
        for gx in range(0, W, 40):
            pygame.draw.line(screen, GRID_COLOR, (gx, 0), (gx, H))
        for gy in range(0, H, 40):
            pygame.draw.line(screen, GRID_COLOR, (0, gy), (W, gy))

        # ── EVENTS ──
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                pygame.quit(); sys.exit()

            if event.type == pygame.KEYDOWN:
                if event.key == pygame.K_ESCAPE:
                    MODE        = "MENU"
                    running_sim = False
                    waypoints   = []
                    trace       = []

                if event.key == pygame.K_r:
                    running_sim = False
                    trace       = []
                    waypoints   = list(s_path) if MODE == "PREDEFINED" else []
                    if MODE == "PREDEFINED":
                        start_sim(waypoints, s_path[0][0], s_path[0][1], 0)

                if event.key == pygame.K_SPACE and MODE == "CUSTOM":
                    if len(waypoints) >= 2 and not running_sim:
                        yaw = math.atan2(
                            waypoints[1][1] - waypoints[0][1],
                            waypoints[1][0] - waypoints[0][0]
                        )
                        start_sim(waypoints, waypoints[0][0], waypoints[0][1], yaw)

                if event.key == pygame.K_c and MODE == "CUSTOM":
                    waypoints   = []
                    running_sim = False
                    trace       = []

                # speed control
                if event.key == pygame.K_UP:
                    target_speed = min(target_speed + 10, 150)
                if event.key == pygame.K_DOWN:
                    target_speed = max(target_speed - 10, 10)

            if event.type == pygame.MOUSEBUTTONDOWN:
                if MODE == "MENU":
                    mx, my = event.pos
                    # button zones checked below in draw
                    if 400 <= mx <= 680 and 260 <= my <= 310:
                        MODE      = "PREDEFINED"
                        waypoints = list(s_path)
                        start_sim(waypoints, s_path[0][0], s_path[0][1], 0)
                    elif 400 <= mx <= 680 and 330 <= my <= 380:
                        MODE        = "CUSTOM"
                        waypoints   = []
                        running_sim = False

                elif MODE == "CUSTOM" and not running_sim:
                    waypoints.append(event.pos)

        # ── SIM UPDATE ──
        if running_sim and len(waypoints) >= 2:
            steering = stanley.compute(vehicle.x, vehicle.y, vehicle.yaw, vehicle.speed, waypoints)
            throttle = pid.compute(target_speed, vehicle.speed)
            vehicle.update(throttle, steering, dt)
            trace.append((int(vehicle.x), int(vehicle.y)))
            if len(trace) > 1200:
                trace.pop(0)

        # ── DRAW ──

        if MODE == "MENU":
            # title
            title = font_big.render("ADAS  SIMULATOR", True, ACCENT)
            sub   = font_sm.render("2D Top View  |  PID + Stanley", True, DIM_TEXT)
            screen.blit(title, (W//2 - title.get_width()//2, 160))
            screen.blit(sub,   (W//2 - sub.get_width()//2,   195))

            # buttons
            for label, rect, color in [
                ("  S-CURVE PATH  (predefined)", pygame.Rect(400, 260, 280, 50), GREEN),
                ("  CUSTOM PATH   (click to place)", pygame.Rect(400, 330, 280, 50), CYAN),
            ]:
                pygame.draw.rect(screen, UI_BG,    rect, border_radius=6)
                pygame.draw.rect(screen, color,    rect, 2, border_radius=6)
                t = font_big.render(label, True, color)
                screen.blit(t, (rect.x + 10, rect.y + 15))

            hint = font_tiny.render("ESC → menu   R → restart   SPACE → start   ↑↓ → target speed", True, DIM_TEXT)
            screen.blit(hint, (W//2 - hint.get_width()//2, H - 30))

        else:
            # draw trace
            if len(trace) > 1:
                pygame.draw.lines(screen, TRACE_COLOR, False, trace, 2)

            # draw path
            if len(waypoints) > 1:
                pygame.draw.lines(screen, PATH_COLOR, False, waypoints, 2)
            for i, (wx, wy) in enumerate(waypoints):
                r = 5 if i == 0 else 3
                pygame.draw.circle(screen, DOT_COLOR, (int(wx), int(wy)), r)

            # draw vehicle
            vehicle.draw(screen)

            # ── HUD panel ──
            panel = pygame.Rect(10, 10, 220, 200)
            pygame.draw.rect(screen, UI_BG,    panel, border_radius=8)
            pygame.draw.rect(screen, UI_BORDER, panel, 1, border_radius=8)

            def hud(label, value, color, y_off):
                l = font_tiny.render(label, True, DIM_TEXT)
                v = font_big.render(value,  True, color)
                screen.blit(l, (22, 20 + y_off))
                screen.blit(v, (22, 34 + y_off))

            hud("SPEED",        f"{vehicle.speed:.1f} km/h",  ACCENT,  0)
            hud("TARGET SPEED", f"{target_speed:.0f} km/h",   GREEN,  50)
            hud("YAW",          f"{math.degrees(vehicle.yaw):.1f}°", CYAN,  100)
            hud("WAYPOINTS",    f"{len(waypoints)}",           TEXT_COLOR, 150)

            # mode tag
            mode_tag = font_big.render(f"MODE: {MODE}", True, CYAN)
            screen.blit(mode_tag, (W - mode_tag.get_width() - 15, 15))

            # instructions
            lines = [
                "ESC  → menu",
                "R    → restart",
                "↑ ↓  → target speed",
            ]
            if MODE == "CUSTOM":
                lines += [
                    "CLICK → place waypoint",
                    "SPACE → start",
                    "C    → clear waypoints",
                ]
            if not running_sim and MODE == "CUSTOM":
                hint = font_big.render(
                    "Place waypoints then press SPACE" if len(waypoints) < 2 else "Press SPACE to start",
                    True, ACCENT
                )
                screen.blit(hint, (W//2 - hint.get_width()//2, H - 40))

            iy = H - 15 - len(lines) * 16
            for line in lines:
                t = font_tiny.render(line, True, DIM_TEXT)
                screen.blit(t, (W - t.get_width() - 15, iy))
                iy += 16

        pygame.display.flip()


if __name__ == "__main__":
    main()



