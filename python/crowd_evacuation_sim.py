"""Simple interactive crowd evacuation demo using individual people and SPH density.

This is an educational 2-D simulation, not a building-code or life-safety design tool.
The sudden incident is represented as a danger zone; blast physics are not modeled.
"""

import math
from dataclasses import dataclass

import matplotlib.pyplot as plt
import numpy as np
from matplotlib.animation import FuncAnimation
from matplotlib.patches import Circle
from matplotlib.widgets import Button


# ----------------------------- User settings -----------------------------

ROOM_W = 13.0                 # room width in meters
ROOM_H = 8.0                  # room height in meters
N_PEOPLE = 200                # choose a value from 100 to 200

PERSON_WIDTH = 0.55           # approximate shoulder width in meters
PERSON_RADIUS = 0.23           # circle radius used for drawing/collision
EXIT_WIDTH = 1.80              # about 3 people side by side (3 * 0.55 m + clearance)
EXIT_SERVICE_INTERVAL = 1.0    # release up to 3 people through each exit per interval

FREE_WALK_SPEED = 1.25         # average free walking speed, m/s
TIME_STEP = 0.04               # simulation time step, seconds
HAZARD_AFTER = 5.0             # automatic incident time, seconds after Start
HAZARD_RADIUS = 1.20           # displayed danger-zone radius, meters
HAZARD_AVOID_RADIUS = 3.60     # distance where people start avoiding the hazard

SMOOTHING_LENGTH = 0.75        # SPH density smoothing length, meters
COMFORT_DENSITY = 1.8          # approximate density where people begin slowing, people/m^2
OBSTACLES = []                 # optional circular obstacles: [(x, y, radius), ...]
RANDOM_SEED = 7                # same starting crowd each time the simulation resets


# ----------------------------- SPH functions -----------------------------

def cubic_spline_kernel(distance, h):
    """2-D cubic-spline SPH kernel. The support radius is 2h."""
    q = distance / h
    sigma = 10.0 / (7.0 * math.pi * h ** 2)

    if 0 <= q < 1:
        return sigma * (1 - 1.5 * q ** 2 + 0.75 * q ** 3)
    if 1 <= q < 2:
        return sigma * (0.25 * (2 - q) ** 3)
    return 0.0


def cubic_spline_gradient(position_i, position_j, h):
    """Gradient of the 2-D cubic-spline kernel with respect to position_i."""
    difference = position_i - position_j
    distance = np.linalg.norm(difference)

    if distance == 0:
        return np.zeros(2)

    q = distance / h
    sigma = 10.0 / (7.0 * math.pi * h ** 2)

    if 0 <= q < 1:
        dW_dq = sigma * (-3.0 * q + 2.25 * q ** 2)
    elif 1 <= q < 2:
        dW_dq = -0.75 * sigma * (2 - q) ** 2
    else:
        return np.zeros(2)

    return (dW_dq / h) * (difference / distance)


def sph_density_and_gradient(positions, h):
    """Estimate local crowd density and its gradient from individual people."""
    count = len(positions)
    if count == 0:
        return np.zeros(0), np.zeros((0, 2))

    delta = positions[:, None, :] - positions[None, :, :]
    distance = np.linalg.norm(delta, axis=2)
    q = distance / h
    sigma = 10.0 / (7.0 * math.pi * h ** 2)

    weights = np.zeros_like(distance)
    first = (q >= 0) & (q < 1)
    second = (q >= 1) & (q < 2)
    weights[first] = sigma * (1 - 1.5 * q[first] ** 2 + 0.75 * q[first] ** 3)
    weights[second] = sigma * 0.25 * (2 - q[second]) ** 3
    density = np.sum(weights, axis=1)

    dW_dq = np.zeros_like(distance)
    dW_dq[first] = sigma * (-3.0 * q[first] + 2.25 * q[first] ** 2)
    dW_dq[second] = -0.75 * sigma * (2 - q[second]) ** 2
    dW_dr = dW_dq / h
    unit = delta / np.maximum(distance[:, :, None], 1e-12)
    gradient = np.sum(dW_dr[:, :, None] * unit, axis=1)
    return density, gradient


# ------------------------------ Exit layout ------------------------------

@dataclass(frozen=True)
class Exit:
    side: str
    center: float
    width: float

    def wall_point(self):
        if self.side == "left":
            return np.array([0.0, self.center])
        if self.side == "right":
            return np.array([ROOM_W, self.center])
        if self.side == "bottom":
            return np.array([self.center, 0.0])
        return np.array([self.center, ROOM_H])

    def target_point(self, person_position):
        """Return a point just outside this exit, aligned with the person."""
        low = self.center - self.width / 2 + PERSON_RADIUS
        high = self.center + self.width / 2 - PERSON_RADIUS
        if self.side == "left":
            return np.array([-0.45, np.clip(person_position[1], low, high)])
        if self.side == "right":
            return np.array([ROOM_W + 0.45, np.clip(person_position[1], low, high)])
        if self.side == "bottom":
            return np.array([np.clip(person_position[0], low, high), -0.45])
        return np.array([np.clip(person_position[0], low, high), ROOM_H + 0.45])


def make_initial_positions(count, rng):
    """Spread the starting crowd across most of the room."""
    usable_w = ROOM_W - 1.6
    usable_h = ROOM_H - 1.6
    cols = int(math.ceil(math.sqrt(count * usable_w / usable_h)))
    rows = int(math.ceil(count / cols))
    xs = np.linspace(0.8, ROOM_W - 0.8, cols)
    ys = np.linspace(0.8, ROOM_H - 0.8, rows)
    grid = np.array([(x, y) for y in ys for x in xs], dtype=float)[:count]
    grid += rng.uniform(-0.025, 0.025, grid.shape)
    return grid


def exit_candidates():
    """Candidate door centers. Door centers stay away from room corners."""
    margin = EXIT_WIDTH / 2 + 0.35
    values_y = np.arange(margin, ROOM_H - margin + 0.001, 0.4)
    values_x = np.arange(margin, ROOM_W - margin + 0.001, 0.4)
    candidates = []
    candidates += [Exit("left", float(y), EXIT_WIDTH) for y in values_y]
    candidates += [Exit("right", float(y), EXIT_WIDTH) for y in values_y]
    candidates += [Exit("bottom", float(x), EXIT_WIDTH) for x in values_x]
    candidates += [Exit("top", float(x), EXIT_WIDTH) for x in values_x]
    return candidates


def choose_exit_pair(initial_positions):
    """Choose two opposite-wall exits using travel distance and load balance.

    This is a simple model-based placement score, not a building-code calculation.
    The two exits are put on opposite walls so one blocked side does not remove
    both routes. The score favors short routes and a balanced split of people.
    """
    candidates = exit_candidates()
    left = [e for e in candidates if e.side == "left"]
    right = [e for e in candidates if e.side == "right"]
    bottom = [e for e in candidates if e.side == "bottom"]
    top = [e for e in candidates if e.side == "top"]
    pairs = [(a, b) for group_a, group_b in ((left, right), (bottom, top))
             for a in group_a for b in group_b]

    best_pair = None
    best_score = float("inf")
    for first, second in pairs:
        p1 = first.wall_point()
        p2 = second.wall_point()
        separation = np.linalg.norm(p1 - p2)
        if separation < 0.65 * min(ROOM_W, ROOM_H):
            continue

        d1 = np.linalg.norm(initial_positions - p1, axis=1)
        d2 = np.linalg.norm(initial_positions - p2, axis=1)
        nearest = np.minimum(d1, d2)
        assigned_first = int(np.sum(d1 <= d2))
        load_imbalance = abs(assigned_first - (len(initial_positions) - assigned_first)) / max(len(initial_positions), 1)

        # Approximate route penalty if a direct route passes very close to an obstacle.
        obstacle_penalty = 0.0
        for obstacle_x, obstacle_y, obstacle_radius in OBSTACLES:
            for start, end in ((initial_positions, p1), (initial_positions, p2)):
                for fraction in np.linspace(0.15, 0.85, 6):
                    sample = start + fraction * (end - start)
                    gap = np.linalg.norm(sample - np.array([obstacle_x, obstacle_y]), axis=1)
                    obstacle_penalty += float(np.mean(gap < obstacle_radius + 0.55))

        score = (float(np.mean(nearest))
                 + 0.30 * float(np.percentile(nearest, 90))
                 + 2.0 * load_imbalance
                 + 0.45 * obstacle_penalty)
        if score < best_score:
            best_score = score
            best_pair = (first, second)

    if best_pair is None:
        # Safe fallback for a rectangular room.
        best_pair = (Exit("left", ROOM_H / 2, EXIT_WIDTH),
                     Exit("right", ROOM_H / 2, EXIT_WIDTH))
    return best_pair


# ------------------------------ Simulation -------------------------------

class CrowdSimulation:
    def __init__(self):
        self.rng = np.random.default_rng(RANDOM_SEED)
        self.reset()

    def reset(self):
        self.rng = np.random.default_rng(RANDOM_SEED)
        self.positions = make_initial_positions(N_PEOPLE, self.rng)
        self.velocities = np.zeros_like(self.positions)
        self.active = np.ones(N_PEOPLE, dtype=bool)
        self.exit_choice = np.full(N_PEOPLE, -1, dtype=int)
        self.exits = choose_exit_pair(self.positions)
        self.last_exit_batch = np.full(2, -10.0)
        self.time = 0.0
        self.hazard_center = None
        self.hazard_triggered = False
        self.paused = True
        self.speed_multiplier = 1

    def trigger_hazard(self):
        """Start a sudden danger event at a randomly selected point in the crowd."""
        if self.hazard_triggered:
            return
        people = np.flatnonzero(self.active)
        if len(people) == 0:
            return
        chosen = int(self.rng.choice(people))
        self.hazard_center = self.positions[chosen].copy()
        self.hazard_triggered = True

    def path_hazard_cost(self, positions, targets):
        if self.hazard_center is None:
            return np.zeros(len(positions))
        fractions = np.linspace(0.15, 0.85, 8)[None, :, None]
        line = positions[:, None, :] + fractions * (targets - positions)[:, None, :]
        distance = np.linalg.norm(line - self.hazard_center, axis=2)
        risk = np.maximum(HAZARD_AVOID_RADIUS - distance, 0.0) / HAZARD_AVOID_RADIUS
        return np.mean(risk ** 2, axis=1)

    def path_obstacle_cost(self, positions, targets):
        costs = np.zeros(len(positions))
        if not OBSTACLES:
            return costs
        fractions = np.linspace(0.15, 0.85, 8)[None, :, None]
        line = positions[:, None, :] + fractions * (targets - positions)[:, None, :]
        for ox, oy, radius in OBSTACLES:
            distance = np.linalg.norm(line - np.array([ox, oy]), axis=2)
            near = np.maximum(radius + 0.55 - distance, 0.0) / 0.55
            costs += 1.4 * np.mean(near ** 2, axis=1)
        return costs

    def choose_routes(self, indices, positions):
        if len(indices) == 0:
            return np.zeros((0, 2)), np.zeros(0, dtype=int)

        previous_loads = self.exit_choice[self.active]
        previous_loads = previous_loads[previous_loads >= 0]
        assigned_loads = np.bincount(previous_loads, minlength=2)
        costs = np.zeros((len(indices), 2))
        targets_by_exit = []
        for exit_index, exit_door in enumerate(self.exits):
            targets = np.array([exit_door.target_point(p) for p in positions])
            targets_by_exit.append(targets)
            distances = np.linalg.norm(targets - positions, axis=1)
            hazard_cost = self.path_hazard_cost(positions, targets)
            obstacle_cost = self.path_obstacle_cost(positions, targets)
            lane_count = max(1, int(exit_door.width // PERSON_WIDTH))
            load_cost = 1.3 * assigned_loads[exit_index] / (lane_count * 12.0)
            costs[:, exit_index] = distances + 3.2 * hazard_cost + obstacle_cost + load_cost

        choices = np.argmin(costs, axis=1)

        # Avoid people switching exits back and forth for tiny cost changes.
        previous = self.exit_choice[indices]
        for local_i, old_choice in enumerate(previous):
            if old_choice >= 0 and costs[local_i, old_choice] <= costs[local_i, choices[local_i]] + 0.45:
                choices[local_i] = old_choice

        targets = np.array([targets_by_exit[choices[i]][i] for i in range(len(indices))])
        return targets, choices

    def incident_force(self, positions):
        if self.hazard_center is None:
            return np.zeros_like(positions)
        delta = positions - self.hazard_center
        distance = np.linalg.norm(delta, axis=1)
        direction = delta / np.maximum(distance[:, None], 1e-9)
        zero = distance < 1e-9
        if np.any(zero):
            angles = self.rng.uniform(0, 2 * math.pi, int(np.sum(zero)))
            direction[zero] = np.column_stack((np.cos(angles), np.sin(angles)))
        strength = 7.0 * np.clip((HAZARD_AVOID_RADIUS - distance) / HAZARD_AVOID_RADIUS, 0.0, 1.0) ** 2
        return direction * strength[:, None]

    def person_repulsion(self, positions):
        if len(positions) < 2:
            return np.zeros_like(positions)
        delta = positions[:, None, :] - positions[None, :, :]
        distance = np.linalg.norm(delta, axis=2)
        unit = delta / np.maximum(distance[:, :, None], 1e-9)
        overlap = np.maximum(0.0, 0.48 - distance)
        np.fill_diagonal(overlap, 0.0)
        return 18.0 * np.sum(overlap[:, :, None] * unit, axis=1)

    def obstacle_repulsion(self, positions):
        force = np.zeros_like(positions)
        for ox, oy, radius in OBSTACLES:
            delta = positions - np.array([ox, oy])
            distance = np.linalg.norm(delta, axis=1)
            direction = delta / np.maximum(distance[:, None], 1e-9)
            overlap = np.maximum(radius + PERSON_RADIUS + 0.10 - distance, 0.0)
            force += 24.0 * overlap[:, None] * direction
        return force

    def try_exit(self, old_positions, new_positions, velocities, choices):
        """Release people through a door when they cross or reach its queue area.

        The queue-area check prevents numerical deadlocks where crowd forces keep
        someone just inside the wall, so the exact wall-crossing check never fires.
        """
        remaining = np.ones(len(old_positions), dtype=bool)
        exited_ids = []
        for exit_index, door in enumerate(self.exits):
            if door.side == "right":
                crossed = (new_positions[:, 0] >= ROOM_W) & (old_positions[:, 0] < ROOM_W)
                near_door = new_positions[:, 0] >= ROOM_W - PERSON_RADIUS - 0.18
                tangent = new_positions[:, 1]
            elif door.side == "left":
                crossed = (new_positions[:, 0] <= 0) & (old_positions[:, 0] > 0)
                near_door = new_positions[:, 0] <= PERSON_RADIUS + 0.18
                tangent = new_positions[:, 1]
            elif door.side == "top":
                crossed = (new_positions[:, 1] >= ROOM_H) & (old_positions[:, 1] < ROOM_H)
                near_door = new_positions[:, 1] >= ROOM_H - PERSON_RADIUS - 0.18
                tangent = new_positions[:, 0]
            else:
                crossed = (new_positions[:, 1] <= 0) & (old_positions[:, 1] > 0)
                near_door = new_positions[:, 1] <= PERSON_RADIUS + 0.18
                tangent = new_positions[:, 0]

            in_opening = np.abs(tangent - door.center) <= door.width / 2 - PERSON_RADIUS * 0.15
            approaching_this_exit = choices == exit_index
            eligible = crossed | (near_door & approaching_this_exit)
            candidates = np.flatnonzero(eligible & in_opening & remaining)
            allowed_now = self.time - self.last_exit_batch[exit_index] >= EXIT_SERVICE_INTERVAL
            if len(candidates) and allowed_now:
                # Release up to the number of side-by-side people the width supports.
                lanes = max(1, int(door.width // PERSON_WIDTH))
                nearest = np.argsort(np.abs(tangent[candidates] - door.center))
                selected = candidates[nearest[:lanes]]
                exited_ids.extend(selected.tolist())
                remaining[selected] = False
                self.last_exit_batch[exit_index] = self.time

        for i in range(len(new_positions)):
            if remaining[i]:
                new_positions[i, 0] = np.clip(new_positions[i, 0], PERSON_RADIUS, ROOM_W - PERSON_RADIUS)
                new_positions[i, 1] = np.clip(new_positions[i, 1], PERSON_RADIUS, ROOM_H - PERSON_RADIUS)
                # A person whose crossing was not released waits just inside the wall.
                if old_positions[i, 0] < ROOM_W and new_positions[i, 0] >= ROOM_W - PERSON_RADIUS:
                    new_positions[i, 0] = ROOM_W - PERSON_RADIUS
                    velocities[i, 0] = min(velocities[i, 0], 0.0)
                if old_positions[i, 0] > 0 and new_positions[i, 0] <= PERSON_RADIUS:
                    new_positions[i, 0] = PERSON_RADIUS
                    velocities[i, 0] = max(velocities[i, 0], 0.0)
                if old_positions[i, 1] < ROOM_H and new_positions[i, 1] >= ROOM_H - PERSON_RADIUS:
                    new_positions[i, 1] = ROOM_H - PERSON_RADIUS
                    velocities[i, 1] = min(velocities[i, 1], 0.0)
                if old_positions[i, 1] > 0 and new_positions[i, 1] <= PERSON_RADIUS:
                    new_positions[i, 1] = PERSON_RADIUS
                    velocities[i, 1] = max(velocities[i, 1], 0.0)

        return remaining, exited_ids

    def step(self):
        self.time += TIME_STEP
        if not self.hazard_triggered and self.time >= HAZARD_AFTER:
            self.trigger_hazard()

        active_ids = np.flatnonzero(self.active)
        if len(active_ids) == 0:
            return

        positions = self.positions[active_ids]
        velocities = self.velocities[active_ids]
        targets, choices = self.choose_routes(active_ids, positions)
        self.exit_choice[active_ids] = choices

        density, density_gradient = sph_density_and_gradient(positions, SMOOTHING_LENGTH)
        direction = targets - positions
        distance = np.linalg.norm(direction, axis=1)
        direction /= np.maximum(distance[:, None], 1e-9)

        preferred_speed = FREE_WALK_SPEED / (1.0 + 0.12 * np.maximum(density - COMFORT_DENSITY, 0.0))
        preferred_speed = np.clip(preferred_speed, 0.35, FREE_WALK_SPEED)
        desired_velocity = direction * preferred_speed[:, None]

        acceleration = (desired_velocity - velocities) / 0.55
        acceleration += self.person_repulsion(positions)
        acceleration += self.incident_force(positions)
        acceleration += self.obstacle_repulsion(positions)

        overcrowding = np.maximum(density - COMFORT_DENSITY, 0.0)
        acceleration -= 1.8 * overcrowding[:, None] * density_gradient / np.maximum(density[:, None], 0.2)

        magnitude = np.linalg.norm(acceleration, axis=1)
        too_large = magnitude > 7.0
        acceleration[too_large] *= (7.0 / magnitude[too_large])[:, None]

        new_velocities = velocities + acceleration * TIME_STEP
        speeds = np.linalg.norm(new_velocities, axis=1)
        speed_limit = np.minimum(1.55, FREE_WALK_SPEED + 0.25)
        too_fast = speeds > speed_limit
        new_velocities[too_fast] *= (speed_limit / speeds[too_fast])[:, None]
        new_positions = positions + new_velocities * TIME_STEP

        still_inside, exited_local_ids = self.try_exit(
            positions, new_positions, new_velocities, choices
        )
        self.positions[active_ids] = new_positions
        self.velocities[active_ids] = new_velocities

        if exited_local_ids:
            exited_global = active_ids[np.array(exited_local_ids, dtype=int)]
            self.active[exited_global] = False
            self.velocities[exited_global] = 0.0


# ------------------------------- Animation --------------------------------

simulation = CrowdSimulation()
fig = plt.figure(figsize=(11, 7))
ax = fig.add_axes([0.07, 0.18, 0.77, 0.72])

ax.set_xlim(-0.8, ROOM_W + 0.8)
ax.set_ylim(-0.7, ROOM_H + 0.7)
ax.set_aspect("equal")
ax.set_xlabel("X position (m)")
ax.set_ylabel("Y position (m)")
ax.set_title("Crowd Evacuation Simulation - one dot = one person")
ax.grid(True, alpha=0.18)

# Draw room walls, then mark the selected door openings in green.
ax.plot([0, ROOM_W], [0, 0], color="black", linewidth=2)
ax.plot([0, ROOM_W], [ROOM_H, ROOM_H], color="black", linewidth=2)
ax.plot([0, 0], [0, ROOM_H], color="black", linewidth=2)
ax.plot([ROOM_W, ROOM_W], [0, ROOM_H], color="black", linewidth=2)

for label, door in zip(("Exit A", "Exit B"), simulation.exits):
    if door.side in ("left", "right"):
        x = 0.0 if door.side == "left" else ROOM_W
        ax.plot([x, x], [door.center - door.width / 2, door.center + door.width / 2],
                color="white", linewidth=7, solid_capstyle="butt", zorder=3)
        ax.plot([x, x], [door.center - door.width / 2, door.center + door.width / 2],
                color="#19a65a", linewidth=4, solid_capstyle="butt", zorder=4)
        dx = -0.35 if door.side == "left" else 0.35
        ha = "right" if door.side == "left" else "left"
        ax.text(x + dx, door.center, f"{label}\n1.8 m / 3 wide", ha=ha, va="center", fontsize=9,
                color="#087a3c", fontweight="bold")
    else:
        y = 0.0 if door.side == "bottom" else ROOM_H
        ax.plot([door.center - door.width / 2, door.center + door.width / 2], [y, y],
                color="white", linewidth=7, solid_capstyle="butt", zorder=3)
        ax.plot([door.center - door.width / 2, door.center + door.width / 2], [y, y],
                color="#19a65a", linewidth=4, solid_capstyle="butt", zorder=4)
        dy = -0.3 if door.side == "bottom" else 0.3
        va = "top" if door.side == "bottom" else "bottom"
        ax.text(door.center, y + dy, f"{label}: 1.8 m (3 people wide)", ha="center", va=va,
                fontsize=9, color="#087a3c", fontweight="bold")

for ox, oy, radius in OBSTACLES:
    ax.add_patch(Circle((ox, oy), radius, facecolor="#555555", edgecolor="black", zorder=2))

initial_density, _ = sph_density_and_gradient(simulation.positions, SMOOTHING_LENGTH)
scatter = ax.scatter(simulation.positions[:, 0], simulation.positions[:, 1],
                     c=initial_density, cmap="viridis", s=42,
                     vmin=0, vmax=max(4.5, float(np.max(initial_density))),
                     edgecolors="black", linewidths=0.25, zorder=5)
colorbar = fig.colorbar(scatter, ax=ax, fraction=0.035, pad=0.04)
colorbar.set_label("Estimated density (people/m²)")

hazard_patch = Circle((0, 0), HAZARD_RADIUS, facecolor="red", edgecolor="darkred",
                      alpha=0.25, linewidth=2, visible=False, zorder=2)
ax.add_patch(hazard_patch)
hazard_mark, = ax.plot([], [], marker="X", color="red", markersize=11,
                       linestyle="None", visible=False, zorder=7)
hazard_label = ax.text(0, 0, "DANGER AREA", color="darkred", fontsize=9,
                       fontweight="bold", ha="center", visible=False, zorder=8)

status_text = ax.text(0.02, 0.98, "", transform=ax.transAxes, va="top", ha="left",
                      fontsize=10, bbox=dict(facecolor="white", alpha=0.85, edgecolor="none"), zorder=10)
layout_text = ax.text(0.98, 0.98, "", transform=ax.transAxes, va="top", ha="right",
                      fontsize=9, bbox=dict(facecolor="white", alpha=0.85, edgecolor="none"), zorder=10)


def update_display():
    ids = np.flatnonzero(simulation.active)
    if len(ids):
        density, _ = sph_density_and_gradient(simulation.positions[ids], SMOOTHING_LENGTH)
        scatter.set_offsets(simulation.positions[ids])
        scatter.set_array(density)
    else:
        scatter.set_offsets(np.empty((0, 2)))
        scatter.set_array(np.array([]))

    if simulation.hazard_center is not None:
        hazard_patch.center = tuple(simulation.hazard_center)
        hazard_patch.set_visible(True)
        hazard_mark.set_data([simulation.hazard_center[0]], [simulation.hazard_center[1]])
        hazard_mark.set_visible(True)
        hazard_label.set_position((simulation.hazard_center[0], simulation.hazard_center[1] + HAZARD_RADIUS + 0.2))
        hazard_label.set_visible(True)
    else:
        hazard_patch.set_visible(False)
        hazard_mark.set_visible(False)
        hazard_label.set_visible(False)

    exited = N_PEOPLE - int(np.sum(simulation.active))
    status_text.set_text(
        f"People remaining: {N_PEOPLE - exited}    Exited: {exited}\n"
        f"Time: {simulation.time:5.1f} s    Speed: {simulation.speed_multiplier}x\n"
        f"Status: {'Paused' if simulation.paused else 'Running'}    "
        f"Incident: {'Active' if simulation.hazard_triggered else f'after {HAZARD_AFTER:.0f} s'}"
    )
    layout_text.set_text(
        f"Room: {ROOM_W:.0f} m x {ROOM_H:.0f} m\n"
        f"People per dot: 1\nExit width: {EXIT_WIDTH:.1f} m (3 people side by side)"
    )


def animate(_frame):
    if not simulation.paused:
        for _ in range(simulation.speed_multiplier):
            simulation.step()
    update_display()
    return scatter, status_text, layout_text, hazard_patch, hazard_mark, hazard_label


def toggle_run(_event):
    simulation.paused = not simulation.paused
    start_button.label.set_text("Start" if simulation.paused else "Pause")


def reset_simulation(_event):
    simulation.reset()
    start_button.label.set_text("Start")
    update_display()


def trigger_now(_event):
    simulation.trigger_hazard()
    update_display()


def change_speed(_event):
    options = (1, 2, 4)
    current = options.index(simulation.speed_multiplier)
    simulation.speed_multiplier = options[(current + 1) % len(options)]
    speed_button.label.set_text(f"Speed: {simulation.speed_multiplier}x")
    update_display()


start_ax = fig.add_axes([0.12, 0.055, 0.16, 0.07])
reset_ax = fig.add_axes([0.32, 0.055, 0.16, 0.07])
hazard_ax = fig.add_axes([0.52, 0.055, 0.19, 0.07])
speed_ax = fig.add_axes([0.75, 0.055, 0.16, 0.07])

start_button = Button(start_ax, "Start")
reset_button = Button(reset_ax, "Restart")
hazard_button = Button(hazard_ax, "Trigger incident")
speed_button = Button(speed_ax, "Speed: 1x")

start_button.on_clicked(toggle_run)
reset_button.on_clicked(reset_simulation)
hazard_button.on_clicked(trigger_now)
speed_button.on_clicked(change_speed)

update_display()
animation = FuncAnimation(fig, animate, interval=40, blit=False, cache_frame_data=False)


if __name__ == "__main__":
    plt.show()
