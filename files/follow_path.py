"""
follow_path.py

Dynamic path following steering behavior (in the style of Craig Reynolds).

The path is supplied as a sequence of 2D points (pygame.Vector2 or anything
Vector2 accepts). Every frame the algorithm:

  1. Predicts where the agent will be in `predict_time` seconds, based on its
     current velocity (this is what makes the behavior "dynamic").
  2. Finds the closest point on the path to that predicted position and how
     far along the path that point is.
  3. Picks a target point `lookahead` units further along the path.
  4. Steers toward that target (seek), slowing down to arrive at the end of the
     path if the path is not a loop.
"""

from __future__ import annotations

from typing import NamedTuple, Optional, Sequence

from pygame import Vector2


# --------------------------------------------------------------------------- #
# Path
# --------------------------------------------------------------------------- #
class Path:
    """A polyline built from an array of points, with an optional closing segment."""

    def __init__(self, points: Sequence, radius: float = 25.0, loop: bool = False):
        self.points: list[Vector2] = [Vector2(p) for p in points]
        self.radius = radius          # half-width of the "corridor" around the path
        self.loop = loop
        self._build()

    # -- construction ------------------------------------------------------- #
    def _build(self) -> None:
        pts = self.points + ([self.points[0]] if self.loop and len(self.points) > 2 else [])
        # Each segment: (start, end, length, distance along path at start)
        self.segments: list[tuple[Vector2, Vector2, float, float]] = []
        total = 0.0
        for a, b in zip(pts, pts[1:]):
            length = a.distance_to(b)
            if length == 0:
                continue
            self.segments.append((a, b, length, total))
            total += length
        self.length = total

    def add_point(self, point) -> None:
        self.points.append(Vector2(point))
        self._build()

    def set_loop(self, loop: bool) -> None:
        self.loop = loop
        self._build()

    @property
    def end(self) -> Vector2:
        return self.segments[-1][1] if self.segments else Vector2()

    # -- queries ------------------------------------------------------------ #
    def closest_point(self, position: Vector2) -> tuple[Vector2, float, float]:
        """
        Return (closest point on path, distance to it, distance along the path).
        The path must have at least one segment.
        """
        best_point, best_dist, best_s = Vector2(), float("inf"), 0.0
        for a, b, length, start in self.segments:
            ab = b - a
            t = max(0.0, min(1.0, (position - a).dot(ab) / (length * length)))
            point = a + ab * t
            dist = position.distance_to(point)
            if dist < best_dist:
                best_point, best_dist, best_s = point, dist, start + t * length
        return best_point, best_dist, best_s

    def point_at(self, s: float) -> Vector2:
        """Point at distance `s` along the path (wraps if looped, clamps otherwise)."""
        if self.loop:
            s %= self.length
        else:
            s = max(0.0, min(self.length, s))
        for a, b, length, start in self.segments:
            if s <= start + length:
                return a.lerp(b, (s - start) / length)
        return Vector2(self.end)


# --------------------------------------------------------------------------- #
# Agent (minimal vehicle model the steering force is applied to)
# --------------------------------------------------------------------------- #
class Agent:
    def __init__(
        self,
        position,
        max_speed: float = 200.0,
        max_force: float = 400.0,
        mass: float = 1.0,
    ):
        self.position = Vector2(position)
        self.velocity = Vector2()
        self.max_speed = max_speed
        self.max_force = max_force
        self.mass = mass

    def update(self, force: Vector2, dt: float) -> None:
        """
        Newton-Euler first-order (explicit Euler) integration:

            a(t)      = F(t) / m
            x(t + dt) = x(t) + v(t) * dt      <- uses the OLD velocity
            v(t + dt) = v(t) + a(t) * dt

        The position is advanced with the velocity from the start of the step,
        before the velocity itself is updated.
        """
        acceleration = force / self.mass

        self.position += self.velocity * dt
        self.velocity += acceleration * dt

        # Speed limit applied to the new velocity.
        if self.velocity.length() > self.max_speed:
            self.velocity.scale_to_length(self.max_speed)


# --------------------------------------------------------------------------- #
# Steering
# --------------------------------------------------------------------------- #
class PathSteering(NamedTuple):
    force: Vector2
    future: Vector2                 # predicted position
    closest: Vector2                # closest point on the path to `future`
    target: Optional[Vector2]       # point being steered toward
    on_path: bool                   # predicted position inside the corridor?


def _steer_toward(agent: Agent, target: Vector2, desired_speed: float) -> Vector2:
    """Reynolds steering: desired velocity minus current velocity, capped."""
    offset = target - agent.position
    if offset.length_squared() > 1e-9 and desired_speed > 0:
        desired = offset.normalize() * desired_speed
    else:
        desired = Vector2()
    steering = desired - agent.velocity
    if steering.length() > agent.max_force:
        steering.scale_to_length(agent.max_force)
    return steering


def follow_path(
    agent: Agent,
    path: Path,
    predict_time: float = 0.5,
    lookahead: float = 50.0,
    arrive_radius: float = 120.0,
) -> PathSteering:
    """
    Compute the steering force that makes `agent` follow `path`.

    predict_time   seconds into the future to project the agent's position
    lookahead      how far ahead along the path (in units) to aim
    arrive_radius  for non-looping paths, distance from the end at which the
                   agent begins slowing down to stop at the last point
    """
    if not path.segments:
        return PathSteering(Vector2(), Vector2(agent.position), Vector2(agent.position), None, False)

    # 1. Predict future position from current velocity.
    future = agent.position + agent.velocity * predict_time

    # 2. Project it onto the path.
    closest, dist, s = path.closest_point(future)
    on_path = dist <= path.radius

    # 3. Choose a target ahead on the path. If we've drifted off the path,
    #    aim closer so we rejoin it more aggressively.
    ahead = lookahead if on_path else lookahead * 0.5
    target = path.point_at(s + ahead)

    # 4. Cruise at full speed, but ease to a stop at the end of an open path.
    speed = agent.max_speed
    if not path.loop:
        speed *= min(1.0, max(0.0, path.length - s) / arrive_radius)

    force = _steer_toward(agent, target, speed)
    return PathSteering(force, future, closest, target, on_path)
