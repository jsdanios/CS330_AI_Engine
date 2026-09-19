"""
main.py  -  pygame demo for the path following behavior in follow_path.py

Controls
    Left click   append a waypoint to the path
    L            toggle looping
    D            toggle debug overlay
    R            reset path and agent
    Esc          quit
"""

import sys

import pygame
from pygame import Vector2

from follow_path import Agent, Path, follow_path

WIDTH, HEIGHT = 1000, 700
FPS = 60

# The path is supplied as an array of vectors.
PATH_POINTS = [
    Vector2(100, 120),
    Vector2(400, 100),
    Vector2(600, 250),
    Vector2(900, 150),
    Vector2(880, 500),
    Vector2(600, 600),
    Vector2(350, 450),
    Vector2(120, 580),
]

BG = (24, 26, 33)
CORRIDOR = (40, 46, 62)
PATH_COLOR = (110, 130, 180)
AGENT_COLOR = (240, 200, 80)
FUTURE_COLOR = (255, 255, 255)
CLOSEST_COLOR = (90, 220, 130)
TARGET_COLOR = (240, 90, 90)
TEXT_COLOR = (200, 205, 220)


def make_world():
    path = Path(PATH_POINTS, radius=25, loop=True)
    agent = Agent(position=(120, 330), max_speed=220, max_force=450)
    return path, agent


def draw_path(screen, path):
    pts = [tuple(p) for p in path.points]
    if len(pts) < 2:
        return
    width = int(path.radius * 2)
    closed = path.loop and len(pts) > 2
    # Corridor (thick line with round joints)
    pygame.draw.lines(screen, CORRIDOR, closed, pts, width)
    for p in pts:
        pygame.draw.circle(screen, CORRIDOR, p, path.radius)
    # Center line and waypoints
    pygame.draw.lines(screen, PATH_COLOR, closed, pts, 2)
    for p in pts:
        pygame.draw.circle(screen, PATH_COLOR, p, 4)


def draw_agent(screen, agent, heading):
    shape = [Vector2(16, 0), Vector2(-10, -9), Vector2(-10, 9)]
    pts = [agent.position + p.rotate(heading) for p in shape]
    pygame.draw.polygon(screen, AGENT_COLOR, pts)


def draw_debug(screen, agent, steering):
    pygame.draw.line(screen, (80, 80, 90), agent.position, steering.future, 1)
    pygame.draw.circle(screen, FUTURE_COLOR, steering.future, 5, 1)
    pygame.draw.circle(screen, CLOSEST_COLOR, steering.closest, 5)
    pygame.draw.line(screen, CLOSEST_COLOR, steering.future, steering.closest, 1)
    if steering.target is not None:
        pygame.draw.circle(screen, TARGET_COLOR, steering.target, 6)
        pygame.draw.line(screen, TARGET_COLOR, agent.position, steering.target, 1)


def main():
    pygame.init()
    screen = pygame.display.set_mode((WIDTH, HEIGHT))
    pygame.display.set_caption("Path Following")
    clock = pygame.time.Clock()
    font = pygame.font.SysFont("consolas", 16)

    path, agent = make_world()
    heading = 0.0
    show_debug = True

    while True:
        dt = min(clock.tick(FPS) / 1000.0, 0.05)

        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                pygame.quit()
                sys.exit()
            elif event.type == pygame.KEYDOWN:
                if event.key == pygame.K_ESCAPE:
                    pygame.quit()
                    sys.exit()
                elif event.key == pygame.K_l:
                    path.set_loop(not path.loop)
                elif event.key == pygame.K_d:
                    show_debug = not show_debug
                elif event.key == pygame.K_r:
                    path, agent = make_world()
            elif event.type == pygame.MOUSEBUTTONDOWN and event.button == 1:
                path.add_point(event.pos)

        # --- update ---
        steering = follow_path(agent, path, predict_time=0.5, lookahead=50, arrive_radius=120)
        agent.update(steering.force, dt)
        if agent.velocity.length() > 5:
            heading = agent.velocity.as_polar()[1]

        # --- draw ---
        screen.fill(BG)
        draw_path(screen, path)
        if show_debug:
            draw_debug(screen, agent, steering)
        draw_agent(screen, agent, heading)

        hud = f"loop: {'on' if path.loop else 'off'}   debug: {'on' if show_debug else 'off'}   " \
              f"speed: {agent.velocity.length():5.1f}"
        screen.blit(font.render(hud, True, TEXT_COLOR), (12, 10))
        screen.blit(
            font.render("click: add point | L: loop | D: debug | R: reset", True, TEXT_COLOR),
            (12, HEIGHT - 26),
        )
        pygame.display.flip()


if __name__ == "__main__":
    main()
