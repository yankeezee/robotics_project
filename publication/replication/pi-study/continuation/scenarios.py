"""Frozen single-walker encounters. SI units, ENU coordinates, no simulator API."""
import math
import random

STEP = 0.032
STRIDE = 6
DEADLINE = 20.16
FAMILIES = ("cross", "oncoming", "stop_turn")


def _mask(t):
    return STRIDE * int(math.floor(t / (STEP * STRIDE) + 0.5))


def cases():
    """Generate a fresh list. Each seed has its own RNG, including the side draw."""
    out = []
    for family_id, scene in enumerate(FAMILIES):
        for i in range(20):
            seed = 26121700 + 100 * family_id + i
            rng = random.Random(seed)
            u = rng.uniform
            side = rng.choice((-1, 1))
            c = dict(scene=scene, seed=seed, side=side)
            if scene == "oncoming":
                x0 = u(3.12, 3.78)
                lane = u(.19, .67)
                creep = u(-.09, .09)
                speed = u(.57, 1.04)
                start = u(0., .72)
                ramp = u(.47, .77)
                # Meeting with an unimpeded rover starting after 0.55 s.
                meeting = (x0 + speed * (start + ramp / 2) + .34 * .55) / (speed + .34)
                c.update(x0=x0, x_end=-.91, lane=lane, drift=creep, speed=speed,
                         start=start, ramp=ramp, event=meeting,
                         mask_step=_mask(meeting - u(.52, 1.13)))
            else:
                x = u(1.48, 2.26)
                y0 = u(1.39, 1.69)
                far = u(1.39, 1.69)
                speed = u(.65, 1.08)
                ramp = u(.45, .70)
                arrival = x / .34 + .55
                if scene == "cross":
                    event = arrival + u(-1.45, 1.45)
                    start = event - y0 / speed - ramp / 2
                    mask = event - u(.38, .84)
                    c.update(x=x, y0=y0, far=far, speed=speed, start=start,
                             event=event, ramp=ramp, mask_step=_mask(mask))
                else:
                    stop_at = u(-.16, .43)
                    event = arrival - u(.46, 1.52)
                    start = event - (y0 - stop_at) / speed - ramp
                    turn = rng.choice((False, True))
                    mask = event - u(.08, .42)
                    c.update(x=x, y0=y0, far=far, speed=speed, start=start,
                             event=event, ramp=ramp, mask_step=_mask(mask),
                             stop_at=stop_at, pause=u(.38, 1.32), turn=turn,
                             restart_speed=u(.62, 1.08))
            if c["start"] < 0 or c["mask_step"] < 4 * STRIDE:
                raise ValueError("Invalid approach timing")
            out.append(c)
    return out


def _travel(elapsed, distance, speed, ramp):
    """Rest-to-rest distance for a trapezoidal speed profile."""
    if elapsed <= 0:
        return 0.
    coast_end = distance / speed
    if coast_end < ramp:
        raise ValueError("Leg too short to reach cruise speed")
    if elapsed < ramp:
        return .5 * speed * elapsed**2 / ramp
    if elapsed < coast_end:
        return speed * (elapsed - .5 * ramp)
    remaining = coast_end + ramp - elapsed
    if remaining > 0:
        return distance - .5 * speed * remaining**2 / ramp
    return distance


def person(case, t):
    """Return world (x,y) at t seconds. No future samples are needed by a planner."""
    c = case
    elapsed = t - c["start"]
    if c["scene"] == "oncoming":
        length = c["x0"] - c["x_end"]
        s = _travel(elapsed, length, c["speed"], c["ramp"])
        return c["x0"] - s, c["side"] * (c["lane"] + c["drift"] * s / length)
    if c["scene"] == "cross":
        y = c["y0"] - _travel(elapsed, c["y0"] + c["far"], c["speed"], c["ramp"])
    elif c["scene"] == "stop_turn":
        y = c["y0"] - _travel(elapsed, c["y0"] - c["stop_at"], c["speed"], c["ramp"])
        direction = 1 if c["turn"] else -1
        y += direction * _travel(t - c["event"] - c["pause"],
                                  c["far"] - direction * c["stop_at"],
                                  c["restart_speed"], c["ramp"])
    else:
        raise ValueError(c["scene"])
    return c["x"], c["side"] * y
