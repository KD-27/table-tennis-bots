"""Draws chaos mode and squash: balls with trails, wind, shoves and the score."""
import time
from concurrent.futures import ThreadPoolExecutor

import cv2
import mujoco
import numpy as np

import chaos
import squash

FONT = cv2.FONT_HERSHEY_DUPLEX
COLOURS = ((242, 128, 20), (38, 173, 82), (26, 115, 230), (148, 71, 217))      # the robots, R G B
KEYS = "1-4 shove a robot   W wind   S smack a ball   B extra ball   N fewer   R restart   Q quit"


class Screen:
    TRAIL, THICK = 18, 1.0      # length and thickness of the ball's trail

    def __init__(self, game, width=1280, height=720):
        self.w, self.h = width, height
        self.r = mujoco.Renderer(game.w.m, height, width)
        self.cam, self.opt = mujoco.MjvCamera(), mujoco.MjvOption()
        self.opt.sitegroup[:] = 0
        self.view((0, 0, 0.75), 5.5, 60, -27)
        self.trails = {}
        rng = np.random.default_rng(1)
        self.dust = rng.uniform([-3, -3, 0.3], [3, 3, 2.6], (45, 3))

    def view(self, look, distance, azimuth, elevation):
        self.cam.lookat[:] = look
        self.cam.distance, self.cam.azimuth, self.cam.elevation = distance, azimuth, elevation

    def _add(self, kind, size, pos, rgba, line=None):
        s = self.r.scene
        if s.ngeom >= s.maxgeom:
            return
        g = s.geoms[s.ngeom]
        mujoco.mjv_initGeom(g, kind, np.array(size, float), np.array(pos, float), np.eye(3).ravel(),
                            np.array(rgba, np.float32))
        if line is not None:
            mujoco.mjv_connector(g, kind, size[0], np.array(line[0], float), np.array(line[1], float))
        s.ngeom += 1

    def draw(self, g, dt, keys=True):
        self.snapshot(g, dt)
        return self.paint(keys)

    def snapshot(self, g, dt):
        """Copy what is needed from the game. After this, the game may go on while we paint."""
        self.score, self.now = dict(g.score), g.t
        self.news = g.news[0] if g.news else (-9, "")
        self.r.update_scene(g.w.d, self.cam, self.opt)
        for b in g.balls:
            self._trail(b.i, g.w.ball_state(b.i)[0])
        wind = g.w.wind
        if np.abs(wind).max() > 0:
            self.dust += wind * dt * 1.6
            self.dust[:, :2] = (self.dust[:, :2] + 3) % 6 - 3
            for q in self.dust:
                self._add(mujoco.mjtGeom.mjGEOM_CAPSULE, [0.004] * 3, q, [0.85, 0.95, 1, 0.45], (q, q + wind * 0.13))
        for _, i, force in g.shoves:
            at = np.array([*g.w.robots[i].pose[:2], 0.35])
            way = np.array([*force, 0]) / np.linalg.norm(force)
            self._add(mujoco.mjtGeom.mjGEOM_ARROW, [0.05] * 3, at, [1, 0.1, 0.1, 0.9], (at - way * 0.95, at - way * 0.3))

    def _trail(self, ball, p):
        t = self.trails.setdefault(ball, [])
        if p[0] > 40:                           # not in play
            t.clear()
            return
        t.append(p)
        del t[:-self.TRAIL]
        for i, q in enumerate(t):
            f = (i + 1) / len(t)
            self._add(mujoco.mjtGeom.mjGEOM_SPHERE, [self.THICK * (0.004 + 0.008 * f)] * 3, q, [1, 0.8, 0.35, 0.1 + 0.5 * f])

    def paint(self, keys=True):
        img = self.r.render().copy()
        self._words(img, keys)
        return img

    def _text(self, img, text, x, y, size, colour=(255, 255, 255), thick=1, middle=False):
        (tw, _), _ = cv2.getTextSize(text, FONT, size, thick)
        x = int(x - tw / 2) if middle else int(x)
        cv2.putText(img, text, (x + 2, int(y) + 2), FONT, size, (15, 20, 30), thick, cv2.LINE_AA)
        cv2.putText(img, text, (x, int(y)), FONT, size, colour, thick, cv2.LINE_AA)

    def _words(self, img, keys):
        s = self.score
        self._text(img, f"{s['streak']}", 36, 84, 2.4, thick=3)
        self._text(img, "hits in a row", 38, 116, 0.7)
        self._text(img, f"best {s['best']}    drops {s['drops']}    falls {s['falls']}", 38, 146, 0.6, (200, 210, 225))
        self._text(img, f"swaps {s['swaps']}   spins {s['spins']}   lobs {s['lobs']}   saves {s['saves']}",
                   38, 172, 0.6, (200, 210, 225))
        when, text = self.news
        if self.now - when < 1.6:
            villain = text.startswith("You") or text == "Wind!"
            bad = text == "Dropped!" or "fell" in text
            colour = (255, 110, 90) if villain or bad else (255, 225, 120)
            self._text(img, text, self.w / 2, 70, 1.3, colour, 2, middle=True)
        for i, c in enumerate(COLOURS):         # which number is which robot
            x = self.w - 200 + 46 * i
            cv2.circle(img, (x, 52), 19, c, -1, cv2.LINE_AA)
            self._text(img, str(i + 1), x, 61, 0.8, thick=2, middle=True)
        if keys:
            self._text(img, KEYS, self.w / 2, self.h - 22, 0.62, (225, 230, 240), middle=True)


class Court(Screen):
    """The same picture for squash, with a scoreboard."""
    TRAIL, THICK = 24, 2.0
    LOOK, FAR = (0.2, 0, 0.75), 7.3         # the whole court fits in

    def __init__(self, game, width=1280, height=720):
        super().__init__(game, width, height)
        self.view(self.LOOK, self.FAR, 32, -24)

    def snapshot(self, g, dt):
        self.points, self.now, self.hits, self.server = list(g.points), g.t, g.hits, g.server
        self.in_play, self.over = g.state == "rally", g.winner is not None
        self.news = g.news[0] if g.news else (-9, "")
        self.r.update_scene(g.w.d, self.cam, self.opt)
        self._trail(0, g.w.ball_state(0)[0])

    def _words(self, img, keys):
        mid = self.w / 2
        for i, side in ((0, -1), (1, 1)):
            colour = COLOURS[2 * i]
            cv2.rectangle(img, (int(mid + side * 62) - 44, 22), (int(mid + side * 62) + 44, 104), colour, -1, cv2.LINE_AA)
            self._text(img, str(self.points[i]), mid + side * 62, 86, 2.0, thick=3, middle=True)
            self._text(img, squash.NAMES["AB"[i]], mid + side * 178, 74, 1.0, thick=2, middle=True)
            if self.server == i:
                cv2.circle(img, (int(mid + side * 262), 64), 7, (255, 255, 255), -1, cv2.LINE_AA)
        if self.in_play and self.hits:
            self._text(img, f"rally {self.hits}", 36, 60, 1.0, (200, 210, 225))
        when, text = self.news
        if self.over or self.now - when < 2.0:
            self._text(img, text, mid, 152, 1.1, (255, 225, 120), 2, middle=True)
        if keys:
            self._text(img, "drag to look around   R new match   Q quit", mid, self.h - 22, 0.62, (225, 230, 240), middle=True)


def run(seed, Game=chaos.Chaos, Look=Screen, name="Chaos mode: you are the villain"):
    """The live window."""
    g = Game(seed)
    screen = Look(g)
    cv2.namedWindow(name, cv2.WINDOW_NORMAL | cv2.WINDOW_KEEPRATIO)
    cv2.resizeWindow(name, 1280, 720)
    drag = {}

    def mouse(event, x, y, flags, _):
        if event == cv2.EVENT_LBUTTONDOWN:
            drag["at"] = (x, y)
        elif event == cv2.EVENT_MOUSEMOVE and flags & cv2.EVENT_FLAG_LBUTTON and "at" in drag:
            screen.cam.azimuth -= 0.3 * (x - drag["at"][0])
            screen.cam.elevation = float(np.clip(screen.cam.elevation - 0.3 * (y - drag["at"][1]), -89, -4))
            drag["at"] = (x, y)
        elif event == cv2.EVENT_MOUSEWHEEL:
            screen.cam.distance = float(np.clip(screen.cam.distance * (0.92 if flags > 0 else 1.08), 2, 12))

    cv2.setMouseCallback(name, mouse)
    frames, late, frame = 0, 0.0, 0.033     # frame: s of game per picture

    def play_on(game):
        until = game.t + frame - 1e-6
        while game.t < until:
            game.step()

    with ThreadPoolExecutor(1) as other:
        due = time.time()
        while True:
            screen.snapshot(g, frame)
            job = other.submit(play_on, g)      # the game goes on while the GPU paints
            cv2.imshow(name, cv2.cvtColor(screen.paint(), cv2.COLOR_RGB2BGR))
            job.result()
            frames += 1
            due += frame
            wait = due - time.time()
            if wait < 0:                        # the computer is busy: play slower, don't jump
                late, due = late - wait, time.time()
            key = cv2.waitKey(max(1, int(1000 * wait))) & 0xFF
            if key in (ord("q"), 27) or cv2.getWindowProperty(name, cv2.WND_PROP_VISIBLE) < 1:
                break
            if key == ord("r"):
                g = Game(int(time.time()), world=g.w)
                screen.trails.clear()
            elif Game is not chaos.Chaos:
                pass                            # the other keys are for the villain
            elif ord("1") <= key <= ord("4"):
                g.shove(key - ord("1"))
            elif key == ord("w"):
                g.gust()
            elif key == ord("s"):
                g.smack()
            elif key == ord("b"):
                g.extra_ball()
            elif key == ord("n"):
                g.fewer_balls()
    cv2.destroyAllWindows()
    return g, frames, late
