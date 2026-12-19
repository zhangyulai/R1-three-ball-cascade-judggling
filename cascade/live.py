"""GLFW window for the running simulation. Camera controls never edit physics."""

import time

import glfw
import mujoco as mj

from .scene import VIEWS


class Live:
    def __init__(self, camera="main", hidden=False):
        self.view = VIEWS.index(camera)
        self.hidden = hidden
        self.paused = False
        self.window = None
        self.frames = 0

    def key(self, window, key, scancode, action, mods):
        if action != glfw.PRESS:
            return
        if glfw.KEY_1 <= key <= glfw.KEY_5:
            self.view = key - glfw.KEY_1
        if key == glfw.KEY_ESCAPE:
            glfw.set_window_should_close(window, True)
        if key == glfw.KEY_SPACE:
            self.paused = not self.paused

    def start(self, m):
        if not glfw.init():
            raise RuntimeError("GLFW 无法连接显示器，可用 --mode record 离屏运行")
        glfw.window_hint(glfw.VISIBLE, not self.hidden)
        glfw.window_hint(glfw.SAMPLES, 4)
        self.window = glfw.create_window(
            1280,
            720,
            "R1  /  Cascade     1 Front    2 Side    3 Oblique    4 Main    5 Head    Space Pause    Esc Exit",
            None,
            None,
        )
        if not self.window:
            raise RuntimeError("GLFW window creation failed")
        glfw.make_context_current(self.window)
        glfw.swap_interval(0)
        glfw.set_key_callback(self.window, self.key)
        glfw.set_window_aspect_ratio(self.window, 16, 9)
        self.sc = mj.MjvScene(m, maxgeom=1000)
        self.sc.flags[mj.mjtRndFlag.mjRND_FOG] = 1
        self.ctx = mj.MjrContext(m, mj.mjtFontScale.mjFONTSCALE_100)
        self.opt = mj.MjvOption()
        self.cam = mj.MjvCamera()
        self.cam.type = mj.mjtCamera.mjCAMERA_FIXED
        self.origin = time.perf_counter()

    def __call__(self, i, m, d):
        if not self.window:
            self.start(m)
        if i % 16:
            return True
        glfw.poll_events()
        if self.paused:
            paused = time.perf_counter()
            while self.paused and not glfw.window_should_close(self.window):
                glfw.wait_events_timeout(0.04)
            self.origin += time.perf_counter() - paused
        if glfw.window_should_close(self.window):
            return False
        self.cam.fixedcamid = m.camera(VIEWS[self.view]).id
        mj.mjv_updateScene(
            m, d, self.opt, None, self.cam, mj.mjtCatBit.mjCAT_ALL, self.sc
        )
        mj.mjr_render(
            mj.MjrRect(0, 0, *glfw.get_framebuffer_size(self.window)), self.sc, self.ctx
        )
        glfw.swap_buffers(self.window)
        self.frames += 1
        wait = self.origin + d.time - time.perf_counter()
        if wait > 0:
            time.sleep(wait)
        return True

    def close(self):
        if self.window:
            self.ctx.free()
            glfw.destroy_window(self.window)
            self.window = None
            glfw.terminate()
