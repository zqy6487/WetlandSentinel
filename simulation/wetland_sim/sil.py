"""sil.py — 编译并加载 WetlandControl.h 的 SIL 动态库（固件控制代码原样运行）"""
import ctypes
import os
import shutil
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
SIM_ROOT = os.path.dirname(HERE)
SRC = os.path.join(SIM_ROOT, "sil", "sil_api.cpp")
HDR = os.path.join(SIM_ROOT, "..", "firmware", "ESP32主控代码", "NEW_BALL_MAX_8.30.1", "WetlandControl.h")
_EXT = ".dll" if os.name == "nt" else ".so"
LIB = os.path.join(SIM_ROOT, "sil", f"libwetland_sil{_EXT}")


def build(force=False):
    newest = max(os.path.getmtime(SRC), os.path.getmtime(HDR))
    if force or not os.path.exists(LIB) or os.path.getmtime(LIB) < newest:
        if shutil.which("g++"):
            cmd = ["g++", "-O2", "-std=c++11", "-Wall", "-Wextra", "-shared"]
            if os.name == "nt":
                cmd += ["-Wl,--export-all-symbols"]
            else:
                cmd += ["-fPIC"]
            cmd += [SRC, "-o", LIB]
        else:
            cmd = [sys.executable, "-m", "ziglang", "c++", "-O2", "-std=c++11", "-Wall", "-Wextra", "-shared"]
            if os.name == "nt":
                cmd += ["-Wl,--export-all-symbols"]
            else:
                cmd += ["-fPIC"]
            cmd += [SRC, "-o", LIB]
        subprocess.check_call(cmd)
    return LIB


_lib = None


def lib():
    global _lib
    if _lib is None:
        L = ctypes.CDLL(build())
        vp, f, i, cp = ctypes.c_void_p, ctypes.c_float, ctypes.c_int, ctypes.c_char_p
        L.sil_new.restype = vp
        L.sil_free.argtypes = [vp]
        L.sil_kf_reset.argtypes = [vp, f, f]
        L.sil_sensor.argtypes = [vp, f, f, f, f, f, f, f]
        L.sil_control.argtypes = [vp, f, f]
        L.sil_stepgen.argtypes = [vp, i, f]; L.sil_stepgen.restype = i
        L.sil_stepgen_moveto.argtypes = [vp, i, f]
        L.sil_stepgen_setpos.argtypes = [vp, i]
        L.sil_set.argtypes = [vp, cp, f]
        L.sil_get.argtypes = [vp, cp]; L.sil_get.restype = f
        L.sil_fuzzy.argtypes = [f, f, i]; L.sil_fuzzy.restype = f
        _lib = L
    return _lib


class FirmwareController:
    """固件控制器（修复版）的 Python 句柄"""
    name = "fixed"

    def __init__(self, **params):
        self.L = lib()
        self.h = self.L.sil_new()
        for k, v in params.items():
            self.set(k, v)

    def __del__(self):
        try:
            self.L.sil_free(self.h)
        except Exception:
            pass

    def set(self, k, v):
        self.L.sil_set(self.h, k.encode(), float(v))

    def get(self, k):
        return self.L.sil_get(self.h, k.encode())

    def sensor(self, g, a, dt):
        self.L.sil_sensor(self.h, g[0], g[1], g[2], a[0], a[1], a[2], dt)

    def control(self, speed_meas_pwm, cps_meas, dt):
        self.L.sil_control(self.h, speed_meas_pwm, dt)

    def stepgen(self, n, tick):
        return self.L.sil_stepgen(self.h, n, tick)

    def setpos(self, pos):
        self.L.sil_stepgen_setpos(self.h, int(pos))


def fuzzy(e, edot, symmetric=True):
    return lib().sil_fuzzy(e, edot, 1 if symmetric else 0)
