#!/usr/bin/env python3
"""시험용: 켜져 있는 Gazebo 창에 실제 키 입력을 넣는다. X11의 XTest를 쓰며 따로 설치할 것은 없다.

초점이 Gazebo 창에 있을 때만 키를 넣어 다른 창에 입력되지 않게 한다.
"""

import ctypes
from ctypes import POINTER, byref, c_char_p, c_int, c_uint, c_ulong, c_void_p
import time

CODES = {"up": "Up", "down": "Down", "left": "Left", "right": "Right", "a": "a", "d": "d", "space": "space", "q": "q"}


class GazeboWindow:
    def __init__(self):
        self.x = x = ctypes.CDLL("libX11.so.6")
        self.test = ctypes.CDLL("libXtst.so.6")
        x.XOpenDisplay.restype = c_void_p
        x.XDefaultRootWindow.argtypes, x.XDefaultRootWindow.restype = (c_void_p,), c_ulong
        x.XQueryTree.argtypes = (c_void_p, c_ulong, POINTER(c_ulong), POINTER(c_ulong),
                                 POINTER(POINTER(c_ulong)), POINTER(c_uint))
        x.XFetchName.argtypes = (c_void_p, c_ulong, POINTER(c_char_p))
        x.XFree.argtypes = (c_void_p,)
        x.XStringToKeysym.restype = c_ulong
        x.XKeysymToKeycode.argtypes = (c_void_p, c_ulong)
        x.XSetInputFocus.argtypes = (c_void_p, c_ulong, c_int, c_ulong)
        x.XGetInputFocus.argtypes = (c_void_p, POINTER(c_ulong), POINTER(c_int))
        x.XSync.argtypes = (c_void_p, c_int)
        self.test.XTestFakeKeyEvent.argtypes = (c_void_p, c_uint, c_int, c_ulong)
        # 찾는 동안 사라진 창 때문에 프로그램이 끝나지 않게 한다.
        self.ignore = ctypes.CFUNCTYPE(c_int, c_void_p, c_void_p)(lambda *_: 0)
        x.XSetErrorHandler(self.ignore)
        self.display = x.XOpenDisplay(None)
        if not self.display:
            raise SystemExit("화면에 연결하지 못했다")
        found = self.find(x.XDefaultRootWindow(self.display))
        if len(found) != 1:
            raise SystemExit(f"Gazebo 창이 하나여야 한다. 찾은 수: {len(found)}")
        self.window, = found

    def find(self, window):
        name, found = c_char_p(), []
        if self.x.XFetchName(self.display, window, byref(name)) and name.value == b"Gazebo Sim":
            found.append(window)
        root, parent, children, count = c_ulong(), c_ulong(), POINTER(c_ulong)(), c_uint()
        if self.x.XQueryTree(self.display, window, byref(root), byref(parent), byref(children), byref(count)):
            for index in range(count.value):
                found += self.find(children[index])
            if count.value:
                self.x.XFree(children)
        return found

    def focused(self):
        window, revert = c_ulong(), c_int()
        self.x.XGetInputFocus(self.display, byref(window), byref(revert))
        return window.value == self.window

    def focus(self, on=True):
        # 0은 어느 창에도 초점을 두지 않는다는 뜻이다.
        self.x.XSetInputFocus(self.display, self.window if on else 0, 1, 0)
        self.x.XSync(self.display, 0)
        time.sleep(0.5)

    def key(self, name, down):
        if down and not self.focused():
            raise SystemExit("초점이 Gazebo 창에 없어 키를 넣지 않는다")
        code = self.x.XKeysymToKeycode(self.display, self.x.XStringToKeysym(CODES[name].encode()))
        self.test.XTestFakeKeyEvent(self.display, code & 0xff, down, 0)
        self.x.XSync(self.display, 0)

    def hold(self, name, seconds):
        self.key(name, True)
        try:
            time.sleep(seconds)
        finally:
            self.key(name, False)
