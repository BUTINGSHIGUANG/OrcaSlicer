#!/usr/bin/env python3
"""Drive the running Snapmaker Orca GUI through Win32 messages for buting_perf.

The process must already be running with BUTING_PERF_LOG set.  This script only
uses window messages, so it also works in sessions without an interactive
desktop (no screen capture or foreground window required).

Usage:
  python run_gui_probe.py --pid 12345
"""

import argparse
import ctypes
import ctypes.wintypes as wt
import time
from pathlib import Path

user32 = ctypes.windll.user32
WM_CLOSE = 0x0010
WM_LBUTTONDOWN = 0x0201
WM_LBUTTONUP = 0x0202
WM_RBUTTONDOWN = 0x0204
WM_RBUTTONUP = 0x0205
WM_MOUSEMOVE = 0x0200
WM_KEYDOWN = 0x0100
WM_KEYUP = 0x0101
VK_RETURN = 0x0D
VK_ESCAPE = 0x1B
VK_DOWN = 0x28
VK_RIGHT = 0x27


def top_windows(pid):
    out = []

    @ctypes.WINFUNCTYPE(wt.BOOL, wt.HWND, wt.LPARAM)
    def cb(hwnd, _):
        p = wt.DWORD()
        user32.GetWindowThreadProcessId(hwnd, ctypes.byref(p))
        if p.value == pid and user32.IsWindowVisible(hwnd):
            n = user32.GetWindowTextLengthW(hwnd)
            b = ctypes.create_unicode_buffer(n + 1)
            user32.GetWindowTextW(hwnd, b, n + 1)
            cls = ctypes.create_unicode_buffer(256)
            user32.GetClassNameW(hwnd, cls, 256)
            r = wt.RECT()
            user32.GetWindowRect(hwnd, ctypes.byref(r))
            out.append((hwnd, b.value, cls.value, (r.left, r.top, r.right, r.bottom)))
        return True

    user32.EnumWindows(cb, 0)
    return out


def children(hwnd):
    out = []

    @ctypes.WINFUNCTYPE(wt.BOOL, wt.HWND, wt.LPARAM)
    def cb(child, _):
        if not user32.IsWindowVisible(child):
            return True
        n = user32.GetWindowTextLengthW(child)
        b = ctypes.create_unicode_buffer(n + 1)
        user32.GetWindowTextW(child, b, n + 1)
        cls = ctypes.create_unicode_buffer(256)
        user32.GetClassNameW(child, cls, 256)
        r = wt.RECT()
        user32.GetWindowRect(child, ctypes.byref(r))
        if r.right > r.left and r.bottom > r.top:
            out.append((child, b.value.strip(), cls.value, (r.left, r.top, r.right, r.bottom)))
        return True

    user32.EnumChildWindows(hwnd, cb, 0)
    return out


def click_hwnd(hwnd, rx=0.5, ry=0.5):
    r = wt.RECT()
    user32.GetWindowRect(hwnd, ctypes.byref(r))
    w, h = r.right - r.left, r.bottom - r.top
    if w <= 0 or h <= 0:
        return False
    x, y = int(w * rx), int(h * ry)
    lp = (y << 16) | (x & 0xFFFF)
    user32.PostMessageW(hwnd, WM_MOUSEMOVE, 0, lp)
    time.sleep(0.03)
    user32.PostMessageW(hwnd, WM_LBUTTONDOWN, 1, lp)
    time.sleep(0.03)
    user32.PostMessageW(hwnd, WM_LBUTTONUP, 0, lp)
    return True


def click_canvas(canvas, x, y, right=False):
    lp = (y << 16) | (x & 0xFFFF)
    user32.PostMessageW(canvas, WM_MOUSEMOVE, 0, lp)
    time.sleep(0.03)
    user32.PostMessageW(canvas, WM_RBUTTONDOWN if right else WM_LBUTTONDOWN, 2 if right else 1, lp)
    time.sleep(0.03)
    user32.PostMessageW(canvas, WM_RBUTTONUP if right else WM_LBUTTONUP, 0, lp)


def press(hwnd, vk):
    user32.PostMessageW(hwnd, WM_KEYDOWN, vk, 0)
    user32.PostMessageW(hwnd, WM_KEYUP, vk, 0)
    time.sleep(0.15)


def popup_menus(pid):
    out = []

    @ctypes.WINFUNCTYPE(wt.BOOL, wt.HWND, wt.LPARAM)
    def cb(hwnd, _):
        p = wt.DWORD()
        user32.GetWindowThreadProcessId(hwnd, ctypes.byref(p))
        if p.value == pid and user32.IsWindowVisible(hwnd):
            cls = ctypes.create_unicode_buffer(256)
            user32.GetClassNameW(hwnd, cls, 256)
            if cls.value == "#32768":
                r = wt.RECT()
                user32.GetWindowRect(hwnd, ctypes.byref(r))
                out.append((hwnd, r.left, r.top, r.right, r.bottom))
        return True

    user32.EnumWindows(cb, 0)
    return out


def close_dialog_like(pid, main_hwnd, keep_titles=()):
    for hwnd, title, cls, _ in top_windows(pid):
        if hwnd == main_hwnd:
            continue
        if any(k and k in title for k in keep_titles):
            continue
        if cls == "#32770" or any(k in title for k in ("配置向导", "克隆", "保存", "另存", "选择")):
            user32.PostMessageW(hwnd, WM_CLOSE, 0, 0)


def find_children_by_label(main, wanted):
    found = []
    for hwnd, label, cls, rect in children(main):
        if label in wanted or any(w and w in label for w in wanted):
            found.append((hwnd, label, cls, rect))
    return found


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--pid", type=int, required=True)
    args = ap.parse_args()
    pid = args.pid

    main = None
    canvas = None
    for _ in range(60):
        wins = [w for w in top_windows(pid) if "Snapmaker Orca" in w[1]]
        if wins:
            main = max(wins, key=lambda w: (w[3][2] - w[3][0]) * (w[3][3] - w[3][1]))[0]
            break
        time.sleep(1)
    if main is None:
        raise SystemExit("main window not found")

    # Close first-run configuration wizard / blocking dialogs.
    for _ in range(5):
        close_dialog_like(pid, main)
        time.sleep(0.8)

    for hwnd, label, cls, _ in children(main):
        if cls == "wxGLCanvas":
            canvas = hwnd
    if canvas is None:
        raise SystemExit("GL canvas not found")

    print("main", main, "canvas", canvas, flush=True)

    # Top tabs and top/right buttons.  Keep this whitelist conservative: every
    # entry is safe to open and can be closed with WM_CLOSE.
    labels = ["准备", "预览", "设备", "项目", "切片单盘", "打印",
              "冲刷体积", "混色匹配", "校准", "喷嘴 1", "喷嘴 2", "喷嘴 3", "喷嘴 4"]
    for label in labels:
        matches = find_children_by_label(main, [label])
        for hwnd, text, cls, _ in matches[:1]:
            print("click", text, cls, flush=True)
            click_hwnd(hwnd)
            time.sleep(1.0)
            close_dialog_like(pid, main)
            time.sleep(0.4)

    # Return to Prepare.
    for hwnd, text, cls, _ in find_children_by_label(main, ["准备"])[:1]:
        click_hwnd(hwnd)
        time.sleep(1.5)

    # Main toolbar: add/addplate positions verified from previous run.
    click_canvas(canvas, 60, 20)
    time.sleep(1.0)
    close_dialog_like(pid, main, keep_titles=("Snapmaker Orca",))
    time.sleep(0.5)

    # Find an object-menu hit point by right-clicking a few canvas points.
    object_point = None
    for y in (360, 300, 420, 500):
        for x in (380, 300, 460):
            click_canvas(canvas, x, y, right=True)
            time.sleep(0.8)
            ms = popup_menus(pid)
            if ms:
                hwnd, l, t, r, b = ms[-1]
                if (b - t) > 200:
                    object_point = (x, y)
                    user32.PostMessageW(hwnd, WM_KEYDOWN, VK_ESCAPE, 0)
                    user32.PostMessageW(hwnd, WM_KEYUP, VK_ESCAPE, 0)
                    time.sleep(0.3)
                else:
                    user32.PostMessageW(hwnd, WM_KEYDOWN, VK_ESCAPE, 0)
                    user32.PostMessageW(hwnd, WM_KEYUP, VK_ESCAPE, 0)
            if object_point:
                break
        if object_point:
            break
    print("object point", object_point, flush=True)

    def menu_click(downs, right=False):
        if object_point is None:
            return
        x, y = object_point
        click_canvas(canvas, x, y, right=True)
        time.sleep(0.8)
        ms = popup_menus(pid)
        if not ms:
            print("no menu", flush=True)
            return
        h = ms[-1][0]
        for _ in range(downs):
            press(h, VK_DOWN)
        if right:
            press(h, VK_RIGHT)
            time.sleep(0.4)
            ms2 = popup_menus(pid)
            if ms2:
                h = ms2[-1][0]
                press(h, VK_DOWN)
        press(h, VK_RETURN)
        time.sleep(1.2)
        close_dialog_like(pid, main, keep_titles=("Snapmaker Orca",))
        time.sleep(0.5)

    # Object menu order: Clone(1), Fix(2), Simplify(3), Subdivision(4),
    # MeshBoolean(5), Center(6), Drop(7), Split(8), Mirror(9).
    for _ in range(2):
        menu_click(6)  # Center
    for _ in range(2):
        menu_click(7)  # Drop
    menu_click(9, right=True)  # Mirror -> X

    # Gizmo toolbar: sweep the strip to the right of the main toolbar.  ESC
    # after each hit closes the gizmo again; disabled icons simply ignore it.
    for x in range(180, 760, 40):
        click_canvas(canvas, x, 20)
        time.sleep(0.35)
        press(canvas, VK_ESCAPE)
        time.sleep(0.15)

    print("done", flush=True)


if __name__ == "__main__":
    main()
