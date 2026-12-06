"""Observe Escape during a Windows training run without intercepting input."""

from __future__ import annotations

import ctypes
from ctypes import wintypes
import threading


_ESCAPE = 0x1B
_KEY_DOWN = (0x0100, 0x0104)  # WM_KEYDOWN, WM_SYSKEYDOWN
_INJECTED = 0x12  # LLKHF_INJECTED or LLKHF_LOWER_IL_INJECTED
_QUIT = 0x0012


class _KeyboardEvent(ctypes.Structure):
    _fields_ = [
        ("virtual_key", wintypes.DWORD),
        ("scan_code", wintypes.DWORD),
        ("flags", wintypes.DWORD),
        ("time_ms", wintypes.DWORD),
        ("extra_info", ctypes.c_size_t),
    ]


class TrainingEscape:
    """Latch a current Escape key-down and keep injected events separate."""

    def __init__(self):
        self.escape = None
        self.injected_escape = None
        self._ready = threading.Event()
        self._closing = threading.Event()
        self._error = None
        self._thread = threading.Thread(target=self._listen, name="training-escape", daemon=True)

    def _observe(self, message, event):
        if message not in _KEY_DOWN or event.virtual_key != _ESCAPE:
            return
        evidence = {"source": "win32_escape_keydown", "flags": event.flags,
                    "scan_code": event.scan_code, "event_time_ms": event.time_ms}
        if event.flags & _INJECTED:
            if self.injected_escape is None:
                self.injected_escape = evidence
        elif self.escape is None:
            self.escape = evidence

    def __enter__(self):
        self._thread.start()
        if not self._ready.wait(3):
            self._closing.set()
            if self._ready.is_set() and self._thread.is_alive():
                self._post(self._thread_id, _QUIT, 0, 0)
            raise RuntimeError("Escape monitor did not start")
        self.check()
        return self

    def check(self):
        if self._error is not None or not self._thread.is_alive():
            raise RuntimeError("Escape monitor is unavailable") from self._error
        return self.escape

    def __exit__(self, exc_type, exc, traceback):
        self._closing.set()
        if self._thread.is_alive():
            self._post(self._thread_id, _QUIT, 0, 0)
            self._thread.join(2)
            if self._thread.is_alive():
                raise RuntimeError("Escape monitor did not close")

    def _listen(self):
        hook = None
        try:
            user = ctypes.WinDLL("user32", use_last_error=True)
            kernel = ctypes.WinDLL("kernel32", use_last_error=True)
            callback_type = ctypes.WINFUNCTYPE(ctypes.c_ssize_t, ctypes.c_int, wintypes.WPARAM, wintypes.LPARAM)
            user.SetWindowsHookExW.argtypes = (ctypes.c_int, callback_type, wintypes.HINSTANCE, wintypes.DWORD)
            user.SetWindowsHookExW.restype = wintypes.HANDLE
            user.CallNextHookEx.argtypes = (wintypes.HANDLE, ctypes.c_int, wintypes.WPARAM, wintypes.LPARAM)
            user.CallNextHookEx.restype = ctypes.c_ssize_t
            user.UnhookWindowsHookEx.argtypes = (wintypes.HANDLE,)
            user.GetMessageW.argtypes = (ctypes.POINTER(wintypes.MSG), wintypes.HWND, wintypes.UINT, wintypes.UINT)
            user.GetMessageW.restype = ctypes.c_int
            user.PeekMessageW.argtypes = (*user.GetMessageW.argtypes, wintypes.UINT)
            user.PostThreadMessageW.argtypes = (wintypes.DWORD, wintypes.UINT, wintypes.WPARAM, wintypes.LPARAM)
            kernel.GetModuleHandleW.argtypes = (wintypes.LPCWSTR,)
            kernel.GetModuleHandleW.restype = wintypes.HMODULE
            self._post = user.PostThreadMessageW
            self._thread_id = kernel.GetCurrentThreadId()

            @callback_type
            def receive(code, message, data):
                if code == 0 and message in _KEY_DOWN:
                    self._observe(message, ctypes.cast(data, ctypes.POINTER(_KeyboardEvent)).contents)
                return user.CallNextHookEx(None, code, message, data)

            msg = wintypes.MSG()
            user.PeekMessageW(ctypes.byref(msg), None, 0, 0, 0)  # Create the queue before signaling readiness.
            hook = user.SetWindowsHookExW(13, receive, kernel.GetModuleHandleW(None), 0)  # WH_KEYBOARD_LL
            if not hook:
                raise ctypes.WinError(ctypes.get_last_error())
            self._ready.set()
            if self._closing.is_set():
                return
            result = user.GetMessageW(ctypes.byref(msg), None, 0, 0)
            while result > 0:
                result = user.GetMessageW(ctypes.byref(msg), None, 0, 0)
            if result < 0:
                raise ctypes.WinError(ctypes.get_last_error())
        except (AttributeError, OSError) as error:
            self._error = error
        finally:
            if hook:
                user.UnhookWindowsHookEx(hook)
            self._ready.set()
