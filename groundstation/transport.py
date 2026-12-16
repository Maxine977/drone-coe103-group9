"""Bounded transports. Factory-compatible describes the radio payload, not USB framing."""
from __future__ import annotations
from .protocol import USB_V2, wire_frame
import ctypes
import os
from pathlib import Path
import sys
import threading
import time

PROFILES = {
    'uart-raw32': {'description':'Direct USART1, 115200 8N1; unwrapped 32-byte frames', 'baud':115200},
    USB_V2: {'description':'CH340 USB V2, 31 serial bytes per radio packet', 'baud':115200},
    'nrf-raw32': {'description':'Legacy firmware and transparent raw32 radio only', 'baud':115200},
}

class SerialTransport:
    def __init__(self, port: str, *, profile: str, baud: int | None = None):
        if profile not in PROFILES: raise ValueError('Choose an explicit supported bridge profile')
        try: import serial
        except ImportError as e: raise RuntimeError('Install serial support: python -m pip install -r groundstation/requirements.txt') from e
        self.port, self.profile = port, profile
        self.radio = USB_V2 if profile == USB_V2 else profile == 'nrf-raw32'
        if self.radio == USB_V2 and baud not in (None, 115200):
            raise ValueError('USB V2 requires the paired 115200 baud setting')
        # No URL schemes or automatic DTR pulse. These adapters need only TX/RX.
        self.serial = serial.Serial(port=None,baudrate=baud or PROFILES[profile]['baud'],timeout=0,write_timeout=.2)
        self.serial.dtr = self.serial.rts = False
        self.serial.port = port
        self.serial.open()
    def write(self, data: bytes):
        if len(data)!=32: raise ValueError('Only complete raw32 frames may be transmitted')
        data = wire_frame(data, self.radio)
        if self.serial.write(data)!=len(data): raise OSError('Short serial write; result unknown')
    def read(self, timeout: float) -> bytes:
        self.serial.timeout = max(0,timeout)
        return self.serial.read(min(256,max(1,self.serial.in_waiting)))
    def close(self): self.serial.close()

class NativeTransport:
    """Actual FlightCore + FlightLink + Telemetry in a native library.

    Plant is a first-order velocity response, not a validated aircraft model.
    RC heartbeat is an explicit simulator input. No legacy RC packets are sent.
    The C ABI has singleton state; allow only one native transport per process.
    """
    _guard = threading.Lock()
    _active = False
    def __init__(self, library: str | None = None, *, realtime=True):
        with self._guard:
            if self.__class__._active: raise RuntimeError('Only one native simulator is supported per process')
            self.__class__._active = True
        self.closed = False
        try:
            root = Path(__file__).resolve().parents[1]
            name = 'g9_sim.dll' if sys.platform=='win32' else 'libg9_sim.dylib' if sys.platform=='darwin' else 'libg9_sim.so'
            path = Path(library) if library else root/'build/host'/name
            if sys.platform=='win32' and Path('C:/msys64/ucrt64/bin').is_dir():
                self._dll_dir = os.add_dll_directory('C:/msys64/ucrt64/bin')
            self.lib = ctypes.CDLL(str(path))
            byte_ptr = ctypes.POINTER(ctypes.c_uint8)
            self.lib.Sim_Request.argtypes = [byte_ptr,byte_ptr]; self.lib.Sim_Request.restype = ctypes.c_uint8
            self.lib.Sim_Step.argtypes = [ctypes.c_uint32]; self.lib.Sim_Step.restype = None
            self.lib.Sim_Stream.argtypes = [byte_ptr]; self.lib.Sim_Stream.restype = ctypes.c_uint8
            self.lib.Sim_Reset.argtypes = []; self.lib.Sim_Reset.restype = None
            self.lib.Sim_SetFaults.argtypes = [ctypes.c_uint32]; self.lib.Sim_SetFaults.restype = None
            self.lib.Sim_Time.argtypes = []; self.lib.Sim_Time.restype = ctypes.c_uint32
            self.lib.Sim_Truth.argtypes = [ctypes.POINTER(ctypes.c_float)]; self.lib.Sim_Truth.restype = None
            self.lib.Sim_Reset()
            self.pending = bytearray(); self.realtime = realtime; self.last_step = time.monotonic()
        except BaseException:
            self.close(); raise
    def advance(self, milliseconds: int):
        if self.closed: raise OSError('Simulator is closed')
        if not 0<=milliseconds<=3600000: raise ValueError('Step outside 0..1 hour')
        self.lib.Sim_Step(milliseconds)
    def _pump(self):
        if self.realtime:
            now=time.monotonic(); elapsed=int((now-self.last_step)*1000)
            if elapsed:
                self.advance(elapsed); self.last_step+=elapsed/1000
        dst=(ctypes.c_uint8*32)()
        while self.lib.Sim_Stream(dst): self.pending.extend(dst)
    def write(self, data: bytes):
        if self.closed: raise OSError('Simulator is closed')
        if len(data)!=32: raise ValueError('Expected a complete 32-byte request')
        self._pump()
        src = (ctypes.c_uint8*32).from_buffer_copy(data); dst = (ctypes.c_uint8*32)()
        if self.lib.Sim_Request(src,dst): self.pending.extend(dst)
    def read(self, timeout: float) -> bytes:
        if self.closed: raise OSError('Simulator is closed')
        self._pump()
        data = bytes(self.pending); self.pending.clear()
        if not data and timeout>0: time.sleep(min(timeout,.01))
        return data
    def truth(self):
        a = (ctypes.c_float*6)(); self.lib.Sim_Truth(a)
        return dict(zip(('x_m','y_m','height_m','vx_mps','vy_mps','climb_mps'),a))
    def close(self):
        if not getattr(self,'closed',True):
            self.closed = True
            with self._guard: self.__class__._active = False
            if hasattr(self,'_dll_dir'): self._dll_dir.close()
