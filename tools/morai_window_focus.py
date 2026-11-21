#!/usr/bin/env python3
"""Read MORAI's X11 foreground state; activate only with explicit --activate.

No sensor, simulation clock, scene, control, rendering or networking setting is
changed. EWMH activation is idempotent, unlike a taskbar toggle click.
"""
import argparse
import ctypes
import json
import time


class ClientData(ctypes.Union):
    _fields_ = [('b', ctypes.c_char*20), ('s', ctypes.c_short*10), ('l', ctypes.c_long*5)]


class ClientMessage(ctypes.Structure):
    _fields_ = [('type', ctypes.c_int), ('serial', ctypes.c_ulong),
                ('send_event', ctypes.c_int), ('display', ctypes.c_void_p),
                ('window', ctypes.c_ulong), ('message_type', ctypes.c_ulong),
                ('format', ctypes.c_int), ('data', ClientData)]


class Event(ctypes.Union):
    _fields_ = [('message', ClientMessage), ('padding', ctypes.c_long*24)]


class MoraiWindow:
    def __init__(self, pid=None):
        self.x = x = ctypes.CDLL('libX11.so.6')
        x.XOpenDisplay.restype = ctypes.c_void_p
        self.display = x.XOpenDisplay(None)
        if not self.display: raise RuntimeError('No X11 display')
        x.XDefaultRootWindow.argtypes=[ctypes.c_void_p];x.XDefaultRootWindow.restype=ctypes.c_ulong
        x.XInternAtom.argtypes=[ctypes.c_void_p,ctypes.c_char_p,ctypes.c_int];x.XInternAtom.restype=ctypes.c_ulong
        x.XGetWindowProperty.argtypes=[ctypes.c_void_p,ctypes.c_ulong,ctypes.c_ulong,ctypes.c_long,ctypes.c_long,ctypes.c_int,ctypes.c_ulong,ctypes.POINTER(ctypes.c_ulong),ctypes.POINTER(ctypes.c_int),ctypes.POINTER(ctypes.c_ulong),ctypes.POINTER(ctypes.c_ulong),ctypes.POINTER(ctypes.POINTER(ctypes.c_ubyte))]
        x.XFree.argtypes=[ctypes.c_void_p];x.XFlush.argtypes=[ctypes.c_void_p]
        x.XMapRaised.argtypes=[ctypes.c_void_p,ctypes.c_ulong]
        x.XSendEvent.argtypes=[ctypes.c_void_p,ctypes.c_ulong,ctypes.c_int,ctypes.c_long,ctypes.POINTER(Event)]
        self.root=x.XDefaultRootWindow(self.display)
        matches=[]
        for window in self.property(self.root, b'_NET_CLIENT_LIST'):
            owner=self.property(window,b'_NET_WM_PID')
            if pid is not None and owner!=[pid]:continue
            kind=self.property(window,b'WM_CLASS')
            if pid is None and (not isinstance(kind,bytes) or b'simulator' not in kind.lower()):continue
            matches.append((window,owner[0]if owner else None,kind))
        if len(matches)!=1:raise RuntimeError(f'Expected one MORAI window, found {len(matches)}')
        self.window,self.pid,kind=matches[0]
        self.window_class=kind.decode(errors='replace').replace('\0',' ')if isinstance(kind,bytes)else None

    def property(self,window,name):
        atom=self.x.XInternAtom(self.display,name,0);kind=ctypes.c_ulong();fmt=ctypes.c_int();n=ctypes.c_ulong();left=ctypes.c_ulong();data=ctypes.POINTER(ctypes.c_ubyte)()
        status=self.x.XGetWindowProperty(self.display,window,atom,0,4096,0,0,ctypes.byref(kind),ctypes.byref(fmt),ctypes.byref(n),ctypes.byref(left),ctypes.byref(data))
        try:
            if status!=0 or not n.value:return []
            if fmt.value==32:return list(ctypes.cast(data,ctypes.POINTER(ctypes.c_ulong))[:n.value])
            if fmt.value==8:return ctypes.string_at(data,n.value)
            return []
        finally:
            if data:self.x.XFree(data)

    def focused(self):
        return self.property(self.root,b'_NET_ACTIVE_WINDOW')==[self.window]

    def activate(self):
        event=Event();m=event.message;m.type=33;m.display=self.display;m.window=self.window
        m.message_type=self.x.XInternAtom(self.display,b'_NET_ACTIVE_WINDOW',0);m.format=32
        m.data.l[0]=2;m.data.l[1]=0
        self.x.XMapRaised(self.display,self.window)
        self.x.XSendEvent(self.display,self.root,0,(1<<19)|(1<<20),ctypes.byref(event))
        self.x.XFlush(self.display);end=time.monotonic()+3.
        while time.monotonic()<end:
            if self.focused():return True
            time.sleep(.05)
        return False


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--pid',type=int);parser.add_argument('--activate',action='store_true');a=parser.parse_args();w=MoraiWindow(a.pid);before=w.focused();activated=w.activate()if a.activate else None
    print(json.dumps(dict(morai_pid=w.pid,morai_window=w.window,window_class=w.window_class,focused_before=before,activation_requested=a.activate,activated=activated,focused_after=w.focused(),settings_changed=False)))
