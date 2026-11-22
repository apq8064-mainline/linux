#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Initialise libva on the DRM render node and list what the backend reports.

Run on the phone. A healthy backend prints vaInitialize: 0, a vendor string,
the three H.264 profiles and the VLD entry point for each.
"""
import ctypes as C, os, sys
va = C.CDLL("libva.so.2"); vadrm = C.CDLL("libva-drm.so.2")
fd = os.open("/dev/dri/renderD128", os.O_RDWR)
vadrm.vaGetDisplayDRM.restype = C.c_void_p
dpy = vadrm.vaGetDisplayDRM(fd)
maj, mnr = C.c_int(), C.c_int()
st = va.vaInitialize(C.c_void_p(dpy), C.byref(maj), C.byref(mnr))
print("vaInitialize:", st, "version", maj.value, mnr.value, "(0 = success)")
if st == 0:
    va.vaQueryVendorString.restype = C.c_char_p
    print("vendor:", va.vaQueryVendorString(C.c_void_p(dpy)))
    n = va.vaMaxNumProfiles(C.c_void_p(dpy)); prof = (C.c_int * n)(); cnt = C.c_int()
    print("QueryConfigProfiles:", va.vaQueryConfigProfiles(C.c_void_p(dpy), prof, C.byref(cnt)), list(prof[:cnt.value]))
    names = {13:"H264ConstrainedBaseline", 6:"H264Main", 7:"H264High"}
    for p in prof[:cnt.value]:
        ne = va.vaMaxNumEntrypoints(C.c_void_p(dpy)); ep = (C.c_int * ne)(); c2 = C.c_int()
        s2 = va.vaQueryConfigEntrypoints(C.c_void_p(dpy), p, ep, C.byref(c2))
        print("  profile", p, names.get(p, "?"), "entrypoints", s2, list(ep[:c2.value]), "(1 = VLD)")
    va.vaTerminate(C.c_void_p(dpy))
