#!/usr/bin/env python3
"""Minimal NFSv2 server (UDP, with portmapper, mountd and NTP) for the QEMU test: what the RTEMS
IOC needs to boot, on localhost only. Not for production. A subdirectory can be
mounted, so it serves several boards.   usage: nfsd2.py <directory exported as />"""
import os
import select
import socket
import struct
import sys
import time

ROOT = os.path.realpath(sys.argv[1])
PMAP, NFS, MOUNT, NTP = 111, 2049, 20048, 123
paths = {1: ROOT}          # file id -> path
ids = {ROOT: 1}


def fid(path):
    if path not in ids:
        ids[path] = len(ids) + 1
        paths[ids[path]] = path
    return ids[path]


def fh(path):
    return struct.pack(">I28x", fid(path))


def u32(*v):
    return struct.pack(f">{len(v)}I", *v)


def opaque(b):
    return u32(len(b)) + b + b"\0" * (-len(b) % 4)


class Args:
    def __init__(self, data):
        self.d, self.p = data, 0

    def u(self):
        self.p += 4
        return struct.unpack(">I", self.d[self.p - 4:self.p])[0]

    def raw(self, n):
        self.p += n
        return self.d[self.p - n:self.p]

    def opaque(self):
        n = self.u()
        v = self.raw(n)
        self.p += -n % 4
        return v

    def path(self):
        return paths[struct.unpack(">I28x", self.raw(32))[0]]

    def child(self):
        d = self.path()
        name = self.opaque().decode()
        if name == "..":
            return d if d == ROOT else os.path.dirname(d)
        return d if name == "." else os.path.join(d, name)


def attr(path):
    s = os.lstat(path)
    kind = 2 if os.path.isdir(path) else 1
    t = [int(s.st_atime), 0, int(s.st_mtime), 0, int(s.st_ctime), 0]
    return u32(kind, s.st_mode, s.st_nlink, 0, 0, s.st_size, 4096, 0, (s.st_size + 511) // 512, 1,
               fid(path), *t)


def nfs(proc, a):
    if proc == 0:
        return b""
    if proc == 1:                                       # getattr
        return u32(0) + attr(a.path())
    if proc == 2:                                       # setattr
        p = a.path()
        a.raw(12)
        size = a.u()
        if size != 0xFFFFFFFF:
            os.truncate(p, size)
        return u32(0) + attr(p)
    if proc == 4:                                       # lookup
        p = a.child()
        return u32(0) + fh(p) + attr(p) if os.path.exists(p) else u32(2)
    if proc == 6:                                       # read
        p, offset, count = a.path(), a.u(), a.u()
        with open(p, "rb") as f:
            f.seek(offset)
            return u32(0) + attr(p) + opaque(f.read(min(count, 8192)))
    if proc == 8:                                       # write
        p = a.path()
        a.u()
        offset = a.u()
        a.u()
        with open(p, "r+b") as f:
            f.seek(offset)
            f.write(a.opaque())
        return u32(0) + attr(p)
    if proc == 9:                                       # create
        p = a.child()
        open(p, "wb").close()
        return u32(0) + fh(p) + attr(p)
    if proc == 10:                                      # remove
        os.remove(a.child())
        return u32(0)
    if proc == 11:                                      # rename
        old = a.child()
        new = a.child()
        os.replace(old, new)
        ids.pop(new, None)
        i = ids.pop(old, None)
        if i:
            ids[new], paths[i] = i, new
        return u32(0)
    if proc == 16:                                      # readdir
        p = a.path()
        cookie = struct.unpack(">I", a.raw(4))[0]
        names = [".", ".."] + sorted(os.listdir(p))
        out = u32(0)
        for n, name in enumerate(names[cookie:cookie + 50], cookie + 1):
            out += u32(1, n + 1) + opaque(name.encode()) + u32(n)
        return out + u32(0, 1 if cookie + 50 >= len(names) else 0)
    if proc == 17:                                      # statfs
        return u32(0, 8192, 4096, 1 << 20, 1 << 19, 1 << 19)
    return None


def pmap(proc, a):
    if proc != 3:
        return b""
    program = a.u()
    return u32({100003: NFS, 100005: MOUNT}.get(program, 0))


def mount(proc, a):
    if proc != 1:
        return b""
    path = os.path.realpath(os.path.join(ROOT, a.opaque().decode().lstrip("/")))
    if path != ROOT and not path.startswith(ROOT + os.sep) or not os.path.isdir(path):
        return u32(2)
    return u32(0) + fh(path)


def ntp(request):
    t = time.time() + 2208988800
    now = u32(int(t), int(t % 1 * 2**32))
    return bytes([0x24, 1, 0, 0xEC]) + u32(0, 0) + b"LOCL" + now + request[40:48] + now + now


socks = {}
for port, handler in ((PMAP, pmap), (NFS, nfs), (MOUNT, mount), (NTP, ntp)):
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    # macOS lets an unprivileged process bind a low port only on the wildcard address
    s.bind(("", port))
    socks[s] = handler
print("nfsd2 ready", flush=True)
while True:
    for s in select.select(list(socks), [], [])[0]:
        data, peer = s.recvfrom(65536)
        if peer[0] != "127.0.0.1":
            continue
        if socks[s] is ntp:
            s.sendto(ntp(data), peer)
            continue
        a = Args(data)
        xid, call = a.u(), a.u()
        a.u(), a.u(), a.u()
        proc = a.u()
        for _ in range(2):
            a.u()
            a.opaque()
        if call:
            continue
        try:
            result = socks[s](proc, a)
        except FileNotFoundError:
            result = u32(2)
        except PermissionError:
            result = u32(13)
        except (OSError, KeyError) as e:
            print("nfsd2:", proc, repr(e), flush=True)
            result = u32(5)
        s.sendto(u32(xid, 1, 0, 0, 0) + (u32(0) + result if result is not None else u32(3)), peer)
