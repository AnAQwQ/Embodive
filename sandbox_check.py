"""Run the pinned Freefall two-button test on Linux x86_64 in private volatile storage."""
import ctypes as ct
import os
from pathlib import Path
import resource
import subprocess as sp

BIN=Path(__file__).resolve().parent/"experiment"/"bin"
HASH={"freefall":"6bbf22309e42052ec100cf7b34fc0e1ede741e8d263f66b3d3e32031f8ee8da5",
      "freefall-rtc":"91469adff498bd31eb280955567d75f11dc269d7ee0fbb45def002fed5dcd771"}
def restrict(tmp, adapter=None):
    """Deny filesystem access by default. Linux Landlock ABI >= 3."""
    resource.setrlimit(resource.RLIMIT_CORE,(0,0))
    libc=ct.CDLL(None,use_errno=True)
    def checked(n):
        if n<0: raise OSError(ct.get_errno(),os.strerror(ct.get_errno()))
        return n
    version=checked(libc.syscall(444,0,0,1))
    if version<3: raise RuntimeError("Landlock ABI 3 required")
    access=ct.c_uint64((1<<15)-1)
    rules=checked(libc.syscall(444,ct.byref(access),8,0))
    class Beneath(ct.Structure):
        _pack_=1
        _fields_=[("rights",ct.c_uint64),("parent_fd",ct.c_int)]
    def allow(path,mask):
        if not os.path.exists(path): return
        fd=os.open(path,os.O_PATH|os.O_CLOEXEC)
        try:
            if not os.path.isdir(path): mask &= 7
            checked(libc.syscall(445,rules,1,ct.byref(Beneath(mask,fd)),0))
        finally: os.close(fd)
    for lib in ("/usr/lib","/usr/lib64",BIN): allow(lib,13)
    if adapter:
        allow(adapter,13)
        allow("/usr/bin/python3",5)
    for path in ("/etc/ld.so.cache","/etc/resolv.conf","/etc/nsswitch.conf","/etc/hosts",
                 "/etc/gai.conf","/etc/localtime","/etc/ssl/certs","/etc/fonts",
                 "/usr/share/fonts","/usr/share/zoneinfo","/dev/random","/dev/urandom"):
        allow(path,12)
    allow("/dev/null",6)
    allow(tmp,access.value & ~1)
    checked(libc.prctl(38,1,0,0,0))
    checked(libc.syscall(446,rules,0))
    os.close(rules)

def start(tmp, args, adapter=None):
    env=dict(HOME=tmp,TMPDIR=tmp,CODEX_HOME=tmp+"/empty",PATH=str(BIN),
             XDG_STATE_HOME=tmp+"/state",XDG_CONFIG_HOME=tmp+"/config",
             XDG_CACHE_HOME=tmp+"/cache",XDG_RUNTIME_DIR=tmp,LANG="C.UTF-8",
             RUST_BACKTRACE="0",TOKIO_WORKER_THREADS="2")
    return sp.Popen([str((adapter or BIN)/"freefall"),*args],cwd=tmp,env=env,preexec_fn=lambda:restrict(tmp, adapter),
                    stdout=sp.PIPE,stderr=sp.STDOUT,stdin=sp.DEVNULL,text=True,
                    errors="replace",start_new_session=True)

def check(tmp):
    def guard():
        restrict(tmp)
        for p in ("/etc/passwd",str(Path.home()),"/dev/shm"):
            try:
                fd=os.open(p,os.O_RDONLY)
            except PermissionError: continue
            os.close(fd)
            raise RuntimeError("unexpected read access")
    sp.run([str(BIN/"freefall"),"--help"],env={"HOME":tmp,"PATH":str(BIN)},
           cwd=tmp,preexec_fn=guard,timeout=8,stdout=sp.DEVNULL,check=True)
    print("FILESYSTEM_GUARD_OK",flush=True)

