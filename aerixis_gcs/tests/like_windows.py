"""Runs a program of the ground station the way Windows would: without the modules, names and commands only Linux has.

    python3 like_windows.py <program.py> [its arguments]

Not a Windows, but it finds what made 1.4.5 deaf there: a name that does not exist on Windows (socket.MSG_DONTWAIT), whose
error was swallowed. GitHub also runs the real installer on a real Windows (tests/windows_check.py)."""
import importlib.abc
import os
import runpy
import select
import signal
import socket
import sys
import time
import types

# The library's own users of these names, loaded while they still exist.
import concurrent.futures, ctypes, ctypes.wintypes, http.server, platform, shutil, ssl, subprocess, tempfile, urllib.request, uuid, webbrowser  # noqa: E401,F401

MODULES = {'fcntl', 'termios', 'pty', 'tty', 'resource', 'pwd', 'grp', 'syslog', 'crypt', 'spwd', 'posix_ipc'}
NAMES = ((os, ('killpg', 'getpgid', 'getpgrp', 'setsid', 'setpgid', 'getuid', 'geteuid', 'getgid', 'getgroups', 'fork', 'forkpty', 'uname', 'getloadavg',
               'sched_getaffinity', 'sched_setaffinity', 'mkfifo', 'sysconf', 'nice', 'chown', 'lchown', 'openpty', 'O_NONBLOCK', 'O_NOCTTY')),
         (signal, ('SIGKILL', 'SIGHUP', 'SIGUSR1', 'SIGUSR2', 'SIGSTOP', 'SIGCONT', 'SIGALRM', 'SIGQUIT', 'pause', 'setitimer', 'pthread_kill')),
         (socket, ('MSG_DONTWAIT', 'SO_REUSEPORT', 'AF_UNIX', 'AF_PACKET', 'AF_NETLINK', 'SO_BINDTODEVICE')),
         (select, ('poll', 'epoll')), (time, ('clock_gettime', 'CLOCK_BOOTTIME', 'tzset')))


class NotOnWindows(importlib.abc.MetaPathFinder):
    def find_spec(self, name, path=None, target=None):
        if name.split('.')[0] in MODULES:
            raise ModuleNotFoundError(f'No module named {name!r} (Linux only)', name=name)


if __name__ == '__main__':
    for name in MODULES:
        sys.modules.pop(name, None)
    sys.meta_path.insert(0, NotOnWindows())
    for module, names in NAMES:
        for name in names:
            if hasattr(module, name):
                delattr(module, name)
    os.environ['PATH'] = os.environ.get('LIKE_WINDOWS_PATH', '/nonexistent')      # no ip, nmcli, bash, pgrep ...
    os.environ['SystemRoot'] = '/nonexistent'
    if getattr(shutil, '_winapi', 0) is None:            # Python 3.12 asks Windows whether to look in the current folder first
        shutil._winapi = types.SimpleNamespace(NeedCurrentDirectoryForExePath=lambda name: False)
    sys.platform = 'win32'
    sys.argv = sys.argv[1:]
    sys.path[0] = os.path.dirname(os.path.abspath(sys.argv[0]))
    runpy.run_path(sys.argv[0], run_name='__main__')
