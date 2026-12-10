"""The launch's warnings, errors and crashes in one file to share (battery_swap.launch.py writes it).

It reads every launched process's output, MoveIt and the camera included, whatever their log level on screen,
and keeps:
  - WARN / ERROR / FATAL log lines from any node
  - every line of the station and the TurtleBot nodes (battery_swap, amr_driver, virtual_battery): the swap's
    story (READY, SWAPPING, ...), so the errors have context
  - Python tracebacks and C++ crashes, and which process exited with which code
A line repeated by the same process is written once, with how many times it came.
"""
import re
import time
from pathlib import Path

LEVEL = re.compile(r'\[(WARN|WARNING|ERROR|FATAL)\]')
SWAP_NODES = re.compile(r'\[(battery_swap|amr_driver|virtual_battery)\]')
CRASH = re.compile(r'terminate called|Segmentation fault|core dumped|Aborted|Error:|Exception:')
ANSI = re.compile(r'\x1b\[[0-9;]*m')
STAMP = re.compile(r'\[\d+\.\d+\]')  # the ROS log's time stamp: left out when looking for repeats


def default_dir(launch_file):
    """debug_logs/ in the workspace the launch file was installed from (install/<pkg>/share/<pkg>/launch/)."""
    here = Path(launch_file).absolute()
    if len(here.parents) > 5 and here.parents[4].name == 'install':
        return here.parents[5] / 'debug_logs'
    return Path.home() / '.ros' / 'debug_logs'


class DebugLog:
    def __init__(self, folder, name, header):
        folder = Path(folder).expanduser()
        folder.mkdir(parents=True, exist_ok=True)
        self.path = folder / f'{time.strftime("%Y-%m-%d_%H-%M-%S")}_{name}.log'
        self.file = open(self.path, 'w', buffering=1)  # line-buffered: a crash still leaves what came before
        self.file.write(header.rstrip() + '\n\n')
        self.partial = {}  # pid -> the start of a line not finished yet
        self.traceback = set()  # pids in the middle of a Python traceback
        self.last = {}  # pid -> [line without its time stamp, times repeated since written]

    # ---- launch event handlers (OnProcessIO, OnProcessExit) ----
    def on_output(self, event):
        text = self.partial.pop(event.pid, '') + event.text.decode(errors='replace')
        lines = text.split('\n')
        self.partial[event.pid] = lines.pop()
        for line in lines:
            self._line(event.process_name, event.pid, ANSI.sub('', line).rstrip())

    def on_exit(self, event):
        rest = self.partial.pop(event.pid, '')
        if rest:
            self._line(event.process_name, event.pid, ANSI.sub('', rest).rstrip())
        self._flush_repeats(event.process_name, event.pid)
        code = event.returncode
        what = 'exited normally' if code == 0 else f'EXITED WITH CODE {code}'
        self._write(event.process_name, f'*** {what} (any process exiting shuts the launch down)')

    # ---- what to keep ----
    def _line(self, name, pid, line):
        if pid in self.traceback:
            self._write(name, line)
            # The traceback ends with the exception's own line: the first unindented one after the frames
            if line and not line.startswith((' ', '\t', 'Traceback')):
                self.traceback.discard(pid)
            return
        if 'Traceback (most recent call last)' in line:
            self._flush_repeats(name, pid)
            self.traceback.add(pid)
            self._write(name, line)
            return
        ros_line = line.startswith('[')
        if not (LEVEL.search(line) or SWAP_NODES.search(line) or (not ros_line and CRASH.search(line))):
            return
        key = STAMP.sub('', line)
        last = self.last.get(pid)
        if last and last[0] == key:
            last[1] += 1
            return
        self._flush_repeats(name, pid)
        self.last[pid] = [key, 0]
        self._write(name, line)

    def _flush_repeats(self, name, pid):
        last = self.last.pop(pid, None)
        if last and last[1]:
            self._write(name, f'    (the line above {last[1]} more times)')

    def _write(self, name, line):
        self.file.write(f'{time.strftime("%H:%M:%S")} [{name}] {line}\n')
