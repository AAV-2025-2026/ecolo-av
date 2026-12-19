"""
The numbers of `pixi run profile` (tools/profile_run.py), with no ROS and no processes.

A sample is a look at every program of this workspace: its name, the CPU seconds it has
used so far and its memory. Two samples in a row give each program's CPU % over that
second (100 % = one core whole). `Usage` adds the samples up; `table` writes them out, the
heaviest first.
"""

from dataclasses import dataclass, field
import os

# Programs that start other programs, not nodes: their name is the thing they run.
RUNNERS = ('python', 'python3', 'python3.12', 'pixi', 'bash', 'sh', 'zsh', 'env')
# A shell's `-c "<commands>"` is a wrapper (a terminal's pipeline, a launch file's
# shell=True): the program it starts is counted on its own.
SHELLS = ('bash', 'sh', 'zsh')
LAUNCH_FILES = ('.launch.py', '.launch.xml', '.launch.yaml', '.py', '.xml', '.yaml')


def program_name(cmdline):
    """
    Return a program's short name from its command line (a list), or None.

    A node's name is its executable's: `.../lib/aav_ego_rs/ego_node --ros-args ...` is
    `ego_node`, and `python3 .../lib/aav_hud/aav_web ...` is `aav_web`.
    `ros2 launch x y.launch.py a:=b` is `launch y.launch.py` (the file, not its last
    argument). A shell's `-c` is None: it only wraps what it starts.
    """
    words = list(cmdline)
    while words and os.path.basename(words[0]) in RUNNERS:
        if os.path.basename(words[0]) in SHELLS and '-c' in words[1:2]:
            return None
        words.pop(0)
        while words and words[0].startswith('-'):   # python3 -u, env -i
            words.pop(0)
    if not words:
        return None
    name = os.path.basename(words[0])
    if name == 'ros2' and len(words) > 2:
        if words[1] != 'launch':
            return f'ros2 {words[1]}'
        args = [word for word in words[2:] if ':=' not in word and not word.startswith('-')]
        files = [word for word in args if word.endswith(LAUNCH_FILES)]
        return f'launch {os.path.basename((files or args or words[2:])[-1])}'
    if name.endswith('.py'):
        name = name[:-3]
    return name or None


@dataclass
class Program:
    """One program's numbers over a run."""

    cpu: list = field(default_factory=list)   # % of a core, a sample each second
    peak_mb: float = 0.0

    @property
    def mean_cpu(self):
        return sum(self.cpu) / len(self.cpu) if self.cpu else 0.0

    @property
    def peak_cpu(self):
        return max(self.cpu, default=0.0)


class Usage:
    """Every program's CPU and memory, from samples one after another."""

    def __init__(self):
        self.programs = {}
        self.last = {}     # pid: (cpu seconds, time)
        self.samples = 0

    def add(self, now, seen):
        """
        Add one sample: `seen` is [(pid, name, cpu seconds so far, MB)].

        A program's CPU % is its CPU seconds since its last sample over the time between
        them, so a program's first sample gives only its memory. Programs of one name
        (two of a node) add up. Returns this sample's {name: (CPU % or None, MB)}.
        """
        cpu, mb, last = {}, {}, {}
        for pid, name, seconds, size in seen:
            last[pid] = (seconds, now)
            mb[name] = mb.get(name, 0.0) + size
            if pid in self.last:
                before, then = self.last[pid]
                if now > then:
                    share = max(0.0, seconds - before) / (now - then) * 100
                    cpu[name] = cpu.get(name, 0.0) + share
        self.last = last
        self.samples += 1
        for name, size in mb.items():
            program = self.programs.setdefault(name, Program())
            program.peak_mb = max(program.peak_mb, size)
            if name in cpu:
                program.cpu.append(cpu[name])
        return {name: (cpu.get(name), size) for name, size in mb.items()}

    def heaviest(self):
        """Return [(name, Program)], the most CPU first."""
        return sorted(self.programs.items(), key=lambda kv: (-kv[1].mean_cpu, kv[0]))

    def totals(self):
        """Return (mean CPU % of them all, peak MB of them all, as the peaks add up)."""
        return (sum(p.mean_cpu for p in self.programs.values()),
                sum(p.peak_mb for p in self.programs.values()))


def table(usage, top=None):
    """Return the Markdown table, the heaviest first (`top`: only so many)."""
    rows = usage.heaviest()[:top] if top else usage.heaviest()
    lines = ['| Program | CPU % (mean) | CPU % (peak) | Memory MB (peak) |',
             '|---|---:|---:|---:|']
    lines += [f'| {name} | {p.mean_cpu:.1f} | {p.peak_cpu:.1f} | {p.peak_mb:.0f} |'
              for name, p in rows]
    cpu, mb = usage.totals()
    lines.append(f'| **all {len(usage.programs)}** | **{cpu:.1f}** | | **{mb:.0f}** |')
    return '\n'.join(lines)
