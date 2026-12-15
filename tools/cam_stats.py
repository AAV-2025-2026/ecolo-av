"""
The numbers behind pixi run cam-check: pictures a second, ms from picture to boxes, what was seen.

No ROS, no OpenCV: the node hands in each detection message's times and labels.

    stats = CamStats()
    stats.add(now=10.0, stamp=9.95, labels=['person', 'cup'])
    stats.line()      # '1 pictures, 1.0 /s, 50 ms (95 %: 50 ms); now: 1 cup, 1 person; ...'
"""

from collections import Counter, deque
from dataclasses import dataclass, field
import math

# The rate is over the last this many seconds.
WINDOW = 5.0
# A box counts once it is in this many pictures in a row: one picture's stray box (a
# coat on a chair taken for a person) is not a person (Ben's run, 15 Dec: 3 people
# counted, he was alone).
STEADY = 3


def percentile(values, share):
    """Return the value under which `share` (0-1) of the values lie (nearest rank)."""
    if not values:
        return 0.0
    ordered = sorted(values)
    rank = max(0, min(len(ordered) - 1, math.ceil(share * len(ordered)) - 1))
    return ordered[rank]


def steady(recent):
    """Return the labels in every one of the recent pictures, each as often as the fewest."""
    if not recent:
        return []
    common = Counter(recent[0])
    for labels in recent[1:]:
        common &= Counter(labels)
    return sorted(common.elements())


def seen_words(labels):
    """Return '2 person, 1 cup' for a picture's labels (most first), or 'nothing'."""
    counts = Counter(labels)
    if not counts:
        return 'nothing'
    return ', '.join(f'{n} {name}' for name, n in
                     sorted(counts.items(), key=lambda kv: (-kv[1], kv[0])))


@dataclass
class CamStats:
    """Every detection message's times and labels, summed up."""

    frames: int = 0
    latencies: list = field(default_factory=list)     # s, picture's stamp to arrival
    times: deque = field(default_factory=deque)       # arrivals within WINDOW
    pictures_with: Counter = field(default_factory=Counter)   # label: pictures it was in
    boxes: Counter = field(default_factory=Counter)           # label: boxes in all
    most_people: int = 0
    now_labels: list = field(default_factory=list)       # steady: in STEADY pictures
    recent: deque = field(default_factory=lambda: deque(maxlen=STEADY))
    first: float = 0.0
    last: float = 0.0

    def add(self, now, stamp, labels):
        """Take one detection message: when it came, its picture's stamp, its labels."""
        if not self.frames:
            self.first = now
        self.frames += 1
        self.last = now
        self.latencies.append(max(0.0, now - stamp))
        self.times.append(now)
        while self.times and self.times[0] < now - WINDOW:
            self.times.popleft()
        self.recent.append(list(labels))
        self.now_labels = steady(list(self.recent)) if len(self.recent) == STEADY else []
        self.boxes.update(labels)
        self.pictures_with.update(set(labels))
        self.most_people = max(self.most_people, self.now_labels.count('person'))

    def rate(self):
        """Return pictures a second, over the last WINDOW s."""
        if len(self.times) < 2:
            return 0.0
        span = self.times[-1] - self.times[0]
        return (len(self.times) - 1) / span if span > 0 else 0.0

    def ms(self, share=0.5):
        return 1000.0 * percentile(self.latencies[-200:], share)

    def people_now(self):
        return self.now_labels.count('person')

    def line(self):
        """Return one line for the terminal and the page."""
        return (f'{self.frames} pictures, {self.rate():.1f} /s, {self.ms():.0f} ms '
                f'(95 %: {self.ms(0.95):.0f} ms); now: {seen_words(self.now_labels)}; '
                f'people now {self.people_now()}, most at once {self.most_people}')

    def summary(self):
        """Return the whole run, as a dict (for the end of the run and the tests)."""
        seconds = self.last - self.first
        return {
            'pictures': self.frames,
            'seconds': round(seconds, 1),
            'per_second': round((self.frames - 1) / seconds, 1) if seconds > 0 else 0.0,
            'ms_median': round(1000.0 * percentile(self.latencies, 0.5), 1),
            'ms_95': round(1000.0 * percentile(self.latencies, 0.95), 1),
            'pictures_with': dict(self.pictures_with.most_common()),
            'boxes': dict(self.boxes.most_common()),
            'most_people': self.most_people,
        }
