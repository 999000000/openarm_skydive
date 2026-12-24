"""基于单调时钟和累计计数的滑动窗口频率；不把循环耗时倒数当作帧率。"""

from collections import deque
import time


class CounterRate:
    def __init__(self, window=1.0):
        self.window = window
        self.samples = deque(maxlen=1000)
        self.count = 0

    def update(self, count=None, now=None):
        now = time.monotonic() if now is None else now
        count = self.count + 1 if count is None else count
        if self.samples and (count < self.count or now < self.samples[-1][0]):
            self.samples.clear()
        self.count = count
        self.samples.append((now, count))
        while len(self.samples) > 2 and self.samples[1][0] < now - self.window:
            self.samples.popleft()
        return self.value(now)

    def value(self, now=None):
        now = time.monotonic() if now is None else now
        if len(self.samples) < 2 or now - self.samples[-1][0] > 0.2:
            return 0.0
        first, last = self.samples[0], self.samples[-1]
        return (
            max(0.0, (last[1] - first[1]) / (last[0] - first[0]))
            if last[0] > first[0]
            else 0.0
        )
