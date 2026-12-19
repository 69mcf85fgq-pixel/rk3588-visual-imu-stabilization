"""Suppress accelerometer vibration only while estimating gyro bias."""
from collections import deque

class RestInput:
    def __init__(self):
        self.window=deque(maxlen=5)

    def feed(self,s):
        if self.window and not 0 < (s[1]-self.window[-1][1]) % 2**32 <=120:
            self.window.clear()
        self.window.append(s)
        if len(self.window)<5:
            return s
        axes=list(zip(*(r[2:5] for r in self.window)))
        # Preserve raw excursions, all gyro readings, original ticks and ranges.
        if any(max(col)-min(col)>.12*16384 or min(col)<=-32768 or max(col)>=32767 for col in axes):
            return s
        return s[:2]+tuple(round(sum(col)/5) for col in axes)+s[5:]
