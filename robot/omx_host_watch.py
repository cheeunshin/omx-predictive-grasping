"""Host heartbeat for the Docker robot process; no hardware access."""
import threading
import time

class HostWatch:
    def __init__(self,stream,timeout=1.5):
        self.last=time.monotonic();self.reason=None;self.timeout=timeout
        def consume():
            try:
                for line in stream:
                    text=line.strip()
                    if text=='PING':self.last=time.monotonic()
                    elif text=='STOP':
                        self.reason='host requested STOP';return
            finally:
                if self.reason is None:self.reason='host input closed/disconnected'
        threading.Thread(target=consume,daemon=True).start()

    def check(self):
        if self.reason:raise RuntimeError(self.reason)
        if time.monotonic()-self.last>self.timeout:
            raise RuntimeError('host heartbeat timeout')
