"""Separate real-time budgets for first camera output and stable pictures."""
class CameraWarmupGate:
    def __init__(self,started,first_timeout_s=120.,stable_timeout_s=120.):
        self.started=started;self.first_ready=None;self.first_timeout_s=first_timeout_s;self.stable_timeout_s=stable_timeout_s;self.ready_frames=0;self.stable_frames=0
    def update(self,now,ready,difference):
        if self.first_ready is None:
            if now-self.started>self.first_timeout_s:raise TimeoutError('Camera first-output timeout: no complete RGB/depth set within '+str(self.first_timeout_s)+'s')
            if ready:self.first_ready=now
        if self.first_ready is not None and now-self.first_ready>self.stable_timeout_s:raise TimeoutError('Camera picture-stability timeout: stable_frames='+str(self.stable_frames)+', difference='+str(difference))
        if ready:
            self.ready_frames+=1;self.stable_frames=self.stable_frames+1 if difference<2. else 0
        else:self.ready_frames=0;self.stable_frames=0
        return ready and self.ready_frames>=32 and self.stable_frames>=5
