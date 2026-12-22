"""Local Node bridge shared by CyberRT and nuPlan. No network access."""
import subprocess,os,json,math,threading,select
from pathlib import Path
class Engine:
    def __init__(self,mode='adaptive',delay=0):
        if not isinstance(delay,int) or not 0<=delay<=18:raise ValueError('delay')
        self.mode,self.delay,self.gear=mode,delay,None
        self.lock=threading.Lock()
        self.proc=subprocess.Popen([os.environ.get('NODE','node'),str(Path(__file__).with_name('worker.js'))],
                                   text=True,stdin=subprocess.PIPE,stdout=subprocess.PIPE,bufsize=1)
    def plan(self,ref,state,gear):
        if len(ref)!=27 or gear not in (1,-1):raise ValueError('single gear, 27 samples required')
        if not all(math.isfinite(state[k]) for k in ('x','y','h','v','u')):raise ValueError('bad state')
        if abs(state['u'])>math.radians(35.01) or not -.03<=state['v']*gear<=(.61 if gear==-1 else 1.51):
            raise ValueError('vehicle outside low-speed envelope')
        for p in ref:
            if not all(math.isfinite(p[k]) for k in ('x','y','h','v','k')) or not -1e-6<=p['v']*gear<=(.601 if gear==-1 else 1.501):
                raise ValueError('invalid reference velocity/pose')
        if math.hypot(ref[0]['x']-state['x'],ref[0]['y']-state['y'])>1 or math.cos(ref[0]['h']-state['h'])<.7:
            raise ValueError('frame mismatch')
        with self.lock:
            req=dict(mode=self.mode,delay=self.delay,ref=ref,state=state,gear=gear,reset=self.gear!=gear)
            self.proc.stdin.write(json.dumps(req,allow_nan=False)+'\n')
            if not select.select([self.proc.stdout],[],[],2.)[0]:
                self.close()
                raise TimeoutError('worker timed out')
            a=json.loads(self.proc.stdout.readline())
            if 'error' in a:raise ValueError(a['error'])
            self.gear=gear
            return a['points']
    def close(self):
        if self.proc.poll() is None:
            self.proc.stdin.close()
            try:self.proc.wait(timeout=2)
            except subprocess.TimeoutExpired:self.proc.kill();self.proc.wait()
        self.proc.stdout.close()
    def __enter__(self):return self
    def __exit__(self,*args):self.close()
