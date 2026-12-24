"""Authenticated request/reply over bounded radio fragments.

2026-11-18: the client resends a request that got no reply (lost chunk at range) until its deadline.
Safe for commands too: a resend carries the SAME request_id and body, and RadioRelay answers a repeat
from its reply cache (or ignores it while the first is still running) - the mission manager runs each
request at most once."""
from concurrent.futures import ThreadPoolExecutor
import json
import os
import threading
import time
import uuid
import urllib.parse
import urllib.request
import urllib.error
try:
    from .radio import encode,Receiver,authentic_expiry,HEADER
except ImportError:
    from radio_codec import encode,Receiver,authentic_expiry,HEADER
MESSAGE_TYPE=42001

class RadioClient:
    STALL_S=1.5   # no new chunk for this long while a reply is incomplete: ask again
    DRONE_CLOCK_BEHIND_S=600   # a drone clock up to 10 min behind still answers (see radio_codec.Receiver)
    frame_gap=.04 # between request frames; the bridge sets 0.1 on a telemetry radio (its buffer overflows)
    def __init__(self,send):
        self.send=send;self.lock=threading.RLock();self.bus=threading.Lock();self.pending={};self.outcomes=[]
        self.buses={};self.bus_key=None   # 2026-12-23: one queue per link (bus_key(system)); None = one shared radio
        self.gap_for=None;self.reply_ms={}   # pause between frames per link; first-reply time per system
        self.current=None   # the last command/upload over the link, for the GCS progress bar (2026-11-19)
    def receive(self,system,frame):
        with self.lock:
            for key,item in list(self.pending.items()):
                if item['system']!=system:continue
                item['last_rx']=time.monotonic()      # chunks are arriving (stall detection in request)
                item.setdefault('first_rx',item['last_rx'])
                value=item['receiver'].accept(frame)
                if value and value.get('request_id')==key:
                    item['response']=value;item['event'].set()
    def transfer_stats(self):
        """Chunks received so far of each reply still being assembled (2026-11-18 diagnostics)."""
        with self.lock:
            out=[]
            for item in self.pending.values():
                for transfer in item['receiver'].pending.values():out.append([len(transfer['parts']),transfer['count']])
            return out
    def _bus(self,system):
        key=self.bus_key(system) if self.bus_key else None
        if key is None:return self.bus
        with self.lock:return self.buses.setdefault(key,threading.Lock())
    def _note(self,record,**values):
        with self.lock:record.update(values)
    def progress(self):
        """The last command or upload sent over the link (2026-11-19): chunks and bytes sent of the total,
        send speed, try number, phase (queued/sending/waiting/done/failed) and reply chunks so far."""
        with self.lock:
            p=self.current
            if not p:return None
            out={k:v for k,v in p.items() if k!='item'}
            parts=[(len(t['parts']),t['count']) for t in p['item']['receiver'].pending.values()]
            out['reply']=list(max(parts,default=(0,0)))
            out['kbps']=round(out['sent_bytes']/1024/out['send_s'],2) if out['send_s']>0 else None
            out['age_s']=round(time.time()-out['finished'],1) if out.get('finished') else None
            return out
    def request(self,profile,path,body=None,timeout=25):
        system=int(profile['system_id']);key=profile['token'].encode();identity=uuid.uuid4().hex
        item=dict(system=system,event=threading.Event(),receiver=Receiver(key,time.time,behind=self.DRONE_CLOCK_BEHIND_S),response=None)
        request=dict(request_id=identity,drone_id=profile['drone_id'],path=path,body=body)
        frames=encode(request,key,time.time(),ttl=60);encoded=time.monotonic()
        if len(frames)>200:raise ValueError('XML/request too large for this radio profile; reduce mission size')
        gap=(self.gap_for(system) if self.gap_for else None) or self.frame_gap;record=None
        track=not path.startswith('/api/status')   # uploads and commands show progress; status polls do not
        if track:
            with self.lock:record=self.current=dict(path=path.split('?')[0],drone_id=profile['drone_id'],item=item,
                raw_bytes=len(json.dumps(body or {})),bytes=sum(len(f) for f in frames),frames=len(frames),
                sent=0,sent_bytes=0,attempt=0,phase='queued',started=time.time(),send_s=0.0,finished=None,ok=None)
        # One in-flight transfer per link; polling cannot interleave uploads. Drones on their own links never wait
        # for each other (2026-12-23).
        with self._bus(system):
            with self.lock:self.pending[identity]=item
            try:
                # The time limit counts from the end of sending: a paced 200-frame upload takes ~20 s on a radio.
                deadline=time.monotonic()+timeout+len(frames)*gap;attempts=0
                status=path.startswith('/api/status')
                while True:
                    # Resend the SAME frames (2026-11-19): the relay merges the parts it missed and answers a completed
                    # transfer from its reply cache. A new transfer id made a big upload start from zero on every try:
                    # one lost chunk per try and it never completed. New frames only when these would expire (TTL 60 s).
                    if attempts and time.monotonic()-encoded+len(frames)*gap+5>=60:
                        frames=encode(request,key,time.time(),ttl=60);encoded=time.monotonic()   # same request_id
                    sent=time.monotonic();sent_bytes=0
                    for n,frame in enumerate(frames,1):
                        self.send(system,frame);time.sleep(gap);sent_bytes+=len(frame)
                        if track:self._note(record,sent=n,sent_bytes=sent_bytes,attempt=attempts+1,phase='sending',send_s=time.monotonic()-sent)
                    if track:self._note(record,phase='waiting')   # sent: the drone works on it (an upload is validated)
                    attempts+=1
                    # Wait for the reply. Before its first chunk: 6 s plus twice the send time (the onboard
                    # manager may be working). Once chunks flow: resend when they stop for STALL_S with the
                    # reply still incomplete - the relay repeats the SAME frames, the gaps fill (2026-11-18).
                    # Status: first chunk normally within ~0.5 s, so a lost request is resent after 2.5 s.
                    sent_end=time.monotonic();first_wait=(2.5 if status else 6.0)+2*(sent_end-sent)
                    while not item['event'].is_set():
                        now=time.monotonic()
                        if now>=deadline:break
                        last=item.get('last_rx',0.0)
                        if last>sent_end:
                            if now-last>self.STALL_S:break
                        elif now-sent_end>first_wait:break
                        item['event'].wait(min(0.1,deadline-now))
                    if item['event'].is_set() or deadline-time.monotonic()<1.0:break
                    # A status poll to a silent aircraft (switched off, out of range) gives up after the first
                    # wait as before: on a shared radio it must not hold the link for the others.
                    # (one resend of a lost status request; a silent aircraft frees the radio after ~5.5 s)
                    if status and not item.get('last_rx') and attempts>=2:break
                with self.lock:self.attempts_total=getattr(self,'attempts_total',0)+attempts
                if not item['event'].is_set():
                    with self.lock:
                        got=[[len(t['parts']),t['count'],sorted(set(range(t['count']))-set(t['parts']))] for t in item['receiver'].pending.values()]
                        self.outcomes=(self.outcomes+[dict(path=path.split('?')[0],ok=False,chunks=got,t=round(time.time()))])[-20:]
                    if track:self._note(record,phase='failed',finished=time.time(),ok=False)
                    raise ValueError('Radio acknowledgement timed out; inspect onboard status before retrying')
                with self.lock:self.outcomes=(self.outcomes+[dict(path=path.split('?')[0],ok=True,t=round(time.time()))])[-20:]
                response=item['response']
                if track:self._note(record,phase='done',finished=time.time(),ok='error' not in response,error=str(response.get('error',''))[:200])
                if attempts==1:self.reply_ms[system]=max(0,round(1000*(item['first_rx']-(sent_end-gap))))   # request sent -> first answer
                if response.get('drone_id')!=profile['drone_id']:raise ValueError('Radio drone identity mismatch')
                if 'error' in response:raise ValueError(response['error'])
                return response['result']
            finally:
                with self.lock:self.pending.pop(identity,None)

class RadioRelay:
    ALLOWED={'/api/status','/api/registry','/api/mission/stage','/api/mission/start','/api/mission/cancel','/api/mission/reconcile','/api/avoidance','/api/tuning'}
    TTL=60   # every sender stamps expires = its clock + 60 s (encode(..., ttl=60))
    def __init__(self,drone_id,key,send,endpoint='http://127.0.0.1:8790',clock_file=None,clock=time.time,log=None):
        parsed=urllib.parse.urlparse(endpoint)
        if parsed.scheme!='http' or parsed.hostname not in ('127.0.0.1','localhost') or parsed.path or parsed.username or parsed.password or parsed.query or parsed.fragment:
            raise ValueError('Radio relay only forwards to a loopback mission manager')
        self.drone_id=drone_id;self.key=key;self.send=send;self.endpoint=endpoint
        self.base_clock=clock;self.offset=0.0;self.clock_file=clock_file;self.log=log or (lambda text:None)
        self.newest_gcs=self.saved_gcs=self._load_newest()
        self.receiver=Receiver(key,self.now);self.executor=ThreadPoolExecutor(max_workers=1);self.lock=threading.Lock();self.pending=set();self.cache={}
        self.transfers={};self.resent_at={}   # completed transfer id -> request_id; last cached-reply resend
    def now(self):return self.base_clock()+self.offset
    def follow_clock(self,frame):
        """2026-11-19: in the field the Pi has no time source (no RTC battery, no internet): it boots at its last
        saved time, days behind, and Receiver silently dropped every GCS request ('expires' outside our window)
        while MAVLink telemetry kept working - mission manager ERROR away from Wi-Fi. An AUTHENTIC frame (HMAC)
        outside our window now sets this relay's clock to the GCS's. Replay guard: never to a GCS time at or
        before the newest one already seen (kept in clock_file across reboots), so recorded frames cannot
        wind it back."""
        expires=authentic_expiry(frame,self.key)
        if expires is None:return
        gcs=expires-self.TTL;now=self.now()
        if not now<=expires<=now+301:
            if gcs<=self.newest_gcs:return
            self.offset=gcs-self.base_clock()
            self.log('Radio clock now follows the GCS: moved %+.0f s (no time source on this computer)'%(gcs-now))
        if gcs>self.newest_gcs:
            self.newest_gcs=gcs
            if self.clock_file and gcs-self.saved_gcs>=30:self._save_newest()
    def _load_newest(self):
        try:
            with open(self.clock_file) as stream:return float(json.load(stream)['newest_gcs_time'])
        except (OSError,TypeError,ValueError,KeyError):return 0.0
    def _save_newest(self):
        try:
            temp=str(self.clock_file)+'.tmp'
            with open(temp,'w') as stream:json.dump(dict(newest_gcs_time=self.newest_gcs),stream)
            os.replace(temp,self.clock_file);self.saved_gcs=self.newest_gcs
        except OSError:pass
    def receive(self,frame):
        with self.lock:
            self.follow_clock(frame)
            transfer=HEADER.unpack(frame[:HEADER.size])[1] if len(frame)>=HEADER.size else None
            done=self.transfers.get(transfer)
            if done is not None:
                # 2026-11-19: the GCS resends the SAME frames when our reply was lost (a big upload is not
                # re-encoded any more). Receiver ignores a completed transfer, so answer it here from the reply
                # cache - at most every 2 s, not once per resent frame. Still running: the reply comes when done.
                cached=self.cache.get(done);now=time.monotonic()
                if cached and now-self.resent_at.get(done,0.0)>=2.0 and authentic_expiry(frame,self.key) is not None:
                    self.resent_at[done]=now;self.executor.submit(self.send_frames,cached[1])
                return
            value=self.receiver.accept(frame)
            if not value:return
            identity=value.get('request_id')
            if not isinstance(identity,str) or len(identity)!=32 or value.get('drone_id')!=self.drone_id:return
            self.transfers[transfer]=identity
            if len(self.transfers)>256:self.resent_at.pop(self.transfers.pop(next(iter(self.transfers))),None)
            fingerprint=json.dumps(value,sort_keys=True)
            if identity in self.cache:
                # 2026-11-18: a repeat gets the SAME frames again (same transfer id), so the GCS merges
                # them with the chunks it already has; a fresh encoding could never fill the gaps.
                old,frames=self.cache[identity]
                if old==fingerprint:self.executor.submit(self.send_frames,frames)
                return
            if identity in self.pending or len(self.pending)>=4:return
            self.pending.add(identity);self.executor.submit(self.forward,value,fingerprint)
    def encode_reply(self,value):
        frames=encode(value,self.key,self.now(),ttl=self.TTL)
        if len(frames)>200:frames=encode(dict(request_id=value['request_id'],drone_id=self.drone_id,error='Response exceeds radio profile limit'),self.key,self.now())
        return frames
    def send_frames(self,frames):
        for frame in frames:self.send(frame);time.sleep(.04)
    def reply(self,value):
        self.send_frames(self.encode_reply(value))
    def forward(self,value,fingerprint):
        response=dict(request_id=value['request_id'],drone_id=self.drone_id)
        try:
            path=value['path'];body=value.get('body');base,_,query=path.partition('?')
            # Only the status poll takes a query (its delta cursors); nothing else may.
            if base not in self.ALLOWED or (query and base!='/api/status') or (base in ('/api/status','/api/registry'))!=(body is None):raise ValueError('Unsupported radio API request')
            req=urllib.request.Request(self.endpoint+path,data=None if body is None else json.dumps(body).encode(),headers={'Authorization':'Bearer '+self.key.decode(),'Content-Type':'application/json'})
            try:
                with urllib.request.urlopen(req,timeout=10) as stream:result=json.load(stream)
            except urllib.error.HTTPError as exc:
                result=json.loads(exc.read(4096));raise ValueError(result.get('error','Onboard HTTP failure')) from None
            response['result']=result
        except Exception as exc:response['error']=str(exc)[:300]
        frames=self.encode_reply(response)
        with self.lock:
            self.pending.discard(value['request_id']);self.cache[value['request_id']]=(fingerprint,frames)
            if len(self.cache)>256:self.cache.pop(next(iter(self.cache)))
        self.send_frames(frames)
    def close(self):self.executor.shutdown(wait=False,cancel_futures=True)
