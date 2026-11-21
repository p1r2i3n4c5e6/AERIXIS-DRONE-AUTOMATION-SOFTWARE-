"""Authenticated request/reply over bounded radio fragments; no automatic command retries."""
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
    def __init__(self,send):
        self.send=send;self.lock=threading.RLock();self.bus=threading.Lock();self.pending={}
    def receive(self,system,frame):
        with self.lock:
            for key,item in list(self.pending.items()):
                if item['system']!=system:continue
                value=item['receiver'].accept(frame)
                if value and value.get('request_id')==key:
                    item['response']=value;item['event'].set()
    def request(self,profile,path,body=None,timeout=25):
        system=int(profile['system_id']);key=profile['token'].encode();identity=uuid.uuid4().hex
        item=dict(system=system,event=threading.Event(),receiver=Receiver(key,time.time),response=None)
        request=dict(request_id=identity,drone_id=profile['drone_id'],path=path,body=body)
        frames=encode(request,key,time.time(),ttl=60)
        if len(frames)>200:raise ValueError('XML/request too large for this radio profile; reduce mission size')
        # One in-flight transfer on a shared serial transport; polling cannot interleave uploads.
        with self.bus:
            with self.lock:self.pending[identity]=item
            try:
                for frame in frames:self.send(system,frame);time.sleep(.04)
                if not item['event'].wait(timeout):raise ValueError('Radio acknowledgement timed out; inspect onboard status before retrying')
                response=item['response']
                if response.get('drone_id')!=profile['drone_id']:raise ValueError('Radio drone identity mismatch')
                if 'error' in response:raise ValueError(response['error'])
                return response['result']
            finally:
                with self.lock:self.pending.pop(identity,None)

class RadioRelay:
    ALLOWED={'/api/status','/api/registry','/api/mission/stage','/api/mission/start','/api/mission/cancel','/api/mission/reconcile','/api/avoidance'}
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
