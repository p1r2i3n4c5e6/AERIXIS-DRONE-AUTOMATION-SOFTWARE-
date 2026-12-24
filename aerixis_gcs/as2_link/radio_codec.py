"""Bounded authenticated fragmentation for low-bandwidth radios.
Transport-neutral: a serial/LoRa modem or MAVLink extension carries each frame.
"""
import hashlib
import hmac
import json
import secrets
import struct
import zlib

HEADER=struct.Struct('<4sQHHIH')
CHUNK=180
MAX_PARTS=800

def encode(value,key,now,ttl=60):
    if len(key)<32:raise ValueError('Radio authentication key must contain at least 32 bytes')
    raw=json.dumps(value,allow_nan=False,separators=(',',':')).encode()
    if len(raw)>1_000_000:raise ValueError('Radio object too large')
    data=zlib.compress(raw);parts=[data[i:i+CHUNK] for i in range(0,len(data),CHUNK)]
    if len(parts)>MAX_PARTS or not 1<=ttl<=300:raise ValueError('Transfer exceeds radio bounds')
    transfer=secrets.randbits(64);frames=[]
    for index,part in enumerate(parts):
        frame=HEADER.pack(b'A2R1',transfer,index,len(parts),int(now+ttl),len(part))+part
        frames.append(frame+hmac.new(key,frame,hashlib.sha256).digest()[:16])
    return frames

class Receiver:
    def __init__(self,key,clock,behind=0):
        """behind: seconds the SENDER's clock may lag ours (0 = strict). 2026-12-10: the GCS reply receiver allows a
        drone clock that is behind (Pi without time source after a power cycle, 145 s behind: every reply looked
        expired and the GCS showed 'mission manager ERROR' with 100 % telemetry). Replies stay signed (HMAC) and
        are accepted only for the GCS's own fresh request id, so an old reply cannot be replayed."""
        if len(key)<32:raise ValueError('Radio authentication key too short')
        self.key=key;self.clock=clock;self.behind=max(0,int(behind));self.pending={};self.completed={}
    def accept(self,packet):
        now=self.clock();oldest=now-self.behind
        self.pending={k:v for k,v in self.pending.items() if v['expires']>=oldest};self.completed={k:v for k,v in self.completed.items() if v>=oldest}
        if len(packet)<HEADER.size+16:return None
        magic,identity,index,count,expires,length=HEADER.unpack(packet[:HEADER.size])
        if magic!=b'A2R1' or not 1<=count<=MAX_PARTS or index>=count or not 0<length<=CHUNK or not oldest<=expires<=now+301:return None
        size=HEADER.size+length
        if len(packet)<size+16 or not hmac.compare_digest(packet[size:size+16],hmac.new(self.key,packet[:size],hashlib.sha256).digest()[:16]):return None
        if identity in self.completed:return None
        if identity not in self.pending:
            if len(self.pending)>=4:return None
            self.pending[identity]=dict(count=count,expires=expires,parts={})
        transfer=self.pending[identity]
        if transfer['count']!=count or transfer['expires']!=expires:return None
        old=transfer['parts'].get(index)
        part=packet[HEADER.size:size]
        if old is not None and old!=part:self.pending.pop(identity,None);return None
        transfer['parts'][index]=part
        if len(transfer['parts'])!=count:return None
        self.pending.pop(identity)
        try:
            stream=zlib.decompressobj();raw=stream.decompress(b''.join(transfer['parts'][i] for i in range(count)),1_000_001)
            if len(raw)>1_000_000 or stream.unconsumed_tail or not stream.eof or stream.unused_data:return None
            value=json.loads(raw)
            if not isinstance(value,dict):return None
            self.completed[identity]=expires
            if len(self.completed)>2048:self.completed.pop(next(iter(self.completed)))
            return value
        except (ValueError,zlib.error):return None

def authentic_expiry(packet,key):
    """The expiry stamped in a frame whose signature is valid, whatever our clock says; else None.
    2026-11-19: lets a receiver with a wrong clock learn the sender's time (RadioRelay.follow_clock)."""
    if len(packet)<HEADER.size+16:return None
    magic,_,index,count,expires,length=HEADER.unpack(packet[:HEADER.size])
    if magic!=b'A2R1' or not 1<=count<=MAX_PARTS or index>=count or not 0<length<=CHUNK:return None
    size=HEADER.size+length
    if len(packet)<size+16 or not hmac.compare_digest(packet[size:size+16],hmac.new(key,packet[:size],hashlib.sha256).digest()[:16]):return None
    return expires
