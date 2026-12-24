"""Laptop-side fleet directory; requests execution on authenticated onboard endpoints."""
from concurrent.futures import ThreadPoolExecutor
import copy
import ipaddress
import json
import os
from pathlib import Path
import re
import ssl
import threading
import time
import urllib.error
import urllib.parse
import urllib.request


class NoRedirect(urllib.request.HTTPRedirectHandler):
    def redirect_request(self, *args, **kwargs):
        raise ValueError('Onboard redirects are not allowed')


BT_STATUS={'I':'IDLE','R':'RUNNING','S':'SUCCESS','F':'FAILURE','K':'SKIPPED'}
BT_DISPLAY={'p':'pending','r':'running','s':'success','f':'failed','k':'skipped','c':'cancelled','u':'unknown'}


def merge_status(previous,delta):
    """Rebuild the full status shape from an onboard lite delta and the last full view."""
    if not delta.get('lite'):return delta
    previous=previous or {}
    data=dict(delta)
    seen=set();logs=[]
    for entry in (previous.get('logs') or [])+delta.get('logs',[]):
        if entry.get('id') in seen:continue
        seen.add(entry.get('id'))
        # Onboard folds repeats into one line ("… (×N)") under a new id: replace, don't append.
        if entry.get('base') and logs and logs[-1].get('base',logs[-1].get('message'))==entry['base']:logs[-1]=entry
        else:logs.append(entry)
    data['logs']=logs[-200:]
    if 'bt_nodes' not in delta:
        nodes=copy.deepcopy(previous.get('bt_nodes') or [])
        codes=delta.get('bt_status','')
        for index,node in enumerate(sorted(nodes,key=lambda n:n['node_uid'])):
            if 2*index+1<len(codes):
                node['status']=BT_STATUS.get(codes[2*index],'IDLE');node['display_status']=BT_DISPLAY.get(codes[2*index+1],'pending')
        data['bt_nodes']=nodes
    for key in ('mission','execution','registry_hash','execution_location'):
        if key not in delta and key in previous:data[key]=previous[key]
    ros=dict(delta.get('ros') or {})
    if 'nodes' not in ros:ros['nodes']=(previous.get('ros') or {}).get('nodes')
    # Link health sent only when it changed (2026-11-18): rebuild from the last copy + the live values.
    live=ros.pop('links_live',None)
    if 'links' not in ros and isinstance((previous.get('ros') or {}).get('links'),dict):
        ros['links']=_overlay(copy.deepcopy(previous['ros']['links']),live or {})
        ros.setdefault('links_key',(previous.get('ros') or {}).get('links_key',''))
    data['ros']=ros
    return data


def _overlay(base,live):
    for k,v in live.items():
        if isinstance(v,dict) and isinstance(base.get(k),dict):_overlay(base[k],v)
        else:base[k]=v
    return base


def status_path(previous):
    """Ask only for what changed since the last merged view (cursors are opaque to the GCS)."""
    previous=previous or {}
    query={'lite':'1','log':previous.get('log_cursor',''),
           'bt':previous.get('bt_key','') if previous.get('bt_nodes') else '',
           'ros':(previous.get('ros') or {}).get('nodes_key','') if (previous.get('ros') or {}).get('nodes') is not None else '',
           'st':previous.get('static_key','') if 'execution' in previous else '',
           'lk':(previous.get('ros') or {}).get('links_key','') if isinstance((previous.get('ros') or {}).get('links'),dict) else ''}
    return '/api/status?'+urllib.parse.urlencode(query)


def read_list(path):
    """(aircraft, note). A damaged list, for example after a power cut while it was written, is put aside and what can be read of
    it is used: it kept the whole ground station from starting (2026-12-24)."""
    path=Path(path)
    if not path.exists():return {},''
    good={}
    try:
        data=json.loads(path.read_text())
        good={k:p for k,p in data.items() if isinstance(p,dict) and all(isinstance(p.get(w),str) for w in ('label','endpoint','token'))}
        if len(good)==len(data):return good,''
    except (ValueError,AttributeError):pass
    aside=path.with_name(f'{path.stem}_damaged_{int(time.time())}.json')
    os.replace(path,aside)
    return good,(f'The saved aircraft list was damaged: {len(good)} aircraft could be read. Add missing ones again on the Connect page. '
                 f'The damaged file was kept as {aside.name}.')


class Fleet:
    MISSES_BEFORE_ERROR=3   # status polls missed in a row before an aircraft shows ERROR (and is backed off)
    # A status younger than this counts as fresh. Was 6 s: on the radio one lost poll (2.5-9 s) already made it
    # STALE and every page showed the aircraft as 'not answering' (2026-11-19, 16 of 40 samples on the bench),
    # although the miss tolerance kept it CONNECTED. The age stays visible ('status 8.2 s old'); the aircraft
    # re-checks its own fresh ground state before any reconcile/start, so an older view cannot unlock it.
    FRESH_S=15
    def __init__(self, path, radio=None):
        self.radio=radio
        self.path=Path(path)
        self.lock=threading.RLock()
        self.profiles={}
        self.states={}
        self.stop=threading.Event()
        self.polling=set()   # aircraft with a status request under way
        self.profiles,self.note=read_list(self.path)
        if self.note:self._save()
        self.pool=ThreadPoolExecutor(max_workers=32)      # silent aircraft on links of their own must not use up all threads
        self.thread=threading.Thread(target=self._poll,daemon=True)
        self.thread.start()

    def _save(self):
        self.path.parent.mkdir(parents=True,exist_ok=True,mode=0o700)
        temp=self.path.with_suffix('.tmp')
        with open(temp,'w') as stream:
            os.chmod(temp,0o600);json.dump(self.profiles,stream);stream.flush();os.fsync(stream.fileno())
        os.replace(temp,self.path)

    def configure(self,data):
        drone_id=data.get('drone_id','')
        if not re.fullmatch(r'[A-Za-z_][A-Za-z0-9_]{0,63}',drone_id):raise ValueError('Use a ROS drone ID such as drone0')
        transport=data.get('transport','https')
        if transport not in ('https','mavlink'):raise ValueError('Unsupported mission transport')
        system_id=int(data.get('system_id') or 0)
        if transport=='mavlink':
            if self.radio is None or not 1<=system_id<=254:raise ValueError('MAVLink requires an available telemetry link and unique system ID 1–254')
            url=f'mavlink://{system_id}'
        else:
            url=data.get('endpoint','').rstrip('/')
        parsed=urllib.parse.urlparse(url)
        if transport!='mavlink' and (parsed.scheme not in ('http','https') or not parsed.hostname or parsed.username or
                parsed.password or parsed.path or parsed.query or parsed.fragment):
            raise ValueError('Use an onboard base URL with host and port only')
        if parsed.scheme == 'http' and parsed.hostname not in ('localhost','127.0.0.1','::1'):
            raise ValueError('Remote aircraft require HTTPS; HTTP is supported only for local bench tests')
        token=data.get('token','')
        if not isinstance(token,str) or len(token)<32:raise ValueError('Enter the onboard token (at least 32 characters)')
        label=str(data.get('label') or drone_id)[:60]
        with self.lock:
            if transport=='mavlink' and any(p.get('system_id')==system_id and p.get('transport')=='mavlink' and key!=drone_id for key,p in self.profiles.items()):
                raise ValueError('MAVLink system ID is already assigned to another aircraft')
            old=self.states.get(drone_id,{})
            if (old.get('data') or {}).get('active'):raise ValueError('Cannot change connection while that drone is executing')
            self.profiles[drone_id]=dict(drone_id=drone_id,label=label,endpoint=url,token=token,transport=transport,system_id=system_id)
            self.states[drone_id]={'connection':'CONNECTING','last_ok':None,'error':'','data':None}
            self._save()
        return {'ok':True}

    def _request(self,profile,path,body=None):
        if profile.get('transport')=='mavlink':
            # Status polls share one radio with every aircraft: an absent drone must not
            # hold the link for the full command timeout and freeze everyone else's status.
            return self.radio.request(profile,path,body,timeout=9 if path.startswith('/api/status') else 25)
        context=ssl.create_default_context()
        ca_file=os.environ.get('AS2_FLEET_CA_FILE')
        if ca_file:context.load_verify_locations(cafile=ca_file)
        opener=urllib.request.build_opener(NoRedirect(),urllib.request.HTTPSHandler(context=context))
        request=urllib.request.Request(profile['endpoint']+path,
            data=None if body is None else json.dumps(body).encode(),
            headers={'Authorization':'Bearer '+profile['token'],'Content-Type':'application/json'},
            method='GET' if body is None else 'POST')
        try:
            with opener.open(request,timeout=3) as response:
                raw=response.read(2_000_001)
                if len(raw)>2_000_000:raise ValueError('Onboard response exceeded size limit')
                return json.loads(raw)
        except urllib.error.HTTPError as exc:
            try:message=json.loads(exc.read(4096)).get('error',str(exc.code))
            except Exception:message=f'Onboard HTTP {exc.code}'
            raise ValueError(message) from None

    def kick(self):
        """Link back, or the operator pressed Open link (2026-11-19): ask every silent aircraft now instead of
        waiting out its 15 s back-off (after a cable/link drop the mission manager stayed 'error' for up to 15 s).
        Its misses are kept, so an aircraft that is still silent backs off again."""
        with self.lock:
            for state in self.states.values():
                if state.get('connection') in ('ERROR','DISCONNECTED'):state['attempt']=0.0

    def _one(self,profile):
        now=time.monotonic()
        with self.lock:
            state=self.states.get(profile['drone_id'],{})
            # Back off aircraft that are not answering; retry every 15 s. (Only after MISSES_BEFORE_ERROR
            # misses in a row: one lost radio frame used to show ERROR and stop polling for 15 s, 2026-11-18.)
            if state.get('connection') in ('ERROR','DISCONNECTED') and now-state.get('attempt',0)<15:return
            # The radio is shared: poll a flying aircraft every second, an idle one every 2.5 s.
            active=(state.get('data') or {}).get('active')
            if state.get('connection')=='CONNECTED' and now-state.get('attempt',0)<(0.9 if active else 2.4):return
            self.states.setdefault(profile['drone_id'],{'connection':'CONNECTING','last_ok':None,'error':'','data':None})['attempt']=now
            previous=state.get('data')
        try:
            data=merge_status(previous,self._request(profile,status_path(previous)))
            if data.get('drone_id')!=profile['drone_id']:raise ValueError('Connected endpoint reports a different drone ID')
            update={'connection':'CONNECTED','last_ok':time.monotonic(),'error':'','data':data,'misses':0}
        except Exception as exc:
            misses=state.get('misses',0)+1
            last_ok=state.get('last_ok')
            if (state.get('connection') in ('CONNECTED','STALE') and misses<self.MISSES_BEFORE_ERROR and
                    last_ok is not None and time.monotonic()-last_ok<self.FRESH_S):
                # A lossy radio drops a poll now and then: keep the aircraft and its last status, ask again
                # at the normal rate. The snapshot still shows STALE when the status gets old (> 6 s).
                update={'misses':misses}
            else:
                update={'connection':'ERROR' if isinstance(exc,ValueError) else 'DISCONNECTED','error':str(exc)[:240],
                        'misses':misses}
        with self.lock:
            if self.profiles.get(profile['drone_id'])==profile:
                previous=self.states.get(profile['drone_id'],{'last_ok':None,'data':None})
                self.states[profile['drone_id']]={**previous,**update}

    def _poll(self):
        while not self.stop.is_set():
            with self.lock:profiles=copy.deepcopy(list(self.profiles.values()))
            # Each aircraft on its own (2026-12-23): waiting for all of them let one silent drone hold up the
            # status of the others for ~5 s. On one shared radio the link's own queue still takes turns.
            for profile in profiles:
                key=profile['drone_id']
                if key in self.polling:continue
                self.polling.add(key);self.pool.submit(self._poll_one,profile)
            self.stop.wait(0.3)

    def _poll_one(self,profile):
        try:self._one(profile)
        finally:self.polling.discard(profile['drone_id'])

    def snapshot(self):
        with self.lock:
            rows=[]
            for key,p in self.profiles.items():
                state=copy.deepcopy(self.states.get(key,{'connection':'CONNECTING','last_ok':None,'error':'','data':None}))
                last=state.pop('last_ok',None)
                age=None if last is None else time.monotonic()-last
                state['age_s']=age
                state.setdefault('connection','CONNECTING');state.pop('attempt',None);state.pop('misses',None)
                state['fresh']=age is not None and age<self.FRESH_S and state['connection']=='CONNECTED'
                if not state['fresh'] and state['connection']=='CONNECTED':state['connection']='STALE'
                rows.append(dict(drone_id=key,label=p['label'],endpoint=p['endpoint'],system_id=p.get('system_id'),**state))
            return {'drones':rows,'server_time':time.time()}

    def command(self,data):
        key=data.get('drone_id')
        with self.lock:
            if key not in self.profiles:raise ValueError('Add and connect this aircraft first')
            profile=copy.deepcopy(self.profiles[key])
        action=data.get('action')
        paths={'stage':'/api/mission/stage','start':'/api/mission/start',
               'cancel':'/api/mission/cancel','reconcile':'/api/mission/reconcile',
               'avoidance':'/api/avoidance','tuning':'/api/tuning'}
        if action not in paths:raise ValueError('Unsupported fleet operation')
        body={k:v for k,v in data.items() if k not in ('action',)}
        # Identity check before a command. On the radio it is built in (each request is signed with that drone's
        # key and the relay drops another drone_id); the FULL status it fetched was ~11 radio chunks and often
        # failed on a weak link, so the command was never sent (2026-11-19). HTTP links still check.
        if profile.get('transport')!='mavlink':
            identity=self._request(profile,'/api/status?lite=1&log=&bt=&ros=')
            if identity.get('drone_id') != key:
                raise ValueError('Connected endpoint reports a different drone ID; command rejected')
        result=self._request(profile,paths[action],body)
        if action=='stage':
            with self.lock:
                state=self.states.setdefault(key,{'connection':'CONNECTING','last_ok':None,'error':'','data':None})
                state['xml_bytes']=len(body.get('xml') or '');state['bundle_bytes']=len(json.dumps(body.get('route_bundle') or {}))
        self._one(profile)
        return result

    def use(self,path):
        """Switch to another aircraft list (Simulation and Field keep separate lists, 2026-10-31:
        both use drone0, and the simulated drone's token must not replace the real one)."""
        path=Path(path)
        with self.lock:
            if path==self.path:return {'ok':True,'changed':False,'list':path.name}
            if any((s.get('data') or {}).get('active') for s in self.states.values()):
                raise ValueError('An aircraft is executing a mission: switch after it has finished')
            # Read first: a damaged list left the old aircraft in memory with the new file's name, and the next change wrote the
            # real drones into the simulation list (2026-12-24).
            profiles,self.note=read_list(path)
            self.path,self.profiles,self.states=path,profiles,{}
            if self.note:self._save()
        return {'ok':True,'changed':True,'list':path.name,**({'note':self.note} if self.note else {})}

    def remove(self,drone_id):
        with self.lock:
            if drone_id not in self.profiles:raise ValueError('Unknown aircraft')
            if (self.states.get(drone_id,{}).get('data') or {}).get('active'):raise ValueError('Cannot remove an aircraft while it is executing')
            self.profiles.pop(drone_id);self.states.pop(drone_id,None);self._save()
        return {'ok':True}

    def close(self):
        self.stop.set();self.thread.join(timeout=5);self.pool.shutdown(wait=False,cancel_futures=True)
