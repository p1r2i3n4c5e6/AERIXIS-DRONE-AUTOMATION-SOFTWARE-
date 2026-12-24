"""Shared KML -> reviewable per-aircraft XML and immutable route bundles."""
import hashlib
import json
import math
from . import bundle, coverage, kml, watch

MODES={'survey':'surveillance','waypoints':'waypoints','search_geotag':'search_geotag',
       'rescue_delivery':'rescue_delivery','waypoint_delivery':'waypoint_delivery',
       'swarm_search':'swarm_search','swarm_delivery':'swarm_delivery',
       'human_track_rtl':'human_track_rtl','human_orbit':'human_orbit','human_geotag_resume':'human_geotag_resume',
       'human_geotag_drop_resume':'human_geotag_drop_resume','swarm_coverage':'swarm_coverage',
       'custom':'custom'}
DEFAULT_TEMPLATE='human_geotag_resume'
VISION_OPTIONS=('search_pitch_deg','lost_timeout_s','track_duration_s','track_distance_m','track_record','orbit_radius_m','orbit_laps',
                'orbit_speed','approach_speed','rtl_speed','suppress_s','mesh_wait_s','search_time_s','scan_rate_dps',
                'delivery_wait_s','delivery_speed','airborne_wait_s')
MAX_AREA_VERTICES=40


def search_area(shell):
    """KML shell for the onboard detection filter, thinned to a radio-friendly vertex count."""
    ring=[list(p[:2]) for p in shell]
    if len(ring)>1 and ring[0]==ring[-1]:ring=ring[:-1]
    if len(ring)>MAX_AREA_VERTICES:
        step=len(ring)/MAX_AREA_VERTICES;ring=[ring[int(i*step)] for i in range(MAX_AREA_VERTICES)]
    return ring


def station_for(region,waypoints):
    """Watch point for one aircraft: the middle of its own share of the area, kept inside."""
    xs=[w['pose'][0] for w in waypoints];ys=[w['pose'][1] for w in waypoints]
    centre=[sum(xs)/len(xs),sum(ys)/len(ys)]
    if region.contains(centre):return centre
    return min((w['pose'][:2] for w in waypoints),key=lambda p:math.hypot(p[0]-centre[0],p[1]-centre[1]))

LOCAL_RADIUS_M=(20.0,500.0)
LOCAL_DEFAULT_RADIUS_M=150.0


def local_area_kml(latitude,longitude,radius_m=LOCAL_DEFAULT_RADIUS_M):
    """Missions without a KML (2026-11-12): a square area centred on the drones' position.

    Watch/orbit and track missions only need a place to stand and an area in which a person
    counts; the GCS sends where the drones are (``local_area``) and this square becomes the
    planning area, the onboard detection filter and the geofence."""
    lat,lon,r=float(latitude),float(longitude),float(radius_m)
    if not all(map(math.isfinite,(lat,lon,r))) or not -85<=lat<=85 or not -180<=lon<=180:
        raise ValueError('The local area needs the drones\' latitude and longitude')
    if not LOCAL_RADIUS_M[0]<=r<=LOCAL_RADIUS_M[1]:
        raise ValueError('Local area size must be %d..%d m around the drones'%LOCAL_RADIUS_M)
    dlat=r/110540.0;dlon=r/(111320.0*math.cos(math.radians(lat)))
    ring=[(lon-dlon,lat-dlat),(lon+dlon,lat-dlat),(lon+dlon,lat+dlat),(lon-dlon,lat+dlat),(lon-dlon,lat-dlat)]
    coords=' '.join('%.7f,%.7f,0'%p for p in ring)
    return ('<?xml version="1.0" encoding="UTF-8"?><kml xmlns="http://www.opengis.net/kml/2.2"><Document>'
            '<Placemark><name>local area %d m</name><Polygon><outerBoundaryIs><LinearRing><coordinates>%s'
            '</coordinates></LinearRing></outerBoundaryIs></Polygon></Placemark></Document></kml>'%(round(r),coords))


def plan_mission(request):
    # Trees are owned by this package (trees.py) so the planner depends on
    # nothing from the runtime, keeping the package graph acyclic.
    from .trees import mission, vision_mission, delivery_mission, search_sweep, VISION_DEFAULTS, VISION_MODES, END_ACTIONS, xml, DELIVERY_LAYER_M, encode_lanes
    from .features import custom_mission, feature_spec
    document=request.get('kml')
    local=request.get('local_area')
    if local and not document:
        if not isinstance(local,dict):raise ValueError('local_area must be an object')
        document=local_area_kml(local.get('latitude'),local.get('longitude'),
                                local.get('radius_m') or LOCAL_DEFAULT_RADIUS_M)
        request=dict(request,kml=document,area=None)
    elif local:raise ValueError('Send either a KML area or a local area, not both')
    if not isinstance(document,str) or len(document.encode())>1_000_000:
        raise ValueError('KML text must be at most 1 MB')
    identity=request.get('mission_id');revision=request.get('revision',1)
    if not isinstance(revision,int) or isinstance(revision,bool) or revision<1:
        raise ValueError('Revision must be a positive integer')
    mode=request.get('template') or DEFAULT_TEMPLATE
    if mode not in MODES:raise ValueError('Unknown mission template')
    # Custom missions (GCS mission builder): a feature spec composed into a tree by features.py.
    spec=feature_spec(request.get('features')) if mode=='custom' else None
    emergency=request.get('emergency_action') or (spec['emergency'] if spec else 'RTL')
    if emergency not in END_ACTIONS:raise ValueError('Emergency action must be RTL or LAND')
    if spec:spec['emergency']=emergency
    # Per-drone behaviour (2026-11-01): a fleet entry may carry its own feature spec, e.g. "Search &
    # orbit" where only the drones the operator chose orbit a person and the others geotag. Only
    # what the drone does with a person may differ: the mission type (lanes or watch), camera,
    # payload/drop and the finish/emergency actions stay those of the mission.
    own_specs={}
    for entry in request.get('fleet') or []:
        if isinstance(entry,dict) and entry.get('features') is not None:
            if not spec:raise ValueError('Per-aircraft features need a custom mission (template "custom")')
            own=feature_spec(dict(entry['features'],emergency=emergency))
            # 2026-11-02: each drone may have its own sensors and tasks (camera, payload, geotag, drop,
            # orbit): its own tree and its own drop permission. Shared: lanes/watch, finish, emergency.
            for key in ('type','finish','emergency'):
                if own[key]!=spec[key]:
                    raise ValueError('%s: per-aircraft features may not change %s'%(entry.get('drone_id'),key))
            own_specs[entry.get('drone_id')]=own
    # Without a KML a track mission holds a station at the drones and waits for a person there.
    station_track=bool(local) and (mode=='human_track_rtl' or bool(spec and spec['type']=='track'))
    if station_track and mode=='human_track_rtl':
        from .features import BUILTIN_FEATURES
        mode='custom';spec=feature_spec(dict(BUILTIN_FEATURES['human_track_rtl'],emergency=emergency))
    watching=mode=='human_orbit' or bool(spec and spec['type']=='watch') or station_track
    dropping=mode=='human_geotag_drop_resume' or bool(spec and spec['drop'])
    speed=float(request.get('speed_mps',.5));altitude=float(request.get('altitude_m',0))
    from .trees import MAX_SURVEY_SPEED_MPS
    if not math.isfinite(speed) or not 0<speed<=MAX_SURVEY_SPEED_MPS:raise ValueError('Survey speed must be in (0, %g] m/s'%MAX_SURVEY_SPEED_MPS)
    if not math.isfinite(altitude) or not 1<=altitude<=50:raise ValueError('Explicit common-frame altitude 1..50 m required')
    parsed=kml.parse_kml(document);areas=parsed.areas
    if request.get('area'):areas=[a for a in areas if a.name==request['area']]
    if len(areas)!=1:raise ValueError('Select exactly one KML planning area by name')
    region=parsed.region(areas[0]);fleet=request.get('fleet')
    if not isinstance(fleet,list) or not 1<=len(fleet)<=64:raise ValueError('Fleet must contain 1..64 aircraft')
    # Mission 7 (2026-11-01): fleet entries with role 'delivery' fly no lanes. They wait for the
    # search drones' geotags (over the mesh), claim one each and drop (trees.delivery_mission).
    for entry in fleet:
        if isinstance(entry,dict) and entry.get('role') not in (None,'search','delivery'):
            raise ValueError('%s: role must be search or delivery'%entry.get('drone_id'))
    delivery_ids=[e['drone_id'] for e in fleet if isinstance(e,dict) and e.get('role')=='delivery']
    fleet_by_id={e['drone_id']:e for e in fleet if isinstance(e,dict) and isinstance(e.get('drone_id'),str)}
    cameras={}
    searchers=[e for e in fleet if not (isinstance(e,dict) and e.get('role')=='delivery')]
    if delivery_ids:
        if not spec or spec['type']!='coverage':
            raise ValueError('Delivery drones need a coverage mission whose search drones geotag')
        if not searchers:raise ValueError('Delivery drones need at least one search drone')
        if not any(own_specs.get(e.get('drone_id'),spec)['geotag'] for e in searchers):
            raise ValueError('Delivery drones need a coverage mission whose search drones geotag')
        if any(i in own_specs for i in delivery_ids):raise ValueError('A delivery drone takes no per-aircraft features')
    # Area split (2026-11-02): strips (bands of lanes, default) or squares (a near-square grid,
    # e.g. 2 x 2 for 4 drones). The GCS sends split_grid 1 for squares, 2 for "best" (2026-12-05: the
    # planner plans both, equal area per drone, and keeps the one whose slowest drone finishes first).
    split_grid=float(request.get('split_grid') or 0)
    split=(request.get('split') if request.get('split') in ('strips','grid','auto') else
           'auto' if split_grid>=2 else 'grid' if split_grid>=1 else 'strips')
    spacing=float(request.get('spacing_m',10))
    if local:
        # No lanes are flown without a KML (each drone holds a station): two wide lanes per drone,
        # only so the area is shared out and each station sits in the middle of its share.
        spacing=max(spacing,2*float(local.get('radius_m') or LOCAL_DEFAULT_RADIUS_M)/(2*len(searchers)))
    # Lane direction (2026-12-12, mission 43 zig-zag): lane_align 0 = along the area's long side (auto),
    # 1 = the operator's heading_deg. Requests without lane_align keep an explicit heading_deg; with
    # neither, auto.
    align=request.get('lane_align')
    manual=float(align)>=1 if isinstance(align,(int,float)) and not isinstance(align,bool) else 'heading_deg' in request
    heading=float(request.get('heading_deg',0)) if manual else coverage.long_side_heading(region)
    # Start near each drone (2026-12-12): the GCS sends each aircraft's GPS position as 'home'.
    starts={}
    for entry in searchers:
        home=entry.get('home') if isinstance(entry,dict) else None
        if isinstance(home,dict):
            try:
                lat,lon=float(home.get('latitude')),float(home.get('longitude'))
            except (TypeError,ValueError):
                continue
            if math.isfinite(lat) and math.isfinite(lon) and -90<=lat<=90 and -180<=lon<=180 and (lat or lon):
                starts[entry['drone_id']]=parsed.projection.to_enu(lat,lon)
    plan=coverage.partition_region(region,searchers,spacing,
        heading,speed,float(request.get('corridor_m',coverage.DEFAULT_CORRIDOR_M)),split=split,starts=starts)
    region_data=dict(shell=region.shell,holes=region.holes,exclusions=region.exclusions,name=region.name)
    origin=dict(latitude=parsed.projection.latitude,longitude=parsed.projection.longitude,
                altitude=0.,altitude_verified=False)
    built=bundle.build_bundles(plan,identity,revision,altitude,request.get('capabilities'))
    xmls={};reasons=[]
    if not plan['complete']:reasons.append(plan['reason'])
    if any(not isinstance(a.get('endurance_s'),(int,float)) or a['endurance_s']<=0 for a in fleet):
        reasons.append('All aircraft need a positive measured endurance budget')
    if len(plan['assignments'])!=len(searchers):reasons.append('Not enough coverage lanes for every selected aircraft')
    # Routes drawn in the KML (a LineString named after each aircraft): flown instead of the
    # computed lanes, e.g. to test or fly crossing paths. Every selected aircraft needs one.
    drawn={item['drone_id']:parsed.route(item['drone_id']) for item in built['bundles']}
    use_routes=bool(parsed.routes) and all(drawn.values())
    if parsed.routes and not use_routes:
        reasons.append('Drawn routes (%s) must name every selected aircraft (%s)'%(', '.join(sorted(parsed.routes)),
            ', '.join(sorted(drawn))))
    if use_routes and watching:
        reasons.append('Drawn routes are flown by coverage missions, not by watch stations')
    if use_routes:
        for item in built['bundles']:
            own=item['drone_id'];points=drawn[own]
            outside=[k for k,p in enumerate(points) if not region.contains(p)]
            if outside:reasons.append('%s: drawn route point(s) %s outside the area'%(own,', '.join(map(str,outside))))
            item['coverage']['waypoints']=[dict(segment_id='%s_route_%d'%(own,k),
                pose=[round(float(x),3),round(float(y),3),float(altitude)]) for k,(x,y) in enumerate(points)]
            length=sum(math.dist(a,b) for a,b in zip(points,points[1:]))
            item['assignment']=dict(item['assignment'],pattern='route',distance_m=round(length,1),
                estimated_duration_s=round(length/speed,1))
    watch_lists={}
    if watching:
        # Mission 2 watch stations (planned + alternates the runtime may move to, watch.py).
        planned={b['drone_id']:station_for(region,b['coverage']['waypoints']) for b in built['bundles']}
        for item in built['bundles']:
            own=item['drone_id']
            watch_lists[own]=watch.encode(watch.alternates(region,item['coverage']['waypoints'],planned[own]),
                {d:p for d,p in planned.items() if d!=own})
    for drone_id in delivery_ids:
        # Delivery drone: an empty route (no lanes) in the same bundle format and manifest.
        body={'schema_version':bundle.BUNDLE_SCHEMA,'mission_id':identity,'revision':revision,'drone_id':drone_id,
            'assignment':{'lane_count':0,'distance_m':0.0,'estimated_duration_s':0.0,'lane_range':[0,-1],'pattern':'delivery'},
            'coverage':{'frame_id':'earth','altitude_m':float(altitude),'altitude_verified':False,'waypoints':[]},
            'capabilities':{'coverage':False,'detection':False,'payload':True},
            'plan_sha256':built['manifest']['plan_sha256']}
        built['bundles'].append(body)
    # Phase 3 (2026-12-04): every search drone's lanes, in every plan of the fleet, so a drone that is done
    # may fly a slower drone's remaining lanes (approved legs only; route_node checks them).
    fleet_lanes={b['drone_id']:[[float(v) for v in w['pose']] for w in b['coverage']['waypoints']]
                 for b in built['bundles'] if b['coverage']['waypoints']} if len(fleet)>1 and not watching else {}
    for item in built['bundles']:
        if watching:
            # Mission 2 does not survey: each aircraft holds one station in its share of the
            # area and watches. The single leg is the entry transit from launch.
            station=planned[item['drone_id']]
            item['coverage']['waypoints']=[dict(segment_id=item['drone_id']+watch.STATION_SUFFIX,
                pose=[round(float(station[0]),3),round(float(station[1]),3),float(altitude)])]
            item['assignment']=dict(item['assignment'],pattern='station',distance_m=0.0,
                estimated_duration_s=float(request.get('search_time_s') or 600))
        if item['drone_id'] in delivery_ids:
            options={k:float(request[k]) for k in VISION_OPTIONS if request.get(k) is not None}
            # Height layers (SITL 2026-11-01: a delivery drone flying to a geotag at the search
            # height came within the separation margin of the search drone, which ended its search).
            # Delivery drones fly DELIVERY_LAYER_M above the search drones unless the operator
            # sets delivery_altitude_m; separation counts a clear height difference (swarm.py).
            layer=request.get('delivery_altitude_m')
            delivery_altitude=float(layer) if layer not in (None,'',0) else min(50.0,float(altitude)+DELIVERY_LAYER_M)
            if not 1<=delivery_altitude<=50:raise ValueError('Delivery flight height must be 1..50 m')
            xmls[item['drone_id']]=xml(delivery_mission(delivery_altitude,request.get('swarm_id') or identity,fleet_size=len(fleet),
                emergency=emergency,finish=spec['finish'],**options))
            item.update(region=region_data,origin=origin,xml_sha256=hashlib.sha256(xmls[item['drone_id']].encode()).hexdigest(),
                delivery_policy=dict(drop_mode='overhead',overhead_authorized=True,planned_waypoint=False,target_id='geotag'))
            item['bundle_sha256']=bundle.body_checksum({k:v for k,v in item.items() if k!='bundle_sha256'})
            continue
        points=[w['pose'] for w in item['coverage']['waypoints']]
        if any(not region.contains_segment(a[:2],b[:2]) for a,b in zip(points,points[1:])):
            reasons.append(item['drone_id']+': a transit crosses an excluded/outside area; change partition or provide a safe corridor')
        segments=[w['segment_id'] for w in item['coverage']['waypoints']]
        if mode in VISION_MODES or spec:
            options={}
            for key in VISION_OPTIONS:
                if request.get(key) is not None:
                    value=float(request[key])
                    if not math.isfinite(value):raise ValueError(key+' must be finite')
                    options[key]=value
            # Straight-down search (2026-11-01): the gimbal sweep comes from this drone's camera
            # field of view (fleet entry, else the request, else the A8's 65 x 42 deg), the height
            # and the lane spacing, so each lane sees exactly its own strip.
            entry=fleet_by_id.get(item['drone_id'],{})
            sees=(own_specs.get(item['drone_id'],spec) if spec else {'detect':True})['detect']
            if sees and options.get('search_pitch_deg',VISION_DEFAULTS['search_pitch_deg'])<=-80 and not watching:
                hfov=float(entry.get('camera_hfov_deg') or request.get('camera_hfov_deg') or 65.0)
                vfov=float(entry.get('camera_vfov_deg') or request.get('camera_vfov_deg') or 42.0)
                sweep=search_sweep(altitude,float(request.get('spacing_m',10)),speed,hfov,vfov)
                options.update(sweep_deg=sweep['sweep_deg'],sweep_period_s=sweep['period_s'])
                cameras[item['drone_id']]=dict(sweep,hfov_deg=hfov,vfov_deg=vfov)
                if sweep['covered'] and not sweep['fast_enough']:
                    reasons.append('%s: %.1f m/s is too fast for the camera to sweep lanes %.0f m apart at %.0f m (people beside the lane would be missed); fly at most %.1f m/s, use narrower lanes or fly higher'%(
                        item['drone_id'],speed,float(request.get('spacing_m',10)),altitude,sweep['max_speed_mps']))
                if not sweep['covered']:
                    reasons.append('%s: lane spacing %.0f m is too wide for its camera at %.0f m (sees %.0f m across even when sweeping); use narrower lanes or fly higher'%(
                        item['drone_id'],float(request.get('spacing_m',10)),altitude,sweep['swath_m']))
            common=dict(segment_ids=segments,speed=speed,fleet_size=len(fleet),area=search_area(region.shell),
                stations=watch_lists.get(item['drone_id']),help_lanes=encode_lanes(fleet_lanes) if len(fleet_lanes)>1 else None,**options)
            if spec:tree=custom_mission(own_specs.get(item['drone_id'],spec),points,request.get('swarm_id') or identity,
                station=station_track,**common)
            else:
                # Per-drone payload (2026-12-06, user): in a "Geotag + drop" plan a drone marked payload=False
                # searches, geotags and helps like Mission 3 but has no drop / delivery steps.
                entry=next((e for e in request.get('fleet') or [] if isinstance(e,dict) and e.get('drone_id')==item['drone_id']),{})
                own_mode='human_geotag_resume' if mode=='human_geotag_drop_resume' and entry.get('payload') is False else mode
                tree=vision_mission(own_mode,points,request.get('swarm_id') or identity,emergency=emergency,**common)
        else:
            tree=mission(MODES[mode],points,request.get('swarm_id') or identity,
                request.get('target_id') or 'delivery-zone-1',segment_ids=segments,speed=speed,
                payload_confirmation=request.get('payload_confirmation','sensors'))
        xmls[item['drone_id']]=xml(tree)
        own=own_specs.get(item['drone_id']) if spec else None
        if own is not None:
            # Per-drone features: this drone's own drop decides its drop permission.
            drops=bool(own['drop']);drop_mode='overhead' if drops else 'beside';authorized=drops
        else:
            drop_mode=request.get('drop_mode','overhead' if dropping else 'beside')
            authorized=request.get('overhead_authorized') is True or dropping
        if drop_mode not in ('beside','overhead'):raise ValueError('Unknown drop geometry')
        if drop_mode=='overhead' and not authorized:
            raise ValueError('Direct-over-person delivery needs explicit mission opt-in')
        # Cooperative phase 2: a search drone whose tree also delivers to other drones' geotags
        # (DropAtTarget after its lanes) targets geotags, like a mission 7 delivery drone.
        target='geotag' if authorized and '<DropAtTarget' in xmls[item['drone_id']] else request.get('target_id') or 'delivery-zone-1'
        if len(fleet_lanes)>1 and '<HelpRemainingLanes' in xmls[item['drone_id']]:item['fleet_lanes']=fleet_lanes
        item.update(region=region_data,origin=origin,xml_sha256=hashlib.sha256(xmls[item['drone_id']].encode()).hexdigest(),
            delivery_policy=dict(drop_mode=drop_mode,overhead_authorized=authorized,
                planned_waypoint=mode=='waypoint_delivery',target_id=target))
        item['bundle_sha256']=bundle.body_checksum({k:v for k,v in item.items() if k!='bundle_sha256'})
    if not use_routes and not coverage.separation_ok(plan['assignments'],plan['corridor_m']):
        reasons.append('Assigned paths do not meet the requested geometric separation')
    result=dict(schema_version=1,mission_id=identity,revision=revision,area=areas[0].name,template=mode,
        altitude=kml.altitude_semantics(areas[0]),origin=origin,region=region_data,
        plan=plan,manifest=built['manifest'],bundles=built['bundles'],xml=xmls,
        complete=not reasons,reason='; '.join(reasons),features=spec,emergency_action=emergency,
        aircraft_features=own_specs or None,delivery=delivery_ids or None,cameras=cameras or None,
        routes='kml' if use_routes else None,local_area=dict(local) if local else None,
        stations={b['drone_id']:b['coverage']['waypoints'][0]['pose'] for b in built['bundles']} if watching else None)
    result['manifest']['artifacts']=[dict(drone_id=b['drone_id'],bundle_sha256=b['bundle_sha256'],xml_sha256=b['xml_sha256']) for b in built['bundles']]
    result['manifest']['origin']=origin
    return result

def validate_route_bundle(value, drone_id, xml_text):
    """Bind namespace, exact XML, complete leg identities and geometry at staging."""
    import xml.etree.ElementTree as ET
    from .geometry import PlannerRegion
    bundle.verify_bundle(value)
    if value.get('drone_id')!=drone_id:raise ValueError('Route bundle belongs to another aircraft')
    if value.get('xml_sha256')!=hashlib.sha256(xml_text.encode()).hexdigest():raise ValueError('Route bundle does not match XML')
    data=value['region'];region=PlannerRegion(data['shell'],data.get('holes'),data.get('exclusions'))
    waypoints=value['coverage']['waypoints'];by_id={w['segment_id']:w for w in waypoints}
    if len(by_id)!=len(waypoints):raise ValueError('Duplicate route segment ID')
    nodes=list(ET.fromstring(xml_text).iter('SurveyWaypoint'))
    if len(nodes)!=len(waypoints):raise ValueError('XML coverage differs from route bundle')
    for node,w in zip(nodes,waypoints):
        if node.get('segment_id')!=w['segment_id'] or [float(x) for x in node.get('pose','').split(';')]!=w['pose']:
            raise ValueError('XML segment identity/pose differs from route bundle')
    points=[w['pose'] for w in waypoints]
    if any(len(p)!=3 or not all(isinstance(x,(int,float)) and math.isfinite(x) for x in p) or not 1<=p[2]<=50 for p in points):
        raise ValueError('Invalid route altitude or coordinates')
    if any(not region.contains_segment(a[:2],b[:2]) for a,b in zip(points,points[1:])):
        raise ValueError('A route transit leaves the approved region')
    # Mission 2 watch: ScanArea's planned station is a staged waypoint and every station it may
    # move the watch to lies inside the region (route_node approves only these goals).
    from .watch import watch_goals
    for node in ET.fromstring(xml_text).iter('ScanArea'):
        if node.get('pose') and [float(x) for x in node.get('pose').split(';')] not in points:
            raise ValueError('ScanArea station differs from the staged route')
    if any(not region.contains(goal[:2]) for goal in watch_goals(xml_text)):
        raise ValueError('A watch station lies outside the approved region')
    return region
