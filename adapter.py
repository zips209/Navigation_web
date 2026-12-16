"""Local UI contract backed by BXI REST commands and navigation telemetry."""
from collections import deque
import copy
import json
import math
import os
from pathlib import Path
import threading
import time
import uuid
import numpy as np
from bxi_client import NavigationClient, decode_cloud, decode_grid
from library import Library
from ground import above_floor, floor_plane


INACTIVE_TOUR_STATES = ('', 'idle', 'completed', 'succeeded', 'stopped', 'canceled', 'failed', 'error', 'finished')


class Adapter:
    def __init__(self,client,data_root,maps_root='/var/lib/bxi/maps'):
        self.client=client;self.data_root=Path(data_root);self.data_root.mkdir(parents=True,exist_ok=True)
        self.library=Library(maps_root,data_root)
        self.lock=threading.RLock();self.commands=threading.Lock();self.stop=threading.Event()
        self._stream_cond=threading.Condition(self.lock);self._pose_seq=0
        self.estop_active=False;self._estop_epoch=0
        self.pause_feedback={};self.pause_channels={};self.gait=None;self.gait_received=0.0
        self.runtime={};self.mapping={};self.tour={};self.nav={};self.maps=[]
        self.bridge=False;self.ws_connected=False;self.error='';self.pending=''
        self.events=deque(maxlen=100);self.trajectory=deque(maxlen=3000)
        self.nav_updates=deque(maxlen=100)
        self.pose=None;self.pose_received=0;self.goal=None;self.kind=None;self.last_result={}
        self.live=[];self.grid=[];self.cloud_version=0;self.map_cloud_id=None;self.map_preview=None
        self._cloud_map_points = None
        self._cloud_map_version = ''
        self.frame='map';self.transition=None;self._last_status=None;self._catalog_at=0
        self._tf=None;self._visual_after_ms=0
        self.demo_plan=None
        self.head_scan=None
        self._swept_transition=None
        self.demo_capture=None
        self.demo_planner=None
        self.ownership=None;self.control_state={};self.control_error=''
        self._control_event=threading.Event();self._manual_pause_done=False
        self._retired_control_sessions=set()
        try:self.settings=json.loads((self.data_root/'settings.json').read_text())
        except (OSError,ValueError):self.settings={}
        self.selected=self.settings.get('selected_map');self.execution_routes=self.settings.get('execution_routes',{})

    def persist(self, **changes):
        settings=dict(self.settings,selected_map=self.selected,execution_routes=self.execution_routes,**changes)
        temp=self.data_root/'settings.tmp'
        temp.write_text(json.dumps(settings,ensure_ascii=False));os.replace(temp,self.data_root/'settings.json')
        self.settings=settings

    def demo_endpoint(self, map_id):
        return self.settings.get('demo_endpoints',{}).get(map_id)

    def note(self,message,level='info'):
        with self.lock:self.events.append(dict(time=time.time(),level=level,message=message))

    def api(self,method,path,body=None,timeout=10):return self.client.request(method,path,body,timeout=timeout)

    def start_mapping(self,timeout=90):
        # A 202 waiting_for_pipeline response has not sent a build goal yet.
        # Reuse the command's existing timeout while completing that handshake.
        deadline=time.monotonic()+timeout
        started=False;result={}
        while not self.stop.is_set():
            remaining=deadline-time.monotonic()
            if remaining<=0:
                raise ValueError('建图启动尚未完成，请检查后台状态后重试开始建图。')
            if not started:
                result=self.api('POST','/api/v1/mapping/start',{},timeout=remaining)
                state=result.get('state')
                if not result.get('accepted') or state not in ['waiting_for_pipeline','mapping_started']:
                    raise ValueError('建图启动未完成：'+str(result))
                started=state=='mapping_started'
            self.refresh()
            with self.lock:
                mapping=dict(self.mapping);runtime=dict(self.runtime)
            if mapping.get('state')=='error' or runtime.get('current_mode')=='error':
                raise ValueError(mapping.get('last_error') or runtime.get('last_error') or '建图启动失败')
            if (started and runtime.get('current_mode') in ['new_mapping','extend_mapping']
                    and mapping.get('state') in ['mapping','paused'] and mapping.get('session_id')):
                return result
            self.stop.wait(min(.5,max(0,deadline-time.monotonic())))
        raise ValueError('网页服务正在停止，请刷新后重试开始建图。')

    def start(self):
        for fn in (self._poll,self._websocket,self._control_worker):threading.Thread(target=fn,daemon=True).start()

    def receive_gait(self,state):
        name=(state.get('current') or {}).get('name')
        if not name:return
        with self.lock:
            self.gait={'name':name,'in_transition':bool(state.get('in_transition'))}
            self.gait_received=time.monotonic()

    def receive_ownership(self,state):
        with self.lock:
            previous=self.control_state
            session=state['session']
            if session in self._retired_control_sessions:return
            if previous.get('session')==session:
                if state['revision']<=previous['revision']:return
            elif previous:
                self._retired_control_sessions.add(previous['session'])
            if not state['manual'] or not previous.get('manual'):
                self._manual_pause_done=False
            if not state['manual']:self.control_error=''
            self.control_state=dict(state)
            if state.get('signal_loss'):
                label='手柄' if state['signal_loss']=='remote' else '网关'
                self.note(label+'速度断流，主控已归零；恢复导航需重新确认。','warning')
            elif state['manual'] and not previous.get('manual'):
                self.note('手柄已接管；松杆后停住，点击恢复导航才继续。')
        self._control_event.set()

    def _has_task(self):
        tour_active=self.tour.get('state','idle') in ['running','paused','starting']
        if self.kind=='multi' or tour_active:return tour_active
        return bool(self.goal or self.nav.get('state') in ['starting','pursuing','blocked','navigating','paused'])

    def _post_navigation(self, path, body, timeout=10):
        result = self.api('POST', path, body, timeout=timeout)
        if isinstance(result, dict) and (result.get('accepted') is False or result.get('success') is False):
            raise ValueError(result.get('message') or '后台拒绝导航请求')
        return result

    def _pause_navigation(self):
        multi=self.kind=='multi' or self.tour.get('state','idle') not in INACTIVE_TOUR_STATES
        return self._post_navigation('/api/v1/tour/pause' if multi else '/api/v1/nav/pause',{} if multi else {'data':True})

    def _pause_all_navigation(self,timeout=5):
        """Send pause to active navigation channels; never disable motors or exit gait."""
        with self.lock:
            tour_active=self.tour.get('state','idle') not in INACTIVE_TOUR_STATES
            include_tour=tour_active or self.kind!='single'
        targets=[('nav','/api/v1/nav/pause',{'data':True})]
        if include_tour:
            targets.insert(0,('tour','/api/v1/tour/pause',{}))
        results={};errors=[]
        for key,path,body in targets:
            try:
                results[key] = self._post_navigation(path, body, timeout=timeout)
            except Exception as exc:
                errors.append((key,exc))
        return results,errors

    def emergency_stop(self):
        """Highest-priority navigation pause: bypasses command lock, keeps robot standing in place."""
        with self.lock:
            self.estop_active=True
            self._estop_epoch+=1
            epoch=self._estop_epoch
            self.pause_channels={}
            self.pause_feedback={}
            self._notify_motion()
        results,errors=self._pause_all_navigation(timeout=5)
        with self.lock:
            if epoch==self._estop_epoch:
                self.pause_channels={key:'submitted' for key in results}
                self.pause_channels.update({key:'failed' for key,_ in errors})
                self.last_result={'estop':True,'requests':dict(self.pause_channels)}
                self._notify_motion()
        if errors:
            self.note('暂停请求部分或全部失败：'+'；'.join(f'{k}: {e}' for k,e in errors),'error')
        else:
            self.note('已提交暂停请求，等待任务反馈。','warning')
        return self.snapshot()

    def _pause_manual(self):
        # Caller holds commands; REST never runs on the ROS/controller callback.
        with self.lock:
            needed=self.control_state.get('manual') and not self._manual_pause_done and self._has_task()
        if needed:
            self._pause_navigation()
            with self.lock:self._manual_pause_done=True;self.control_error=''
            self.note('手柄接管：导航暂停请求已提交。')

    def _control_worker(self):
        while not self.stop.is_set():
            self._control_event.wait(1);self._control_event.clear()
            try:
                with self.commands:self._pause_manual()
            except Exception as exc:
                with self.lock:self.control_error='手柄已接管，导航暂停请求失败：'+str(exc)

    def _release_token(self):
        with self.lock:
            if not self.control_state.get('manual'):return None
            if self.control_state.get('stick_active'):
                raise ValueError('请先松开手柄，再恢复导航。')
            return self.control_state['token']

    def _release_navigation(self,token):
        if token is None:return
        try:
            if self.ownership is None:raise ValueError('主控接管接口未连接。')
            self.ownership.release(token)
        except Exception:
            # A second takeover or failed release keeps the task paused too.
            with self.lock:self._manual_pause_done=False
            try:self._pause_navigation()
            except Exception as exc:
                with self.lock:self.control_error='恢复未确认，导航暂停请求失败：'+str(exc)
            raise

    def _poll(self):
        while not self.stop.is_set():
            try:self.refresh()
            except Exception as exc:
                with self.lock:self.bridge=False;self.error='机器人后台暂不可用：'+str(exc)
            self.stop.wait(1)

    def refresh(self,catalog=False):
        runtime=self.api('GET','/api/v1/runtime/status',timeout=3)
        mapping=self.api('GET','/api/v1/mapping/status',timeout=3)
        with self.lock:tour_ticket=self._estop_epoch
        tour=self.api('GET','/api/v1/tour/status',timeout=3)
        with self.lock:
            if self.estop_active and tour_ticket==self._estop_epoch:self.pause_feedback['tour']=tour.get('state','unknown')
            prior=self.runtime.get('transition_id')
            if runtime.get('transition_id')!=prior:
                self.pose=None;self.pose_received=0;self.live=[];self.grid=[];self.trajectory.clear();self.path=[];self.nav={};self.goal=None;self.kind=None;self.cloud_version+=1
                self._visual_after_ms=int(time.time()*1000)
                self.map_cloud_id=None;self.map_preview=None
                self.frame='odom' if runtime.get('current_mode')=='new_mapping' else 'map'
                self._notify_motion()
            if (runtime.get('transition_id') != prior or not runtime.get('localized')
                    or runtime.get('active_map_id') != self.runtime.get('active_map_id')):
                self.demo_plan=None
                self.demo_capture=None
            self.runtime=runtime;self.mapping=mapping;self.tour=tour;self.bridge=True
            if self.kind=='multi' and tour.get('state') in ['finished','stopped','error']:self.goal=None
            self.error=runtime.get('last_error','')
            if runtime.get('active_map_id'):self.selected=runtime['active_map_id']
        if catalog or time.monotonic()-self._catalog_at>5:
            self.refresh_maps();self._catalog_at=time.monotonic()

    def refresh_maps(self):
        entries=self.api('GET','/api/v1/maps')['maps']
        maps=[]
        for meta in entries:
            item={**meta,'available':bool(meta.get('navigation_ready',False)),'routes':[]}
            for route_meta in self.api('GET',f"/api/v1/maps/{meta['id']}/routes").get('routes',[]):
                if route_meta['id']==self.execution_routes.get(meta['id']):continue
                route=self.api('GET',f"/api/v1/maps/{meta['id']}/routes/{route_meta['id']}")
                item['routes'].append(dict(id=route['id'],name=route.get('name') or '默认路线',items=[dict(x=p['x'],y=p['y'],z=0,yaw=p.get('heading',0),name=p.get('label','')) for p in route.get('waypoints',[])]))
            maps.append(item)
        with self.lock:self.maps=maps
        self.library.catalog(maps)

    def _websocket(self):
        while not self.stop.is_set():
            try:
                for event in self.client.events(seconds=None):
                    if self.stop.is_set():return
                    with self.lock:self.ws_connected=True
                    self.receive(event)
            except Exception:
                pass
            finally:
                with self.lock:
                    self.ws_connected=False
                    self.pause_feedback.pop('nav',None)
            self.stop.wait(1)

    def receive(self,event):
        kind=event.get('type','');p=event.get('payload',{})
        if not isinstance(p,dict):return
        with self.lock:
            active_transition=self.runtime.get('transition_id')
            if p.get('transition_id') and active_transition and p['transition_id']!=active_transition:return
            if kind in ['nav.pose','nav.cloud','nav.path.global']:
                if self.pending=='relocate' or p.get('stamp_ms',self._visual_after_ms)<self._visual_after_ms:return
            if kind=='nav.pose':
                if not all(isinstance(p.get(k),(int,float)) and math.isfinite(p[k]) for k in ['x','y','yaw']):return
                self.pose=dict(x=p['x'],y=p['y'],yaw=p['yaw'],z=0);self.pose_received=time.monotonic()
                point=[p['x'],p['y'],0]
                if not self.trajectory or point!=self.trajectory[-1]:self.trajectory.append(point)
                self._notify_motion()
            elif kind=='nav.status':
                if self.estop_active:self.pause_feedback['nav']=p.get('state','unknown')
                self.nav=p
                self.nav_updates.append(p)
                state=p.get('state')
                if state!=self._last_status:
                    labels={'starting':'目标已受理','pursuing':'正在导航','blocked':'路径暂时受阻','paused':'导航已暂停','succeeded':'已到达目标','failed':'导航失败','canceled':'导航已取消'}
                    if state in labels:self.note(labels[state],'error' if state=='failed' else 'info')
                    self._last_status=state
                if self.kind=='single' and state in ['succeeded','canceled','failed']:self.goal=None
                self._notify_motion()
            elif kind=='nav.tour.status':
                if self.estop_active:self.pause_feedback['tour']=p.get('state','unknown')
                self.tour=p
                if p.get('state') in ['completed','succeeded','canceled','stopped','idle','finished','error'] and self.kind=='multi':self.goal=None
                self._notify_motion()
            elif kind=='nav.cloud':
                xyz=np.asarray(decode_cloud(p),dtype=np.float32).reshape(-1,3)
                xyz=xyz[np.isfinite(xyz).all(axis=1)]
                source=p.get('frame_id','map')
                target='odom' if self.runtime.get('current_mode')=='new_mapping' else 'map'
                if source!=target:
                    if self._tf is None:
                        from transforms import FrameTransforms
                        self._tf=FrameTransforms()
                    xyz=self._tf.transform(xyz,source,target,stamp_ms=p.get('stamp_ms'))
                    if xyz is None:return
                capture=self.demo_capture
                stamp=p.get('stamp_ms',0)
                if (capture is not None and capture['frames'] is not None and stamp > capture['start_ms']
                        and p.get('frame_id') and len(xyz) and stamp not in capture['frames']):
                    capture['frames'][stamp]=xyz
                self.live=xyz.astype(float).round(4).tolist();self.cloud_version+=1
                self._notify_motion()
            elif kind=='nav.map':
                values=np.asarray(decode_grid(p));width=int(p['width'])
                occupied=np.flatnonzero(values>50);occupied=occupied[::max(1,math.ceil(len(occupied)/60000))]
                x=(occupied%width+.5)*p['resolution'];y=(occupied//width+.5)*p['resolution']
                yaw=p.get('origin_yaw',0);c,s=math.cos(yaw),math.sin(yaw)
                self.grid=np.column_stack([p.get('origin_x',0)+c*x-s*y,p.get('origin_y',0)+s*x+c*y,np.zeros(len(x))]).round(4).tolist()
                # Installed SLAM projects new-map odom points directly, but
                # publish_live_map labels every grid "map". Extension uses map.
                self.frame='odom' if self.runtime.get('current_mode')=='new_mapping' else p.get('frame_id','map');self.cloud_version+=1
                self._notify_motion()
            elif kind=='nav.path.global':
                self.path=p.get('poses',[])
                self._notify_motion()

    def _notify_motion(self):
        self._pose_seq+=1
        self._stream_cond.notify_all()

    def motion_snapshot(self):
        with self.lock:
            pose_age=round(time.monotonic()-self.pose_received,2) if self.pose_received else None
            return dict(
                seq=self._pose_seq,
                pose=dict(self.pose) if self.pose else None,
                pose_age=pose_age,
                trajectory_tail=self.trajectory[-1] if self.trajectory else None,
                trajectory_len=len(self.trajectory),
                planned_path=list(getattr(self,'path',[])),
                cloud_version=self.cloud_version,
                ws_connected=self.ws_connected,
                estop_active=self.estop_active,
            )

    def wait_motion(self,last_seq,timeout=0.5):
        with self._stream_cond:
            if self._pose_seq==last_seq and not self.stop.is_set():
                self._stream_cond.wait(timeout=timeout)
            if self.stop.is_set():return None
            return self.motion_snapshot()

    def snapshot(self):
        with self.lock:
            r=self.runtime;n=self.nav.get('state','idle');t=self.tour.get('state','idle')
            mode=r.get('current_mode','idle');desired=r.get('desired_mode','idle')
            mapping=mode in ['new_mapping','extend_mapping']
            multi=t not in INACTIVE_TOUR_STATES
            if mapping:
                session_state=self.mapping.get('state','idle')
                mode='mapping' if session_state in ['mapping','paused','saving','saved'] and self.mapping.get('session_id') else 'error' if session_state=='error' else 'idle'
            elif mode=='navigation':
                mode='paused' if t=='paused' or self.kind!='multi' and n=='paused' else 'error' if t=='error' else 'navigating' if multi or self.kind!='multi' and n in ['starting','pursuing','blocked','navigating'] else 'ready' if r.get('localized') else 'localizing'
                if not r.get('localized') and mode!='paused':mode='localizing'
            elif mode not in ['idle','localizing','error']:mode='localizing' if desired=='navigation' else 'idle'
            manual=bool(self.control_state.get('manual'))
            if manual and not mapping and self._has_task():mode='paused'
            active_map=None if mapping else r.get('active_map_id') or self.selected
            task=None
            if multi or self.kind=='multi' and self.tour.get('total',0):
                total=self.tour.get('total',0);idx=self.tour.get('current_idx',0)
                task=dict(total=total,arrived=total if t=='finished' else min(max(idx,0),total),status=t)
            elif self.goal or self.kind=='single' or (r.get('current_mode')=='navigation' and self._has_task()):
                task=dict(total=1,arrived=1 if n=='succeeded' else 0,status=n)
            healthy=bool(r.get('driver_healthy'))
            gait=self.gait if time.monotonic()-self.gait_received<2.0 else None
            normal=bool(gait and gait['name']=='com.bxi.basic_actions/normal' and not gait['in_transition'])
            channels={}
            if self.estop_active:
                for key,request in self.pause_channels.items():
                    reported=self.pause_feedback.get(key,'unknown')
                    channels[key]=dict(request=request,state=reported if (self.ws_connected if key=='nav' else self.bridge) else 'unknown')
            confirmed=bool(channels) and all(c['request']=='submitted' and c['state'] in
                ('paused','idle','canceled','stopped','succeeded','finished','completed') for c in channels.values())
            table_clearance=None
            if self.demo_plan and self.pose and self.ws_connected and self.bridge and r.get('localized'):
                from demo_table import imu_edge_distance
                p=self.demo_plan
                table_clearance=imu_edge_distance(p['table']['outline'], np.array([self.pose['x'], self.pose['y']]))
            return copy.deepcopy(dict(mode=mode,bridge=self.bridge,armed=normal,gait=gait,pause_channels=channels,ws_connected=self.ws_connected,
                services_starting=bool(self.pending) or (r.get('current_mode') != desired
                    and r.get('current_mode') not in ('error', 'localizing', 'navigation')),
                operation=self.pending,services=[dict(name='lidar_driver',status=0 if healthy else 1),dict(name='bxi_navigation',status=0 if r.get('current_mode','idle')!='idle' else 1)],
                services_checked=time.time(),maps=self.maps,map=active_map,localized_map=r.get('active_map_id') if self.bridge and r.get('current_mode')=='navigation' and r.get('localized') is True and self.pending!='relocate' else None,
                pose=self.pose,pose_age=time.monotonic()-self.pose_received if self.pose_received else None,
                control=self.control_state,control_error=self.control_error,
                demo_endpoint=self.demo_endpoint(active_map),
                goal=self.goal,demo_plan=self.demo_plan,table_clearance=table_clearance,demo_head_phase=self.demo_capture['head_phase'] if self.demo_capture else '',demo_extending=bool(self.demo_capture and self.demo_capture['extending']),task=task,pause_confirmed=confirmed if self.estop_active else (t=='paused' if multi else n=='paused'),estop_active=self.estop_active,trajectory=list(self.trajectory),
                planned_path=getattr(self,'path',[]),events=list(self.events),error=self.control_error or self.error or self.tour.get('error_code','') or ('导航失败，请检查运行记录或重新指定目标。' if n=='failed' else ''),cloud_version=self.cloud_version,last_result=self.last_result,
                runtime=r,mapping=self.mapping))

    def cloud(self, map_version=None):
        with self.lock:
            selected=self.selected;mapping=self.runtime.get('current_mode') in ['new_mapping','extend_mapping']
        if selected and not mapping and self.map_cloud_id!=selected:
            self.library.catalog(self.maps)
            try:
                preview = self.library.cloud('official_'+selected, 'normal')
            except (OSError, ValueError):
                preview = None
            with self.lock:
                if self.selected == selected:
                    self.map_preview = preview
                    self.map_cloud_id = selected
                    self.cloud_version += 1
        with self.lock:
            mapping = self.runtime.get('current_mode') in ['new_mapping','extend_mapping']
            preview = self.map_preview if not mapping and self.map_cloud_id == self.selected else None
            map_points = self.grid if preview is None else preview['points']
            live, version = self.live, self.cloud_version
            if map_version is not None:
                if self._cloud_map_points is not map_points:
                    self._cloud_map_points = map_points
                    self._cloud_map_version = uuid.uuid4().hex
                current_map_version = self._cloud_map_version
        if live:
            xyz = np.asarray(live)
            plane = preview['floor_plane'] if preview is not None else None
            if plane is None:
                plane = floor_plane(xyz)
            live = above_floor(xyz, plane).tolist()
        result = dict(map=map_points, live=live, version=version)
        if map_version is not None:
            result['map_version'] = current_map_version
            if map_version == current_map_version:
                del result['map']
        return result

    @staticmethod
    def pose_args(p):
        out={'x':float(p['x']),'y':float(p['y']),'yaw':float(p.get('yaw',0))}
        if not all(math.isfinite(v) for v in out.values()):raise ValueError('位置和朝向必须是有限数值')
        return out

    def require_localized(self,map_id=None):
        runtime=self.api('GET','/api/v1/runtime/status',timeout=3)
        if runtime.get('current_mode')!='navigation' or runtime.get('localized') is not True or not runtime.get('active_map_id'):
            raise ValueError('当前定位未有效，请等待重定位成功后再导航。')
        if map_id is not None and map_id!=runtime['active_map_id']:
            raise ValueError('目标地图与当前定位地图不一致')

    def save_route(self,map_id,goals,name,route_id=None):
        if not goals:raise ValueError('请先标记路线点')
        if not route_id:
            route_id=self.api('POST',f'/api/v1/maps/{map_id}/routes',{'name':name})['id']
        waypoints=[]
        for i,p in enumerate(goals):
            pose=self.pose_args(p)
            waypoints.append(dict(id=f'p_{i}',x=pose['x'],y=pose['y'],heading=pose['yaw'],seq=i,label=p.get('name',f'目标 {i+1}')))
        self.api('PUT',f'/api/v1/maps/{map_id}/routes/{route_id}',dict(name=name,waypoints=waypoints,segments=[]))
        return route_id,waypoints

    def _can_sweep(self, epoch):
        return (not self.stop.is_set() and not self.estop_active and self._estop_epoch == epoch
                and not self._has_task() and not self.control_state.get('stick_active')
                and self.ws_connected and self.bridge and self.gait and not self.gait.get('in_transition')
                and time.monotonic() - self.gait_received < 2
                and self.gait['name'] in ('com.bxi.basic_actions/normal', 'com.bxi.basic_actions/pd_brake'))

    def sweep_for_localization(self, map_id, transition):
        epoch = self._estop_epoch
        self.refresh()

        def allowed():
            with self.lock:
                r = self.runtime
                return (self._can_sweep(epoch) and r.get('transition_id') == transition
                        and r.get('active_map_id') == map_id and r.get('desired_mode') == 'navigation')

        with self.lock:
            if (self.runtime.get('current_mode') != 'localizing' or self.runtime.get('localized')
                    or self._swept_transition == transition):
                return
            if not self.head_scan or not allowed():
                raise ValueError('当前无法转头补扫，请标记机器人位置和朝向后重定位。')
            self._swept_transition = transition
        # The localization node already consumes live scans. No initial pose is synthesized.
        self.head_scan.sweep(allowed, lambda yaw: None, finished=lambda: self.runtime.get('localized'))

    def plan_demo_table(self):
        from demo_table import DemoPlanner, InsufficientTableScan, approach_goal, match_table, imu_edge_distance
        with self.lock:
            self.demo_plan = None
        self.refresh()
        with self.lock:
            identifier = self.runtime.get('active_map_id')
            transition = self.runtime.get('transition_id')
            robot = self.pose
        self.require_localized(identifier)
        if not identifier or robot is None:
            raise ValueError('正在等待机器人在当前地图中的定位。')
        # The gateway publishes registered scans at 2 Hz. Collect only scans
        # acquired after this request, before the preview's ground filtering.
        start_ms = int(time.time() * 1000)
        capture = dict(start_ms=start_ms, frames={}, extending=False, head_phase='')
        with self.lock:
            self.demo_capture = capture
        try:
            def can_sweep():
                with self.lock:
                    return self.demo_capture is capture and self._can_sweep(epoch)
            def reached(yaw):
                nonlocal sweep_end_ms
                with self.lock:
                    capture['head_phase']='向右扫视' if yaw>0 else '转回正前方' if yaw<0 else '已回正'
                    if yaw==0:
                        sweep_end_ms=int(time.time()*1000)
            epoch=self._estop_epoch
            sweep_start_ms=sweep_end_ms=None
            for attempt in range(2):
                if attempt==0:
                    self.stop.wait(3.)
                elif self.head_scan and can_sweep():
                    sweep_start_ms=int(time.time()*1000)
                    with self.lock:capture['head_phase']='向左扫视'
                    self.head_scan.sweep(can_sweep, reached)
                else:
                    self.stop.wait(7.)

                with self.lock:
                    if self.demo_capture is not capture:
                        raise ValueError('采集期间定位已变化，请重新匹配。')
                    frames = capture['frames'].copy()
                if sweep_end_ms is not None:
                    sweep_count=sum(sweep_start_ms <= stamp <= sweep_end_ms for stamp in frames)
                    self.note(f'本轮匹配使用 {len(frames)} 帧，其中 {sweep_count} 帧采于转头扫视期间。')
                try:
                    table = match_table(list(frames.values()))
                    break
                except InsufficientTableScan:
                    if capture['extending']:
                        raise
                    with self.lock:
                        capture['extending'] = True
            with self.lock:capture['frames']=None
            if sweep_start_ms is not None:
                with self.lock:
                    if self.pose is None or time.monotonic()-self.pose_received>1.25 or not can_sweep():
                        raise ValueError('头部扫描后未取得回正时的定位，请重新预览。')
                    robot=self.pose
            if self.demo_planner is None:
                self.demo_planner = DemoPlanner(self.ownership.node)
            cell = next((m.get('resolution', .05) for m in self.maps if m['id']==identifier), .05)
            footprint = self.demo_planner.footprint()
            goal = approach_goal(table, robot, self.demo_planner.plan, cell)
            position = np.array([goal['x'], goal['y']])
            edge_distance = imu_edge_distance(table['outline'], position)
            self.refresh()
            with self.lock:
                if (self.demo_capture is not capture or self.runtime.get('transition_id') != transition
                        or self.runtime.get('active_map_id') != identifier):
                    raise ValueError('定位已变化，请重新生成桌前目标。')
                self.demo_plan = dict(id=uuid.uuid4().hex, map_id=identifier, table=table, goal=goal,
                                      imu_edge_distance=edge_distance, footprint=footprint, scan_ms=max(frames))
                return self.demo_plan
        finally:
            with self.lock:
                self.demo_capture = None

    def start_navigation(self,op,args):
        with self.lock:
            if self.estop_active:
                raise ValueError('导航急停已锁存，请先点击「解除急停」或「恢复导航」。')
            estop_epoch=self._estop_epoch
        goals=args.get('goals',[]);map_id=args.get('map_id')
        if op=='demo_navigate':
            self.refresh()
            with self.lock:
                plan=self.demo_plan
                if not plan or plan['id']!=args.get('plan_id'):
                    raise ValueError('桌前目标已更新，请重新生成。')
                if self._has_task():
                    raise ValueError('已有导航任务正在执行。')
                if self.estop_active or self._estop_epoch!=estop_epoch:
                    raise ValueError('已暂停本次桌前导航。')
            goals=[plan['goal']]
            map_id=plan['map_id']
        if not goals:raise ValueError('请先标记目标点')
        self.require_localized(map_id)
        token=self._release_token()
        self._pause_manual()
        if len(goals)==1:
            result=self._post_navigation('/api/v1/nav/goal',self.pose_args(goals[0]));self.kind='single'
        else:
            route,points=self.save_route(map_id,goals,'网页执行路线',self.execution_routes.get(map_id))
            self.execution_routes[map_id]=route;self.persist()
            result=self._post_navigation('/api/v1/tour/start',dict(map_id=map_id,route_id=route,waypoint_ids=[p['id'] for p in points],waypoint_headings={p['id']:p['heading'] for p in points},loop=False))
            self.kind='multi'
        with self.lock:
            preempted=self.estop_active or self._estop_epoch!=estop_epoch
        if preempted:
            self._pause_all_navigation(timeout=5)
            raise ValueError('急停已抢占本次导航启动，已重新请求暂停。')
        self.goal=self.pose_args(goals[0]);self.nav={'state':'starting'}
        self._release_navigation(token)
        return result

    def command(self,op,args):
        with self.commands:
            if op=='save_demo_endpoint':
                map_id=args['map_id']
                pose=self.pose_args(args['pose'])
                with self.lock:
                    if not map_id or map_id!=self.runtime.get('active_map_id'):
                        raise ValueError('当前地图已变化，请重新标记搬运终点。')
                    self.persist(demo_endpoints={**self.settings.get('demo_endpoints',{}),map_id:pose})
                    self.note('搬运终点已保存')
                    return self.snapshot()
            with self.lock:self.pending=op;self.error='';self.last_result={}
            try:
                result={}
                if op=='start_services':
                    self.refresh(catalog=True)
                    self.note('导航接口已连接；新建或加载地图时会自动启动雷达和导航服务。')
                elif op=='stop_services':
                    if self.tour.get('state', 'idle') not in INACTIVE_TOUR_STATES:
                        self._post_navigation('/api/v1/tour/stop',{})
                    result=self.api('PUT','/api/v1/runtime/mode',{'mode':'idle'})
                    self.goal=None;self.kind=None
                elif op=='start_mapping':
                    result=self.start_mapping()
                    self.map_cloud_id=None;self.map_preview=None;self.grid=[];self.live=[]
                elif op=='save_mapping':
                    name=args.get('name','')
                    if not isinstance(name,str) or not name.strip():raise ValueError('请先填写地图名称，再结束并保存地图。')
                    result=self.api('POST','/api/v1/mapping/save',{'name':name.strip()},timeout=300)
                    self.selected=result.get('map_id',self.selected);self.map_cloud_id=None;self.persist()
                elif op=='select_map':
                    identifier=args.get('id','')
                    if identifier not in [m['id'] for m in self.maps]:raise ValueError('请选择有效地图')
                    result=self.api('POST',f'/api/v1/maps/{identifier}/activate',{},timeout=90)
                    self.selected=identifier;self.pose=None;self.goal=None;self.map_cloud_id=None;self.live=[];self.trajectory.clear();self.cloud_version+=1;self.persist()
                    with self.lock:self._notify_motion()
                elif op=='relocate':
                    with self.lock:
                        self.demo_plan=None
                        self._visual_after_ms=int(time.time()*1000)
                        self.pose=None;self.pose_received=0;self.trajectory.clear();self.path=[];self.live=[];self.cloud_version+=1
                        self._notify_motion()
                    result=self._post_navigation('/api/v1/nav/initial_pose',self.pose_args(args.get('pose',{})),timeout=90)
                elif op=='save_route':
                    identifier=args.get('map_id')
                    if identifier not in [m['id'] for m in self.maps]:raise ValueError('请选择有效地图')
                    route,_=self.save_route(identifier,args.get('items',[]),args.get('name',''),args.get('route_id'))
                    result={'route_id':route}
                elif op=='demo_localize_scan':
                    self.sweep_for_localization(args['map_id'], args['transition_id'])
                elif op=='demo_plan':
                    self.plan_demo_table()
                elif op in ('navigate','demo_navigate'):
                    result=self.start_navigation(op,args)
                elif op=='clear_estop':
                    with self.lock:
                        self.estop_active=False
                        self._notify_motion()
                    result={'estop_active':False}
                elif op in ['pause','resume','cancel']:
                    with self.lock:
                        estop_epoch=self._estop_epoch
                    if op=='resume':
                        self.require_localized()
                        token=self._release_token()
                        self._pause_manual()
                    multi=self.kind=='multi' or self.tour.get('state','idle') not in INACTIVE_TOUR_STATES
                    if multi:
                        action={'pause':'pause','resume':'resume','cancel':'stop'}[op]
                        result=self._post_navigation('/api/v1/tour/'+action,{})
                    else:
                        result=self._post_navigation('/api/v1/nav/'+('cancel' if op=='cancel' else 'pause'),{} if op=='cancel' else {'data':op=='pause'})
                    if op=='resume':
                        with self.lock:
                            preempted=self._estop_epoch!=estop_epoch
                        if preempted:
                            self._pause_all_navigation(timeout=5)
                            raise ValueError('恢复期间触发了急停，已重新请求暂停导航。')
                        self._release_navigation(token)
                        with self.lock:
                            if self._estop_epoch==estop_epoch:self.estop_active=False;self._notify_motion()
                    if op=='cancel':
                        self.goal=None
                        with self.lock:
                            if self._estop_epoch==estop_epoch:self.estop_active=False;self._notify_motion()
                elif op=='library_refresh':self.library.catalog(self.maps)
                else:raise ValueError('未知操作：'+op)
                with self.lock:self.last_result=result
                try:self.refresh(catalog=True)
                except Exception:self.note('命令已受理，等待后台状态恢复。','warning')
                self.note({'start_mapping':'建图会话已启动','save_mapping':'地图已保存','select_map':'地图加载请求已提交，请标记初始位置','relocate':'初始位置已提交，等待定位反馈','save_route':'路线已保存','navigate':'导航目标已提交','demo_plan':'已生成桌前目标','demo_navigate':'桌前导航目标已提交','pause':'暂停请求已提交','resume':'继续请求已提交','cancel':'结束请求已提交','clear_estop':'急停锁存已解除，可重新开始导航','stop_services':'服务停止请求已提交'}.get(op,'操作完成'))
            except Exception as exc:
                self.note(str(exc),'error');raise
            finally:
                with self.lock:self.pending=''
            return self.snapshot()
