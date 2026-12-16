"""Navigation web command handlers. The adapter owns shared state and telemetry."""
import time

INACTIVE_TOUR_STATES = ('', 'idle', 'completed', 'succeeded', 'stopped', 'canceled', 'failed', 'error', 'finished')


def refresh_library(adapter, args):
    adapter.library.catalog(adapter.maps)


def stop_services(adapter, args):
    if adapter.tour.get('state', 'idle') not in INACTIVE_TOUR_STATES:
        adapter._post_navigation('/api/v1/tour/stop', {})
    result = adapter.api('PUT', '/api/v1/runtime/mode', {'mode': 'idle'})
    with adapter.lock:
        adapter.goal = adapter.kind = None
        adapter.demo_plan = None
    return result


def start_mapping(adapter, args):
    result = adapter.start_mapping()
    with adapter.lock:
        adapter.map_cloud_id = adapter.map_preview = None
        adapter.grid = []
        adapter.live = []
    return result


def save_mapping(adapter, args):
    name = args.get('name', '')
    if not isinstance(name, str) or not name.strip():
        raise ValueError('请先填写地图名称，再结束并保存地图。')
    result = adapter.api('POST', '/api/v1/mapping/save', {'name': name.strip()}, timeout=300)
    with adapter.lock:
        adapter.selected = result.get('map_id', adapter.selected)
        adapter.map_cloud_id = None
        adapter.persist()
    return result


def checked_map(adapter, identifier):
    if not any(m['id'] == identifier for m in adapter.maps):
        raise ValueError('请选择有效地图')
    return identifier


def select_map(adapter, args):
    identifier = checked_map(adapter, args.get('id'))
    result = adapter.api('POST', f'/api/v1/maps/{identifier}/activate', {}, timeout=90)
    with adapter.lock:
        adapter.selected = identifier
        adapter.pose = adapter.goal = adapter.map_cloud_id = None
        adapter.live = []
        adapter.trajectory.clear()
        adapter.cloud_version += 1
        adapter.persist()
        adapter._notify_motion()
    return result


def relocate(adapter, args):
    pose = adapter.pose_args(args.get('pose', {}))
    with adapter.lock:
        adapter.demo_plan = None
        adapter._visual_after_ms = int(time.time() * 1000)
        adapter.pose = None
        adapter.pose_received = 0
        adapter.trajectory.clear()
        adapter.path = []
        adapter.live = []
        adapter.cloud_version += 1
        adapter._notify_motion()
    return adapter._post_navigation('/api/v1/nav/initial_pose', pose, timeout=90)


def save_demo_endpoint(adapter, args):
    map_id = args['map_id']
    pose = adapter.pose_args(args['pose'])
    with adapter.lock:
        if not map_id or map_id != adapter.runtime.get('active_map_id'):
            raise ValueError('当前地图已变化，请重新标记搬运终点。')
        adapter.persist(demo_endpoints={**adapter.settings.get('demo_endpoints', {}), map_id: pose})
        adapter.note('搬运终点已保存')
        return adapter.snapshot()


def save_route(adapter, args):
    identifier = checked_map(adapter, args.get('map_id'))
    route, _ = adapter.save_route(identifier, args.get('items', []), args.get('name', ''), args.get('route_id'))
    return {'route_id': route}


def clear_estop(adapter, args):
    with adapter.lock:
        adapter.estop_active = False
        adapter._notify_motion()
    return {'estop_active': False}


def control_navigation(adapter, op):
    with adapter.lock:
        epoch = adapter._estop_epoch
    if op == 'resume':
        adapter.require_localized()
        token = adapter._release_token()
        adapter._pause_manual()
    if adapter.kind == 'multi' or adapter.tour.get('state', 'idle') not in INACTIVE_TOUR_STATES:
        action = 'stop' if op == 'cancel' else op
        result = adapter._post_navigation('/api/v1/tour/' + action, {})
    elif op == 'cancel':
        result = adapter._post_navigation('/api/v1/nav/cancel', {})
    else:
        result = adapter._post_navigation('/api/v1/nav/pause', {'data': op == 'pause'})
    if op == 'resume':
        with adapter.lock:
            preempted = adapter._estop_epoch != epoch
        if preempted:
            adapter._pause_all_navigation(timeout=5)
            raise ValueError('恢复期间触发了急停，已重新请求暂停导航。')
        adapter._release_navigation(token)
    with adapter.lock:
        if op == 'cancel':
            adapter.goal = None
        if op in ('resume', 'cancel') and adapter._estop_epoch == epoch:
            adapter.estop_active = False
            adapter._notify_motion()
    return result


SCANS = {
    'demo_localize_scan': (lambda a, args: a.sweep_for_localization(args['map_id'], args['transition_id']), '定位补扫结束'),
    'demo_plan': (lambda a, args: a.plan_demo_table(), '已生成桌前目标'),
}

NAVIGATION = {
    'navigate': (lambda a, args: a.start_navigation('navigate', args), '导航目标已提交'),
    'demo_navigate': (lambda a, args: a.start_navigation('demo_navigate', args), '桌前导航目标已提交'),
    'pause': (lambda a, args: control_navigation(a, 'pause'), '暂停请求已提交'),
    'resume': (lambda a, args: control_navigation(a, 'resume'), '继续请求已提交'),
    'cancel': (lambda a, args: control_navigation(a, 'cancel'), '结束请求已提交'),
    'clear_estop': (clear_estop, '急停锁存已解除'),
}

COMMANDS = {
    **SCANS,
    **NAVIGATION,
    'start_services': (lambda a, args: a.refresh(catalog=True), '导航接口已连接；新建或加载地图时会自动启动雷达和导航服务。'),
    'stop_services': (stop_services, '服务停止请求已提交'),
    'start_mapping': (start_mapping, '建图会话已启动'),
    'save_mapping': (save_mapping, '地图已保存'),
    'select_map': (select_map, '地图加载请求已提交，请标记初始位置'),
    'relocate': (relocate, '初始位置已提交，等待定位反馈'),
    'save_route': (save_route, '路线已保存'),
    'library_refresh': (refresh_library, '地图库已更新'),
}
