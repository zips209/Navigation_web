"""Submit a single goal or an ordered route through the navigation gateway."""


def navigate(adapter, map_id, goals, estop_epoch):
    if not goals:
        raise ValueError('请先标记目标点')
    adapter.require_localized(map_id)
    token = adapter._release_token()
    adapter._pause_manual()
    if len(goals) == 1:
        result = adapter._post_navigation('/api/v1/nav/goal', adapter.pose_args(goals[0]))
        adapter.kind = 'single'
    else:
        route, points = adapter.save_route(map_id, goals, '网页执行路线', adapter.execution_routes.get(map_id))
        with adapter.lock:
            adapter.execution_routes[map_id] = route
            adapter.persist()
        result = adapter._post_navigation('/api/v1/tour/start', {
            'map_id': map_id,
            'route_id': route,
            'waypoint_ids': [point['id'] for point in points],
            'waypoint_headings': {point['id']: point['heading'] for point in points},
            'loop': False,
        })
        adapter.kind = 'multi'
    with adapter.lock:
        preempted = adapter.estop_active or adapter._estop_epoch != estop_epoch
    if preempted:
        adapter._pause_all_navigation(timeout=5)
        raise ValueError('急停已抢占本次导航启动，已重新请求暂停。')
    adapter.goal = adapter.pose_args(goals[0])
    adapter.nav = {'state': 'starting'}
    adapter._release_navigation(token)
    return result
