"""Creates and removes its own test route; never sends movement commands."""
from pathlib import Path
import json
import sys
import tempfile
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from backend.navigation.state import Adapter
from backend.robot.client import NavigationClient
c=NavigationClient();map_id=c.maps()['maps'][0]['id'];base=f'/api/v1/maps/{map_id}/routes'
before=c.request('GET',base+'/default')
route_id=None
try:
    with tempfile.TemporaryDirectory() as temp:
        a=Adapter(c,temp);a.refresh()
        result=a.command('save_route',dict(map_id=map_id,name='网页接口验证_临时',items=[dict(x=.1,y=.2,yaw=.3),dict(x=-.2,y=.5,yaw=-.7)]))
        route_id=result['last_result']['route_id']
        route=c.request('GET',base+'/'+route_id)
        assert [(p['x'],p['y'],p['heading']) for p in route['waypoints']]==[(.1,.2,.3),(-.2,.5,-.7)]
        a.command('save_route',dict(map_id=map_id,route_id=route_id,name='网页接口验证_更新',items=[dict(x=.6,y=.7,yaw=-1.2)]))
        updated=c.request('GET',base+'/'+route_id)
        assert updated['name']=='网页接口验证_更新';assert updated['waypoints'][0]['heading']==-1.2
        assert c.request('GET',base+'/default')==before
finally:
    if route_id:c.request('DELETE',base+'/'+route_id)
assert route_id not in [r['id'] for r in c.request('GET',base)['routes']]
print(json.dumps({'create_read_update_delete':'passed','default_route_unchanged':True,'movement_commands_sent':0},ensure_ascii=False))
