"""Read-only browser checks against the deployed service."""
import json
from pathlib import Path
from playwright.sync_api import sync_playwright
out=Path(__file__).resolve().parents[1]/'validation';out.mkdir(exist_ok=True)
with sync_playwright() as p:
    browser=p.chromium.launch(headless=True,args=['--no-sandbox'])
    page=browser.new_page(viewport={'width':1440,'height':1000})
    errors=[];writes=[]
    page.on('pageerror',lambda e:errors.append(str(e)))
    page.on('request',lambda r:writes.append(r.url) if r.method=='POST' else None)
    page.goto('http://127.0.0.1:8090')
    page.wait_for_function("() => state?.bridge && catalog.maps.length>0")
    page.locator('#nav-library-tab').click()
    page.get_by_role('button',name='查看完整地图').first.click()
    page.wait_for_function('() => libraryCloud?.displayed>0')
    page.locator('#three-d').click()
    page.screenshot(path=str(out/'desktop.png'),full_page=True)
    assert page.locator('#execute').is_disabled()
    detail=page.locator('#library-view-detail').inner_text()
    page.locator('#library-live').click()
    page.wait_for_function('() => libraryView===null')
    page.set_viewport_size({'width':375,'height':812})
    page.screenshot(path=str(out/'mobile.png'),full_page=True)
    assert page.evaluate('document.documentElement.scrollWidth<=innerWidth'), 'mobile overflow'
    assert not errors,errors
    assert not writes,writes
    result={'errors':errors,'write_requests':writes,'library_preview':detail,'mobile_width':375,'desktop_width':1440}
    (out/'browser.json').write_text(json.dumps(result,ensure_ascii=False,indent=2))
    print(json.dumps(result,ensure_ascii=False))
    browser.close()
