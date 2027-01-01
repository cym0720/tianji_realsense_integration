"""MD Chrome smoke test. Control clicks only on the isolated, explicitly marked test app."""
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import time
from urllib.request import urlopen
from websockets.sync.client import connect


def check(live=False, fault=False):
    port = 9000 if live else 19147
    base = 'http://127.0.0.1:%d' % port
    if not live:
        assert urlopen(base+'/offline-only').read() == b'isolated-tianji'
    with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as d, subprocess.Popen([
        'google-chrome','--headless=new','--disable-gpu','--no-first-run','--no-default-browser-check',
        '--disable-background-networking','--user-data-dir='+d,'--remote-debugging-port=0',
        '--window-size=1560,1000','about:blank'], stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL) as chrome:
        try:
            path = Path(d)/'DevToolsActivePort'
            for _ in range(120):
                if path.exists(): break
                time.sleep(.05)
            debug = path.read_text().splitlines()[0]
            page = next(x for x in json.load(urlopen('http://127.0.0.1:'+debug+'/json/list')) if x['type']=='page')
            with connect(page['webSocketDebuggerUrl'],max_size=10000000) as ws:
                seq = 0
                def rpc(method, **params):
                    nonlocal seq
                    seq += 1
                    ws.send(json.dumps(dict(id=seq,method=method,params=params)))
                    while True:
                        event = json.loads(ws.recv(timeout=8))
                        if event.get('id') == seq:
                            return event['result']
                def js(expr):
                    return rpc('Runtime.evaluate',expression=expr,returnByValue=True)['result'].get('value')
                def snapshot():
                    return js('''['observe','infer','control'].map(name=>{const b=document.querySelector('#btn-'+name); if(!b)return null; return [b.disabled,b.classList.contains('btn-active'),b.querySelector('.thread-btn-sub')?.textContent,getComputedStyle(b).opacity]})''')
                def status():
                    return json.load(urlopen(base+'/api/client/status',timeout=3))['data']
                def wait(flags, active=True):
                    for _ in range(150):
                        buttons = snapshot()
                        if buttons and all(buttons) and js("document.readyState==='complete' && typeof App!=='undefined' && App.ws?.readyState===1 && document.querySelector('#tianji-status')?.textContent.includes('｜')"):
                            s = status()
                            states = [s[k+'_running'] for k in ('observe','inference','control')]
                            if (states==flags and [x[1] for x in buttons]==flags and
                                 all(x[2]==('Stop' if bit else 'Start') for x,bit in zip(buttons,flags)) and
                                 (not active or not buttons[0][0] and (not flags[0] or not buttons[1][0]) and (not flags[1] or not buttons[2][0]))):
                                print('UI',buttons,'infer_count',s['infer_count'],flush=True)
                                return s
                        time.sleep(.08)
                    print('FAIL',snapshot(),js("document.querySelector('#tianji-status')?.textContent"),status().get('tianji'),flush=True)
                    raise AssertionError(flags)
                def click(name):
                    assert not live and js('location.origin')==base
                    time.sleep(.35)
                    for _ in range(100):
                        xy=js("(()=>{const b=document.querySelector('#btn-"+name+"');const r=b.getBoundingClientRect();const x=r.x+r.width/2,y=r.y+r.height/2;return !b.disabled && b.contains(document.elementFromPoint(x,y))?[x,y]:null})()")
                        if xy and not status()['tianji']['changing']: break
                        time.sleep(.08)
                    else: raise AssertionError('not clickable: '+name)
                    print('click',name,xy,flush=True)
                    for phase in ['mousePressed','mouseReleased']:
                        rpc('Input.dispatchMouseEvent',type=phase,x=xy[0],y=xy[1],button='left',clickCount=1)
                rpc('Page.navigate',url=base+'/')
                if live:
                    s=status(); wait([s[k+'_running'] for k in ('observe','inference','control')]);return
                wait([False]*3);click('observe');wait([True,False,False]);click('infer');wait([True,True,False]);time.sleep(1.4)
                click('control');a=wait([True]*3);time.sleep(2)
                if fault:
                    b=wait([True,True,False],active=False)
                    assert b['infer_count']>a['infer_count'] and snapshot()[2][0]
                    assert 'Observe' in b['tianji']['notice']
                    click('observe');wait([False]*3)
                    click('observe');wait([True,False,False]);click('infer');wait([True,True,False]);time.sleep(1)
                    click('control');a=wait([True]*3);time.sleep(1)
                b=wait([True]*3);assert b['infer_count']>a['infer_count']
                click('control');c=wait([True,True,False]);time.sleep(.7);assert status()['infer_count']>c['infer_count']
                click('infer');wait([True,False,False]);click('observe');wait([False]*3)
        finally:
            chrome.terminate()
            chrome.wait(timeout=8)


if __name__=='__main__':
    check('--live' in sys.argv,'--fault' in sys.argv)
