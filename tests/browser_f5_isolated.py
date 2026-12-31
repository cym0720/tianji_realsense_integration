import asyncio,json,tempfile,subprocess,time,urllib.request
from websockets.sync.client import connect
origin='http://127.0.0.2:19081'
def status():
    with urllib.request.build_opener(urllib.request.ProxyHandler({})).open(origin+'/api/client/status',timeout=3) as r: return json.load(r)['data']
async def run():
    with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as tmp:
        chrome=subprocess.Popen(['google-chrome','--headless','--no-first-run','--disable-background-networking','--disable-dev-shm-usage','--no-proxy-server','--remote-debugging-port=0',f'--user-data-dir={tmp}','about:blank'],stdout=subprocess.DEVNULL,stderr=subprocess.PIPE,text=True)
        try:
            assert chrome.stderr is not None
            for line in chrome.stderr:
                if 'DevTools listening on' in line: break
            else: raise RuntimeError('Chrome failed to launch')
            with connect(line.split()[-1],proxy=None) as ws:
                seq=0
                def call(method,params,session=None):
                    nonlocal seq
                    seq+=1
                    req=dict(id=seq,method=method,params=params)
                    if session: req['sessionId']=session
                    ws.send(json.dumps(req))
                    while True:
                        ans=json.loads(ws.recv(timeout=4))
                        if ans.get('id')==seq: return ans['result']
                tab=call('Target.createTarget',{'url':'about:blank'})['targetId']
                sid=call('Target.attachToTarget',dict(targetId=tab,flatten=True))['sessionId']
                call('Network.enable',{},sid)
                call('Network.setBlockedURLs',{'urls':['*:8765/*','*:9000/*','*://127.0.0.1/*','*://localhost/*','https://*']},sid)
                await asyncio.to_thread(call,'Page.navigate',{'url':origin+'/'},sid)
                async def click(which,label):
                    selector='btn-'+which
                    expr=f'''(()=>{{let b=document.getElementById('{selector}');if(typeof App!=='undefined' &&  location.origin==='{origin}' && b && !b.disabled && b.querySelector('.thread-btn-sub').textContent.trim()==='{label}'){{b.click();return true}}return document.body?.innerText.slice(0,300)}})()'''
                    result=None
                    for _ in range(100):
                        await asyncio.sleep(.02)
                        result=call('Runtime.evaluate',{'expression':expr,'returnByValue':True},sid)['result'].get('value')
                        if result is True: return
                    raise AssertionError((selector,label,result))
                await asyncio.sleep(1.6)
                assert not status()['observe_running']
                for which,label,flag,goal in [('observe','Start','obv_fps',True),('infer','Start','infer_count',True),('control','Start','control_running',True),('control','Stop','control_running',False)]:
                    await click(which,label)
                    for _ in range(100):
                        await asyncio.sleep(.1)
                        d=status()
                        if bool(d[flag])==goal:break
                    print(which,label,{k:d[k] for k in ['observe_running','obv_fps','infer_count','inference_error','control_running']},flush=True)
                    assert bool(d[flag])==goal
                    await asyncio.sleep(.65)
                assert not status()['control_running']
                await click('infer','Stop')
                await asyncio.sleep(.5)
                await click('observe','Stop')
        finally:
            chrome.terminate();chrome.wait(timeout=6)
asyncio.run(run())
