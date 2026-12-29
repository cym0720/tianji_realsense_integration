"""Offline only. Run from the repository root; SDK_DIR is the vendor header directory."""
import collections,os,pathlib,shlex,subprocess,sys,tempfile
log_dir=pathlib.Path(tempfile.mkdtemp(prefix="tianji-known-failures-"))
print("log_dir="+str(log_dir),flush=True)
here=pathlib.Path(__file__).resolve().parent
root=pathlib.Path.cwd()
sdk=pathlib.Path(os.environ.get('SDK_DIR',root/'third_party/TJ_FX_ROBOT_CONTRL_SDK/contrlSDK100343')).resolve()
assert (sdk/'MarvinSDK.h').is_file()
summary=[]
failed=False
with tempfile.TemporaryDirectory() as td:
 for probe,fixture,runs in [('gap','control_motion_sdk',1),('handoff','control_pipeline',10)]:
  name='test_'+fixture
  log=subprocess.check_output(['make','-Bn','SDK_DIR='+str(sdk),fixture.replace('_','-')+'-test'],cwd=root/'controller',text=True)
  cmd=shlex.split(next(l for l in log.splitlines() if '../tests/'+name+'.cpp' in l))
  cmd[cmd.index('-o')+1]=str(pathlib.Path(td)/probe)
  cmd.remove('../tests/'+name+'.cpp');cmd+=['-I'+str(root),str(here/(probe+'_probe.cpp'))]
  if probe=='gap':cmd+=['src/control/control_coordinator.cpp','src/control/control_protocol.cpp']
  subprocess.run(cmd,cwd=root/'controller',check=True)
  counts=collections.Counter()
  with (log_dir/(probe+'.log')).open('w') as f:
   for i in range(runs):
    r=subprocess.run([str(pathlib.Path(td)/probe)],capture_output=True,text=True,timeout=20)
    print(r.stdout,'exit_code='+str(r.returncode),file=f,sep='');assert r.returncode in (0,1),r.stderr
    failed |= bool(r.returncode)
    for l in r.stdout.splitlines():
     if l.startswith('case='):counts[(l.split()[0],l.split()[4])]+=1
     if l.startswith('lost_arm='):summary.append(l)
  summary+=[' '.join(k)+' n='+str(v) for k,v in sorted(counts.items())]
summary.append('exit_code='+str(int(failed)))
print(*summary,sep='\n');(log_dir/'summary.log').write_text('\n'.join(summary)+'\n');sys.exit(int(failed))
