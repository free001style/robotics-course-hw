import os,sys,pexpect,time,pathlib,signal
if not os.environ.get('ARDUROVER_BIN'):
    raise SystemExit('This test requires a local SITL binary in ARDUROVER_BIN.')
d=pathlib.Path(sys.argv[1])
p=pexpect.spawn('./sitl-start.sh',['--nowait','--default-modules=link,log,signing,wp,rally,fence,ftp,param,relay,tuneopt,arm,mode,rc,cmdlong,output,misc'],encoding='utf-8',codec_errors='replace',timeout=40)
p.logfile=open(d/'console.log','w',buffering=1)
def run(s,t=1):
    p.sendline(s)
    end=time.monotonic()+t
    while time.monotonic()<end:
        try: p.read_nonblocking(4096,timeout=.15)
        except pexpect.TIMEOUT: pass
try:
    p.expect(['Received [0-9]+ parameters','Flight battery','Mode MANUAL','AP: ArduRover','Detected vehicle','Heartbeat from'],timeout=24)
    run('rc 1 1500',.5)
    run('rc 3 1500',2)
    run('mode MANUAL',22)
    for i in range(8):
        p.sendline('arm throttle')
        k=p.expect([r'(?im)^ARMED\s*$',r'(?i)already armed',r'(?i)AP: throttle armed',pexpect.TIMEOUT],timeout=4)
        if k!=3:break
        run('rc 3 1500',.4)
    if k==3: raise RuntimeError('No ARMED feedback')
    (d/f'armed-{os.getppid()}').touch()
    run('rc 3 1500',1.8)
    run('rc 3 1580',4.2)
    run('rc 1 1590',1.8)
    run('rc 1 1500',4.0)
    run('rc 3 1500',1.5)
    run('disarm',5)
    run('status SERVO_OUTPUT_RAW',.5)
finally:
    if p.isalive():
        try:
            run('rc 3 1500',.2)
            run('disarm',.4)
            p.sendcontrol('c')
            p.expect(pexpect.EOF,timeout=2)
        except Exception: pass
    if p.isalive():
        try:os.killpg(p.pid,signal.SIGTERM)
        except ProcessLookupError:pass
    p.close()
