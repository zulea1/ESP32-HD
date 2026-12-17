import sys; sys.argv=['x']
src=open('t.py').read().split("import sys\nwhich")[0]
exec(src)
import ref_tester as ft
from ecm_sim_local import LoopBus
mf='3431754.bin'; img=open(T+'maps/'+mf,'rb').read()
for mode in ('backup','restore'):
    fw=run(241,mf,mode)
    sim=SimEcm(T+'keytables',version=241); sim.flash11[0:0x2000]=img[:0x2000]
    bus=LoopBus(sim); t=ft.RefTester(bus,T+'keytables',T+'stubs/server_originals',None,False,fast_gap=False); t.reboot_wait=0
    if mode=='backup': t.run_backup()
    else:
        new=bytearray(img[:0x2000]); new[0x100]^=0x5A
        s=sum(new[2:0x2000])&0xFFFF; new[0]=((-s)&0xFFFF)>>8; new[1]=(-s)&0xFF
        t.run_restore(bytes(new)+img[0x2000:])
    def tail(l):
        for i,f in enumerate(l):
            if f[:3]==bytes([0x10,0x0B,0x34]): return l[i:]
    a,b=tail(fw),tail(bus.sent); n=min(len(a),len(b))
    d=[i for i in range(n) if a[i]!=b[i]]
    print(mode,len(a),len(b),'diffs',d[:6],[(a[i].hex(' ')[:23],b[i].hex(' ')[:23]) for i in d[:3]])
