import sys, ctypes, struct
sys.path.insert(0,'/path/to/reference_tester/tools')
sys.path.insert(0,'.')
import ecm_sim_local as ecm_sim
from ecm_sim_local import SimEcm
T='/path/to/reference_tester/'
lib=ctypes.CDLL('./libh.so')
CB=ctypes.CFUNCTYPE(None,ctypes.POINTER(ctypes.c_uint8))
def run(version, mapfile, mode):
    sim=SimEcm(T+'keytables', version=version)
    img=open(T+'maps/'+mapfile,'rb').read()
    log=[]
    def cb(p):
        d=bytes(p[:8]); log.append(d)
        for cid,f in sim.on_frame(d):
            lib.h_push((ctypes.c_uint8*8)(*f))
    keep=CB(cb); lib.h_set_tx(keep)
    msg=ctypes.create_string_buffer(400)
    if mode=='backup':
        (sim.flash11.__setitem__(slice(0,0x2000),img[:0x2000]) if version<256 else sim.flash.__setitem__(slice(0x4000,0x4000+len(img)),img))
        out=(ctypes.c_uint8*30000)()
        n=lib.h_backup(out,msg,400)
        res=bytes(out[:max(n,0)])
        print('backup n=',n,msg.value.decode())
        exp=bytearray(img[:0x6000])
        # tail label replaces blank page 0x9F
        print('match span:', res[:0x2000 if version<256 else 0x5F00]==img[:0x2000 if version<256 else 0x5F00], 'tail label:', res[0x5F00:0x5F40])
        print('F1E8 restored:', sim.dids[0xF1E8].hex(), 'mode', sim.mode)
    else:
        sim.flash[0x4000:0x4000+len(img)] = img  # existing header valid
        sim.dids[0xF1E8]=bytes([0,0,0,0,1,2,3,4])
        span=struct.unpack('>I',img[8:12])[0]-struct.unpack('>I',img[4:8])[0]+1
        new=bytearray(img[:span]); 
        # make a distinct but valid image: change one data byte and fix checksum
        new[0x100]^=0x5A
        s=sum(new[2:span])&0xFFFF; new[0]=((-s)&0xFFFF)>>8; new[1]=(-s)&0xFF
        (sim.flash11.__setitem__(slice(0,0x2000),img[:0x2000]) if version<256 else (sim.flash.__setitem__(slice(0x4000,0xA000),b'\xFF'*0x6000), sim.flash.__setitem__(slice(0x4000,0x4000+len(img)),img)))
        r=lib.h_restore(bytes(new),len(new),1,msg,400)
        print('restore',r,msg.value.decode())
        print('flash==new:', (bytes(sim.flash11[:span]) if version<256 else bytes(sim.flash[0x4000:0x4000+span]))==bytes(new), 'F1E8:',sim.dids[0xF1E8].hex(), 'mode',sim.mode)
    return log
import sys
which=sys.argv[1:]
for w in which:
    v,m,mode=w.split(':'); run(int(v),m,mode)

if which==[]:
    import ref_tester as ft
    from ecm_sim import LoopBus
    for mode,mf,ver in (('backup','2315020.bin',614),('restore','2315020.bin',614)):
        fw=run(ver,mf,mode)
        sim=SimEcm(T+'keytables',version=ver); img=open(T+'maps/'+mf,'rb').read()
        sim.flash[0x4000:0x4000+len(img)]=img
        bus=LoopBus(sim); t=ft.RefTester(bus,T+'keytables',T+'stubs/server_originals',None,False,fast_gap=False); t.reboot_wait=0
        if mode=='backup': t.run_backup()
        else:
            new=bytearray(img); t.run_restore(bytes(new))
        def tail(l):
            for i,f in enumerate(l):
                if f[:3]==bytes([0x10,0x0B,0x34]): return l[i:]
        a,b=tail(fw),tail(bus.sent)
        # cut firmware tail before post-reset ROM frames
        print(mode,'fw frames',len(a),'ref frames',len(b))
        n=min(len(a),len(b)); d=[i for i in range(n) if a[i]!=b[i]]
        print(' first diffs:',d[:5], [ (a[i].hex(' '),b[i].hex(' ')) for i in d[:3]])
