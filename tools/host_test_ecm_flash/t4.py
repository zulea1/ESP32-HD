import sys,re,ctypes,struct
sys.argv=['x']
exec(open('t.py').read().split("import sys\nwhich")[0])
L=open('/mnt/user-data/attachments/772f8c17-f7af-5123-97a6-5cef38a50d97/12abdcb2-UDS_Backup_Restore_Softail_2011_ECU_241.txt',errors='replace').read().split('\n')
rx=[]
for l in L:
    m=re.match(r'\+([\d.]+)s\s+RX\s+7E0\s+\S+\s+\[([0-9A-F ]+)\]',l)
    if m: rx.append((float(m.group(1)),bytes.fromhex(m.group(2).replace(' ',''))))
# restore map image from the log blocks
blocks={}
for t,p in rx:
    if t>200 and p[0]==0x36 and len(p)==258: blocks[p[1]]=p[2:]
img=b''.join(blocks[i] for i in sorted(blocks)); print('image',len(img),'blocks',len(blocks))
print(ecm_sim.__name__, struct.unpack('>H',img[0x10:0x12]))
def msgs_from_frames(fr):
    out=[];i=0
    while i<len(fr):
        f=fr[i];t=f[0]>>4
        if t==0: out.append(bytes(f[1:1+(f[0]&15)]));i+=1
        elif t==1:
            n=((f[0]&15)<<8)|f[1];buf=bytearray(f[2:]);i+=1
            while len(buf)<n and i<len(fr) and fr[i][0]>>4==2: buf+=fr[i][1:];i+=1
            out.append(bytes(buf[:n]))
        else: i+=1
    return out
def mine(mode):
    sim=SimEcm(T+'keytables',version=241)
    sim.dids[0xF1F5]=struct.pack('>H',241)
    log=[]
    sim.flash11[0:0x2000]=img[:0x2000]
    def cb(p):
        d=bytes(p[:8]); log.append(d)
        for cid,f in sim.on_frame(d): lib.h_push((ctypes.c_uint8*8)(*f))
    global keep; keep=CB(cb); lib.h_set_tx(keep)
    msg=ctypes.create_string_buffer(400)
    if mode=='backup':
        out=(ctypes.c_uint8*30000)(); lib.h_backup(out,msg,400)
    else:
        lib.h_restore(img,len(img),1,msg,400)
    print(mode,msg.value.decode()[:150])
    return msgs_from_frames([f for f in log if f[0]>>4!=3])
def logseq(lo,hi):
    return [p for t,p in rx if lo<=t<hi]
for mode,(lo,hi) in (('backup',(94,150)),('restore',(199,243))):
    a=mine(mode); b=logseq(lo,hi)
    def start(l): 
        for i,p in enumerate(l):
            if p[:3]==b'\x34\x00\x44': return i
    a=a[start(a):]; b=b[start(b):]
    print(mode,'mine',len(a),'ref log',len(b))
    n=min(len(a),len(b)); d=[i for i in range(n) if a[i]!=b[i]]
    print(' diffs',len(d),[(i,a[i][:12].hex(' '),b[i][:12].hex(' ')) for i in d[:5]])
    print(' tail mine',[x[:8].hex(' ') for x in a[-3:]],' tail log',[x[:8].hex(' ') for x in b[-3:]])
