import sys; sys.argv=['x']
exec(open('t.py').read().split("import sys\nwhich")[0])
import struct
# negative: map v614 restored to ECU 375
sim=SimEcm(T+'keytables',version=375)
img=open(T+'maps/2315020.bin','rb').read()
log=[]
def cb(p):
    d=bytes(p[:8]); log.append(d)
    for cid,f in sim.on_frame(d): lib.h_push((ctypes.c_uint8*8)(*f))
keep=CB(cb); lib.h_set_tx(keep); msg=ctypes.create_string_buffer(400)
print(lib.h_restore(img,len(img),1,msg,400), msg.value.decode()[-160:], 'sent36:',sum(1 for f in log if f[0]==0x11 and f[2]==0x36))
bad=bytearray(img); bad[0x200]^=1
print(lib.h_restore(bytes(bad),len(bad),1,msg,400), msg.value.decode())
sim=SimEcm(T+'keytables',version=241); log.clear()
def cb2(p):
    for cid,f in sim.on_frame(bytes(p[:8])): lib.h_push((ctypes.c_uint8*8)(*f))
keep=CB(cb2); lib.h_set_tx(keep)
out=(ctypes.c_uint8*30000)(); print(lib.h_backup(out,msg,400), msg.value.decode())
