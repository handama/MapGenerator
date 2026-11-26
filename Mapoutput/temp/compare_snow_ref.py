import re,base64,struct,ctypes,collections,configparser
lib=ctypes.CDLL(r'C:\Program Files\qemu\liblzo2-2.dll'); fn=lib.lzo1x_decompress_safe; fn.argtypes=[ctypes.c_void_p,ctypes.c_size_t,ctypes.c_void_p,ctypes.POINTER(ctypes.c_size_t),ctypes.c_void_p]
def parse(p):
 b=open(p,'rb').read(); m=re.search(rb'\[IsoMapPack5\]([^\[]*)',b,re.I); data=base64.b64decode(b''.join(x.split(b'=',1)[1].strip() for x in m[1].splitlines() if b'=' in x)); out=b''; pos=0
 while pos+4<=len(data):
  a,z=struct.unpack_from('<HH',data,pos); pos+=4; dest=ctypes.create_string_buffer(z); n=ctypes.c_size_t(z); ret=fn(data[pos:pos+a],a,dest,ctypes.byref(n),None); assert ret==0,(ret,a,z);out+=dest.raw[:n.value];pos+=a
 d={}
 for i in range(0,len(out)-10,11):
  x,y,t,s,h,u=struct.unpack_from('<HHIBBB',out,i);d[x,y]=(t,s,h,u)
 return b,d
p=r'E:\YURI\地编\1.001TX\公路示意'; a,A=parse(p+'.yrm');b,B=parse(p+'_雪地.yrm')
for name,d in [('temp',A),('snow',B)]:
 print(name,'cells',len(d));print('tiles',sorted(collections.Counter(v[0] for v in d.values()).items()))
print('shared',len(A.keys()&B.keys())); pairs=collections.Counter((A[k][0],B[k][0]) for k in A.keys()&B.keys());print('pairs',sorted(pairs.items()));print('subheightdiff',collections.Counter((A[k][1:],B[k][1:]) for k in A.keys()&B.keys() if A[k][1:]!=B[k][1:]).most_common(20))
for f in ['temperatmd.ini','snowmd.ini']:
 p=configparser.ConfigParser(strict=False,interpolation=None);p.read('MapGenerator/相关INI/'+f);base=0; print(f)
 for sec in p.sections():
  if not sec.lower().startswith('tileset'):continue
  n=p.getint(sec,'TilesInSet',fallback=0);name=p.get(sec,'SetName',fallback='');file=p.get(sec,'FileName',fallback='');
  if any(s in name.lower() for s in ['paved road','bridge']): print(sec,base,n,name,file)
  base+=n

