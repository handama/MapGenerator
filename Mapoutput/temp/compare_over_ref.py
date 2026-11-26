exec(open('MapGenerator/Mapoutput/temp/compare_snow_ref.py',encoding='utf-8').read().split("p=r'E:")[0])
exec(open('MapGenerator/Mapoutput/temp/tech_overlay.py',encoding='utf-8').read().split('def decode80(src):')[1].split('def decode80pack(name):')[0].join(['def decode80(src):','']))
def unpack(raw,name):
 m=re.search(('\\['+name+'\\]([^\\[]*)').encode(),raw,re.I)
 if not m:return b''
 blob=base64.b64decode(b''.join(x.split(b'=',1)[1].strip() for x in m[1].splitlines() if b'=' in x));out=b'';pos=0
 while pos+4<=len(blob):
  si,so=struct.unpack_from('<HH',blob,pos);pos+=4;out+=decode80(blob[pos:pos+si]);pos+=si
 return out
p=r'E:\YURI\地编\1.001TX\公路示意';a=open(p+'.yrm','rb').read();b=open(p+'_雪地.yrm','rb').read()
for s in ['OverlayPack','OverlayDataPack']:
 x=unpack(a,s);y=unpack(b,s);print(s,len(x),len(y),'same',x==y,'differ',sum(a!=b for a,b in zip(x,y)));print('counts',collections.Counter(x).most_common(20),collections.Counter(y).most_common(20))
