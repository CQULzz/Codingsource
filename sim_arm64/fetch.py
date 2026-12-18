#!/usr/bin/python3
from pathlib import Path
import subprocess as sp,json,hashlib,concurrent.futures,os,re
import apt
os.chdir(Path(__file__).resolve().parent)
pkgs='libsdformat9-dev libignition-common3-dev libignition-transport8-dev libignition-fuel-tools4-dev libogre-1.9-dev libfreeimage-dev libtar-dev libqwt-qt5-dev libprotoc-dev libccd-dev libtinyxml-dev libtinyxml2-dev libgraphviz-dev libgts-dev libopenal-dev libusb-1.0-0-dev libzip-dev libzzip-dev libogre-1.9.0v5 libswscale-dev libavformat-dev libavcodec-dev libzmq3-dev libode-dev libtinyobjloader-dev libspnav-dev freeglut3-dev'.split()
os.environ['LC_ALL']='C'
plan=sp.check_output(['apt-get','-s','--no-install-recommends','install',*pkgs],text=True)
Path('metadata/apt-plan.txt').write_text(plan)
assert not re.findall('^Remv ',plan,re.M)
items=[]
c=apt.Cache()
for p in re.findall(r'^Inst ([^ ]+)',plan,re.M):
 v=c[p].candidate
 assert v.architecture in ('arm64','all') and any(x.trusted and x.origin=='Ubuntu' for x in v.origins),(p,v.origins)
 items.append(dict(package=p,version=v.version,sha256=v.sha256,bytes=v.size,filename=v.filename))
Path('metadata/dependencies.json').write_text(json.dumps(items,indent=2))
def fetch(r):
 filename=r['filename']
 out=Path('packages')/Path(filename).name
 for url in ['https://mirrors.tuna.tsinghua.edu.cn/ubuntu-ports/','https://mirrors.ustc.edu.cn/ubuntu-ports/','https://ports.ubuntu.com/ubuntu-ports/']:
  if not out.is_file() or hashlib.sha256(out.read_bytes()).hexdigest()!=r['sha256']:
   if sp.call(['curl','-sfSL','--connect-timeout','6','--max-time','45',url+filename,'-o',str(out)])!=0:continue
  if out.stat().st_size==r['bytes'] and hashlib.sha256(out.read_bytes()).hexdigest()==r['sha256']:return out
 raise RuntimeError(filename)
with concurrent.futures.ThreadPoolExecutor(6) as pool:
 for out in pool.map(fetch,items):
  print(out,flush=True);sp.run(['dpkg-deb','-x',str(out),'sysroot'],check=True)
