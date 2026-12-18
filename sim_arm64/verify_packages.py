#!/usr/bin/python3
"""Trace the isolated ARM64 .deb archives to Ubuntu's signed Jammy package lists."""
from pathlib import Path
import json, hashlib, subprocess, re, os, shutil
os.chdir(Path(__file__).resolve().parent)
items=json.loads(Path('metadata/dependencies.json').read_text())
pending={r['filename']:r for r in items}
validated={}
for r in items:
 p=Path('packages')/Path(r['filename']).name
 if p.stat().st_size!=r['bytes'] or hashlib.sha256(p.read_bytes()).hexdigest()!=r['sha256']:
  raise ValueError(p)
rel=Path('metadata/signed_lists')
rel.mkdir(parents=True, exist_ok=True)
for suite in ('jammy','jammy-updates','jammy-security'):
 root=Path('/var/lib/apt/lists')
 stem='mirrors.tuna.tsinghua.edu.cn_ubuntu-ports_dists_'+suite+'_'
 src=root/(stem+'InRelease')
 signed=rel/(suite+'.InRelease')
 if not signed.exists():shutil.copy2(src,signed)
 subprocess.run(['gpgv','--keyring','/usr/share/keyrings/ubuntu-archive-keyring.gpg',str(signed)],check=True)
 text=signed.read_text()
 for comp in ('main','universe'):
  index=rel/(suite+'.'+comp+'.Packages')
  if not index.exists():shutil.copy2(root/(stem+comp+'_binary-arm64_Packages'),index)
  b=index.read_bytes()
  digest=hashlib.sha256(b).hexdigest()
  if not re.search(r'^ '+digest+r' +'+str(len(b))+' '+comp+r'/binary-arm64/Packages$',text,re.M):raise ValueError(index)
  for chunk in b.split(b'\n\n'):
   name=re.search(rb'^Filename: (.+)$',chunk,re.M)
   if not name:continue
   name=name[1].decode()
   r=pending.get(name)
   if not r:continue
   fields=dict(line.split(': ',1) for line in chunk.decode().splitlines() if ': ' in line and not line.startswith(' '))
   if fields['SHA256']!=r['sha256'] or fields['Package']!=r['package'] or fields['Version']!=r['version'] or fields['Architecture'] not in ('arm64','all'):raise ValueError(name)
   validated[r['package']]=dict(suite=suite,component=comp,**r)
   pending.pop(name)
 if not pending:break
if pending:raise ValueError(list(pending))
Path('metadata/verified_packages.json').write_text(json.dumps(validated,indent=2,sort_keys=True)+'\n')
print('Verified signed archive chain and package hashes:',len(validated))
