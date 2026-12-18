from pathlib import Path
import re
prefix=Path('sysroot/usr').resolve()
for f in prefix.rglob('*.pc'):
 s=f.read_text()
 t=re.sub(r'(?m)^prefix="?/usr"?$',r'prefix='+str(prefix),s)
 if t!=s:f.write_text(t)
p=prefix/'lib/aarch64-linux-gnu/cmake/sdformat9/sdformat9-config.cmake'
s=p.read_text()
for var in ['SDFormat_INCLUDE_DIRS','SDFormat_LIBRARY_DIRS','SDFormat_CFLAGS','SDFormat_LDFLAGS']:
 s=re.sub(r'(list\(APPEND '+var+r' "(?:-[IL])?)/usr/',r'\1'+str(prefix)+'/',s)
if p.read_text()!=s:p.write_text(s)
# Development packages ship relative links whose runtime files may already be installed on this host.
import os,json
rewrite={}
for link in (prefix/'lib/aarch64-linux-gnu').rglob('*'):
 if not link.is_symlink() or link.exists():continue
 target=link.parent/os.readlink(link)
 host=Path('/usr')/target.relative_to(prefix)
 if host.is_file() and target.parent.resolve().is_relative_to(prefix):
  target.symlink_to(host)
  rewrite[str(target.relative_to(prefix))]=str(host)
if rewrite:Path('metadata/host_links.json').write_text(json.dumps(rewrite,indent=2)+'\n')
