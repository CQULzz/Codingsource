"""Re-extract the pinned Ubuntu runtime dependencies locally without apt install."""
from pathlib import Path
import json,os,subprocess,sys
os.chdir(Path(__file__).resolve().parent)
subprocess.run([sys.executable,'-IBS','verify_packages.py'],check=True)
for r in json.loads(Path('metadata/verified_packages.json').read_text()).values():
 subprocess.run(['dpkg-deb','-x',str(Path('packages')/Path(r['filename']).name),'sysroot'],check=True)
subprocess.run([sys.executable,'-IBS','deps_relocate.py'],check=True)
