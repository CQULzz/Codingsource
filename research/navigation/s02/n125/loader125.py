"""N108 motion source bindings for a fresh offline interpreter. No former runner."""
from hashlib import sha256
from importlib.machinery import ModuleSpec
from pathlib import Path
import sys

W=Path('/mnt/data/lzz/Orin/workspace')
DIR=W/'research/navigation/s02/n125'
NS='research.navigation.s02.'
MAN='5025a6108a3eebf0567dee78a6ae296ca4b93f0e2c7487f33be5dd4a26bb850b'


def checked(path,h):
    if path.resolve()!=path or not path.is_file():raise ValueError('N125 source path')
    data=path.read_bytes()
    if sha256(data).hexdigest()!=h:raise ValueError('N125 source digest '+str(path))
    return data


class Source:
    def __init__(self,files):
        self.files=files;self.loaded={}
        self.pkgs=set()
        for name in files:
            parts=name.split('.')
            self.pkgs.update('.'.join(parts[:k]) for k in range(1,len(parts)))

    def find_spec(self,fullname,path=None,target=None):
        if fullname in self.files:return ModuleSpec(fullname,self,origin=str(self.files[fullname][0]))
        if fullname in self.pkgs:return ModuleSpec(fullname,None,is_package=True)
        if fullname.startswith('research.'):raise ImportError('N125 unsigned import '+fullname)
        return None

    def create_module(self,spec):return None

    def exec_module(self,module):
        path,h=self.files[module.__name__]
        module.__file__=str(path)
        self.loaded[module.__name__]=h
        exec(compile(checked(path,h),str(path),'exec',dont_inherit=True),module.__dict__)


def install():
    files={}
    raw=checked(W/'research/navigation/s02/n108/INPUTS.sha256',MAN)
    for line in raw.decode('ascii').splitlines():
        h,k=line.split('  ',1)
        if not k.endswith('.py') or k.startswith('research/scheduler/'):continue
        if not (k.startswith('research/navigation/s02/') or k in
                ('research/leader/s02/c73/prior.py','research/sim/s02/p56/port56.py')):
            raise ImportError('foreign path')
        name=k[:-3].replace('/','.')
        name=name.replace(NS+'n100.canonical.n82.',NS+'n82.')
        name=name.replace(NS+'n102.canonical.n95.',NS+'n95.')
        if name in files:raise ImportError('duplicate module')
        files[name]=W/k,h
    for line in (DIR/'CORE.sha256').read_text().splitlines():
        h,k=line.split('  ',1)
        if k in ('engine125.py','service125.py','trial125.py'):files[k[:-3]]=DIR/k,h
    if any(k in sys.modules for k in files):raise ImportError('unexpected preloaded source')
    gate=Source(files)
    sys.meta_path.insert(0,gate)
    return gate
