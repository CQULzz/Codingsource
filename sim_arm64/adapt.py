from pathlib import Path
import re
for f in Path('sysroot/usr').rglob('*.pc'):
 s=f.read_text()
 t=re.sub(r'(?m)^prefix=/usr$',r'prefix='+str(Path('sysroot/usr').resolve()),s)
 if t!=s:f.write_text(t)
def change(f,fn):
 p=Path('src/gazebo')/f
 orig=Path('metadata/before')/f
 orig.parent.mkdir(parents=True,exist_ok=True)
 if not orig.exists():orig.write_bytes(p.read_bytes())
 text=fn(orig.read_text())
 if text!=p.read_text():p.write_text(text)
def top(s):
 for k in ['tools','plugins','interfaces']:
  s=s.replace('    add_subdirectory('+k+')','    # Server-only build, no '+k)
 s=s.replace('    add_subdirectory(test EXCLUDE_FROM_ALL)','    # Server build only')
 s=s.replace('    gazebo_gui\n', '')
 return s
def core(s):
 s=s.replace('add_subdirectory(gui)','').replace('add_subdirectory(test)','').replace('add_dependencies(gazebo_gui gazebo_msgs)','')
 s=s[:s.index('gz_add_executable(gazebo gazebo_main.cc)')]+s[s.index('gz_add_library(libgazebo Server.cc'):]
 return s+"""
# Host-only build acceleration. No sensor or controller changed.
target_precompile_headers(gazebo_common PRIVATE <boost/thread.hpp> <boost/filesystem.hpp> <sdf/sdf.hh> <ignition/math.hh>)
target_precompile_headers(gazebo_msgs PRIVATE <google/protobuf/message.h> <boost/shared_ptr.hpp> <gazebo/msgs/MsgFactory.hh>)
foreach(t gazebo_physics gazebo_transport gazebo_sensors gazebo_rendering gazebo_util libgazebo)
 target_precompile_headers(${t} PRIVATE <boost/thread.hpp> <sdf/sdf.hh> <gazebo/msgs/msgs.hh> <gazebo/transport/transport.hh>)
endforeach()
"""
change('CMakeLists.txt',top)
change('gazebo/CMakeLists.txt',core)
