"""Create Python bindings only for the dependencies of two Apollo v9.0.0 messages."""
import shutil, sys, tempfile, subprocess, re, runpy
from pathlib import Path

ROOT=Path(__file__).resolve().parent
def build(src):
    src=Path(src).resolve()
    visited=set()
    def add(name):
        if name in visited or name.startswith('google/protobuf/'):return
        if not name.startswith('modules/common_msgs/') or '..' in Path(name).parts:
            raise ValueError(name)
        visited.add(name)
        for dep in re.findall(r'^import\s+"([^"]+)"', (src/name).read_text(encoding='utf8'),re.M):
            add(dep)
    add('modules/common_msgs/map_msgs/map.proto')
    add('modules/common_msgs/planning_msgs/planning.proto')
    with tempfile.TemporaryDirectory() as tmp:
        subprocess.run(['protoc','-I.', '-I'+str(Path(shutil.which('protoc')).resolve().parents[1]/'include'),f'--python_out={tmp}',*sorted(visited)],cwd=src,check=True)
        sys.path.insert(0,tmp)
        runpy.run_path(str(ROOT/'apollo_io.py'),run_name='__main__')
if __name__=='__main__':
    if len(sys.argv)!=2:raise SystemExit('Give the root of Apollo v9.0.0 containing modules/common_msgs/')
    build(sys.argv[1])
