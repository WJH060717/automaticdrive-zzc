"""Compile the real Apollo path QP in isolation. Inputs are read-only."""
from pathlib import Path
import argparse,shutil,subprocess,tempfile,hashlib,json,difflib
import numpy as np
cli=argparse.ArgumentParser()
for k in ['apollo','osqp','out']:cli.add_argument(k,type=Path)
args=cli.parse_args()
out=args.out.resolve()
out.mkdir(parents=True,exist_ok=True)
base=Path('modules/planning/planning_base/math/piecewise_jerk')
here=Path(__file__).resolve().parent
def run(*cmd):subprocess.run(cmd,check=True,stdout=subprocess.DEVNULL)
with tempfile.TemporaryDirectory() as tmp:
    t=Path(tmp)
    src=t/base
    src.mkdir(parents=True)
    manifest={}
    for stem in ['piecewise_jerk_problem','piecewise_jerk_path_problem']:
        for ext in ['h','cc']:
            name=f'{stem}.{ext}'
            f=(args.apollo/base/name if (args.apollo/base).exists() else args.apollo/name)
            manifest[name]=hashlib.sha256(f.read_bytes()).hexdigest()
            shutil.copyfile(f,src/name)
    (out/'source_hashes.json').write_text(json.dumps(manifest,indent=2))
    # Replace only logging and the flag for OSQP verbosity outside CyberRT.
    log=t/'cyber/common/log.h'
    log.parent.mkdir(parents=True)
    log.write_text("""#pragma once
#include <cassert>
#include <iostream>
#define AERROR std::cerr
#define CHECK_EQ(a,b) assert((a)==(b))
#define CHECK_GE(a,b) assert((a)>=(b))
#define CHECK_NOTNULL(a) assert(a!=nullptr)
""")
    gf=src.parents[1]/'gflags/planning_gflags.h'
    gf.parent.mkdir(exist_ok=True)
    gf.write_text('#pragma once\ninline constexpr bool FLAGS_enable_osqp_debug=false;\n')
    srcq=t/'osqp-src'
    shutil.copytree(args.osqp,srcq)
    cm=srcq/'CMakeLists.txt'
    cm.write_text('\n'.join(s for s in cm.read_text().splitlines() if '(osqp_demo ' not in s))
    lib=t/'build'
    run('cmake','-S',srcq,'-B',lib,'-DENABLE_MKL_PARDISO=OFF','-DCMAKE_POLICY_VERSION_MINIMUM=3.5')
    run('cmake','--build',lib,'--target','osqpstatic','-j','3')
    (t/'osqp').symlink_to(srcq/'include',target_is_directory=True)
    file=src/'piecewise_jerk_path_problem.cc'
    orig=file.read_text()
    tag='  CHECK_EQ(value_index, num_of_nonzeros);'
    assert orig.count(tag)==1
    new=orig.replace(tag,"""  // Added for this experiment: smooth the approach and final alignment.
  for (int i=0; i<n; ++i) {
    const double edge = std::min(i,n-1-i)*delta_s_;
    const double ramp = std::max(0., 1.-edge/6.);
    columns[2*n+i][0].second += 18.*ramp*ramp/(scale_factor_[2]*scale_factor_[2]);
  }
"""+tag)
    (out/'terminal.patch').write_text(''.join(difflib.unified_diff(orig.splitlines(True),new.splitlines(True),'a/'+str(base/file.name),'b/'+str(base/file.name))))
    for name,text in [('stock',orig),('taper',new)]:
        file.write_text(text)
        run('g++','-std=c++17','-O2','-include','bits/stdc++.h','-I'+tmp,'-I'+str(srcq/'include'),
            here/'corridor.cc',*sorted(src.glob('*.cc')),lib/'out/libosqp.a','-ldl','-lm','-o',t/name)
        with (out/(name+'.csv')).open('w') as dst:subprocess.run([t/name],stdout=dst,check=True)
        a=np.loadtxt(out/(name+'.csv'),delimiter=',',skiprows=1)
        assert a.shape==(85,6) and np.isfinite(a).all()
        print(name,'max |ddl|',max(abs(a[:,4])),'tracking MAE',np.mean(abs(a[:,2]+a[:,5])))
