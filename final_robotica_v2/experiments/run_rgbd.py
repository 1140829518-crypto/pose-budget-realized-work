from pathlib import Path
import argparse,subprocess,os
p=argparse.ArgumentParser();p.add_argument("--driver",type=Path,required=True);p.add_argument("--vocabulary",type=Path,required=True);p.add_argument("--camera",type=Path,required=True);p.add_argument("--dataset",type=Path,required=True);p.add_argument("--association",type=Path,required=True);p.add_argument("--output",type=Path,required=True);p.add_argument("--mode",choices=["OFF","COUNT_ONLY"],required=True);p.add_argument("--capture",action="store_true");a=p.parse_args();assert os.getuid()==998 and os.getgid()==998 and not os.getgroups(),"Frozen online driver requires its isolated uid998/gid998/no-groups profile."
assert a.output.resolve().parent==Path("/var/lib/bsrw/runs"),"Retain the original fixed output-root contract."
assert not a.output.exists(),"Native output guard creates the fresh run directory."
env={"PATH":"/usr/bin:/bin","LANG":"C","HOME":"/nonexistent"};env.update(ORB_SLAM2_REALIZED_WORK_MODE=a.mode,ORB_SLAM2_POSE_BUDGET_MODE="B10",ORB_SLAM2_SEMANTIC_MODE="0",ORB_SLAM2_OBJECT_MAP="0",BSRW_PILOT_OUTPUT_ROOT="/var/lib/bsrw/runs",ORB_SLAM2_OUTPUT_DIR=str(a.output.resolve()),BSRW_EXACT_SNAPSHOT="1" if a.capture else "0")
with (a.output.parent/(a.output.name+".launch.log")).open("x") as f:r=subprocess.run([str(a.driver.resolve()),str(a.vocabulary.resolve()),str(a.camera.resolve()),str(a.dataset.resolve()),str(a.association.resolve())],cwd=a.output.parent,env=env,stdout=f,stderr=f)
(a.output.parent/(a.output.name+".exit_code.txt")).write_text(str(r.returncode))
if r.returncode:raise SystemExit(r.returncode)
