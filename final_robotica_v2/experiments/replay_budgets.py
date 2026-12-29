from pathlib import Path
import argparse,subprocess
p=argparse.ArgumentParser();p.add_argument("--tool",type=Path,required=True);p.add_argument("--fixtures",type=Path,required=True);p.add_argument("--output",type=Path,required=True);a=p.parse_args();files=sorted(set(a.fixtures.glob("*.fixture"))|set(a.fixtures.glob("*.txt")))
if not files:raise SystemExit("No supplied .txt/.fixture snapshots found; no replay performed")
a.output.mkdir(parents=True,exist_ok=False)
for f in files:
 for b in [1,3,5,10]:
  purpose="BRIDGE" if b==10 else "RESPONSE"
  with (a.output/(f.stem+"_B"+str(b)+".log")).open("x") as o:r=subprocess.run([str(a.tool.resolve()),str(f.resolve()),"COUNT_ONLY",str(b),purpose],stdout=o,stderr=o)
  if r.returncode:raise RuntimeError("Replay failure retained; no selective retry: "+f.name)
