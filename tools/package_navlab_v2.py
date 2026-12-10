"""Package the confirmed profile and preserve all earlier results."""
import argparse
import hashlib
import json
from pathlib import Path
from package_search_upgrade import package
from run_navlab_release import ROOT, validate_release

parser=argparse.ArgumentParser(description=__doc__)
parser.add_argument('--out',type=Path,required=True)
args=parser.parse_args()
certificate=validate_release()
package(args.out)
p=args.out.with_suffix('.manifest.json')
m=json.loads(p.read_text(encoding='utf-8'))
m['v2_release_validated']=True
m['approved_action_budget']=certificate['approved_action_budget']
m['release_certificate_sha256']=hashlib.sha256((ROOT/'navigation_2d/navlab_agent_v2/release.json').read_bytes()).hexdigest()
p.write_text(json.dumps(m,ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
print('Independent v2 release profile verified before packaging.')
