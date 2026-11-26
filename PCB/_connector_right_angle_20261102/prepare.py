from pathlib import Path
import shutil,json,hashlib,importlib.util,subprocess
HERE=Path(__file__).resolve().parent
ROOT=HERE.parent.parent
MAIN=ROOT/'PCB/AMR_Power_Safety_A/AMR_Power_Safety_A'
assert not list(MAIN.glob('*.lck')),'Editor lock present'
ext={'.kicad_sch','.kicad_pcb','.kicad_pro','.kicad_dru','.kicad_sym'}
files=[p for p in MAIN.iterdir() if p.is_file() and (p.suffix in ext or p.name in ('fp-lib-table','sym-lib-table'))]
for p in MAIN.iterdir():
    if p.is_dir() and (p.suffix=='.pretty' or p.name=='3dmodels'):
        files+=list(q for q in p.rglob('*') if q.is_file())
assert not (HERE/'baseline-hashes.json').exists(),'Baseline exists; never overwrite'
hashes={}
for p in files:
    rel=p.relative_to(MAIN);dst=HERE/'backup'/rel
    dst.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(p,dst)
    digest=hashlib.sha256(p.read_bytes()).hexdigest()
    assert hashlib.sha256(dst.read_bytes()).hexdigest()==digest
    hashes[str(rel)]=digest
    trial=HERE/'working-copy'/rel;trial.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(p,trial)
(HERE/'baseline-hashes.json').write_text(json.dumps(hashes,indent=2)+'\n')
spec=importlib.util.spec_from_file_location('b',ROOT/'PCB/_cost_migration_20261030/audit-board-preservation.py')
b=importlib.util.module_from_spec(spec);spec.loader.exec_module(b)
snap=b.snapshot(MAIN/'AMR_Power_Safety_A.kicad_pcb')
(HERE/'board-before-snapshot.json').write_text(json.dumps(snap,indent=2)+'\n')
result=subprocess.run(['git','-c','safe.directory=D:/Kartik/Projects/AMR','status','--short','--untracked-files=all'],cwd=ROOT,capture_output=True,text=True)
(HERE/'git-status-before.txt').write_text(result.stdout+result.stderr)
print(json.dumps({'backup_files':len(hashes),'board_sha256':snap['sha256'],'footprints':snap['footprint_count'],'tracks_and_vias':sum(isinstance(n,list) and n[0] in ('segment','arc','via') for n in snap['nonfootprint_tree']),'target_poses':{r:snap['footprints'][r]['at'] for r in ('J8','J10')}},indent=2))
