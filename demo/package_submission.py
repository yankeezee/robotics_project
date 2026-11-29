"""Create a checksummed, self-contained archive of versioned project artifacts."""
import argparse
from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path
import subprocess
import zipfile

REPO=Path(__file__).resolve().parents[1]


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',required=True,type=Path)
    args=parser.parse_args()
    output=args.output.resolve()
    if output.exists():
        parser.error('Refusing to overwrite an existing submission archive')
    listing=subprocess.check_output(['git','ls-files','--cached','--others','--exclude-standard','-z'],cwd=REPO)
    paths=sorted({p.decode('utf-8') for p in listing.split(b'\0') if p})
    files={}
    for name in paths:
        path=REPO/name
        if path.resolve()==output:
            continue
        if path.is_file():
            files[name]=hashlib.sha256(path.read_bytes()).hexdigest()
    meta=dict(created_utc=datetime.now(timezone.utc).isoformat(),
              git_commit=subprocess.check_output(['git','rev-parse','HEAD'],cwd=REPO,text=True).strip(),
              working_tree_status=subprocess.check_output(['git','status','--porcelain'],cwd=REPO,text=True),
              files=files,raw_policy='Ignored raw directories are omitted; published raw_logs.zip archives are included.')
    output.parent.mkdir(parents=True,exist_ok=True)
    with zipfile.ZipFile(output,'w',zipfile.ZIP_DEFLATED) as archive:
        for name,digest in files.items():
            payload=(REPO/name).read_bytes()
            if hashlib.sha256(payload).hexdigest()!=digest:
                raise RuntimeError('Source changed during packaging: '+name)
            archive.writestr('robotics_project/'+name,payload)
        archive.writestr('robotics_project/SUBMISSION_MANIFEST.json',json.dumps(meta,indent=2)+'\n')
    with zipfile.ZipFile(output) as archive:
        if archive.testzip() is not None:
            raise RuntimeError('Archive CRC check failed')
        for name,digest in files.items():
            if hashlib.sha256(archive.read('robotics_project/'+name)).hexdigest()!=digest:
                raise RuntimeError('Packaged file hash mismatch: '+name)
    result=dict(archive=str(output),files=len(files),size_bytes=output.stat().st_size,
                sha256=hashlib.sha256(output.read_bytes()).hexdigest(),crc_and_file_hashes_verified=True)
    output.with_suffix('.json').write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps(result,indent=2))


if __name__=='__main__':
    main()
