"""Package tracked bytes and verify that frozen experiments bind those bytes."""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import zipfile


ROOT = Path(__file__).resolve().parents[1]


def package(destination):
    entries = subprocess.check_output(
        ['git', 'ls-files', '--stage', '-z'], cwd=ROOT).split(b'\0')
    files = {}
    for entry in entries:
        if not entry:
            continue
        metadata, raw_name = entry.split(b'\t', 1)
        mode, staged_hash, stage = metadata.split()
        name = raw_name.decode('utf-8')
        if stage != b'0' or mode not in (b'100644', b'100755'):
            raise ValueError('Non-regular or conflicted file: ' + name)
        data = (ROOT / name).read_bytes()
        blob = b'blob ' + str(len(data)).encode() + b'\0' + data
        if hashlib.sha1(blob).hexdigest().encode() != staged_hash:
            raise ValueError('Working bytes differ from staged bytes: ' + name)
        files[name] = hashlib.sha256(data).hexdigest()

    source_sets = [
        ('search_method_improvement_v1', 'revisions/search_v1/navigation_2d'),
        ('search_method_improvement_v2', 'revisions/search_v2/navigation_2d'),
        ('search_method_improvement_v2_budget16', 'revisions/search_v2/navigation_2d'),
        ('search_method_improvement_v3', 'navigation_2d'),
        ('search_method_improvement_v3_budget16', 'navigation_2d'),
    ]
    hash_checks = 0
    for run, source in source_sets:
        manifest_name = f'navigation_2d/results/{run}/manifest.json'
        manifest = json.loads((ROOT / manifest_name).read_text(encoding='utf-8'))
        for name, expected in manifest['source_hashes'].items():
            key = f'{source}/{name}'
            if files.get(key) != expected:
                raise ValueError('Audited source mismatch: ' + key)
            hash_checks += 1
    for run in ('search_method_improvement_v3', 'search_method_improvement_v3_budget16'):
        folder = ROOT / 'navigation_2d/results' / run
        audit = json.loads((folder / 'independent_replay_audit.json').read_text())
        if not all(v for v in audit.values() if isinstance(v, bool)):
            raise ValueError('Incomplete replay audit: ' + run)
        negatives = json.loads((folder / 'negative_evidence_checks.json').read_text())
        if len(negatives) != 3 or not all(row['rejected'] for row in negatives):
            raise ValueError('Incomplete negative checks: ' + run)

    for budget in (12, 24):
        run = f'navlab_agent_v1_1_budget{budget}'
        folder = ROOT / 'navigation_2d/results' / run
        manifest = json.loads((folder / 'manifest.json').read_text(encoding='utf-8'))
        for kind, hashes in manifest['source_hashes'].items():
            prefix = 'navigation_2d/' + ('navlab_agent/' if kind == 'agent' else '')
            for name, expected in hashes.items():
                if files.get(prefix + name) != expected:
                    raise ValueError('Agent source differs from actual experiment: ' + prefix + name)
                hash_checks += 1
        audit = json.loads((folder / 'independent_replay_audit.json').read_text())
        if not all(v for v in audit.values() if isinstance(v, bool)):
            raise ValueError('Incomplete research replay: ' + run)
        negatives = json.loads((folder / 'negative_evidence_checks.json').read_text())
        if len(negatives) != 3 or not all(r['rejected'] for r in negatives):
            raise ValueError('Incomplete research negative checks: ' + run)
    chain = json.loads((ROOT / 'navigation_2d/results/navlab_agent_continuation_v1_1/chain_verification.json').read_text())
    if not chain['memory_and_search_statistics_chain_match']:
        raise ValueError('Incomplete experience continuation')

    destination = Path(destination).resolve()
    if destination == ROOT or ROOT in destination.parents:
        raise ValueError('Write the package outside the repository')
    destination.parent.mkdir(parents=True, exist_ok=True)
    if destination.exists():
        raise FileExistsError(destination)
    with zipfile.ZipFile(destination, 'x', zipfile.ZIP_DEFLATED) as archive:
        for name in sorted(files):
            archive.write(ROOT / name, name)
    with zipfile.ZipFile(destination) as archive:
        if archive.testzip() is not None:
            raise ValueError('ZIP integrity failure')
        for name, expected in files.items():
            if hashlib.sha256(archive.read(name)).hexdigest() != expected:
                raise ValueError('Packaged bytes differ: ' + name)
    result = {
        'archive': destination.name,
        'sha256': hashlib.sha256(destination.read_bytes()).hexdigest(),
        'bytes': destination.stat().st_size,
        'tracked_files': len(files),
        'audited_source_hash_checks': hash_checks,
        'all_staged_and_packaged_bytes_match': True,
        'files_sha256': files,
    }
    destination.with_suffix('.manifest.json').write_text(
        json.dumps(result, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
    print(json.dumps({k: v for k, v in result.items() if k != 'files_sha256'}, indent=2))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', required=True)
    package(parser.parse_args().out)
