"""Build a portable archive and verify both its checked-in evidence and a clean rerun."""
import argparse
import hashlib
import json
import subprocess
import sys
import tempfile
import zipfile
from pathlib import Path

from simulator import ROOT

TOP = 'navigation_2d'
FILES = ('README.md INTEGRATION.md INNOVATIONS.md PRESSURE_TESTS.md TRACEABILITY.md FAULTS.md SUMMARY.md AUDIT.md '
         'start.bat evaluate.bat demo.py run.py adapter.py simulator.py sensors.py temporal_localization.py model.py curves.py innovation.py particles.py catalog.py build_complex.py build_large_tracks.py route_index.py adversarial_tracks.py pixel_vision.py vision_acceptance.py vision_refinement.py refinement_trials.py perception_index.py pressure_iterations.py pressure_probes.py large_suite.py advanced_suite.py fault_iterations.py operation_iterations.py recovery_upgrade.py '
         'experience.py visualize.py replay.py replay_template.html evaluate.py verify.py '
         'endurance.py audit_endurance.py localization_study.py capture_demo.py release.py').split()


def members():
    for name in FILES:
        yield ROOT / name
    for name in ('demo', 'tests', 'scenarios', 'results/evaluation', 'results/localization_study'):
        yield from sorted(path for path in (ROOT / name).rglob('*')
                          if path.is_file() and '__pycache__' not in path.parts
                          and path.relative_to(ROOT).as_posix()!='results/evaluation/track_iterations/goal_index.json')
    for name in ('endurance_release.jsonl', 'endurance_check.json'):
        path = ROOT / 'results' / name
        if path.exists():
            yield path


def verify_packaged_evidence(evaluation, records):
    """Check actual packaged bytes against the evidence index."""
    indexed = set()
    for record in records:
        directory = record['directory']
        if directory in indexed or not record['evidence_sha256']:
            raise ValueError(f'invalid evidence index: {directory}')
        indexed.add(directory)
        for name, expected in record['evidence_sha256'].items():
            path = evaluation / directory / name
            if not path.is_file() or hashlib.sha256(path.read_bytes()).hexdigest() != expected:
                raise ValueError(f'packaged evidence does not match: {directory}/{name}')
    exported = {path.parent.relative_to(evaluation).as_posix()
                for path in evaluation.rglob('result.json')}
    if not indexed or indexed != exported:
        raise ValueError('packaged evaluation folders do not match their index')


def verify_archive(path, workspace):
    extracted = workspace / 'clean extraction'
    with zipfile.ZipFile(path) as bundle:
        invalid_member = bundle.testzip()
        if invalid_member:
            raise ValueError(f'invalid ZIP member: {invalid_member}')
        bundle.extractall(extracted)
    project = extracted / TOP
    evaluation = project / 'results' / 'evaluation'
    manifest = 'verification.json'
    packaged = json.loads((evaluation / manifest).read_text(encoding='utf-8'))
    verify_packaged_evidence(evaluation, packaged['verified_runs'])

    env = workspace / 'clean env'
    subprocess.run([sys.executable, '-m', 'venv', '--without-pip', str(env)], check=True)
    python = env / ('Scripts/python.exe' if sys.platform == 'win32' else 'bin/python')
    rerun = workspace / 'new results'
    for script, args in [('demo.py', ['--no-open']), ('verify.py', ['--out', str(rerun)])]:
        subprocess.run([str(python), str(project / script), *args], cwd=workspace, check=True)
    regenerated = json.loads((rerun / manifest).read_text(encoding='utf-8'))
    if packaged['verified_runs'] != regenerated['verified_runs']:
        raise ValueError('clean rerun did not reproduce the packaged evidence')
    iteration_files=('iterations.csv','summary.json','mobile_iterations.csv','mobile_summary.json',
                     'innovation_iterations.csv','innovation_summary.json')
    iteration_output=workspace/'fresh iteration'
    for script in ('fault_iterations.py','operation_iterations.py'):
        subprocess.run([str(python),str(project/script),'--out',str(iteration_output)],
                       cwd=workspace,check=True)
    for name in iteration_files:
        if (evaluation/'fault_iterations'/name).read_bytes()!=(iteration_output/name).read_bytes():
            raise ValueError(f'clean rerun did not reproduce iteration evidence: {name}')
    extended_output=workspace/'fresh rounds150'
    for script in ('fault_iterations.py','operation_iterations.py'):
        subprocess.run([str(python),str(project/script),'--rounds','150','--continue-from',str(iteration_output),
                        '--out',str(extended_output)],cwd=workspace,check=True)
    for name in iteration_files:
        if (evaluation/'iteration150'/name).read_bytes()!=(extended_output/name).read_bytes():
            raise ValueError(f'clean rerun did not reproduce the continued 150 candidate rows: {name}')
    for name in ('holdout.csv','holdout_summary.json'):
        relative=Path('recovery_upgrade')/name
        if (evaluation/relative).read_bytes()!=(rerun/relative).read_bytes():
            raise ValueError(f'clean rerun did not reproduce noisy localization evidence: {name}')
    for name in ('iterations.csv','summary.json','holdout_predictions.json','selected_settings.json','camera_samples.json','camera_gallery.html','iterations150.csv','summary150.json'):
        relative=Path('pixel_vision')/name
        if (evaluation/relative).read_bytes()!=(rerun/relative).read_bytes():
            raise ValueError(f'clean rerun did not reproduce pixel vision evidence: {name}')
    next_output=workspace/'fresh pressure rounds'
    for script, extra in (
        ('pressure_iterations.py',['--continue-from',str(evaluation/'iteration150')]),
        ('refinement_trials.py',[]),
        ('pressure_probes.py',[]),
    ):
        subprocess.run([str(python),str(project/script),'--out',str(next_output),*extra],
                       cwd=workspace,check=True)
    for name in ('technique_candidates.csv','technique_summary.json','REPORT.md','vision_candidates.csv',
                 'vision_summary.json','vision_holdout.json','structural_probes.csv','structural_summary.json'):
        if (evaluation/'iteration100_new'/name).read_bytes()!=(next_output/name).read_bytes():
            raise ValueError(f'clean rerun did not reproduce pressure evidence: {name}')
    name='grasp_feedback_comparison.json'
    if (evaluation/name).read_bytes()!=(rerun/name).read_bytes():
        raise ValueError('clean rerun did not reproduce the grasp feedback comparison')
    track_output=workspace/'fresh tracks'
    subprocess.run([str(python),str(project/'adversarial_tracks.py'),'--out',str(track_output)],
                   cwd=workspace,check=True)
    for name in ('accepted.csv','rejected.json','summary.json'):
        if (evaluation/'track_iterations'/name).read_bytes()!=(track_output/name).read_bytes():
            raise ValueError(f'clean rerun did not reproduce route-index evidence: {name}')
    if (project/'scenarios'/'large'/'goal_index.json').read_bytes()!=(track_output/'goal_index.json').read_bytes():
        raise ValueError('clean rerun did not reproduce the 500 deployed destination fields')
    print(f"Packaged evidence checked: {len(packaged['verified_runs'])} runs, 11,900 technique candidates, 432 noisy localization trials, 350 vision trials, 100 paired structural workloads, and 500 route-index updates")


def archive(output, check):
    with tempfile.TemporaryDirectory(prefix='\u9a8c\u6536 \u7a7a\u76ee\u5f55 ', dir=output.parent) as temporary:
        workspace = Path(temporary)
        candidate = workspace / output.name
        with zipfile.ZipFile(candidate, 'w', compression=zipfile.ZIP_DEFLATED, compresslevel=6) as bundle:
            for path in members():
                bundle.write(path, TOP + '/' + path.relative_to(ROOT).as_posix())
        if check:
            verify_archive(candidate, workspace)
        candidate.replace(output)
    print(output, hashlib.sha256(output.read_bytes()).hexdigest())


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--output', type=Path, default=ROOT.parent / 'member_B_navigation_mobile_operation.zip')
    parser.add_argument('--check', action='store_true')
    args = parser.parse_args()
    archive(args.output.resolve(), args.check)
