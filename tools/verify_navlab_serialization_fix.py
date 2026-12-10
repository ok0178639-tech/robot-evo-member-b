"""Verify the format-only fix changed no experiment observation or decision."""
import hashlib
import json
from pathlib import Path
import zipfile

ROOT = Path(__file__).resolve().parents[1]


def main():
    archive = ROOT / 'revisions/navlab_initial_serialization_issue.zip'
    with zipfile.ZipFile(archive) as z:
        for name in ('controller.py', 'runtime.py'):
            path = 'navigation_2d/navlab_agent/' + name
            assert z.read(path) == (ROOT / path).read_bytes(), 'Decision logic changed'
        for budget in (12, 24):
            old = f'navigation_2d/results/navlab_agent_v1_budget{budget}/'
            new = ROOT / f'navigation_2d/results/navlab_agent_v1_1_budget{budget}'
            index = json.loads((new / 'episode_index.json').read_text(encoding='utf-8'))
            for entry in index:
                previous = json.loads(z.read(old + entry['path']))
                current = json.loads((new / entry['path']).read_text(encoding='utf-8'))
                assert previous == current, entry['identity']
            for name in ('summary.json', 'test_assessments.json', 'agent_behavior.json', 'accounting.json'):
                assert json.loads(z.read(old + name)) == json.loads((new / name).read_text(encoding='utf-8')), name
            result = dict(original_revision_archive_sha256=hashlib.sha256(archive.read_bytes()).hexdigest(),
                unchanged_research_episodes=len(index), all_original_decisions_and_observations_identical=True,
                held_out_results_identical=True, promotion_decision_unchanged=True,
                correction='Normalize integer checkpoint keys to their saved JSON string representation before indexing; no decision or evaluation rule changed.')
            (new / 'serialization_correction_verification.json').write_text(json.dumps(result, indent=2)+'\n', encoding='utf-8')
            print(budget, result)


if __name__ == '__main__':
    main()
