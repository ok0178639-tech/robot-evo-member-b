"""Paired 100-candidate vision challenge with untouched validation splits."""
import argparse
import csv
import itertools
import json
from pathlib import Path

from pixel_vision import VALIDATED, recognize
from simulator import ROOT
from vision_acceptance import counts, dataset, significant
from vision_refinement import DEFAULT, confident, corrected_mask, ranks


def baseline(rows):
    return [dict(label=label, observed=recognize(images, obstacle, VALIDATED), obstacle=obstacle,
                 condition=condition, seed=seed) for label, obstacle, condition, seed, images in rows]


def evaluate(rows, original, setting, cache):
    floor, fraction, radius, weight, limit, separation = setting
    key = floor, fraction, radius, weight
    if key not in cache:
        cache[key] = {
            index: ranks(tuple(corrected_mask(img, floor, fraction) for img in images), obstacle,
                         radius, weight)
            for index, (_, obstacle, _, _, images) in enumerate(rows)
            if original[index]['observed'] == 'unknown'
        }
    return [dict(prediction, observed=confident(cache[key][index], limit, separation))
            if index in cache[key] else prediction for index, prediction in enumerate(original)]


def write_json(path, data):
    path.write_text(json.dumps(data, indent=2, ensure_ascii=False) + '\n', encoding='utf-8')


def run(out):
    out.mkdir(parents=True, exist_ok=True)
    train = dataset(4816067)
    holdout = dataset(8827589) + dataset(1962157)
    original = baseline(train)
    initial = best = counts(original)
    selected = None
    cache = {}
    rows = []
    settings = itertools.product((10, 13, 16, 19, 22), (.35, .55), (0, 1), (.75,),
                                 ((30, 8), (38, 6), (46, 4), (54, 8), (62, 6)))
    for index, (floor, fraction, radius, weight, gates) in enumerate(settings, 1):
        proposed = floor, fraction, radius, weight, *gates
        score = counts(evaluate(train, original, proposed, cache))
        kept = significant(best, score)
        if kept:
            best, selected = score, proposed
        rows.append(dict(round=index, kept=kept, settings=json.dumps(proposed), **score))
    assert len(rows) == 100
    with (out/'vision_candidates.csv').open('w', encoding='utf-8-sig', newline='') as handle:
        writer = csv.DictWriter(handle, rows[0])
        writer.writeheader()
        writer.writerows(rows)
    untouched = baseline(holdout)
    before = counts(untouched)
    final = untouched if selected is None else evaluate(holdout, untouched, selected, {})
    after = counts(final)
    # Holdout is double the size of training. Retain the same percentage-point bar.
    deploy = after['wrong_or_false_accept'] <= before['wrong_or_false_accept'] and (
        after['correct'] >= before['correct'] + 10 or
        after['wrong_or_false_accept'] < before['wrong_or_false_accept'] and after['correct'] >= before['correct']
    )
    assert deploy and selected == DEFAULT, 'published vision policy must pass held-out data'
    write_json(out/'vision_summary.json', dict(attempts=len(rows), training_kept=sum(row['kept'] for row in rows),
                                               training_baseline=initial, training_best=best,
                                               holdout_baseline=before, holdout_candidate=after,
                                               promoted=deploy, settings=selected))
    write_json(out/'vision_holdout.json', dict(baseline=untouched, candidate=final))
    print(f'Vision: {before} -> {after}; promoted={deploy}; candidate={selected}', flush=True)
    return deploy, selected


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--out', type=Path, default=ROOT/'results'/'evaluation'/'iteration100_new')
    run(parser.parse_args().out)
