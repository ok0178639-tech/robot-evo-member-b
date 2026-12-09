"""Optional plotting helper; experiment and audit themselves need only stdlib."""
import argparse
import json
from pathlib import Path
import statistics

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt


def plot(folder):
    folder = Path(folder)
    summary = json.loads((folder / 'summary.json').read_text(encoding='utf-8'))
    rows = json.loads((folder / 'test_assessments.json').read_text(encoding='utf-8'))
    names = {'fixed_global': 'Fixed global', 'fixed_mixture': 'Fixed mixture',
             'adaptive_scratch': 'Adaptive, fresh', 'learned_frozen': 'Learned, frozen',
             'learned_online': 'Learned + online'}
    colors = ['#64748b', '#94a3b8', '#7c3aed', '#0891b2', '#0f766e']
    fig, axes = plt.subplots(1, 2, figsize=(12, 4.4), layout='constrained')
    for (method, label), color in zip(names.items(), colors):
        points = []
        for checkpoint in sorted({r['checkpoint'] for r in rows}):
            subset = [r['assessment'] for r in rows if r['method'] == method and r['checkpoint'] == checkpoint]
            losses = [r['unsafe_cases'] * 1e9 + r['misses'] * 1e6 + r['cost'] for r in subset]
            points.append((checkpoint, statistics.fmean(losses)))
        axes[0].plot(*zip(*points), marker='o', color=color, label=label, linewidth=1.8)
    if max(a['mean_test_loss'] for a in summary['methods'].values()) > 5000:
        axes[0].set_yscale('log')
    axes[0].set(xlabel='Candidate budget used', ylabel='Mean held-out test loss (lower is better)',
                title='Matched target-task search budgets')
    axes[0].grid(alpha=.2)
    axes[0].legend(fontsize=8)
    operators = ['global', 'coordinate', 'local']
    contexts = list(summary['operator_probabilities_before'])
    ticks, labels = [], []
    for i, stage in enumerate(contexts):
        for j, op in enumerate(operators):
            center = i * 4 + j
            ticks.append(center)
            labels.append(op.title() + '\n' + stage.replace('route_', 'Route '))
            old = summary['operator_probabilities_before'][stage][op]
            new = summary['operator_probabilities_after'][stage][op]
            axes[1].bar(center - .18, old, width=.36, color='#cbd5e1', label='Initial method' if center == 0 else None)
            axes[1].bar(center + .18, new, width=.36, color='#0f766e', label='After source feedback' if center == 0 else None)
    axes[1].set_xticks(ticks, labels, fontsize=7, rotation=25)
    axes[1].set(ylim=(0, 1), ylabel='Proposal probability', title='The search method itself changes')
    axes[1].legend(fontsize=8)
    axes[1].grid(axis='y', alpha=.2)
    fig.suptitle('Bounded feedback-adaptive search in the 2D robot simulator', fontsize=13)
    fig.savefig(folder / 'search_method_comparison.png', dpi=180)
    fig.savefig(folder / 'search_method_comparison.pdf')
    plt.close(fig)
    if 'value_probabilities_after' in summary:
        fig, axes = plt.subplots(4, 2, figsize=(11, 10), layout='constrained')
        for ax, (dimension, after) in zip(axes.flat, summary['value_probabilities_after'].items()):
            before = summary['value_probabilities_before'][dimension]
            keys = list(after)
            xs = list(range(len(keys)))
            ax.bar([x - .17 for x in xs], [before[k] for k in keys], width=.34, color='#cbd5e1', label='Initial')
            ax.bar([x + .17 for x in xs], [after[k] for k in keys], width=.34, color='#0f766e', label='Learned')
            ax.set_xticks(xs, [str(json.loads(k)) for k in keys], fontsize=8)
            ax.set(title=dimension, ylim=(0, 1), ylabel='Proposal probability')
            ax.legend(fontsize=7)
        fig.suptitle('Proposal-value distributions learned from source-task experiments', fontsize=13)
        fig.savefig(folder / 'search_value_distributions.png', dpi=160)
        plt.close(fig)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder', type=Path)
    plot(parser.parse_args().folder)
