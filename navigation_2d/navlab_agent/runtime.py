"""Simulator tool adapter and budgeted pilot/coverage/validation state machine."""
from copy import deepcopy

from adaptive_search import (INITIAL, Searcher, acceptable, assessment_loss, digest,
                             fresh_model, simulator_settings)
from search_benchmark import evaluate_batch, make_case
from .controller import Researcher, empty_memory, select_pilot

METHODS = ('fixed_global', 'adaptive_search', 'learned_search',
           'navlab_no_memory', 'navlab_no_diagnosis', 'navlab_agent')


def aggregate(rows):
    return dict(unsafe_cases=sum(bool(r['unsafe_reasons']) for r in rows),
                misses=sum(r['miss'] for r in rows),
                cost=round(sum(r['cost'] for r in rows if not r['miss']), 9), cases=rows)


def subset(assessment, ids):
    lookup = {r['case_id']: r for r in assessment['cases']}
    return aggregate([lookup[i] for i in ids])


def nonregressing(trial, previous):
    if [r['case_id'] for r in trial['cases']] != [r['case_id'] for r in previous['cases']]:
        raise ValueError('Validation case mismatch')
    return (trial['unsafe_cases'] == 0
            and all(a['miss'] <= b['miss'] for a, b in zip(trial['cases'], previous['cases']))
            and assessment_loss(trial) <= assessment_loss(previous) + 1e-9)


def task(family, seed, label):
    # Layouts 0,1,2 are development; 3,4,5 remain sealed test layouts.
    design = [make_case(family, seed * 100 + i, i % 3, f'{label}/design/{i}') for i in range(6)]
    design.append(make_case(family, seed * 100 + 19, 0, f'{label}/design/blackout', guard=True))
    validation = [make_case(family, seed * 100 + 30 + i, i, f'{label}/validation/{i}') for i in range(3)]
    validation.append(make_case(family, seed * 100 + 39, 0, f'{label}/validation/blackout', guard=True))
    tests = [make_case(family, seed * 100 + 70 + i, i + 3, f'{label}/test/{i}') for i in range(3)]
    tests.append(make_case(family, seed * 100 + 79, 3, f'{label}/test/blackout', guard=True))
    return dict(task_id=label, family=family, development=dict(design=design, validation=validation), test=tests)


def episode(development, method, seed, budget, initial_memory=None, initial_search_model=None):
    """No test argument exists. Each action costs four fresh simulator executions.

    Initial assessment costs eleven executions (7 design + 4 validation) for all
    methods. Candidates cannot change the evaluator, cases, or safety constraints.
    """
    if set(development) != {'design', 'validation'}:
        raise ValueError('Research tool accepts development cases only')
    if method not in METHODS or budget < 1:
        raise ValueError('Invalid method or budget')
    design, validation = development['design'], development['validation']
    if len(design) != 7 or len(validation) != 4:
        raise ValueError('Invalid development pool sizes')
    is_agent = method.startswith('navlab_')
    researcher = Researcher(empty_memory() if method == 'navlab_no_memory' or not is_agent else initial_memory,
                            contextual=method != 'navlab_no_diagnosis')
    smethod = ('fixed_global' if method == 'fixed_global' else
               'adaptive_scratch' if method == 'adaptive_search' else 'learned_online')
    searcher = Searcher(smethod, seed, budget,
                       initial_search_model if smethod == 'learned_online' else fresh_model())
    current = dict(INITIAL)
    best_design, best_validation = evaluate_batch(design, current), evaluate_batch(validation, current)
    initial = dict(policy=deepcopy(current), design=deepcopy(best_design), validation=deepcopy(best_validation),
                   memory=deepcopy(researcher.memory), search_model=deepcopy(searcher.model))
    records, pending, proposals = [], None, 0
    checkpoints = {0: dict(current)}
    lookup = {c['case_id']: c for c in design}
    for slot in range(budget):
        before_memory = digest(researcher.memory)
        if pending is None:
            hypothesis = None
            candidate = None
            if is_agent:
                candidate, hypothesis = researcher.propose(current, best_design, slot)
            if candidate is None:
                candidate, proposal = searcher.propose(current, proposals)
            else:
                changed = [n for n in current if candidate[n] != current[n]]
                proposal = dict(stage='route_' + str(current['route_mode']), operator='coordinate',
                                changed_dimensions=changed, evaluated_policy=dict(candidate),
                                origin='diagnostic_hypothesis')
            selection = select_pilot(best_design, hypothesis['skill'] if hypothesis else None,
                                     proposals, contextual=is_agent and researcher.contextual)
            ids = selection['pilot']
            assessed = evaluate_batch([lookup[i] for i in ids], candidate)
            prior = subset(best_design, ids)
            passes = acceptable(assessed, prior)
            reward = searcher.feedback(proposal, prior, assessed, passes)
            record = dict(slot=slot, action='pilot', candidate=candidate,
                          hypothesis=deepcopy(hypothesis), case_selection=selection,
                          proposal=proposal, before=prior, assessment=assessed,
                          passed=passes, reward=reward)
            proposals += 1
            if passes:
                if hypothesis:
                    hypothesis['status'] = 'pilot_supported'
                pending = dict(candidate=candidate, selection=selection,
                    pilot=assessed, stage='coverage', hypothesis=hypothesis,
                    evidence=[dict(slot=slot, assessment_sha256=digest(assessed))])
            elif hypothesis:
                researcher.remember(hypothesis, prior, assessed, False,
                                    [dict(slot=slot, assessment_sha256=digest(assessed))])
        elif pending['stage'] == 'coverage':
            ids = pending['selection']['coverage']
            assessed = evaluate_batch([lookup[i] for i in ids], pending['candidate'])
            by_id = {r['case_id']: r for r in pending['pilot']['cases']}
            for row in assessed['cases']:
                if row['case_id'] in by_id and by_id[row['case_id']] != row:
                    raise ValueError('Guard replay disagrees')
                by_id[row['case_id']] = row
            combined = aggregate([by_id[c['case_id']] for c in design])
            passes = acceptable(combined, best_design)
            pending['evidence'].append(dict(slot=slot, assessment_sha256=digest(assessed)))
            record = dict(slot=slot, action='coverage', candidate=pending['candidate'],
                          case_ids=ids, assessment=assessed, combined_design=combined, passed=passes)
            if passes:
                pending.update(stage='validate', combined_design=combined)
                if pending['hypothesis']:
                    pending['hypothesis']['status'] = 'coverage_supported'
            else:
                if pending['hypothesis']:
                    researcher.remember(pending['hypothesis'], best_design, combined, False, pending['evidence'])
                pending = None
        else:
            assessed = evaluate_batch(validation, pending['candidate'])
            passes = nonregressing(assessed, best_validation)
            pending['evidence'].append(dict(slot=slot, assessment_sha256=digest(assessed)))
            record = dict(slot=slot, action='validate', candidate=pending['candidate'],
                          before=deepcopy(best_validation), assessment=assessed, passed=passes)
            if pending['hypothesis']:
                researcher.remember(pending['hypothesis'], best_design,
                    pending['combined_design'], passes, pending['evidence'])
            if passes:
                current = dict(pending['candidate'])
                best_design, best_validation = pending['combined_design'], assessed
            pending = None
        record.update(tool='simulator.evaluate_batch',
                      simulation_count=len(record['assessment']['cases']),
                      policy_after=dict(current), memory_before_sha256=before_memory,
                      memory_after_sha256=digest(researcher.memory),
                      search_model_after_sha256=digest(searcher.model))
        records.append(deepcopy(record))
        checkpoints[slot + 1] = dict(current)
    # Unfinished pilot/coverage is never promoted or remembered as a success.
    if pending and pending['hypothesis']:
        pending['hypothesis']['status'] = 'inconclusive_budget_exhausted'
    return dict(initial=initial, records=records, checkpoints=checkpoints,
        selected_policy=current, final_design=best_design, final_validation=best_validation,
        hypotheses=researcher.hypotheses, final_memory=researcher.memory,
        final_search_model=searcher.model, simulator_runs=11 + 4 * budget,
        pending_discarded=pending is not None, proposals=proposals,
        method=method, seed=seed, action_budget=budget,
        test_access=False, policy_changes_require_full_coverage_and_validation=True)
