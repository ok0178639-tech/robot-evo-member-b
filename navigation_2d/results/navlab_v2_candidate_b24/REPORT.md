# Stella NavLab Agent: actual simulator experiment

Bounded rule-based experiment agent; explicit hypotheses, simulator tools, staged validation and episodic memory. No LLM or source rewriting.

|Method|Final held-out composite loss|Unsafe cases|Contract misses|
|---|---:|---:|---:|
|fixed_global|90.177449|0|0|
|adaptive_search|91.308513|0|0|
|learned_search|88.918557|0|0|
|navlab_no_memory|88.506355|0|0|
|navlab_no_diagnosis|88.434501|0|0|
|navlab_agent|88.505855|0|0|

## Paired comparisons: full agent versus each control

|Control|Mean loss reduction|Wins/ties/losses|Task-cluster 95% interval|
|---|---:|---|---|
|fixed_global|1.671593|11/11/2|[0.11481308749999877, 3.5550524458333332]|
|adaptive_search|2.802657|5/13/6|[-0.9216452520833354, 7.054191660416667]|
|learned_search|0.412701|4/14/6|[-2.8412325687500073, 4.242024575]|
|navlab_no_memory|0.000500|2/22/0|[0.0, 0.0015000000000000568]|
|navlab_no_diagnosis|-0.071355|2/19/3|[-0.4652907000000006, 0.2512268249999998]|

## Actual behavior and budget

```json
{
  "pilots": 471,
  "coverage_checks": 54,
  "independent_validations": 51,
  "confirmed_hypotheses": 48,
  "rejected_hypotheses": 417,
  "inconclusive_hypotheses": 6,
  "memory_informed_pilots": 471,
  "distinct_context_diagnoses": [
    "route_efficiency",
    "task_failure"
  ],
  "source_experiences": 194
}
```
```json
{
  "source_simulations_extra": 1328,
  "target_research_simulations": 15408,
  "target_simulations_per_episode": 107,
  "test_simulations": 1728,
  "demonstration_simulations": 16,
  "target_episodes": 144,
  "source_episodes": 16
}
```

Source learning is extra cost. Target tasks reset to INITIAL; targets do not learn from each other. Learned-search and all agent controls receive the same source search statistics; no-memory removes episodic memory only.
Every action uses four fresh simulations, including repeated guards. All candidates require a diagnostic pilot, complementary six-case development coverage and separate development validation before acceptance. ALL groups use the same gate and identical rotating pilot selection; diagnostic-ablation differences concern cost priors and state/context-conditioned retrieval only.
Source test cases are absent. Target held-out tests run only after all target decisions finish; neither test scores nor release decisions feed memory or proposal generation.
Expected blackout safe stops are correct guard outcomes, not completed deliveries. Zero final failures does not imply all rejected experiments were safe.
A fixed finite hypothesis library, cost-calibrated priors and state-conditioned experimental effects are used. Every group can select mission-level ordering, and every group pays for the same public-map route diagnostic in expanded-node cost. The agent does not invent arbitrary algorithms, understand arbitrary natural-language goals or modify its evaluator.
Mirrored seeded layouts are a limited 2D distribution, not evidence of physical robot or open-world generalization. Intervals cluster eight tasks and condition on the fixed search seeds.

## Release decision

```json
{
  "promoted": false,
  "active_method": "fixed_global",
  "rule": "Zero unsafe/misses and positive lower task-cluster interval against global search, learned search AND diagnostic ablation",
  "note": "Finite benchmark gate; no claim of open-world validity."
}
```
