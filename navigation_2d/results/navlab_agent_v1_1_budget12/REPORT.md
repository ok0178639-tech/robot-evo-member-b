# Stella NavLab Agent: actual simulator experiment

Bounded rule-based experiment agent; explicit hypotheses, simulator tools, staged validation and episodic memory. No LLM or source rewriting.

|Method|Final held-out composite loss|Unsafe cases|Contract misses|
|---|---:|---:|---:|
|fixed_global|140.452225|0|0|
|adaptive_search|174.459345|0|0|
|learned_search|116.495434|0|0|
|navlab_no_memory|124.375695|0|0|
|navlab_no_diagnosis|115.699604|0|0|
|navlab_agent|116.389475|0|0|

## Paired comparisons: full agent versus each control

|Control|Mean loss reduction|Wins/ties/losses|Task-cluster 95% interval|
|---|---:|---|---|
|fixed_global|24.062750|17/6/1|[22.70404875208333, 25.5708219125]|
|adaptive_search|58.069870|22/0/2|[34.14265314166668, 83.68486556458333]|
|learned_search|0.105959|9/11/4|[-3.21235359583333, 2.115354162500001]|
|navlab_no_memory|7.986220|13/10/1|[0.03892099583333508, 21.804300414583334]|
|navlab_no_diagnosis|-0.689871|1/21/2|[-2.069613768749999, 0.0]|

## Actual behavior and budget

```json
{
  "pilots": 226,
  "coverage_checks": 31,
  "independent_validations": 31,
  "confirmed_hypotheses": 31,
  "rejected_hypotheses": 195,
  "inconclusive_hypotheses": 0,
  "memory_informed_pilots": 226,
  "distinct_context_diagnoses": [
    "recovery_wait",
    "route_efficiency"
  ],
  "source_experiences": 159
}
```
```json
{
  "source_simulations_extra": 1328,
  "target_research_simulations": 8496,
  "target_simulations_per_episode": 59,
  "test_simulations": 1728,
  "demonstration_simulations": 16,
  "target_episodes": 144,
  "source_episodes": 16
}
```

Source learning is extra cost. Target tasks reset to INITIAL; targets do not learn from each other. Learned-search and all agent controls receive the same source search statistics; no-memory removes episodic memory only.
Every action uses four fresh simulations, including repeated guards. All candidates require a diagnostic pilot, complementary six-case development coverage and separate development validation before acceptance. Baselines use the same gate and rotate pilot cases.
Source test cases are absent. Target held-out tests run only after all target decisions finish; neither test scores nor release decisions feed memory or proposal generation.
Expected blackout safe stops are correct guard outcomes, not completed deliveries. Zero final failures does not imply all rejected experiments were safe.
A fixed finite hypothesis library, developer-written heuristic diagnosis and empirical memory are used. The agent does not invent arbitrary algorithms, understand arbitrary natural-language goals or modify its evaluator.
Mirrored seeded layouts are a limited 2D distribution, not evidence of physical robot or open-world generalization. Intervals cluster eight tasks and condition on the fixed search seeds.

## Release decision

```json
{
  "promoted": false,
  "active_method": "fixed_global",
  "rule": "Zero unsafe/misses and positive lower task-cluster interval against global and learned search",
  "note": "Finite benchmark gate; no claim of open-world validity."
}
```
