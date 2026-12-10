# Stella NavLab Agent: actual simulator experiment

Bounded rule-based experiment agent; explicit hypotheses, simulator tools, staged validation and episodic memory. No LLM or source rewriting.

|Method|Final held-out composite loss|Unsafe cases|Contract misses|
|---|---:|---:|---:|
|fixed_global|90.474911|0|0|
|adaptive_search|41773.889843|0|1|
|learned_search|95.598697|0|0|
|navlab_no_memory|88.464734|0|0|
|navlab_no_diagnosis|88.597057|0|0|
|navlab_agent|88.464734|0|0|

## Paired comparisons: full agent versus each control

|Control|Mean loss reduction|Wins/ties/losses|Task-cluster 95% interval|
|---|---:|---|---|
|fixed_global|2.010177|10/11/3|[0.5714781104166669, 3.736407652083333]|
|adaptive_search|41685.425109|16/5/3|[16.583632291666664, 125011.34485577083]|
|learned_search|7.133963|5/14/5|[-0.11020434791666686, 20.99726642916666]|
|navlab_no_memory|0.000000|0/24/0|[0.0, 0.0]|
|navlab_no_diagnosis|0.132322|3/21/0|[0.0, 0.39696697500000155]|

## Actual behavior and budget

```json
{
  "pilots": 189,
  "coverage_checks": 51,
  "independent_validations": 48,
  "confirmed_hypotheses": 45,
  "rejected_hypotheses": 144,
  "inconclusive_hypotheses": 0,
  "memory_informed_pilots": 189,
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
  "target_research_simulations": 8496,
  "target_simulations_per_episode": 59,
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
