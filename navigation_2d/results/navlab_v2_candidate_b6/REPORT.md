# Stella NavLab Agent: actual simulator experiment

Bounded rule-based experiment agent; explicit hypotheses, simulator tools, staged validation and episodic memory. No LLM or source rewriting.

|Method|Final held-out composite loss|Unsafe cases|Contract misses|
|---|---:|---:|---:|
|fixed_global|375078.509795|0|9|
|adaptive_search|416786.049513|0|10|
|learned_search|500088.581180|0|12|
|navlab_no_memory|88.597057|0|0|
|navlab_no_diagnosis|127.665657|0|0|
|navlab_agent|95.992098|0|0|

## Paired comparisons: full agent versus each control

|Control|Mean loss reduction|Wins/ties/losses|Task-cluster 95% interval|
|---|---:|---|---|
|fixed_global|374982.517697|13/9/2|[124990.0771645875, 749961.8696406708]|
|adaptive_search|416690.057415|21/2/1|[125024.40020029791, 750009.004994877]|
|learned_search|499992.589082|10/14/0|[125000.16525793541, 874983.9695479542]|
|navlab_no_memory|-7.395041|0/21/3|[-22.185124162500003, 0.0]|
|navlab_no_diagnosis|31.673559|9/15/0|[8.602599337500001, 62.81090173125]|

## Actual behavior and budget

```json
{
  "pilots": 60,
  "coverage_checks": 42,
  "independent_validations": 42,
  "confirmed_hypotheses": 39,
  "rejected_hypotheses": 21,
  "inconclusive_hypotheses": 0,
  "memory_informed_pilots": 60,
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
  "target_research_simulations": 5040,
  "target_simulations_per_episode": 35,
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
  "promoted": true,
  "active_method": "navlab_agent",
  "rule": "Zero unsafe/misses and positive lower task-cluster interval against global search, learned search AND diagnostic ablation",
  "note": "Finite benchmark gate; no claim of open-world validity."
}
```
