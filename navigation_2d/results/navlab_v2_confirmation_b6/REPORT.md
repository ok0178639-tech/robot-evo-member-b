# Stella NavLab Agent: actual simulator experiment

Bounded rule-based experiment agent; explicit hypotheses, simulator tools, staged validation and episodic memory. No LLM or source rewriting.

|Method|Final held-out composite loss|Unsafe cases|Contract misses|
|---|---:|---:|---:|
|fixed_global|375116.348407|0|9|
|adaptive_search|750098.252076|0|18|
|learned_search|375096.941250|0|9|
|navlab_no_memory|82.220969|0|0|
|navlab_no_diagnosis|119.240613|0|0|
|navlab_agent|82.094742|0|0|

## Paired comparisons: full agent versus each control

|Control|Mean loss reduction|Wins/ties/losses|Task-cluster 95% interval|
|---|---:|---|---|
|fixed_global|375034.253665|24/0/0|[125030.08443261457, 750018.2589655416]|
|adaptive_search|750016.157334|23/1/0|[250022.0681538646, 1499989.6848775272]|
|learned_search|375014.846508|15/9/0|[125002.02151916041, 750026.6268667624]|
|navlab_no_memory|0.126227|3/21/0|[0.0, 0.37868045624999525]|
|navlab_no_diagnosis|37.145871|15/9/0|[4.831711343749995, 86.97009940625]|

## Actual behavior and budget

```json
{
  "pilots": 60,
  "coverage_checks": 42,
  "independent_validations": 42,
  "confirmed_hypotheses": 42,
  "rejected_hypotheses": 18,
  "inconclusive_hypotheses": 0,
  "memory_informed_pilots": 60,
  "distinct_context_diagnoses": [
    "route_efficiency",
    "task_failure"
  ],
  "source_experiences": 197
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
