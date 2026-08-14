# Benchmark results

This directory is where benchmark runs land. It is gitignored apart from this
file, because timeseries CSVs get large.

Each run produces:

| File | Contents |
|---|---|
| `<scenario>_<mode>_<timestamp>.json` | run summary — ATE, coverage, interventions, recoveries |
| `<scenario>_<mode>_<timestamp>_timeseries.csv` | per-sample truth vs. estimate, health score, coverage, battery |
| `comparison.md` | the baseline-vs-adaptive table, regenerated from every JSON present |

Produce them with:

```bash
src/ira_benchmark/scenarios/run_benchmark.sh cleaning
ros2 run ira_benchmark compare_runs --results-dir results
```

To publish a set of results, commit the `.json` summaries and `comparison.md`
and leave the timeseries CSVs out:

```bash
git add -f results/comparison.md results/*.json
```
