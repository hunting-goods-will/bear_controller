# Raw run data — `raw-data` branch

This branch preserves raw bench/field logs for the Eksovest BEAR-actuator
controller project. It does not track `main` — it exists solely to hold
`logs/` at whatever state it was in when each snapshot was taken, so `main`
can stay lean (source + generated summaries only).

Retrieve any file with:

```
git show raw-data:<path> | gunzip
```

e.g. `git show raw-data:logs/human_live_csvs/human_live_20260821_002111.csv.gz | gunzip > run.csv`

## Index by session

One table per session date, built from each CSV's own header (`#` lines) and END/PARK
lines; files with no header say "not recorded". Spring: L1 = Level 1, Low zone (through
Oct 28); L2 = Level 2, Low zone (from Oct 29). "no data" = header/footer only, no rows.
"Summaries" = files on `main` under `logs/` that cite this run. "Run notes" = yes if the
folder notes below discuss this file (reviews and corrections live there, e.g. watchdog T4).
Paths are under `logs/`.

### 2026-12-03 (W0: first worn run after A13.2; probe at 23:56 on Dec 2)

Session W0, wearer sam. The pre-donning probe (`--wearer sam`, no note; empty arm) read L3, and
the worn run used it through `--probe-file` ("L3, 6 min old; level used=3"). The worn run's
header records `git e5b52ae dirty=no`; the probe CSV records no git (the run came after `e5b52ae`).
Result JSONs and the learner state are also on `main` under `logs/phase2/v2/`.

| File | Run type | Key arguments | Outcome | git |
|---|---|---|---|---|
| `phase2/v2/probe_sam_20261202_235647.csv.gz` | pre-donning probe (Position Mode, empty arm) | wearer sam, no note | DONE L3 (y 4.146, split 1.072 vs table 1.183), 7.28 s; rest act 116.51; 5 lost setting writes, the mode write (2 attempts) and 2 lost restore writes retried | not recorded |
| `phase2/v2/v2_worn_L3_20261203_000411.csv.gz` | v2 worn, note W0 | --level L3 --cap-a 8.0 --alpha 0 --wearer sam --run-s 60 --target-vest 152,160 --probe-file logs/phase2/v2/probe_sam_latest.json --note W0 --fresh-learner | completed (60 s cap); 2 holds at vest 153.8: reading 1 rejected (check 4 failed, u 2.302), reading 2 accepted (u 2.994); disable and limit_i_max restore confirmed | e5b52ae clean |
| `phase2/v2/learner_sam_20261203.json.gz` | learner state file (sam), saved after W0 | - | one reading: vest 153.778, u 2.994 | - |
| `phase2/v2/probe_sam_20261204_003034.csv.gz` | pre-donning probe (Position Mode, empty arm) | wearer sam, no note | DONE L3 (y 4.085, split 1.138 vs table 1.18), 6.75 s; rest act 114.72; 6 lost setting writes retried; mode write retried (2 attempts) | not recorded |
| `phase2/v2/probe_sam_20261204_003055.csv.gz` | pre-donning probe (Position Mode, empty arm) | wearer sam, no note | DONE L3 (y 4.069, split 1.113 vs table 1.18), 6.66 s; rest act 114.30; 7 lost setting writes retried; mode write retried (2 attempts) | not recorded |
| `phase2/v2/v2_worn_L3_20261204_003954.csv.gz` | v2 worn, note W1a-1 | --level L3 --cap-a 8.0 --alpha 0 --wearer sam --run-s 60 --target-vest 152,160 --probe-file logs/phase2/v2/probe_sam_latest.json --note W1a-1 --fresh-learner | completed (60 s cap); no reading logged | ac387a5 clean |
| `phase2/v2/v2_worn_L3_20261204_004303.csv.gz` | v2 worn, note W1a-2 | --level L3 --cap-a 8.0 --alpha 0 --wearer sam --run-s 60 --target-vest 152,160 --probe-file logs/phase2/v2/probe_sam_latest.json --note W1a-2 | interrupted (Ctrl-C) at about 29 s; no reading; disable and limit_i_max restore confirmed | ac387a5 clean |
| `phase2/v2/v2_worn_L3_20261204_004417.csv.gz` | v2 worn, note W1a-2 | --level L3 --cap-a 8.0 --alpha 0 --wearer sam --run-s 60 --target-vest 152,160 --probe-file logs/phase2/v2/probe_sam_latest.json --note W1a-2 | completed (60 s cap); 1 hold at vest 156.9: reading rejected (checks 2, 4, 5 failed, u 4.460, split 0.364) | ac387a5 clean |
| `phase2/v2/v2_worn_L3_20261204_004613.csv.gz` | v2 worn, note W1b-1 | --level L3 --cap-a 8.0 --alpha 0 --wearer sam --run-s 60 --target-vest 152,160 --probe-file logs/phase2/v2/probe_sam_latest.json --note W1b-1 | completed (60 s cap); 1 hold at vest 153.8: reading rejected (checks 2, 4, 5 failed, u 4.559, split 0.354) | ac387a5 clean |
| `phase2/v2/v2_worn_L3_20261204_004734.csv.gz` | v2 worn, note W1b-1.5 | --level L3 --cap-a 8.0 --alpha 0 --wearer sam --run-s 60 --target-vest 152,160 --probe-file logs/phase2/v2/probe_sam_latest.json --note W1b-1.5 | completed (60 s cap); 1 hold at vest 155.4: reading accepted (u 3.520, split 0.485) | ac387a5 clean |
| `phase2/v2/v2_worn_L3_20261204_004859.csv.gz` | v2 worn, note W1b-2 | --level L3 --cap-a 8.0 --alpha 0 --wearer sam --run-s 60 --target-vest 152,160 --probe-file logs/phase2/v2/probe_sam_latest.json --note W1b-2 | completed (60 s cap); 1 hold at vest 155.4: reading accepted (u 3.690, split 0.490) | ac387a5 clean |
| `phase2/v2/learner_sam_20261204.json.gz` | learner state file (sam), saved after the Dec 4 runs | - | three readings: vest 155.396 u 3.520, vest 155.443 u 3.690, vest 155.198 u 3.624 (after W2-2) | - |
| `phase2/v2/v2_worn_L3_20261204_010401.csv.gz` | v2 worn, note W2-1 | --level L3 --cap-a 8.0 --alpha 0.10 --wearer sam --run-s 60 --target-vest 152,160 --probe-file logs/phase2/v2/probe_sam_latest.json --note W2-1 | FAULT at about 57 s ("exchange failed (all retries used)"), after the hold reading at vest 156.2 was rejected (checks 2, 3, 5 failed, u 4.726, split 0.313); disable and limit_i_max restore confirmed. Two earlier W2-1 attempts (00:59:49, 00:59:58) were refused (watchdog read back 0 us) and are not kept | 84bd0f0 clean |
| `phase2/v2/v2_worn_L3_20261204_010526.csv.gz` | v2 worn, note W2-2 | --level L3 --cap-a 8.0 --alpha 0.10 --wearer sam --run-s 60 --target-vest 152,160 --probe-file logs/phase2/v2/probe_sam_latest.json --note W2-2 | completed (60 s cap); 1 hold at vest 155.2: reading accepted (u 3.624, split 0.455); disable and limit_i_max restore confirmed | 84bd0f0 clean |

### 2026-12-02 (spring not recorded in the files)

Pre-donning probe bench shakedown after A13.2 (turnaround act 91.5, tracking 8 deg, mode-write
retry, friction-split check, upper band 0.5). Empty arm, `--wearer bench`: SH-1..SH-3 (22:58-23:01),
then a 15-run series S1-01..S1-15 (23:22-23:41), every one DONE (5 at L1, 5 at L2, 5 at L3, in mixed order; the dial setting is not in the files). The probe
CSVs do not record argv or git; the runs came after `c566794` (22:45). Each run's result JSON is
on `main` under `logs/phase2/v2/`. Every run had lost writes, all recovered by the retries.

| File | Run type | Key arguments | Outcome | git |
|---|---|---|---|---|
| `phase2/v2/probe_bench_20261202_225853.csv.gz` | pre-donning probe (Position Mode, empty arm) | wearer bench, note SH-3 | DONE L3 (y 4.124, split 1.117 vs table 1.183), 6.74 s; rest act 114.96; 1 lost setting write + 3 lost restore writes retried | not recorded |
| `phase2/v2/probe_bench_20261202_230028.csv.gz` | pre-donning probe (Position Mode, empty arm) | wearer bench, note SH-2 | DONE L2 (y 2.513, split 1.057 vs table 1.051), 7.26 s; rest act 116.56; 7 lost setting writes, the mode write (2 attempts) and 3 lost restore writes retried | not recorded |
| `phase2/v2/probe_bench_20261202_230135.csv.gz` | pre-donning probe (Position Mode, empty arm) | wearer bench, note SH-1 | DONE L1 (y 0.968, split 0.860 vs table 0.850), 7.12 s; rest act 116.54; 8 lost setting writes retried | not recorded |
| `phase2/v2/probe_bench_20261202_232242.csv.gz` | pre-donning probe (Position Mode, empty arm) | wearer bench, note S1-01 | DONE L1 (y 0.961, split 0.839 vs table 0.850), 6.77 s; rest act 114.35; 6 lost writes retried | not recorded |
| `phase2/v2/probe_bench_20261202_232314.csv.gz` | pre-donning probe (Position Mode, empty arm) | wearer bench, note S1-02 | DONE L1 (y 0.959, split 0.816 vs table 0.850), 6.52 s; rest act 113.61; 7 lost writes retried | not recorded |
| `phase2/v2/probe_bench_20261202_232444.csv.gz` | pre-donning probe (Position Mode, empty arm) | wearer bench, note S1-03 | DONE L3 (y 4.147, split 1.093 vs table 1.183), 7.28 s; rest act 116.46; 8 lost writes retried | not recorded |
| `phase2/v2/probe_bench_20261202_232629.csv.gz` | pre-donning probe (Position Mode, empty arm) | wearer bench, note S1-04 | DONE L2 (y 2.517, split 1.050 vs table 1.051), 7.08 s; rest act 116.23; 8 lost writes retried | not recorded |
| `phase2/v2/probe_bench_20261202_232652.csv.gz` | pre-donning probe (Position Mode, empty arm) | wearer bench, note S1-05 | DONE L2 (y 2.511, split 1.030 vs table 1.051), 6.75 s; rest act 114.32; 9 lost writes retried | not recorded |
| `phase2/v2/probe_bench_20261202_232758.csv.gz` | pre-donning probe (Position Mode, empty arm) | wearer bench, note S1-06 | DONE L3 (y 4.167, split 1.106 vs table 1.182), 7.28 s; rest act 116.53; 16 lost writes retried | not recorded |
| `phase2/v2/probe_bench_20261202_232925.csv.gz` | pre-donning probe (Position Mode, empty arm) | wearer bench, note S1-07 | DONE L1 (y 0.958, split 0.807 vs table 0.850), 7.06 s; rest act 115.98; 3 lost writes retried | not recorded |
| `phase2/v2/probe_bench_20261202_233041.csv.gz` | pre-donning probe (Position Mode, empty arm) | wearer bench, note S1-08 | DONE L2 (y 2.521, split 1.027 vs table 1.051), 6.99 s; rest act 115.96; 10 lost writes retried | not recorded |
| `phase2/v2/probe_bench_20261202_233249.csv.gz` | pre-donning probe (Position Mode, empty arm) | wearer bench, note S1-09 | DONE L1 (y 0.971, split 0.793 vs table 0.850), 6.87 s; rest act 115.10; 3 lost writes retried | not recorded |
| `phase2/v2/probe_bench_20261202_233409.csv.gz` | pre-donning probe (Position Mode, empty arm) | wearer bench, note S1-10 | DONE L3 (y 4.156, split 1.091 vs table 1.182), 7.06 s; rest act 115.93; 5 lost writes retried | not recorded |
| `phase2/v2/probe_bench_20261202_233522.csv.gz` | pre-donning probe (Position Mode, empty arm) | wearer bench, note S1-11 | DONE L2 (y 2.538, split 1.035 vs table 1.051), 7.00 s; rest act 115.99; 3 lost writes retried | not recorded |
| `phase2/v2/probe_bench_20261202_233647.csv.gz` | pre-donning probe (Position Mode, empty arm) | wearer bench, note S1-12 | DONE L3 (y 4.174, split 1.093 vs table 1.182), 6.97 s; rest act 115.98; 2 lost writes retried | not recorded |
| `phase2/v2/probe_bench_20261202_233801.csv.gz` | pre-donning probe (Position Mode, empty arm) | wearer bench, note S1-13 | DONE L1 (y 0.974, split 0.781 vs table 0.850), 6.88 s; rest act 115.12; 4 lost writes retried | not recorded |
| `phase2/v2/probe_bench_20261202_233924.csv.gz` | pre-donning probe (Position Mode, empty arm) | wearer bench, note S1-14 | DONE L2 (y 2.522, split 1.021 vs table 1.051), 6.82 s; rest act 115.19; 7 lost writes retried | not recorded |
| `phase2/v2/probe_bench_20261202_234105.csv.gz` | pre-donning probe (Position Mode, empty arm) | wearer bench, note S1-15 | DONE L3 (y 4.171, split 1.082 vs table 1.183), 6.69 s; rest act 114.34; 2 lost writes retried | not recorded |
| `phase2/v2/truth_S1.csv.gz` | truth sheet for S1-01..S1-15 (probe_id, session, kind, dial) | - | dial = the level each probe determined; Sam confirmed every S1 reading was correct (Dec 2), so this is not an independent record of the dial | - |

### 2026-12-01 (spring not recorded in the files)

First pre-donning probe bench shakedown, before A13 (turnaround at theta_p act 98, tracking
limit 4 deg). Empty arm, `--wearer bench`, note SH-3. The probe CSVs do not record argv or git;
HEAD was `5c3c6ff` at the time. Result JSONs are on `main` under `logs/phase2/v2/`.

| File | Run type | Key arguments | Outcome | git |
|---|---|---|---|---|
| `phase2/v2/probe_bench_20261201_191417.csv.gz` | pre-donning probe (Position Mode, empty arm) | wearer bench, note SH-3 | NO LEVEL: abort, tracking error -4.00 deg at act 113.1 (1.56 s); rest act 115.83; 5 lost restore writes (incl. mode) retried; restored | not recorded |
| `phase2/v2/probe_bench_20261201_191438.csv.gz` | pre-donning probe (Position Mode, empty arm) | wearer bench, note SH-3 | NO LEVEL: enable refused, mode reads 0 not 2 (the mode write was lost; 0.53 s); no data rows; rest act 115.36; restored | not recorded |

### 2026-11-30 (spring not recorded in the files)

Short bare sweeps over the top band with the new `--top-deg` option (`2c23550`), about 10 s planned each.
The headers still print `envelope_deg=20.0..100.0` even with `--top-deg 112`.
Run 011350 ended with `limit_i_max` NOT restored (read back 10.0, wrote 5.5 A).

| File | Run type | Key arguments | Outcome | git |
|---|---|---|---|---|
| `phase2/observer_csvs/observer_sweep_bare_20261130_000914.csv.gz` | H0 sweep (short, top band) | i_max 10, bottom_deg 85, top_deg 112, soft_start 0.3 s, velocity 0.15 | complete; parked | not recorded |
| `phase2/observer_csvs/observer_sweep_bare_20261130_000939.csv.gz` | H0 sweep (short, top band) | same as above | complete; parked | not recorded |
| `phase2/observer_csvs/observer_sweep_bare_20261130_002236.csv.gz` | H0 sweep (short, top band) | same as above | complete; parked | not recorded |
| `phase2/observer_csvs/observer_sweep_bare_20261130_002250.csv.gz` | H0 sweep (short, top band) | same as above | complete; parked | not recorded |
| `phase2/observer_csvs/observer_sweep_bare_20261130_002352.csv.gz` | H0 sweep (short, top band) | same as above | complete; parked | not recorded |
| `phase2/observer_csvs/observer_sweep_bare_20261130_002407.csv.gz` | H0 sweep (short, top band) | same as above | complete; parked | not recorded |
| `phase2/observer_csvs/observer_sweep_bare_20261130_011050.csv.gz` | H0 sweep (short, top band) | same as above | complete; parked | not recorded |
| `phase2/observer_csvs/observer_sweep_bare_20261130_011118.csv.gz` | H0 sweep (short, top band) | same as above | complete; parked | not recorded |
| `phase2/observer_csvs/observer_sweep_bare_20261130_011319.csv.gz` | H0 sweep (short, top band) | same as above | complete; parked | not recorded |
| `phase2/observer_csvs/observer_sweep_bare_20261130_011350.csv.gz` | H0 sweep (short, top band) | same as above | complete; parked; limit_i_max NOT restored (read back 10.0, wrote 5.5): power-cycle needed before the next script | not recorded |

### 2026-11-29 (spring not recorded in the files)

Wrench runs: 1.137 kg plate, r 0.213 m.

| File | Run type | Key arguments | Outcome | git |
|---|---|---|---|---|
| `phase2/stiff_band/stiff_band_id1_20261129_201903.csv.gz` | stiff-band readout (read-only) | "right, new bracket, stops" | - | - |
| `phase2/stiff_band/stiff_band_id1_20261129_203757.csv.gz` | stiff-band readout (read-only) | no label | - | - |
| `phase2/stiff_band/stiff_band_id1_20261129_204047.csv.gz` | stiff-band readout (read-only) | no label | - | - |
| `phase2/observer_csvs/observer_sweep_bare_20261129_205013.csv.gz` | H0 sweep | i_max 8.5, bottom_deg 30, soft_start 0.3 s, velocity 0.10 | complete; parked | not recorded |
| `phase2/observer_csvs/observer_sweep_bare_20261129_205129.csv.gz` | H0 sweep | same as above | complete; parked | not recorded |
| `phase2/observer_csvs/observer_sweep_bare_20261129_205507.csv.gz` | H0 sweep | i_max 8.5, bottom_deg 60, soft_start 0.3 s, velocity 0.10 | complete; parked | not recorded |
| `phase2/observer_csvs/observer_sweep_bare_20261129_205554.csv.gz` | H0 sweep | same as above | complete; parked | not recorded |
| `phase2/observer_csvs/observer_sweep_wrench_20261129_205934.csv.gz` | H0 sweep, 1.137 kg plate | i_max 8.5, bottom_deg 30, --park high (model said LOW) | complete; parked | not recorded |
| `phase2/observer_csvs/observer_sweep_wrench_20261129_210154.csv.gz` | H0 sweep, 1.137 kg plate | i_max 10, bottom_deg 45, --park high (model said LOW) | abort -- \|present_iq\| > 9.5 A for 3 consecutive samples (last 9.592 A at 46.5 deg); parked | not recorded |
| `phase2/observer_csvs/observer_sweep_wrench_20261129_210220.csv.gz` | H0 sweep, 1.137 kg plate | i_max 10, bottom_deg 45, --park high (model said LOW) | complete; parked | not recorded |
| `phase2/observer_csvs/observer_sweep_wrench_20261129_230114.csv.gz` | H0 sweep, 1.137 kg plate | i_max 10, bottom_deg 50, --park high (model said LOW) | complete; parked | not recorded |
| `phase2/observer_csvs/observer_sweep_wrench_20261129_230206.csv.gz` | H0 sweep, 1.137 kg plate | same as above | complete; parked | not recorded |
| `phase2/observer_csvs/observer_sweep_bare_20261129_230352.csv.gz` | H0 sweep | i_max 8.5, bottom_deg 60, soft_start 0.3 s, velocity 0.10 | complete; parked | not recorded |
| `phase2/observer_csvs/observer_sweep_bare_20261129_230420.csv.gz` | H0 sweep | same as above | complete; parked | not recorded |
| `phase2/observer_csvs/observer_sweep_bare_20261129_231437.csv.gz` | H0 sweep | i_max 8.5, bottom_deg 30, soft_start 0.3 s, velocity 0.10 | complete; parked | not recorded |
| `phase2/observer_csvs/observer_sweep_bare_20261129_231516.csv.gz` | H0 sweep | same as above | complete; parked | not recorded |
| `phase2/observer_csvs/observer_sweep_bare_20261129_231706.csv.gz` | H0 sweep | i_max 8.5, bottom_deg 60, soft_start 0.3 s, velocity 0.10 | complete; parked | not recorded |
| `phase2/observer_csvs/observer_sweep_bare_20261129_231733.csv.gz` | H0 sweep | same as above | complete; parked | not recorded |
| `phase2/observer_csvs/observer_sweep_wrench_20261129_232040.csv.gz` | H0 sweep, 1.137 kg plate | i_max 8.5, bottom_deg 30, --park high (model said LOW) | complete; parked | not recorded |
| `phase2/observer_csvs/observer_sweep_wrench_20261129_232242.csv.gz` | H0 sweep, 1.137 kg plate | i_max 10, bottom_deg 50, --park high (model said LOW) | complete; parked | not recorded |
| `phase2/observer_csvs/observer_sweep_wrench_20261129_232316.csv.gz` | H0 sweep, 1.137 kg plate | same as above | complete; parked | not recorded |

### 2026-11-14 (v2 bench L1 and v2 worn L3 runs)

A refused v2 worn run (140937, "watchdog read back 0 us, wrote 10000 us", no data) was deleted.

| File | Run type | Key arguments | Outcome | git |
|---|---|---|---|---|
| `phase2/v2/v2_bench_L1_20261114_130213.csv.gz` | v2 bench | --level L1 --cap-a 8.0 --bench-angles 78,82,85,88 --bench-hold-s 32, payload 1.593 kg r 0.213 m | completed (bench plan done) | not recorded |
| `phase2/v2/v2_bench_L1_20261114_130545.csv.gz` | v2 bench | same as above | plan completed, but END EXIT NOT CLEAN (watchdog reads 10000) | not recorded |
| `phase2/v2/v2_worn_L3_20261114_140047.csv.gz` | v2 worn | --level L3 --cap-a 5.5 --alpha 0 --wearer sam --run-s 60 | completed (60 s cap) | 85e265f clean |
| `phase2/v2/v2_worn_L3_20261114_140310.csv.gz` | v2 worn | --level L3 --cap-a 5.5 --alpha 0 --wearer sam --run-s 60 | completed (60 s cap) | 85e265f clean |
| `phase2/v2/v2_worn_L3_20261114_140442.csv.gz` | v2 worn | --level L3 --cap-a 5.5 --alpha 0 --wearer sam --run-s 60 | completed (60 s cap) | 85e265f clean |
| `phase2/v2/v2_worn_L3_20261114_140643.csv.gz` | v2 worn | --level L3 --cap-a 8.0 --alpha 0 --wearer sam --run-s 60 | run completed, but END EXIT NOT CLEAN (watchdog reads 10000) | 85e265f clean |
| `phase2/v2/v2_worn_L3_20261114_140759.csv.gz` | v2 worn | --level L3 --cap-a 8.0 --alpha 0 --wearer sam --run-s 60 | completed (60 s cap) | 85e265f clean |
| `phase2/v2/v2_worn_L3_20261114_140912.csv.gz` | v2 worn | --level L3 --cap-a 8.0 --alpha 0 --wearer sam --run-s 60 | completed (60 s cap) | 85e265f clean |
| `phase2/v2/v2_worn_L3_20261114_161212.csv.gz` | v2 worn | --level L3 --cap-a 5.5 --alpha 0 --wearer sam --run-s 60 --target-vest 152,160 | completed (60 s cap) | d3a468b clean |
| `phase2/v2/v2_worn_L3_20261114_161327.csv.gz` | v2 worn | --level L3 --cap-a 5.5 --alpha 0 --wearer sam --run-s 60 --target-vest 152,160 | completed (60 s cap) | d3a468b clean |
| `phase2/v2/v2_worn_L3_20261114_161451.csv.gz` | v2 worn | --level L3 --cap-a 8.0 --alpha 0 --wearer sam --run-s 60 --target-vest 152,160 | completed (60 s cap) | d3a468b clean |
| `phase2/v2/v2_worn_L3_20261114_161601.csv.gz` | v2 worn | --level L3 --cap-a 8.0 --alpha 0 --wearer sam --run-s 60 --target-vest 152,160 | completed (60 s cap) | d3a468b clean |
| `phase2/v2/v2_worn_L3_20261114_174448.csv.gz` | v2 worn (alpha 0.1, assist on) | --level L3 --cap-a 8.0 --alpha 0.1 --wearer sam --run-s 60 --target-vest 152,160 | completed (60 s cap) | 87a2e09 clean |
| `phase2/v2/v2_worn_L3_20261114_174605.csv.gz` | v2 worn (alpha 0.1, assist on) | --level L3 --cap-a 8.0 --alpha 0.1 --wearer sam --run-s 60 --target-vest 152,160 | completed (60 s cap) | 87a2e09 clean |
| `phase2/v2/v2_worn_L3_20261114_201413.csv.gz` | v2 worn (alpha 0), note low1 | --level L3 --cap-a 8.0 --alpha 0 --wearer sam --run-s 60 --fresh-learner --target-vest 148,152 | completed (60 s cap) | c1e8c04 clean |
| `phase2/v2/v2_worn_L3_20261114_201632.csv.gz` | v2 worn (alpha 0), note high1 | --level L3 --cap-a 8.0 --alpha 0 --wearer sam --run-s 60 --fresh-learner --target-vest 162,165 | completed (60 s cap) | c1e8c04 clean |
| `phase2/v2/v2_worn_L3_20261114_201827.csv.gz` | v2 worn (alpha 0), note mid1 | --level L3 --cap-a 8.0 --alpha 0 --wearer sam --run-s 60 --fresh-learner --target-vest 155,159 | completed (60 s cap) | c1e8c04 clean |
| `phase2/v2/v2_worn_L3_20261114_202025.csv.gz` | v2 worn (alpha 0), note high2 | --level L3 --cap-a 8.0 --alpha 0 --wearer sam --run-s 60 --fresh-learner --target-vest 162,165 | completed (60 s cap) | c1e8c04 clean |
| `phase2/v2/v2_worn_L3_20261114_202213.csv.gz` | v2 worn (alpha 0), note low2 | --level L3 --cap-a 8.0 --alpha 0 --wearer sam --run-s 60 --fresh-learner --target-vest 148,152 | completed (60 s cap) | c1e8c04 clean |
| `phase2/v2/v2_worn_L3_20261114_202418.csv.gz` | v2 worn (alpha 0), note mid2 | --level L3 --cap-a 8.0 --alpha 0 --wearer sam --run-s 60 --fresh-learner --target-vest 155,159 | completed (60 s cap) | c1e8c04 clean |
| `phase2/v2/learner_sam_20261114.json.gz` | learner state file (sam), saved after the last run | - | state after the last run of the day (2-point window, level 0, A_id null); overwritten Nov 14 evening, the earlier empty snapshot is in git history | - |
| `phase2/v2/probe_bench_20261204_013420.csv.gz` | pre-donning probe (Position Mode, empty arm) | wearer bench, note S2-01 | DONE L2 (y 2.495, split 1.106 vs table 1.051), 9.14 s; rest act 115.97; 2 lost setting writes retried; mode write retried; 7 lost restore writes retried | not recorded |
| `phase2/v2/probe_bench_20261204_013524.csv.gz` | pre-donning probe (Position Mode, empty arm) | wearer bench, note S2-02 | DONE L1 (y 0.917, split 0.791 vs table 0.850), 6.88 s; rest act 115.13; 8 lost setting writes retried | not recorded |
| `phase2/v2/probe_bench_20261204_013720.csv.gz` | pre-donning probe (Position Mode, empty arm) | wearer bench, note S2-03 | DONE L3 (y 4.126, split 1.094 vs table 1.183), 6.79 s; rest act 115.02; 9 lost setting writes retried; mode write retried | not recorded |
| `phase2/v2/probe_bench_20261204_013817.csv.gz` | pre-donning probe (Position Mode, empty arm) | wearer bench, note S2-04 | DONE L2 (y 2.485, split 1.022 vs table 1.051), 6.77 s; rest act 115.03; 7 lost setting writes retried | not recorded |
| `phase2/v2/probe_bench_20261204_013829.csv.gz` | pre-donning probe (Position Mode, empty arm) | wearer bench, note S2-05 | DONE L2 (y 2.494, split 1.019 vs table 1.051), 6.75 s; rest act 114.86 | not recorded |
| `phase2/v2/probe_bench_20261204_013922.csv.gz` | pre-donning probe (Position Mode, empty arm) | wearer bench, note S2-06 | DONE L3 (y 4.116, split 1.084 vs table 1.183), 6.72 s; rest act 114.69; 4 lost setting writes retried; mode write retried | not recorded |
| `phase2/v2/probe_bench_20261204_014040.csv.gz` | pre-donning probe (Position Mode, empty arm) | wearer bench, note S2-07 | DONE L1 (y 0.947, split 0.774 vs table 0.850), 7.09 s; rest act 115.95; mode write retried | not recorded |
| `phase2/v2/probe_bench_20261204_014249.csv.gz` | pre-donning probe (Position Mode, empty arm) | wearer bench, note S2-08 | DONE L2 (y 2.502, split 1.013 vs table 1.051), 6.74 s; rest act 114.36; 1 lost setting writes retried | not recorded |
| `phase2/v2/probe_bench_20261204_014418.csv.gz` | pre-donning probe (Position Mode, empty arm) | wearer bench, note S2-09 | DONE L1 (y 0.944, split 0.764 vs table 0.850), 6.87 s; rest act 115.09; 9 lost setting writes retried; mode write retried | not recorded |
| `phase2/v2/probe_bench_20261204_014538.csv.gz` | pre-donning probe (Position Mode, empty arm) | wearer bench, note S2-10 | DONE L3 (y 4.128, split 1.083 vs table 1.182), 6.76 s; rest act 114.86; 1 lost setting writes retried | not recorded |
| `phase2/v2/probe_bench_20261204_014559.csv.gz` | pre-donning probe (Position Mode, empty arm) | wearer bench, note S2-11 | DONE L3 (y 4.116, split 1.091 vs table 1.183), 6.67 s; rest act 114.35 | not recorded |
| `phase2/v2/probe_bench_20261204_014655.csv.gz` | pre-donning probe (Position Mode, empty arm) | wearer bench, note S2-12 | DONE L1 (y 0.959, split 0.769 vs table 0.850), 7.12 s; rest act 115.95; 9 lost setting writes retried; mode write retried | not recorded |
| `phase2/v2/probe_bench_20261204_014718.csv.gz` | pre-donning probe (Position Mode, empty arm) | wearer bench, note S2-13 | DONE L1 (y 0.951, split 0.763 vs table 0.850), 6.74 s; rest act 114.32; 5 lost setting writes retried; mode write retried | not recorded |
| `phase2/v2/probe_bench_20261204_014834.csv.gz` | pre-donning probe (Position Mode, empty arm) | wearer bench, note S2-14 | DONE L2 (y 2.511, split 1.007 vs table 1.051), 6.63 s; rest act 114.37; 9 lost setting writes retried; mode write retried | not recorded |
| `phase2/v2/probe_bench_20261204_014940.csv.gz` | pre-donning probe (Position Mode, empty arm) | wearer bench, note S2-15 | DONE L3 (y 4.125, split 1.086 vs table 1.183), 6.71 s; rest act 114.59; 8 lost setting writes retried; mode write retried | not recorded |
| `phase2/v2/probe_bench_20261204_015108.csv.gz` | pre-donning probe (Position Mode, empty arm) | wearer bench, note S2-16 | ABORT: arm at act 26.7 deg, not in the top region (needs >= 104.5): is the arm in the cuff?, 0.51 s (no motion) | not recorded |
| `phase2/v2/probe_bench_20261204_015137.csv.gz` | pre-donning probe (Position Mode, empty arm) | wearer bench, note S2-17 | DONE L2 (y 2.914, split 0.993 vs table 1.051), 7.10 s; rest act 115.95; 1 lost setting writes retried | not recorded |
| `phase2/v2/probe_bench_20261204_015156.csv.gz` | pre-donning probe (Position Mode, empty arm) | wearer bench, note S2-17 | ABORT: torque -6.02 N m outside [-5.98, +0.41] at act 102.3 (an arm or a hand on the vest arm?), 2.95 s; rest act 114.57; 7 lost setting writes retried; mode write retried; 8 lost restore writes retried | not recorded |
| `phase2/v2/probe_bench_20261204_015217.csv.gz` | pre-donning probe (Position Mode, empty arm) | wearer bench, note S2-17 | ABORT: torque -6.03 N m outside [-6.00, +0.41] at act 102.3 (an arm or a hand on the vest arm?), 3.39 s; rest act 114.98; 8 lost setting writes retried; 9 lost restore writes retried | not recorded |
| `phase2/v2/probe_bench_20261204_015239.csv.gz` | pre-donning probe (Position Mode, empty arm) | wearer bench, note S2-18 | ABORT: speed -0.31 rad/s, 2.20 s; rest act 115.97; 3 lost setting writes retried; 2 lost restore writes retried | not recorded |
| `phase2/v2/probe_bench_20261204_015547.csv.gz` | pre-donning probe (Position Mode, empty arm) | wearer bench, note S2-19 | ABORT: iq at or above 9.5 A, 3 times, 3.36 s; rest act 108.51; 4 lost restore writes retried | not recorded |
| `phase2/v2/probe_bench_20261204_015710.csv.gz` | pre-donning probe (Position Mode, empty arm) | wearer bench, note S2-20 | ABORT: Ctrl-C, 1.44 s; rest act 116.51; 1 lost setting writes retried; 6 lost restore writes retried | not recorded |
| `phase2/v2/probe_bench_20261204_015744.csv.gz` | pre-donning probe (Position Mode, empty arm) | wearer bench, note S2-21 | ABORT: read failed (comm failure), then exit not clean: disable NOT confirmed, 2.13 s; rest act 115.70; 6 lost setting writes retried; mode write retried | not recorded |

### 2026-11-14

| File | Run type | Key arguments | Outcome | git |
|---|---|---|---|---|
| `phase2/observer_csvs/observer_sweep_bare_20261114_132601.csv.gz` | H0 sweep | i_max 8.5, bottom_deg 60 | complete; parked | not recorded |
| `phase2/observer_csvs/observer_sweep_wrench_20261114_133005.csv.gz` | H0 sweep, 1.137 kg plate | i_max 10, bottom_deg 45, --park high | complete; parked | not recorded |
| `phase2/observer_csvs/observer_sweep_wrench_20261114_125437.csv.gz` | H0 sweep, 1.593 kg load r 0.213 m | i_max 8.5, bottom_deg 45, --park low | complete; parked | not recorded |

### 2026-11-13

| File | Run type | Key arguments | Outcome | git |
|---|---|---|---|---|
| `phase2/observer_csvs/observer_sweep_bare_20261113_195031.csv.gz` | H0 sweep | i_max 8.5, bottom_deg 60 | complete; parked | not recorded |
| `phase2/observer_csvs/observer_sweep_wrench_20261113_195436.csv.gz` | H0 sweep, 1.137 kg plate | i_max 10, bottom_deg 45, --park high | complete; parked | not recorded |

### 2026-11-10 (spring not recorded in the files)

All hold-bench runs: git 9be7286 clean, bare (no payload), single angle each, creep_cycles 10, i_max 8.5, driven from the one sweep below. Run 194605 ended with `limit_i_max` NOT restored (read back 8.5, wrote 5.5): power-cycle needed before the next script.

| File | Run type | Key arguments | Outcome | git |
|---|---|---|---|---|
| `phase2/observer_csvs/observer_sweep_bare_20261110_191001.csv.gz` | H0 sweep | i_max 8.5, bottom_deg 60, soft_start 0.3 s, velocity 0.10 | complete; parked | not recorded |
| `phase2/hold_bench/hold_bench_20261110_193408.csv.gz` | H1 bare | angles [95] | completed | 9be7286 clean |
| `phase2/hold_bench/hold_bench_20261110_193619.csv.gz` | H1 bare | angles [88] | completed | 9be7286 clean |
| `phase2/hold_bench/hold_bench_20261110_194004.csv.gz` | H1 bare | angles [80] | completed | 9be7286 clean |
| `phase2/hold_bench/hold_bench_20261110_194408.csv.gz` | H1 bare | angles [95] | completed | 9be7286 clean |
| `phase2/hold_bench/hold_bench_20261110_194605.csv.gz` | H1 bare | angles [88] | completed; limit_i_max NOT restored | 9be7286 clean |
| `phase2/hold_bench/hold_bench_20261110_194748.csv.gz` | H1 bare | angles [80] | completed | 9be7286 clean |
| `phase2/observer_csvs/observer_sweep_wrench_20261110_201024.csv.gz` | H0 sweep, 1.137 kg plate | i_max 10, bottom_deg 45, soft_start 0.3 s, --park high (model said LOW) | complete; parked | not recorded |

### 2026-11-10 (worn, motor off; spring Level 2 per run notes)

| File | Run type | Key arguments | Outcome | git |
|---|---|---|---|---|
| `phase2/worn/worn_20261110_205000.csv.gz` | worn logger (H4 run 1) | blocks rest:10, mock_work:180; tasks: screws, level, sanding, place part | completed (94965 rows) | 9be7286 |
| `phase2/worn/worn_20261110_205706.csv.gz` | worn logger (H4 run 2) | blocks mock_work:180, lower_controlled:8x3 | completed (101967 rows) | 9be7286 |

### 2026-11-08 (spring not recorded in the files)

Aborted, interrupted and refused hold-bench runs from this day were deleted (Sam, Nov 8).

| File | Run type | Key arguments | Outcome | git |
|---|---|---|---|---|
| `phase2/observer_csvs/observer_sweep_bare_20261108_162028.csv.gz` | H0 sweep | i_max 5.5, bottom_deg 30 | complete; parked | not recorded |
| `phase2/observer_csvs/observer_sweep_bare_20261108_162210.csv.gz` | H0 sweep | i_max 8.5, bottom_deg 60 | complete; parked | not recorded |
| `phase2/observer_csvs/observer_sweep_bare_20261108_164845.csv.gz` | H0 sweep | i_max 8.5, bottom_deg 60 | complete; parked | not recorded |
| `phase2/observer_csvs/observer_sweep_bare_20261108_181155.csv.gz` | H0 sweep | i_max 8.5, bottom_deg 60, soft_start 0.3 s | complete; parked | not recorded |
| `phase2/hold_bench/hold_bench_20261108_185329.csv.gz` | H2 payload | i_max 8.5, angles [95, 88, 80], payload 1.137 kg r 0.213 m angle 0.0 | completed | 71ee7ae clean |
| `phase2/hold_bench/hold_bench_20261108_185534.csv.gz` | H2 payload | i_max 8.5, angles [95, 88, 80], payload 1.137 kg r 0.213 m angle 0.0 | completed | 71ee7ae clean |
| `phase2/hold_bench/hold_bench_20261108_185905.csv.gz` | H1 bare | i_max 8.5, angles [95, 80], creep_cycles 6 | completed | 71ee7ae clean |
| `phase2/hold_bench/hold_bench_20261108_191718.csv.gz` | H2 payload | i_max 8.5, angles [95, 88, 80], payload 1.137 kg r 0.213 m angle 0.0 | completed | 71ee7ae clean |
| `phase2/observer_csvs/observer_sweep_wrench_20261108_195616.csv.gz` | H0 sweep, 1.137 kg plate | i_max 8.5, bottom_deg 30, --park high (model said LOW) | complete; parked | not recorded |
| `phase2/observer_csvs/observer_sweep_wrench_20261108_201818.csv.gz` | H0 sweep, 1.137 kg plate | i_max 10, bottom_deg 45, --park high | complete; parked | 9be7286 (script) |
| `phase2/hold_bench/hold_bench_20261108_202309.csv.gz` | H1 bare | i_max 8.5, angles [95, 80], creep 1 deg at 0.5 Hz x10 cycles | completed | 9be7286 clean |
| `phase2/hold_bench/hold_bench_20261108_193156.csv.gz` | H1 bare | i_max 8.5, angles [88], creep_cycles 6 | completed | 71ee7ae clean |
| `phase2/hold_bench/hold_bench_20261108_182610.csv.gz` | H1 bare | i_max 8.5, angles [95, 88, 80], creep 1 deg | completed | 71ee7ae clean |
| `phase2/hold_bench/hold_bench_20261108_183104.csv.gz` | H1 bare | same as above | completed | 71ee7ae clean |
| `phase2/stiff_band/stiff_band_id1_20261108_161512.csv.gz` | stiff-band readout (read-only) | no label | - | - |
| `phase2/config/config_dump_id1_20261108_161356.json.gz` | actuator config dump | - | - | - |

### 2026-11-07

| File | Run type | Key arguments | Outcome | git |
|---|---|---|---|---|
| `phase2/observer_csvs/observer_sweep_bare_20261107_232523.csv.gz` | H0 sweep | i_max 5.5, bottom_deg 30 | complete; PARK: released early (\|present_iq\| > 5.0 A during park) | not recorded |
| `phase2/observer_csvs/observer_sweep_bare_20261107_232707.csv.gz` | H0 sweep | i_max 8.5, bottom_deg 60 | complete; parked | not recorded |
| `phase2/observer_csvs/observer_sweep_bare_20261107_234129.csv.gz` | H0 sweep | i_max 8.5, bottom_deg 60 | complete; parked | not recorded |
| `phase2/stiff_band/stiff_band_id1_20261107_231802.csv.gz` | stiff-band readout (read-only) | "healthy unit, new bracket, no spring" | - | - |
| `phase2/config/config_dump_id1_20261107_225704.json.gz`, `..._231542.json.gz` | actuator config dumps | - | - | - |

### 2026-11-05

| File | Run type | Key arguments | Outcome | git |
|---|---|---|---|---|
| `phase2/comms/comms_soak_read_20261105_144512.csv.gz` (+ `_detail`) | comms soak, read-only, RT | 30 min, COMM_TRY_NUM 3 | completed | 4c00bb7 clean |
| `phase2/comms/comms_soak_read_20261204_021008.csv.gz` (+ `_detail`) | comms soak, read-only, RT (label 'Dec 4, before any fix') | 10 min, COMM_TRY_NUM 3, COMM_TIMEOUT 0.002, expect rt, priority 80, cpu 3 | completed: 299998 exchanges, 0 failures, 0 PyBEAR warnings, 0 gaps > 4 ms; good-exchange duration median 978 us, p99 1161, max 2000; start-to-start max 3.53 ms; all error bytes 0x80 | 90c7988 dirty |
| `phase2/comms/comms_soak_read_20261204_201223.csv.gz` (+ `_detail`) | comms soak, read-only, RT, left arm (label 'left, Dec 4, bus gate'; `--accept-joint-limit-latch`, torque_enable 3 / error 0x90 expected) | 30 min, COMM_TRY_NUM 3, COMM_TIMEOUT 0.002, expect rt, priority 80, cpu 3 | completed: 899897 exchanges, 1 failure (outage at 1381.7 s, 20:05:24, 4.3 ms, PyBEAR bad_data x1), 50 bulk_timeout warnings; good-exchange duration median 729 us, p99 1239, max 6212; start-to-start max 6.31 ms, 13 gaps > 4 ms, 0 > 10 ms; all error bytes 0x90 | 3cef6c4 clean |
| `phase2/stiff_band/stiff_band_id1_20261105_194834.csv.gz` | stiff-band readout (read-only) | "sticky, bench, free flange" | - | - |
| `phase2/config/config_dump_id1_20261105_194107.json.gz` | actuator config dump | - | - | - |

### 2026-10-29

| File | Run type | Spring | Key arguments | Outcome | git | Summaries | Run notes |
|---|---|---|---|---|---|---|---|
| `phase2/hold_bench/hold_bench_20261029_143245.csv.gz` | H1 bare | L2 | i_max 8.5, angles [90, 80, 70] | ABORT: speed 2.04 rad/s (from position) > 2.0 for 3 cycles | 8deb8e4 clean | `summaries/phase2/hold_bench/hold_bench_20261029_L2.txt` | yes |
| `phase2/hold_bench/hold_bench_20261029_144749.csv.gz` | refusal (H2 payload) | L2 | i_max 8.5, angles [90, 80], payload 1.137 kg r 0.213 m angle 0.0 | REFUSED/FAILED: limit_i_max read back 5.5, wrote 8.5 A -- **no data** | 8deb8e4 clean | - | yes |
| `phase2/hold_bench/hold_bench_20261029_145004.csv.gz` | H2 payload | L2 | i_max 8.5, angles [90, 80], payload 1.137 kg r 0.213 m angle 0.0 | completed | 8deb8e4 clean | `summaries/phase2/hold_bench/hold_bench_20261029_L2.txt` | yes |
| `phase2/hold_bench/hold_thermal_20261029_150849.csv.gz` | H3 thermal | L2 | i_max 7.5, angles [95], idle_s 1200, thermal_s 1200 | ABORT: idle log: read failed | 8deb8e4 clean | - | yes |
| `phase2/hold_bench/hold_thermal_20261029_151735.csv.gz` | H3 thermal | L2 | i_max 7.5, angles [95], idle_s 1200, thermal_s 1200 | ABORT: idle log: read failed | 8deb8e4 clean | - | yes |
| `phase2/hold_bench/hold_thermal_20261029_153336.csv.gz` | H3 thermal | L2 | i_max 7.5, angles [95], idle_s 120, thermal_s 1200 | ABORT: exchange failed (all retries used) | 8deb8e4 dirty | `summaries/phase2/hold_bench/hold_bench_20261029_L2.txt` | yes |
| `phase2/observer_csvs/observer_sweep_bare_20261029_132956.csv.gz` | H0 sweep | L2 | i_max 7, bottom_deg 40 | abort -- \|present_iq\| > 6.5 A for 3 consecutive samples (last 6.751 A at 73.7 deg); PARK: parked | not recorded | - | yes |
| `phase2/observer_csvs/observer_sweep_bare_20261029_141902.csv.gz` | H0 sweep | L2 | i_max 7, bottom_deg 40 | abort -- \|present_iq\| > 6.5 A for 3 consecutive samples (last 6.638 A at 77.0 deg); PARK: parked | not recorded | - | yes |
| `phase2/observer_csvs/observer_sweep_bare_20261029_142652.csv.gz` | H0 sweep | L2 | i_max 8.5, bottom_deg 60 | complete; PARK: parked | not recorded | `summaries/phase2/hold_bench/hold_bench_20261029_L2.txt`, `summaries/phase2/hold_bench/sweep_compare_20261029.txt` | yes |
| `phase2/observer_csvs/observer_sweep_bare_20261029_145313.csv.gz` | H0 sweep | L2 | i_max 8.5, bottom_deg 60 | complete; PARK: parked | not recorded | `summaries/phase2/hold_bench/hold_bench_20261029_L2.txt`, `summaries/phase2/hold_bench/sweep_compare_20261029.txt` | yes |

### 2026-10-28

| File | Run type | Spring | Key arguments | Outcome | git | Summaries | Run notes |
|---|---|---|---|---|---|---|---|
| `phase2/hold_bench/hold_bench_20261028_131713.csv.gz` | refusal (H1 bare) | L1 | i_max 5.5, angles [80, 60, 40] | REFUSED/FAILED: enable refused: goal_iq reads -5.5, not 0 -- **no data** | 617158f dirty | - | yes |
| `phase2/hold_bench/hold_bench_20261028_131743.csv.gz` | refusal (H1 bare) | L1 | i_max 5.5, angles [80, 60, 40] | REFUSED/FAILED: enable refused: goal_iq reads -5.5, not 0 -- **no data** | 617158f dirty | - | yes |
| `phase2/hold_bench/hold_bench_20261028_132245.csv.gz` | H1 bare | L1 | i_max 5.5, angles [80, 60, 40] | completed | 617158f dirty | `summaries/phase2/hold_bench/hold_bench_20261028.txt` | yes |
| `phase2/hold_bench/hold_bench_20261028_184306.csv.gz` | H2 payload | L1 | i_max 5.5, angles [80, 60, 40], payload 1.137 kg r 0.14 m angle 0.0 | completed | 617158f dirty | `summaries/phase2/hold_bench/hold_bench_20261028.txt` | yes |
| `phase2/hold_bench/hold_thermal_20261028_194521.csv.gz` | H3 thermal | L1 | i_max 5.5, angles [60], thermal_s 600 | ABORT: exchange failed (all retries used) | 617158f dirty | `summaries/phase2/hold_bench/hold_bench_20261028.txt` | yes |
| `phase2/observer_csvs/observer_sweep_bare_20261028_125644.csv.gz` | H0 sweep | L1 | i_max 5.5, bottom 30 (pre-option defaults) | complete; PARK: parked | not recorded | `summaries/phase2/hold_bench/hold_bench_20261028.txt`, `summaries/phase2/hold_bench/sweep_compare_20261028.txt` | yes |
| `phase2/observer_csvs/observer_sweep_bare_20261028_192538.csv.gz` | H0 sweep | L1 | i_max 5.5, bottom 30 (pre-option defaults) | complete; PARK: parked | not recorded | `summaries/phase2/hold_bench/hold_bench_20261028.txt`, `summaries/phase2/hold_bench/sweep_compare_20261028.txt` | yes |
| `phase2/observer_csvs/observer_sweep_bare_20261028_193116.csv.gz` | H0 sweep | L1 | i_max 5.5, bottom 30 (pre-option defaults) | complete; PARK: parked | not recorded | `summaries/phase2/hold_bench/sweep_compare_20261028.txt` | yes |

### 2026-10-15

| File | Run type | Spring | Key arguments | Outcome | git | Summaries | Run notes |
|---|---|---|---|---|---|---|---|
| `phase2/j_release/j_release_20261015_000441.csv.gz` | J test (release) | L1 | --repeats 1 | stopped after the drop -- error byte 0x90 in free phase | 7612843 dirty | - | yes |
| `phase2/j_release/j_release_20261015_202949.csv.gz` | J test (release) | L1 | --repeats 1 | complete -- 3 releases | c971b22 clean | `summaries/phase2/j_release/j_release_fit_20261015.txt` | yes |
| `phase2/j_release/j_release_20261015_204934.csv.gz` | J test (release) | L1 | --repeats 2 | complete -- 6 releases | c971b22 clean | `summaries/phase2/j_release/j_release_fit_20261015.txt` | yes |
| `phase2/j_release/j_release_20261015_205429.csv.gz` | J test (release) | L1 | --repeats 2 | complete -- 6 releases | c971b22 clean | `summaries/phase2/j_release/j_release_fit_20261015.txt` | yes |
| `phase2/observer_csvs/observer_jsine_bare_0.5Hz_20261015_214657.csv.gz` | J test (sine) | L1 | 0.5 Hz, amp 5.0, centre 65.0 | complete; PARK: parked | not recorded | `summaries/phase2/j_sine/j_sine_fit_20261015.txt` | yes |
| `phase2/observer_csvs/observer_jsine_bare_1.5Hz_20261015_214948.csv.gz` | J test (sine) | L1 | 1.5 Hz, amp 5.0, centre 65.0 | complete; PARK: parked | not recorded | `summaries/phase2/j_sine/j_sine_fit_20261015.txt` | yes |
| `phase2/observer_csvs/observer_jsine_bare_1Hz_20261015_214859.csv.gz` | J test (sine) | L1 | 1.0 Hz, amp 5.0, centre 65.0 | complete; PARK: parked | not recorded | `summaries/phase2/j_sine/j_sine_fit_20261015.txt` | yes |
| `phase2/observer_csvs/observer_jsine_bare_2.5Hz_20261015_215156.csv.gz` | J test (sine) | L1 | 2.5 Hz, amp 5.0, centre 65.0 | complete; PARK: parked | not recorded | `summaries/phase2/j_sine/j_sine_fit_20261015.txt` | yes |
| `phase2/observer_csvs/observer_jsine_bare_2Hz_20261015_215057.csv.gz` | J test (sine) | L1 | 2.0 Hz, amp 5.0, centre 65.0 | complete; PARK: parked | not recorded | `summaries/phase2/j_sine/j_sine_fit_20261015.txt` | yes |
| `phase2/observer_csvs/observer_sweep_bare_20261015_000248.csv.gz` | bare sweep | L1 | i_max 5.5, bottom 30 (pre-option defaults) | complete; PARK: parked | not recorded | - | yes |
| `phase2/observer_csvs/observer_sweep_bare_20261015_202707.csv.gz` | bare sweep | L1 | i_max 5.5, bottom 30 (pre-option defaults) | complete; PARK: parked | not recorded | `summaries/phase2/j_release/j_release_fit_20261015.txt` | yes |
| `phase2/observer_csvs/observer_sweep_bare_20261015_205603.csv.gz` | bare sweep | L1 | i_max 5.5, bottom 30 (pre-option defaults) | complete; PARK: parked | not recorded | `summaries/phase2/hold_bench/sweep_compare_20261028.txt`, `summaries/phase2/j_release/j_release_fit_20261015.txt` | yes |

### 2026-10-14

| File | Run type | Spring | Key arguments | Outcome | git | Summaries | Run notes |
|---|---|---|---|---|---|---|---|
| `phase2/j_release/j_release_20261014_220710.csv.gz` | J test (release) | L1 | --repeats 1 | abort -- hold at 90.0 deg not settled within 3.0 s (\|vel\| 0.001) | 7612843 clean | - | yes |
| `phase2/observer_csvs/observer_sweep_bare_20261014_220311.csv.gz` | bare sweep | L1 | i_max 5.5, bottom 30 (pre-option defaults) | complete; PARK: parked | not recorded | - | yes |
| `phase2/probes/goal_write_probe_20261014_214721.csv.gz` | probe (never enables) | L1 |  | 15 trials logged | not recorded | - | yes |

### 2026-10-13

| File | Run type | Spring | Key arguments | Outcome | git | Summaries | Run notes |
|---|---|---|---|---|---|---|---|
| `phase2/watchdog/watchdog_test_20261013_153347.csv.gz` | watchdog T1-T5 (Mode 0) | L1 |  | T1: PASS; T2: PASS; T5 (after T2): FAIL | not recorded | `summaries/phase2/watchdog/watchdog_test_20261013_153347.txt` | yes |
| `phase2/watchdog/watchdog_test_20261013_154341.csv.gz` | watchdog T1-T5 (Mode 0) | L1 |  | T1: PASS; T2: PASS; T5 (after T2): PASS; T3: RECORD; T5 (after T3): PASS; ABORT: enable failed: torque_enable reads 0, not 1 | not recorded | `summaries/phase2/watchdog/watchdog_test_20261013_154341.txt` | yes |
| `phase2/watchdog/watchdog_test_20261013_155117.csv.gz` | watchdog T1-T5 (Mode 0) | L1 |  | T1: PASS; T2: PASS; T5 (after T2): PASS; T3: RECORD; T5 (after T3): PASS; T4: FAIL (review); T5 (after T4): FAIL; ABORT: a T5 check failed; remaining tests skipped (can't re-arm from an uncleared trip) | not recorded | `summaries/phase2/watchdog/watchdog_test_20261013_155117.txt` | yes |
| `phase2/watchdog/watchdog_test_20261013_173054.csv.gz` | watchdog T1-T5 (Mode 0) | L1 |  | T1: PASS; T2: PASS; T5 (after T2): PASS; T3: RECORD; T5 (after T3): PASS; T4: FAIL (review); T5 (after T4): PASS; T5 re-arm: PASS; T5: PASS | not recorded | `summaries/phase2/watchdog/watchdog_test_20261013_173054.txt` | yes |

### 2026-10-06

| File | Run type | Spring | Key arguments | Outcome | git | Summaries | Run notes |
|---|---|---|---|---|---|---|---|
| `phase2/latency/comm_budget_20261006_201203.csv.gz` | comm budget (no torque) | L1 | gap_ms 0.5, SCHED_FIFO:80 | complete (torque_enable_end 0) | 501db9b dirty | `summaries/phase2/latency/comm_budget_20261006_201203.txt` | yes |
| `phase2/latency/comm_budget_20261006_203436.csv.gz` | comm budget (no torque) | L1 | gap_ms 0.25, SCHED_FIFO:80 | complete (torque_enable_end 0) | 501db9b dirty | `summaries/phase2/latency/comm_budget_20261006_203436.txt` | yes |

### 2026-09-30

| File | Run type | Spring | Key arguments | Outcome | git | Summaries | Run notes |
|---|---|---|---|---|---|---|---|
| `phase2/observer_csvs/observer_sweep_bare_20260930_144400_ABORTED.csv.gz` | bare sweep | L1 | i_max 5.5, bottom 30 (pre-option defaults) | abort -- \|present_iq\| > 4.0 A for 3 consecutive samples (last 4.095 A at 59.6 deg); PARK: parked | not recorded | `summaries/phase2/observer/observer_sweep_bare_20260930_144400_ABORTED.txt` | yes |
| `phase2/observer_csvs/observer_sweep_bare_20260930_150800.csv.gz` | bare sweep | L1 | i_max 5.5, bottom 30 (pre-option defaults) | complete; PARK: parked | not recorded | `summaries/phase2/observer/observer_sweep_bare_20260930_150800.txt`, `summaries/phase2/observer/observer_sweep_wrench_20260930_162234.txt` | yes |
| `phase2/observer_csvs/observer_sweep_bare_20261204_213428.csv.gz` | H0 sweep, **left arm, L1, bare** (`--mirror`) | `--mode sweep --velocity 0.10 --soft-start-s 0.3 --bottom-deg 30 --i-max 8.5 --arm-mass-kg 0 --arm-com-m 0` | complete; parked; limit_i_max restored to 5.5 A | not recorded |
| `phase2/observer_csvs/observer_sweep_bare_20261204_213829.csv.gz` | H0 sweep, **left arm, L1, bare** (`--mirror`) | same as above | complete; parked; limit_i_max restored to 5.5 A | not recorded |
| `phase2/observer_csvs/observer_sweep_bare_20261204_214713.csv.gz` | H0 sweep, **left arm, L2, bare** (`--mirror`) | `--mode sweep --velocity 0.10 --soft-start-s 0.3 --bottom-deg 60 --i-max 8.5 --arm-mass-kg 0 --arm-com-m 0` | complete; parked; limit_i_max restored to 5.5 A | not recorded |
| `phase2/observer_csvs/observer_sweep_bare_20261204_214814.csv.gz` | H0 sweep, **left arm, L2, bare** (`--mirror`) | same as above | complete; parked; limit_i_max restored to 5.5 A | not recorded |
| `phase2/observer_csvs/observer_sweep_wrench_20261204_215447.csv.gz` | H0 sweep, **left arm, L2, plate** (1.137 kg, `--mirror`) | `--mode sweep --velocity 0.10 --soft-start-s 0.3 --bottom-deg 30 --i-max 8.5 --arm-mass-kg 1.137 --arm-com-m 0.213 --park high` | complete; parked; limit_i_max restored to 5.5 A | not recorded |
| `phase2/observer_csvs/observer_sweep_wrench_20261204_220202.csv.gz` | H0 sweep, **left arm, L3, plate** (1.137 kg, `--mirror`) | `--mode sweep --velocity 0.10 --soft-start-s 0.3 --bottom-deg 50 --i-max 10 --arm-mass-kg 1.137 --arm-com-m 0.213 --park high` | complete; parked; limit_i_max restored to 5.5 A | not recorded |
| `phase2/observer_csvs/observer_sweep_wrench_20261204_220235.csv.gz` | H0 sweep, **left arm, L3, plate** (1.137 kg, `--mirror`) | same as above | complete; parked; limit_i_max restored to 5.5 A | not recorded |
| `phase2/observer_csvs/observer_sweep_bare_20261204_220636.csv.gz` | H0 sweep, **left arm, bare, L3** (`--mirror`) | `--mode sweep --velocity 0.15 --soft-start-s 0.3 --bottom-deg 85 --top-deg 112 --i-max 10 --arm-mass-kg 0 --arm-com-m 0` | complete; parked; limit_i_max restored to 5.5 A | not recorded |
| `phase2/observer_csvs/observer_sweep_bare_20261204_220713.csv.gz` | H0 sweep, **left arm, bare, L3** (`--mirror`) | same as above | complete; parked; limit_i_max restored to 5.5 A | not recorded |
| `phase2/observer_csvs/observer_sweep_bare_20261204_220820.csv.gz` | H0 sweep, **left arm, bare, L2** (`--mirror`) | same as above | complete; parked; limit_i_max restored to 5.5 A | not recorded |
| `phase2/observer_csvs/observer_sweep_bare_20261204_220840.csv.gz` | H0 sweep, **left arm, bare, L2** (`--mirror`) | same as above | complete; parked; limit_i_max restored to 5.5 A | not recorded |
| `phase2/observer_csvs/observer_sweep_bare_20261204_220959.csv.gz` | H0 sweep, **left arm, bare, L1** (`--mirror`) | same as above | complete; parked; limit_i_max restored to 5.5 A | not recorded |
| `phase2/observer_csvs/observer_sweep_bare_20261204_221018.csv.gz` | H0 sweep, **left arm, bare, L1** (`--mirror`) | same as above | complete; parked; limit_i_max restored to 5.5 A | not recorded |
| `phase2/stiff_band/stiff_band_id1_20261204_211806.csv.gz` | stiff-band readout (read-only), **left arm, unhomed** (act about -2186 deg) | label "left, Dec 4, stiff spot" | - | - |
| `phase2/stiff_band/stiff_band_id1_20261204_213021.csv.gz` | stiff-band readout (read-only), **left arm, homed** (act about -116 deg) | label "left, Dec 4, stops" | - | - |
| `phase2/observer_csvs/observer_sweep_wrench_20260930_162234.csv.gz` | wrench sweep | L1 | load 0.711 kg @ 0.1651 m, i_max 5.5, bottom 30 (pre-option defaults) | complete; PARK: parked | not recorded | `summaries/phase2/observer/observer_sweep_wrench_20260930_162234.txt` | yes |

### 2026-08-21

| File | Run type | Spring | Key arguments | Outcome | git | Summaries | Run notes |
|---|---|---|---|---|---|---|---|
| `human_live_csvs/human_live_20260821_001640.csv.gz` | Phase 1 live assist (human) | L1 | not recorded in the file | not recorded in the file | not recorded | `summaries/human_live/human_live_20260821_001640.txt` | yes |
| `human_live_csvs/human_live_20260821_002111.csv.gz` | Phase 1 live assist (human) | L1 | not recorded in the file | not recorded in the file | not recorded | `summaries/human_live/human_live_20260821_002111.txt` | yes |
| `human_monitor_csvs/human_monitor_20260821_000840.csv.gz` | Phase 1 monitor, 0 torque (human) | L1 | not recorded in the file | not recorded in the file | not recorded | `summaries/human_monitor/human_monitor_20260821_000840.txt` | yes |
| `human_monitor_csvs/human_monitor_20260821_001025.csv.gz` | Phase 1 monitor, 0 torque (human) | L1 | not recorded in the file | not recorded in the file | not recorded | `summaries/human_monitor/human_monitor_20260821_001025.txt` | yes |

### 2026-08-20

| File | Run type | Spring | Key arguments | Outcome | git | Summaries | Run notes |
|---|---|---|---|---|---|---|---|
| `model_validation_csvs/model_validation_20260820_234335.csv.gz` | model validation sweep (Position Mode) | L1 |  | not recorded in the file | not recorded | `summaries/model_validation/model_validation_20260820_234335.txt`, `summaries/model_validation/model_validation_20260820_235718.txt` | yes |
| `model_validation_csvs/model_validation_20260820_235718.csv.gz` | model validation sweep (Position Mode) | L1 |  | not recorded in the file | not recorded | `summaries/model_validation/model_validation_20260820_235718.txt` | yes |

### 2026-08-18

| File | Run type | Spring | Key arguments | Outcome | git | Summaries | Run notes |
|---|---|---|---|---|---|---|---|
| `human_live_csvs/human_live_20260818_223842.csv.gz` | Phase 1 live assist (human) | L1 | not recorded in the file | not recorded in the file | not recorded | `summaries/human_live/human_live_20260818_223842.txt` | yes |
| `human_live_csvs/human_live_20260818_223956.csv.gz` | Phase 1 live assist (human) | L1 | not recorded in the file | not recorded in the file | not recorded | `summaries/human_live/human_live_20260818_223956.txt` | yes |
| `human_live_csvs/human_live_20260818_224009.csv.gz` | Phase 1 live assist (human) | L1 | not recorded in the file | not recorded in the file | not recorded | `summaries/human_live/human_live_20260818_224009.txt` | yes |
| `human_live_csvs/human_live_20260818_224632.csv.gz` | Phase 1 live assist (human) | L1 | not recorded in the file | not recorded in the file | not recorded | `summaries/human_live/human_live_20260818_224632.txt` | yes |
| `human_monitor_csvs/human_monitor_20260818_223506.csv.gz` | Phase 1 monitor, 0 torque (human) | L1 | not recorded in the file | not recorded in the file | not recorded | `summaries/human_monitor/human_monitor_20260818_223506.txt` | yes |
| `velocity_profile_csvs/velocity_profile_20260818_002929.csv.gz` | velocity profile (motor off, human) | L1 |  | not recorded in the file | not recorded | `summaries/velocity_profile/velocity_profile_20260818_002929.txt` | yes |

### 2026-08-17

| File | Run type | Spring | Key arguments | Outcome | git | Summaries | Run notes |
|---|---|---|---|---|---|---|---|
| `spring_characterization/bidirectional_sweep_20260817_203602.csv.gz` | spring char., discrete-hold, both directions | L1 |  | not recorded in the file | not recorded | `summaries/spring_characterization/bidirectional_sweep_20260817_203602.txt` | yes |
| `spring_characterization/bidirectional_sweep_20260817_204335.csv.gz` | spring char., discrete-hold, both directions | L1 |  | not recorded in the file | not recorded | `summaries/spring_characterization/bidirectional_sweep_20260817_204335.txt` | yes |

### 2026-08-04

| File | Run type | Spring | Key arguments | Outcome | git | Summaries | Run notes |
|---|---|---|---|---|---|---|---|
| `spring_characterization/position_sweep_FINAL_20260804_203506.csv.gz` | spring char., one direction | L1 |  | not recorded in the file | not recorded | `summaries/spring_characterization/position_sweep_FINAL_20260804_203506.txt` | yes |


## Run notes by folder

Per-folder notes: reviews, corrections and context the headers can't carry.

### `human_live_csvs/` — live-torque human runs (assist actually applied)
Producer: `useful_tools/run_assist_human.py --live`. Dates 2026-08-18 and 2026-08-21.

| File | Notes |
|---|---|
| `human_live_20260818_223842.csv.gz` | 2026-08-18 session |
| `human_live_20260818_223956.csv.gz` | 2026-08-18 session |
| `human_live_20260818_224009.csv.gz` | 2026-08-18 session |
| `human_live_20260818_224632.csv.gz` | 2026-08-18 session |
| `human_live_20260821_001640.csv.gz` | 2026-08-21 session |
| `human_live_20260821_002111.csv.gz` | 2026-08-21 session |

### `human_monitor_csvs/` — zero-torque monitor-mode human runs
Producer: `useful_tools/run_assist_human.py --monitor`. Logs what would be
commanded at zero applied torque — same date range as the live runs above.

| File | Notes |
|---|---|
| `human_monitor_20260818_223506.csv.gz` | 2026-08-18 session |
| `human_monitor_20260821_000840.csv.gz` | 2026-08-21 session |
| `human_monitor_20260821_001025.csv.gz` | 2026-08-21 session |

### `model_validation_csvs/` — scripted open-loop model validation
Producer: `useful_tools/validate_model.py`. Actuator drives the arm at
constant velocity in Position Mode while the model computes and logs without
applying anything; used to compare predicted vs. measured residual torque.
Dated 2026-08-20.

| File | Notes |
|---|---|
| `model_validation_20260820_234335.csv.gz` | 2026-08-20 session. Bare-rig run, **held-out** check of the current spring table. Its logged prediction used the wrong load constant (1.5025 kg); see the correction below. Summarized on `main` with gravity recomputed as bare rig. |
| `model_validation_20260820_235718.csv.gz` | 2026-08-20 session. Bare-rig run, **in-sample**: the current `TAU_SPRING_TABLE` was extracted from this run. |

**Missing data**: Five validation runs were made on 2026-08-20/21 at 0.05,
0.10, 0.20, 0.35, and 0.50 rad/s. Only two CSVs were retained, both at
~0.08–0.10 rad/s, and their logged tau_spring values match neither the
original nor the final spring table at every angle, so it is unclear whether
they are two of the five runs or later re-runs. No retained data exists at
0.05, 0.20, 0.35, or 0.50 rad/s. The friction-vs-velocity fit and the
±0.006 Nm reproducibility claim in CONTROL_DESIGN_STATE_v4.md are not
reproducible from retained raw data; re-collection is planned.

**Update (corrected 2026-09-25)**: both retained CSVs are bare-rig runs from
the same session at the same speed.

- `model_validation_20260820_235718.csv.gz`: logged `tau_gravity` matches
  `RIG_MGL` alone. Its error against its own logged spring values is
  +0.009 Nm mean, 0.142 Nm max. The current `TAU_SPRING_TABLE` was
  extracted from this run (all 20 entries identical), so it is **in-sample**:
  its near-zero error against the current table is fit residual, not
  predictive accuracy.
- `model_validation_20260820_234335.csv.gz`: the **held-out** check. It is
  **not anomalous**. It was logged while `validate_model.py` hardcoded
  `ARM_MASS_KG = 1.5025` at 0.2739 m, so its logged `tau_gravity` (~5.1 Nm
  at vest 90°, implied mgL 5.1384 Nm) and `residual_predicted` assume a
  wrench that was not fitted. Evidence that the rig was bare: its
  leg-averaged `KT*iq_measured` matches `RIG_MGL`-only gravity minus spring,
  and matches `235718` within 0.044 Nm at every 5° bin; a 1.5 kg load at
  274 mm would have shifted iq by about +6 A. With gravity recomputed from
  `RIG_MGL` alone, its error against the current table is **+0.021 Nm mean,
  0.054 Nm max, 17 bins**.

The 2026-09-17 version of this note called `234335` a "sign-mismatch
anomaly" (negative `iq_measured` against a positive loaded prediction).
That was a misdiagnosis: the sign mismatch came from the wrong load
constant in the logged prediction, not from the measurement. `234335` was
removed from `main` at that time; `main` now carries its summary
(`logs/summaries/model_validation_20260820_234335.txt`). To stop this
recurring, `validate_model.py` now requires `--arm-mass-kg` and
`--arm-com-m` and writes both into every CSV row.

### `velocity_profile_csvs/` — velocity-threshold characterization sweep
Producer: `useful_tools/Velocity_profile.py`. Actuator disabled throughout;
collects labeled velocity distributions across trial conditions (intentional
lifts vs. incidental/quiet motion) used to tune `V_ON`/`V_HI`. Dated
2026-08-18.

| File | Notes |
|---|---|
| `velocity_profile_20260818_002929.csv.gz` | 2026-08-18 session |

### `spring_characterization/` — position-mode spring/friction sweeps
Two producers, both single-CSV-per-run:

| File | Producer | Notes |
|---|---|---|
| `bidirectional_sweep_20260817_203602.csv.gz` | `useful_tools/Bidirectional_sweep.py` | 2026-08-17, descend-then-ascend sweep; direction-separated to help cancel friction |
| `bidirectional_sweep_20260817_204335.csv.gz` | `useful_tools/Bidirectional_sweep.py` | 2026-08-17, second sweep |
| `position_sweep_FINAL_20260804_203506.csv.gz` | `useful_tools/position_hold_characterization.py` | 2026-08-04, single-direction only (friction and spring torque are confounded in this file — see `Bidirectional_sweep.py`'s own docstring) |

### `cyclictest/` — scheduling-latency measurements, grouped by campaign

#### `cyclictest/2026-07_stock_initial/`
Idle/loaded stock-kernel latency measurements taken 2026-07-18. **Kernel was
stock at the time, not PREEMPT_RT**, so these are baseline numbers, not
RT-kernel results. The protocol differs from 2026-09 (100k cycles per
thread, different load), so they are not directly comparable with it.

| File | Notes |
|---|---|
| `idle_20260718_015245.log` | `cyclictest` histogram, idle system |
| `loaded_20260718_020500.log` | `cyclictest` histogram, loaded system |
| `loaded_v220260718_021707.log` | `cyclictest` histogram, loaded system, second run |
| `Initial_Cyclic_Values.txt` | Summary of `cyclictest -t` output across 500Hz/800Hz idle/loaded conditions |
| `README.md` | Short human-written note recording max-latency numbers for the above runs |

#### `cyclictest/2026-09_stock_vs_rt/`
Stock vs PREEMPT_RT comparison on the same 6.18.50 source, 800 Hz interval,
10-minute idle and loaded runs. `README.md` here is identical to the one on
`main` and holds the results and percentile table.

| Folder / file | Notes |
|---|---|
| `README.md` | Protocol, results for both kernels, and the stock-vs-RT comparison |
| `stock_6.18.50/` | Stock `6.18.50+rpt-rpi-v8`, recorded 2026-09-24: idle and loaded histograms, conditions snapshots, and a README with the full test record (commands, clock lock, power, background processes, percentiles) |
| `rt_6.18.50-v8-rt1/` | PREEMPT_RT `6.18.50-v8-rt1`, recorded 2026-09-25: idle and loaded histograms, stress-ng log, four conditions snapshots, and a README with the full test record, results interpretation and procedural differences from stock |

### `phase2/observer_csvs/` — Phase 2 observer excitation runs
Producer: `useful_tools/observer_excitation.py`. Actuator drives the arm in
Position Mode (sweep: constant-velocity down/up legs; sine: smoothstep-ramped
sinusoid) and logs goal, position, velocity register, present_iq and
temperatures every loop, with `loop_dt`. Every file starts with `#` header
lines (argv, all limits, set/readback of gains and limits, park target) and
ends with `# END:` / `# PARK:` outcome lines; read with
`pd.read_csv(path, comment='#')`. The `# ... started` header line (time of
enable) is the authoritative start time. Dated 2026-09-30 to 2026-10-29.

Provenance: observer_excitation.py logs no git hash. The Oct 14–15 sweeps
have the 17-column schema of the committed `501db9b` version. The `jsine`
runs have the 20-column schema (adds `t_pos, t_vel, t_iq`) of the version
committed later in `94a319f`; the file was last modified Oct 15 21:42,
before the first sine run. The Oct 28 sweeps are told apart by their
`limit_position_max` read-back: `125644` used 118° (the committed `617158f`
version), and `192538` / `193116` used 125° (the version committed in `066bf1d`).

| File | Notes |
|---|---|
| `observer_sweep_bare_20260930_144400_ABORTED.csv.gz` | Bare rig, sweep at 0.10 rad/s, **aborted** on the down leg: \|present_iq\| > 4.0 A for 3 samples (4.095 A at act 59.6°). The 4.0 A threshold came from a friction-free estimate; normal bare down-leg current is 3.2–4.8 A (August `model_validation` runs), so it was raised to 5.0 A (trip 5.3 A). Run with the old park: parked LOW at 24° (up to −4.8 A pulling against the spring), and on release the bare arm sprang into the top stop. The park now goes HIGH (110°) on a bare rig. |
| `observer_sweep_bare_20260930_150800.csv.gz` | Bare rig, sweep at 0.10 rad/s, **complete**, with the fixed settings: current abort 5.0 A ×3 / trip 5.3 A, sweep 100→30→100°, park HIGH at 110°. Peak \|present_iq\| 4.62 A. |
| `observer_sweep_wrench_20260930_162234.csv.gz` | Light wrench, **0.711 kg @ 0.1651 m** (per-row `arm_mass_kg`/`arm_com_m`; "wrench" in the name only means mass ≠ 0), sweep at 0.10 rad/s, **complete**, same limits as `150800`. Park chosen from the torque model: net = τ_spring 3.021 − τ_gravity 2.240 = +0.781 Nm at vest 96°, so the spring wins and it parked HIGH at 110°. Peak \|present_iq\| 2.75 A (approach leg, act 107°). |
| `observer_sweep_bare_20261014_220311.csv.gz` | Bare rig, sweep at 0.10 rad/s, `--soft-start-s 0.3`, **complete**, parked. Peak \|present_iq\| 4.67 A. Same-session sweep before `j_release_20261014_220710`. |
| `observer_sweep_bare_20261015_000248.csv.gz` | As `220311`, **complete**, parked. Peak \|present_iq\| 4.62 A. Same-session sweep before `j_release_20261015_000441`. |
| `observer_sweep_bare_20261015_202707.csv.gz` | As `220311`, **complete**, parked. Peak \|present_iq\| 4.64 A. The **before** sweep of the J release fit (`main`: `logs/summaries/phase2/j_release/j_release_fit_20261015.txt`). |
| `observer_sweep_bare_20261015_205603.csv.gz` | As `220311`, **complete**, parked. Peak \|present_iq\| 4.59 A. The **after** sweep of the J release fit. Against `202707`: RMS dy 0.017 (max 0.030), RMS df 0.053 (max 0.087) N m over 14 bins, act 33–98°, so STABLE. Their average y sits 0.01–0.11 N m below `TAU_SPRING_TABLE` − rig gravity at act 43–98°. |
| `observer_jsine_bare_0.5Hz_20261015_214657.csv.gz` | J sine test (`--j-sine`): bare, centre 65°, amp 5°, 6 cycles, limit_velocity_max 2.0 / limit_acc_max 30 for the run. **Complete**, parked. Peak \|present_iq\| 3.77 A. Measured amplitude 2.52° of the 5° goal. |
| `observer_jsine_bare_1Hz_20261015_214859.csv.gz` | As `0.5Hz`, 1.0 Hz, 8 cycles. **Complete**, parked. Peak 3.60 A. Measured amplitude 1.50°. |
| `observer_jsine_bare_1.5Hz_20261015_214948.csv.gz` | As `0.5Hz`, 1.5 Hz, 10 cycles. **Complete**, parked. Peak 3.66 A. Measured amplitude 1.24°. |
| `observer_jsine_bare_2Hz_20261015_215057.csv.gz` | As `0.5Hz`, 2.0 Hz, 12 cycles. **Complete**, parked. Peak 3.79 A. Measured amplitude 1.04°. |
| `observer_jsine_bare_2.5Hz_20261015_215156.csv.gz` | As `0.5Hz`, 2.5 Hz, 14 cycles. **Complete**, parked. Peak 3.64 A. Measured amplitude 0.95°. J sine fit over the five runs (`main`: `logs/summaries/phase2/j_sine/j_sine_fit_20261015.txt`): J −0.025 kg m², R² 0.36, verdict **INCOMPLETE**. The arm tracked only 19–50 % of the goal amplitude (stick-slip). |
| `observer_sweep_bare_20261028_125644.csv.gz` | Oct 28 H0 (args as `20261014_220311`), **complete**, parked. Peak \|present_iq\| 4.59 A (lowest-of-3 4.44). Ran with the **old** `limit_position_max` = 118° (read-back 2.05949 rad). Per `observer_excitation.py`'s comment, the park release's bounce past 118° latched Joint Limit (0x90) after this run. That isn't recorded in this CSV, which ends `PARK: parked`. The session sweep passed to every Oct 28 `hold_bench_test` run. |
| `observer_sweep_bare_20261028_192538.csv.gz` | Oct 28 evening H0, **complete**, parked. Peak 4.66 A (lowest-of-3 4.50). First run with `limit_position_max` = **125°** (read-back 2.18166 rad; the fix committed on `main` in `066bf1d`). Against `125644` (389 min earlier): RMS dy 0.084 (max 0.123), RMS df 0.027 N m, so **MOVED** (`main`: `logs/summaries/phase2/hold_bench/sweep_compare_20261028.txt`). |
| `observer_sweep_bare_20261028_193116.csv.gz` | Repeat of `192538`, 6 min later, limit 125°. **Complete**, parked. Peak 4.63 A (lowest-of-3 4.48). Against `192538`: RMS dy 0.025, RMS df 0.018 N m, so STABLE. |
| `observer_sweep_bare_20261029_132956.csv.gz` | Oct 29, **spring Level 2** (Low zone; every run from here on). H0 at `--i-max 7 --bottom-deg 40`. **Aborted on the down leg**: \|present_iq\| > 6.5 A for 3 samples (last 6.751 A at 73.7°); parked; limit restored to 5.5. Peak 6.75 A. No up leg, so `sweep_tables` can't use it. |
| `observer_sweep_bare_20261029_141902.csv.gz` | Repeat of `132956`, same arguments, same **abort** (6.638 A at 77.0°); parked, limit restored. Peak 6.64 A. No up leg. |
| `observer_sweep_bare_20261029_142652.csv.gz` | H0 at `--i-max 8.5 --bottom-deg 60`, **complete**, parked, limit restored. Peak 8.12 A, lowest-of-3 7.86 A: **0.14 A under the 8.0 A abort**. The session sweep for every Oct 29 hold run. |
| `observer_sweep_bare_20261029_145313.csv.gz` | As `142652`, **complete**. Peak 7.79 A, lowest-of-3 7.65 A (0.35 A margin). Against `142652` (26 min earlier): RMS dy 0.028, df 0.025 N m over 8 bins, so STABLE (`main`: `logs/summaries/phase2/hold_bench/sweep_compare_20261029.txt`; its margin column assumes 5.0 A, so ignore it for these runs). |

### `phase2/hold_bench/` — torque-mode hold bench test (H1–H3)
Producer: `useful_tools/hold_bench_test.py` (on `main` since `617158f`; the file
itself is unchanged since then). **Enables torque (Mode 0).** A software PID hold
on position at 80 / 60 / 40° (settle 3 s, still 10 s, creep ±1° at 0.25 Hz x 3),
then a ramp to 118° and a fade. `--payload-*` gives H2; `--thermal` gives H3, one
still hold at 60° for up to 600 s (rows logged at 50 Hz). One row per 2 ms cycle;
`#` header (git hash + dirty flag, argv-equivalent settings, the `--sweep` path,
gain read-back, predictions, release check); `#` footer (disable confirmation,
`quick:` numbers, `END`). Read with `pd.read_csv(path, comment='#')`. All runs log
`git 617158f dirty=yes`: the `enable()` mode-first fix in `bear_interface.py`
was uncommitted at the time (committed in `066bf1d`). Every run used the session
sweep `observer_sweep_bare_20261028_125644`. Analysed by `analyze_hold_bench.py`
(`main`: `logs/summaries/phase2/hold_bench/hold_bench_20261028.{txt,png}`).
Oct 29 runs (spring Level 2) log `git 8deb8e4` and used the session sweep
`observer_sweep_bare_20261029_142652` (`main`: `hold_bench_20261029_L2.{txt,png}`).
Dated 2026-10-28 to 2026-10-29.

| File | Notes |
|---|---|
| `hold_bench_20261028_131713.csv.gz` | Bare holds. **Refused at `enable()`**: `goal_iq reads -5.5, not 0`. The old `enable()` wrote goal_iq while the actuator was still in Position Mode (mode 2) after the sweep, where goal_iq writes are ignored. Never enabled; `disable()` confirmed, watchdog reset to 0. Header and footer only, no rows. |
| `hold_bench_20261028_131743.csv.gz` | Same as `131713`, 30 s later, same refusal. No rows. These two refusals led to the mode-first `enable()` fix. |
| `hold_bench_20261028_132245.csv.gz` | **H1**, bare, **completed**. Peak \|iq\| 4.14 A. Creep u vs the sweep's −y: 80° −0.001, 60° −0.042, 40° −0.018 N m; hunting ≤ 0.25° p-p. The final ramp ended at 112.4° (the arm reached the stop). Loop dt median 2.00 ms, max 3.23 ms; no error bytes. |
| `hold_bench_20261028_184306.csv.gz` | **H2**, 1.137 kg payload, run with `--payload-r-m 0.14`, but the **measured r is 0.213 m**. **Completed**. Peak \|iq\| 3.11 A. The committed summary's H2 ratios (1.45 / 1.63 / 1.53, "rethink") use the wrong 0.14 m. With 0.213 m, delta-u / (m·g·r·sin) is **0.95 / 1.08 / 1.00** at 80 / 60 / 40°. Also, the header's release check (+0.248 N m, accepted) used 0.14 m. With 0.213 m it would have **refused**: −0.49 N m at 38.5°, which friction (0.93 N m) would hold, so a released weight would not have fallen. The final ramp ended at 103.3°. |
| `hold_thermal_20261028_194521.csv.gz` | **H3**, bare, still hold at 60°, `--thermal-s 600`. **Aborted after 451 s of the hold: `exchange failed (all retries used)`**, a comm failure, with no error bytes before it. `disable()` was confirmed on attempt 1 and the watchdog reset. 1.92 A rms (u −1.28 N m); winding 25.5 → 26.75 °C, powerstage 28.8 → 32.1 °C (first → last row of the hold). Peak \|iq\| 3.84 A. |
| `hold_bench_20261029_143245.csv.gz` | Oct 29, **spring Level 2**. **H1**, bare, `--i-max 8.5` (abort 8.0 A), angles 90 / 80 / 70°. All three holds and creeps ran (creep u −2.864 / −2.892 / −3.640 N m; at 70° the creep stuck, 0.75° amplitude, "in between" in the summary). **Aborted on the final up-ramp**: speed 2.04 rad/s from position for 3 cycles. The arm broke away to 79.3° with the target at 75.5°. Disable confirmed, limit restored. Peak \|iq\| 7.57 A. |
| `hold_bench_20261029_144749.csv.gz` | **H2** (1.137 kg, r 0.213 m) at `--i-max 8.5`. **Refused**: `limit_i_max read back 5.5, wrote 8.5 A`. `set_current_limit()` was called while disabled, but the write did not take, so the read-back check refused before enable. Disable confirmed, limit (re)written 5.5. Header and footer only, **no data**. |
| `hold_bench_20261029_145004.csv.gz` | **H2**, 1.137 kg at r **0.213 m** (measured), angles 90 / 80°, `--i-max 8.5`. **Completed**; the final ramp ended at 112.4°. Release check +1.210 N m. Peak \|iq\| 4.95 A. H2 ratio 1.43 at 90° ("rethink") and 1.13 at 80° ("looks good") in the summary. |
| `hold_thermal_20261029_150849.csv.gz` | **H3** with `--idle-s 1200 --thermal-s 1200 --i-max 7.5` at 95°. **Aborted in the idle log** (motor disabled, never armed): `idle log: read failed` after 2334 idle rows (~467 s). A comm failure with the motor off. |
| `hold_thermal_20261029_151735.csv.gz` | Same as `150849`, same **abort**: `idle log: read failed` after 2362 idle rows (~472 s), motor disabled. |
| `hold_thermal_20261029_153336.csv.gz` | **H3**, `--idle-s 120 --thermal-s 1200 --i-max 7.5`, still hold at 95°. Idle log flat (winding 25.25 → 25.00 °C). **Aborted after 349 s of the hold: `exchange failed (all retries used)`**, a comm failure; disable confirmed, limit restored. 4.82 A rms (u −3.23 N m); winding 26.0 → 31.2 °C, powerstage 28.7 → 36.4 °C. Peak \|iq\| 5.99 A. **The only Oct 29 run logged `dirty=yes`: it ran with `COMM_TRY_NUM = 5`** (committed value 3) in `main_controller/config.py`, edited at 15:09:39 and put back at 15:39:44 (VS Code local history). It still failed with 5 retries. |

### `phase2/j_release/` — J release test (Block 4, abandoned method)
Producer: `useful_tools/j_release_test.py` (on `main` since `fdf0c7a`, last
changed in `c971b22`; each file logs the git hash it ran at). **Enables torque (Position Mode).** Bare rig: holds
the arm at 90 / 75 / 60° in Position Mode, then `disable()` releases it and
the spring drives it free into the top stop while the script only reads. One
row per bus cycle; `#` header (argv, plan, settle/free rules, script git hash
and dirty flag); `#` footer with one line per release and an `END` line. Read
with `pd.read_csv(path, comment='#')`. Fitted by `fit_j_release.py`, verdict
**INCOMPLETE** (`main`: `logs/summaries/phase2/j_release/j_release_fit_20261015.txt`).
Dated 2026-10-14 to 2026-10-15.

| File | Notes |
|---|---|
| `j_release_20261014_220710.csv.gz` | git `7612843`, clean. `--repeats 1`. **Aborted** before the first release: the hold at 90° did not settle within 3.0 s (\|vel\| 0.001). No release. |
| `j_release_20261015_000441.csv.gz` | git `7612843`, **dirty**. `--repeats 1`. One release from 90° (hold −3.005 A, peak \|vel\| 5.03 rad/s), then **stopped**: error byte 0x90 (bit 4, Joint Limit) in the free phase. |
| `j_release_20261015_202949.csv.gz` | git `c971b22`, clean. `--repeats 1`, **complete**, 3 releases (90 / 75 / 60°). Hold current −2.55 / −2.95 / −3.56 A; peak \|vel\| 3.07 / 4.27 / 5.37 rad/s; `disable()` confirmed on attempt 1 in ≤ 2.2 ms each. Used in the fit. |
| `j_release_20261015_204934.csv.gz` | git `c971b22`, clean. `--repeats 2`, **complete**, 6 releases. Peak \|vel\| 3.78–5.46 rad/s (highest from 60°). Used in the fit. |
| `j_release_20261015_205429.csv.gz` | git `c971b22`, clean. `--repeats 2`, **complete**, 6 releases. Peak \|vel\| 3.49–5.78 rad/s (highest from 60°). Used in the fit. In all three fitted files the 60° releases had only 4–5 window samples (< 8), so they were unusable. |

### `phase2/probes/` — one-off register probes
| File | Notes |
|---|---|
| `goal_write_probe_20261014_214721.csv.gz` | `goal_write_probe.py` (added on `main` in `7612843`). **Never enables.** Trials A (mode already 2), B (goal written right after the mode change) and C (50 ms wait), 5 each; rows `trial, k, mode_ms, present, goal_before, first_read, last_read, reads, match_ms`. 14 of 15 writes read back after 58.9 ms (±0.05 ms) in every trial type. A1 (a 0.0325 rad step) was only 0.0232 rad along after 100 ms. So the read-back is a motion-profiled setpoint, not a lost write. This is the basis for `enable_position_mode()`'s settle poll and `GOAL_SETTLE_S`. |

### `phase2/latency/` — serial comm-budget timing
Producer: `useful_tools/measure_comm_budget.py` (added on `main` in
`8738d4d`). Read-only: actuator never enabled; the only register written is
`goal_iq = 0.0`. Times 5000 calls each (+20 warmup) of `ping`,
`get_present_position`, `get_state` (4 single reads), `bulk_read_3`
(pos/vel/iq), `bulk_rw_3_goal_iq0` and `bulk_rw_state4_goal_iq0` (get_state's
four registers), with a `--gap-ms` sleep between calls outside the timed
region. One row per call: `method, i, dt_us, ok, err, fresh_boot, sched`.
`#` header lines record config-register readback, ping scan,
torque_enable/goal_iq at start and end, present_position vs. the 2.0328 rad
top stop, scheduler/affinity, xhci IRQ counts, latency_timer, and the stats
table; read with `pd.read_csv(path, comment='#')`. Both runs log
`git: 501db9b dirty: yes` because the script was uncommitted at the time.
The committed `8738d4d` file is the one that ran: it was last modified at
20:08, before either run. Dated 2026-10-06.

| File | Notes |
|---|---|
| `comm_budget_20261006_201203.csv.gz` | SCHED_FIFO 80, CPU 3, `--gap-ms 0.5`, fresh_boot yes. **Complete**, 0 failures and 0 non-0x80 error bytes on every method; torque_enable 0 and goal_iq 0.0 at start and end. Medians: single-transaction methods 489.5–489.7 µs, get_state 3487.9 µs. Max ≤ 1397.9 µs except get_state 4273.3 µs. present_position 2.0214 rad (115.82°), −0.65° from the expected top stop. |
| `comm_budget_20261006_203436.csv.gz` | Same as `201203` but `--gap-ms 0.25`. **Complete**, 0 failures, 0 non-0x80 error bytes. Medians: single-transaction 739.5–740.2 µs, get_state 3738.3 µs. Max: ping 2742.7, bulk_rw_state4 4119.4, get_state 5736.2 µs, others ≤ 1423.6 µs. |

In both runs, single-transaction median + gap ≈ 1 ms, and get_state's median
≈ that median + 3 × 1 ms. That fits replies being paced by a 1 ms cycle
(FTDI `latency_timer` = 1 ms is logged in the header), so per-call medians
here reflect the phase within that cycle, not the actuator's turnaround. No
SCHED_OTHER (plain) run yet.

### `phase2/watchdog/` — Mode 0 watchdog bench test (T1–T5)
Producer: `useful_tools/watchdog_bench_test.py` (committed on `main` in
`0e33864`). **Enables torque (Mode 0).** Bare rig, arm resting on the top
stop, watchdog 10 ms, 500 Hz loop with one bulk `exchange()` per loop. Tests:
T1 feed `goal_iq = 0` for 10 s; T2 total silence → trip with bit 3 within
12 ms; T3 reads only, no writes → RECORD whether it trips; T4 command −0.5 A
then silence → after the trip \|iq\| < 0.1 A; T5 `disable()` clears the trip
and re-arms. Pass/fail lines are in the `#` header; rows are
`test, t_s, dt_ms, action, pos_rad, vel_rad_s, iq_A, iq_sent_A, err, note`;
read with `pd.read_csv(path, comment='#')`. Dated 2026-10-13.

Provenance: the script file was last edited at 15:43:08, so runs 2–4 used
the committed `0e33864` version. Run 1 used an earlier, uncommitted version.
`bear_interface.py` was last edited at 17:27:47, so only run 4 used the
committed `0e33864` version.

| File | Notes |
|---|---|
| `watchdog_test_20261013_153347.csv.gz` | Run 1, SCHED_OTHER, no pinning. T1 PASS (max dt 5.65 ms), T2 PASS (bit 3 after 12.8 ms). T5 **FAIL**: read once ~1 ms after `disable()`, still torque_enable 3 / 0x88. The T5 procedure was then changed to poll every 5 ms for up to 500 ms. T3/T4 not run. |
| `watchdog_test_20261013_154341.csv.gz` | Run 2, SCHED_FIFO 80, CPU 3. T1 PASS (max dt 3.14 ms), T2 PASS (12.6 ms), T5 PASS (0.9 ms). T3 RECORD: reads alone **do** keep the watchdog alive (no trip in 100 ms). T5 PASS (0.8 ms). Then **ABORT** at T4: enable failed (torque_enable read 0). |
| `watchdog_test_20261013_155117.csv.gz` | Run 3, FIFO 80, CPU 3. T1/T2/T3/T5 as run 2. T4 **FAIL (review)**: max \|iq\| 0.196 A over 17 post-trip reads (max \|vel\| 0.088 rad/s). Reviewed 2026-10-13: PASS by the ‘damping only’ clause pinned before review (every post-trip read with \|iq\| ≥ 0.1 A opposes velocity with \|vel\| > 0.01 rad/s). The CSV header’s ‘FAIL (review)’ is the script’s automatic < 0.1 A check only. T5 after T4 **FAIL**: `disable()` did not clear within 500 ms; a lone `torque_enable = 0` cleared it in 1.0 ms. Aborted, re-arm not tested. |
| `watchdog_test_20261013_173054.csv.gz` | Run 4, FIFO 80, CPU 3, committed `bear_interface.py`. T1 PASS (max dt 3.24 ms), T2 PASS (12.6 ms), T3 RECORD as before, T5 PASS (2.9 / 2.8 ms). T4 **FAIL (review)**: max \|iq\| 0.191 A over 17 reads (max \|vel\| 0.105 rad/s). Reviewed 2026-10-13: PASS by the ‘damping only’ clause pinned before review (every post-trip read with \|iq\| ≥ 0.1 A opposes velocity with \|vel\| > 0.01 rad/s). The CSV header’s ‘FAIL (review)’ is the script’s automatic < 0.1 A check only. T5 after T4 PASS (23.9 ms), re-arm PASS, final T5 PASS (3.8 ms). Only run to reach the end. |

### Other

| File | Notes |
|---|---|
| `Encoder_values.txt` | Standalone note recording an encoder homing-offset value; not a timestamped run |
