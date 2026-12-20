### Stage 1 — ood

Stage 1, split `ood`: 60 maps x 5 fall seeds. Speed table: mixed (see ml/speed_table.yaml `source`). Fail penalty K = 600 s in the planners' cost; a fall ends the episode.

| Method | Episodes | Success [95 % CI] | Falls | Timeouts | Blocked moves / ep | Time / expert plan (mean, median; successes) | STE | Switches / ep |
|---|---|---|---|---|---|---|---|---|
| expert (oracle) | 300 | 93.7 % [90.3, 95.9] | 6.3 % | 0.0 % | 0.00 | 1.000, 1.000 | 0.937 | 3.18 |
| always normal | 300 | 70.3 % [64.9, 75.2] | 29.7 % | 0.0 % | 0.00 | 0.951, 0.939 | 0.752 | 0.00 |
| rule-based | 300 | 93.0 % [89.5, 95.4] | 7.0 % | 0.0 % | 0.00 | 1.207, 1.140 | 0.792 | 4.09 |
| BC | 300 | 91.3 % [87.6, 94.0] | 7.0 % | 1.7 % | 0.00 | 1.064, 1.031 | 0.870 | 3.03 |
| BC+DAgger | 300 | 83.7 % [79.1, 87.4] | 9.3 % | 7.0 % | 0.00 | 1.059, 1.014 | 0.800 | 2.98 |

Falls by terrain (style used), all episodes:

* expert (oracle): slippery (steady) 6, soft (steady) 3, slope (steady) 3, rough (careful) 2, bumpy (normal) 2, smooth (fast) 2, slippery (careful) 1
* always normal: rough (normal) 35, slippery (normal) 34, slope (normal) 10, soft (normal) 6, bumpy (normal) 4
* rule-based: slope (steady) 6, smooth (fast) 4, bumpy (normal) 4, soft (steady) 3, rough (careful) 2, slippery (careful) 2
* BC: slippery (steady) 12, soft (steady) 2, rough (steady) 2, slope (steady) 2, smooth (fast) 2, slippery (careful) 1
* BC+DAgger: slippery (steady) 11, smooth (fast) 5, soft (steady) 4, soft (normal) 1, rough (normal) 1, bumpy (steady) 1, slippery (careful) 1, bumpy (normal) 1, rough (steady) 1, slope (steady) 1, smooth (steady) 1
