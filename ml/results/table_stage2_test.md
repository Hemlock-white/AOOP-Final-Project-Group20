### Stage 2 — test

Stage 2, split `test`: 100 maps x 5 fall seeds. Speed table: mixed (see ml/speed_table.yaml `source`). Fail penalty K = 600 s in the planners' cost; a fall ends the episode.

| Method | Episodes | Success [95 % CI] | Falls | Timeouts | Blocked moves / ep | Time / expert plan (mean, median; successes) | STE | Switches / ep |
|---|---|---|---|---|---|---|---|---|
| expert (oracle) | 500 | 96.6 % [94.6, 97.9] | 3.4 % | 0.0 % | 0.00 | 1.000, 1.000 | 0.966 | 2.22 |
| belief replanner | 500 | 95.4 % [93.2, 96.9] | 4.6 % | 0.0 % | 0.00 | 1.251, 1.184 | 0.787 | 3.72 |
| always normal | 500 | 78.8 % [75.0, 82.2] | 21.2 % | 0.0 % | 0.00 | 1.245, 1.160 | 0.669 | 0.00 |
| rule-based | 500 | 94.2 % [91.8, 95.9] | 5.8 % | 0.0 % | 0.00 | 1.237, 1.185 | 0.782 | 4.78 |
| BC | 500 | 82.4 % [78.8, 85.5] | 11.8 % | 5.8 % | 0.00 | 1.156, 1.070 | 0.737 | 2.49 |
| BC+DAgger | 500 | 94.0 % [91.6, 95.8] | 6.0 % | 0.0 % | 0.00 | 1.168, 1.051 | 0.847 | 2.32 |

Falls by terrain (style used), all episodes:

* expert (oracle): slope (steady) 5, slippery (steady) 5, soft (steady) 3, smooth (normal) 2, bumpy (normal) 1, bumpy (steady) 1
* belief replanner: slippery (steady) 7, slope (steady) 4, soft (normal) 3, rough (fast) 2, slippery (careful) 1, smooth (steady) 1, rough (careful) 1, bumpy (normal) 1, rough (normal) 1, bumpy (steady) 1, rough (steady) 1
* always normal: rough (normal) 54, slippery (normal) 24, slope (normal) 14, soft (normal) 7, smooth (normal) 4, bumpy (normal) 3
* rule-based: slope (steady) 6, soft (steady) 4, bumpy (normal) 4, smooth (fast) 4, rough (fast) 2, slippery (careful) 2, bumpy (fast) 2, rough (steady) 1, slope (normal) 1, rough (normal) 1, soft (fast) 1, slippery (normal) 1
* BC: slippery (steady) 12, slope (normal) 6, slope (steady) 5, bumpy (normal) 5, smooth (fast) 4, slippery (normal) 4, soft (steady) 4, rough (careful) 4, rough (fast) 3, slippery (fast) 2, slippery (careful) 2, rough (normal) 1, bumpy (fast) 1, soft (normal) 1, slope (careful) 1, rough (steady) 1, smooth (steady) 1, bumpy (steady) 1, smooth (normal) 1
* BC+DAgger: slippery (steady) 8, slope (steady) 5, rough (careful) 4, soft (steady) 3, rough (steady) 3, bumpy (normal) 3, rough (fast) 2, rough (normal) 1, bumpy (steady) 1
