### Stage 1 — test

Stage 1, split `test`: 100 maps x 5 fall seeds. Speed table: mixed (see ml/speed_table.yaml `source`). Fail penalty K = 600 s in the planners' cost; a fall ends the episode.

| Method | Episodes | Success [95 % CI] | Falls | Timeouts | Blocked moves / ep | Time / expert plan (mean, median; successes) | STE | Switches / ep |
|---|---|---|---|---|---|---|---|---|
| expert (oracle) | 500 | 96.6 % [94.6, 97.9] | 3.4 % | 0.0 % | 0.00 | 1.000, 1.000 | 0.966 | 2.22 |
| always normal | 500 | 86.0 % [82.7, 88.8] | 14.0 % | 0.0 % | 0.00 | 1.091, 1.054 | 0.814 | 0.00 |
| rule-based | 500 | 96.0 % [93.9, 97.4] | 4.0 % | 0.0 % | 0.00 | 1.156, 1.064 | 0.852 | 2.57 |
| BC | 500 | 92.6 % [90.0, 94.6] | 5.2 % | 2.2 % | 0.00 | 1.042, 1.005 | 0.897 | 2.31 |
| BC+DAgger | 500 | 95.0 % [92.7, 96.6] | 4.4 % | 0.6 % | 0.00 | 1.043, 1.003 | 0.920 | 2.22 |

Falls by terrain (style used), all episodes:

* expert (oracle): slope (steady) 5, slippery (steady) 5, soft (steady) 3, smooth (normal) 2, bumpy (normal) 1, bumpy (steady) 1
* always normal: rough (normal) 24, slope (normal) 21, slippery (normal) 15, soft (normal) 6, bumpy (normal) 2, smooth (normal) 2
* rule-based: slope (steady) 7, smooth (fast) 4, soft (steady) 4, bumpy (normal) 3, slippery (careful) 2
* BC: slippery (steady) 7, slope (steady) 5, soft (steady) 5, smooth (steady) 3, smooth (normal) 2, bumpy (normal) 1, rough (careful) 1, smooth (fast) 1, bumpy (steady) 1
* BC+DAgger: slope (steady) 4, slippery (steady) 4, smooth (fast) 3, soft (steady) 2, rough (careful) 2, smooth (normal) 2, smooth (steady) 2, bumpy (normal) 1, rough (steady) 1, bumpy (steady) 1
