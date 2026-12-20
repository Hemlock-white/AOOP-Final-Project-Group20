### Stage 2 — ood

Stage 2, split `ood`: 60 maps x 5 fall seeds. Speed table: mixed (see ml/speed_table.yaml `source`). Fail penalty K = 600 s in the planners' cost; a fall ends the episode.

| Method | Episodes | Success [95 % CI] | Falls | Timeouts | Blocked moves / ep | Time / expert plan (mean, median; successes) | STE | Switches / ep |
|---|---|---|---|---|---|---|---|---|
| expert (oracle) | 300 | 93.7 % [90.3, 95.9] | 6.3 % | 0.0 % | 0.00 | 1.000, 1.000 | 0.937 | 3.18 |
| belief replanner | 300 | 87.3 % [83.1, 90.6] | 12.7 % | 0.0 % | 0.00 | 1.291, 1.239 | 0.696 | 5.32 |
| always normal | 300 | 50.0 % [44.4, 55.6] | 50.0 % | 0.0 % | 0.00 | 1.209, 1.121 | 0.429 | 0.00 |
| rule-based | 300 | 86.7 % [82.4, 90.1] | 13.3 % | 0.0 % | 0.00 | 1.244, 1.191 | 0.715 | 6.99 |
| BC | 300 | 75.3 % [70.2, 79.9] | 18.3 % | 6.3 % | 0.00 | 1.195, 1.114 | 0.653 | 4.69 |
| BC+DAgger | 300 | 87.0 % [82.7, 90.3] | 12.0 % | 1.0 % | 0.00 | 1.230, 1.092 | 0.760 | 3.50 |

Falls by terrain (style used), all episodes:

* expert (oracle): slippery (steady) 6, soft (steady) 3, slope (steady) 3, rough (careful) 2, bumpy (normal) 2, smooth (fast) 2, slippery (careful) 1
* belief replanner: slippery (steady) 13, rough (normal) 4, slope (steady) 3, soft (normal) 3, rough (steady) 3, soft (steady) 3, rough (careful) 2, smooth (fast) 2, smooth (steady) 1, slippery (normal) 1, bumpy (normal) 1, slippery (careful) 1, slippery (fast) 1
* always normal: rough (normal) 70, slippery (normal) 53, slope (normal) 12, soft (normal) 8, bumpy (normal) 5, smooth (normal) 2
* rule-based: smooth (fast) 9, rough (steady) 6, bumpy (normal) 6, rough (fast) 5, slope (steady) 4, slippery (careful) 2, soft (steady) 2, rough (careful) 1, rough (normal) 1, bumpy (fast) 1, soft (normal) 1, slippery (normal) 1, soft (fast) 1
* BC: rough (careful) 10, slippery (steady) 9, rough (steady) 6, bumpy (steady) 6, slope (steady) 6, rough (fast) 4, slippery (normal) 4, slippery (careful) 2, soft (steady) 2, smooth (fast) 2, rough (normal) 1, smooth (steady) 1, bumpy (normal) 1, slippery (fast) 1
* BC+DAgger: slippery (steady) 12, rough (steady) 6, rough (careful) 4, soft (steady) 4, smooth (fast) 3, slope (steady) 2, rough (fast) 1, bumpy (steady) 1, slope (careful) 1, rough (normal) 1, slippery (careful) 1
