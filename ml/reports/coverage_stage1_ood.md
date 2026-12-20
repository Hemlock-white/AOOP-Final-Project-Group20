### Coverage, stage 1, ood

1606 samples, 160 style switches (10.0 % of steps). Heat maps: `ml/reports/coverage_stage1_ood.png`.

Samples per terrain of the next cell (rows) and style chosen (columns):

| terrain | fast | normal | steady | careful | total |
|---|---|---|---|---|---|
| smooth | 343 | 5 | 9 | 1 | 358 |
| bumpy | 17 | 282 | 6 | 0 | 305 |
| rough | 0 | 0 | 33 | 113 | 146 |
| slippery | 1 | 80 | 226 | 3 | 310 |
| soft | 7 | 210 | 5 | 2 | 224 |
| slope | 20 | 232 | 11 | 0 | 263 |

Style transitions (rows previous, columns new):

| from \ to | fast | normal | steady | careful |
|---|---|---|---|---|
| fast | 346 | 15 | 11 | 4 |
| normal | 30 | 776 | 31 | 9 |
| steady | 11 | 14 | 235 | 17 |
| careful | 1 | 4 | 13 | 89 |

Used cells below 20 samples: smooth/normal (5), smooth/steady (9), smooth/careful (1), bumpy/fast (17), bumpy/steady (6), slippery/fast (1), slippery/careful (3), soft/fast (7), soft/steady (5), soft/careful (2), slope/steady (11); transitions below: fast->normal (15), fast->steady (11), fast->careful (4), normal->careful (9), steady->fast (11), steady->normal (14), steady->careful (17), careful->fast (1), careful->normal (4), careful->steady (13)

Never chosen by the expert (cost model makes them dominated): careful on bumpy, fast on rough, normal on rough, careful on slope
