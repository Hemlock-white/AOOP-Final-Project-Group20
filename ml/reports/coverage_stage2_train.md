### Coverage, stage 2, train

62192 samples, 8353 style switches (13.4 % of steps). Heat maps: `ml/reports/coverage_stage2_train.png`.

Samples per terrain of the next cell (rows) and style chosen (columns):

| terrain | fast | normal | steady | careful | total |
|---|---|---|---|---|---|
| smooth | 25968 | 852 | 1104 | 274 | 28198 |
| bumpy | 0 | 7561 | 1534 | 124 | 9219 |
| rough | 0 | 0 | 0 | 4364 | 4364 |
| slippery | 0 | 0 | 4257 | 1528 | 5785 |
| soft | 0 | 848 | 6533 | 98 | 7479 |
| slope | 0 | 29 | 6991 | 127 | 7147 |

Style transitions (rows previous, columns new):

| from \ to | fast | normal | steady | careful |
|---|---|---|---|---|
| fast | 22803 | 629 | 1137 | 257 |
| normal | 1836 | 8428 | 1622 | 779 |
| steady | 1062 | 109 | 17379 | 250 |
| careful | 267 | 124 | 281 | 5229 |

Used cells below 20 samples: none; transitions below: none

Never chosen by the expert (cost model makes them dominated): fast on bumpy, fast on rough, normal on rough, steady on rough, fast on slippery, normal on slippery, fast on soft, fast on slope
