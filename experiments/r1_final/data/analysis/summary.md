# Key numbers

## main (carla, 40 seeds)
```
variant route tag       method  N  cross  saved  recovered  rec_lo  rec_hi  p_vs_xvao  exposure  hard  collisions  tr_ig  scene_ig  uav_dist  plan_ms
     V1  left         Ego-only 40 22.010  0.000      0.000   0.000   0.000      0.000     0.000 0.100           0  0.000     0.000     0.000    0.000
     V1  left           Escort 40 22.018 -0.008     -0.001  -0.006   0.001      0.000     0.000 0.100           0  6.475   835.050   113.409    0.040
     V1  left     Hover-center 40 22.020 -0.010     -0.002  -0.006   0.001      0.000     0.000 0.100           0  6.925   535.825    64.201    0.005
     V1  left          CZ-next 40 22.015 -0.005     -0.001  -0.005   0.002      0.000     0.000 0.100           0  7.350   543.575    81.911    0.010
     V1  left            CZ-RR 40 22.020 -0.010     -0.002  -0.008   0.002      0.000     0.000 0.100           0 17.350   798.875   142.577    0.012
     V1  left           CZ-TTC 40 22.015 -0.005     -0.001  -0.005   0.002      0.000     0.000 0.100           0  6.625   655.250   126.884    0.024
     V1  left         T-greedy 40 21.300  0.710      0.131   0.074   0.198      0.000     0.000 0.100           0 19.400  1187.100   216.857    0.092
     V1  left         Scene-IG 40 20.821  1.189      0.219   0.114   0.334      0.000     0.000 0.050           0 62.250  1303.925   189.849  132.618
     V1  left          Lane-IG 40 19.476  2.534      0.467   0.378   0.573      0.009     0.000 0.075           0 48.325  1025.775   181.570   67.978
     V1  left          Static* 40 18.478  3.532      0.650   0.553   0.758      0.284     0.000 0.025           0 45.550   844.425   115.311    0.007
     V1  left            X-VAO 40 18.682  3.328      0.613   0.520   0.722        NaN     0.000 0.050           0 78.775   865.925   132.137   64.343
     V1  left        Full-info 40 16.579  5.431      1.000   1.000   1.000      0.000     0.000 0.000           0  0.000     0.000     0.000    0.000
     V2  left         Ego-only 30 21.905  0.000      0.000   0.000   0.000      0.000     0.112 0.100           0  0.000     0.000     0.000    0.000
     V2  left           Escort 30 21.907 -0.002     -0.000  -0.004   0.003      0.000     0.093 0.133           0  5.667   820.867   114.413    0.030
     V2  left     Hover-center 30 21.915 -0.010     -0.002  -0.006   0.002      0.000     0.093 0.133           0  6.100   523.167    65.119    0.004
     V2  left          CZ-next 30 21.902  0.003      0.001  -0.007   0.008      0.000     0.072 0.133           0 83.600   526.333    82.341    0.008
     V2  left            CZ-RR 30 21.897  0.008      0.002  -0.003   0.007      0.000     0.090 0.133           0 64.067   769.600   140.776    0.009
     V2  left           CZ-TTC 30 21.897  0.008      0.002  -0.004   0.008      0.000     0.060 0.133           0 72.167   644.467   127.199    0.019
     V2  left         T-greedy 30 21.903  0.002      0.000  -0.003   0.004      0.000     0.012 0.133           0 39.233  1019.800   218.357    0.065
     V2  left         Scene-IG 30 21.398  0.507      0.094   0.037   0.170      0.000     0.105 0.133           0 66.033  1322.000   195.432  117.605
     V2  left          Lane-IG 30 20.788  1.117      0.207   0.139   0.291      0.000     0.058 0.133           0 71.267  1022.033   190.882   55.954
     V2  left          Static* 30 19.503  2.402      0.445   0.371   0.545      0.061     0.093 0.133           0 66.500   786.567   110.399    0.005
     V2  left            X-VAO 30 19.630  2.275      0.422   0.343   0.523        NaN     0.093 0.133           0 84.833   857.667   134.430   49.964
     V2  left        Full-info 30 16.513  5.392      1.000   1.000   1.000      0.000     0.000 0.000           0  0.000     0.000     0.000    0.000
     V3  left         Ego-only 30 22.215  0.000      0.000   0.000   0.000      0.000     0.508 0.067           0  0.000     0.000     0.000    0.000
     V3  left           Escort 30 22.208  0.007      0.001  -0.003   0.006      0.000     0.408 0.067           0  8.567   821.200   114.455    0.042
     V3  left     Hover-center 30 22.203  0.012      0.003  -0.001   0.006      0.000     0.425 0.067           0  9.300   523.133    65.131    0.006
     V3  left          CZ-next 30 22.220 -0.005     -0.001  -0.003   0.001      0.000     0.382 0.067           0 90.100   526.067    82.254    0.011
     V3  left            CZ-RR 30 22.198  0.017      0.004  -0.002   0.011      0.000     0.418 0.067           0 68.433   776.033   142.033    0.013
     V3  left           CZ-TTC 30 22.213  0.002      0.000  -0.007   0.008      0.000     0.248 0.067           0 83.900   643.900   127.702    0.024
     V3  left         T-greedy 30 22.217 -0.002     -0.000  -0.012   0.011      0.000     0.042 0.067           0 45.600  1112.667   207.693    0.068
     V3  left         Scene-IG 30 21.918  0.297      0.065   0.015   0.142      0.000     0.393 0.067           0 69.867  1358.633   199.770  117.158
     V3  left          Lane-IG 30 21.995  0.220      0.048   0.003   0.108      0.000     0.282 0.067           0 53.900  1062.200   205.734   65.825
     V3  left          Static* 30 19.800  2.415      0.531   0.437   0.659      0.180     0.102 0.067           0 68.633   786.700   110.407    0.007
     V3  left            X-VAO 30 19.897  2.318      0.510   0.410   0.639        NaN     0.102 0.100           0 92.533   824.600   126.344   54.114
     V3  left        Full-info 30 17.667  4.548      1.000   1.000   1.000      0.000     0.000 0.000           0  0.000     0.000     0.000    0.000
```

### by traffic (carla)
```
variant route      tag       method  N  cross  saved  recovered
     V1  left |traffic     Ego-only 36 22.203  0.000      0.000
     V1  left |traffic       Escort 36 22.208 -0.006     -0.001
     V1  left |traffic Hover-center 36 22.211 -0.008     -0.002
     V1  left |traffic      CZ-next 36 22.207 -0.004     -0.001
     V1  left |traffic        CZ-RR 36 22.211 -0.008     -0.002
     V1  left |traffic       CZ-TTC 36 22.204 -0.001     -0.000
     V1  left |traffic     T-greedy 36 21.412  0.790      0.150
     V1  left |traffic     Scene-IG 36 21.185  1.018      0.193
     V1  left |traffic      Lane-IG 36 19.639  2.564      0.486
     V1  left |traffic      Static* 36 18.831  3.372      0.639
     V1  left |traffic        X-VAO 36 19.107  3.096      0.587
     V1  left |traffic    Full-info 36 16.926  5.276      1.000
     V1  left   |empty     Ego-only  4 20.275  0.000      0.000
     V1  left   |empty       Escort  4 20.300 -0.025     -0.004
     V1  left   |empty Hover-center  4 20.300 -0.025     -0.004
     V1  left   |empty      CZ-next  4 20.287 -0.012     -0.002
     V1  left   |empty        CZ-RR  4 20.300 -0.025     -0.004
     V1  left   |empty       CZ-TTC  4 20.312 -0.037     -0.005
     V1  left   |empty     T-greedy  4 20.287 -0.012     -0.002
     V1  left   |empty     Scene-IG  4 17.550  2.725      0.399
     V1  left   |empty      Lane-IG  4 18.013  2.263      0.332
     V1  left   |empty      Static*  4 15.300  4.975      0.729
     V1  left   |empty        X-VAO  4 14.862  5.413      0.793
     V1  left   |empty    Full-info  4 13.450  6.825      1.000
     V2  left |traffic     Ego-only 26 22.156  0.000      0.000
     V2  left |traffic       Escort 26 22.158 -0.002     -0.000
     V2  left |traffic Hover-center 26 22.163 -0.008     -0.001
     V2  left |traffic      CZ-next 26 22.150  0.006      0.001
     V2  left |traffic        CZ-RR 26 22.144  0.012      0.002
     V2  left |traffic       CZ-TTC 26 22.144  0.012      0.002
     V2  left |traffic     T-greedy 26 22.148  0.008      0.001
     V2  left |traffic     Scene-IG 26 21.573  0.583      0.113
     V2  left |traffic      Lane-IG 26 20.979  1.177      0.227
     V2  left |traffic      Static* 26 19.719  2.437      0.471
     V2  left |traffic        X-VAO 26 19.760  2.396      0.463
     V2  left |traffic    Full-info 26 16.981  5.175      1.000
     V2  left   |empty     Ego-only  4 20.275  0.000      0.000
     V2  left   |empty       Escort  4 20.275 -0.000      0.000
     V2  left   |empty Hover-center  4 20.300 -0.025     -0.004
     V2  left   |empty      CZ-next  4 20.288 -0.013     -0.002
     V2  left   |empty        CZ-RR  4 20.287 -0.013     -0.002
     V2  left   |empty       CZ-TTC  4 20.288 -0.013     -0.002
     V2  left   |empty     T-greedy  4 20.312 -0.037     -0.006
     V2  left   |empty     Scene-IG  4 20.263  0.012      0.002
     V2  left   |empty      Lane-IG  4 19.550  0.725      0.107
     V2  left   |empty      Static*  4 18.100  2.175      0.320
     V2  left   |empty        X-VAO  4 18.788  1.487      0.219
     V2  left   |empty    Full-info  4 13.475  6.800      1.000
     V3  left |traffic     Ego-only 28 22.357  0.000      0.000
     V3  left |traffic       Escort 28 22.350  0.007      0.002
     V3  left |traffic Hover-center 28 22.341  0.016      0.004
     V3  left |traffic      CZ-next 28 22.361 -0.004     -0.001
     V3  left |traffic        CZ-RR 28 22.336  0.021      0.005
     V3  left |traffic       CZ-TTC 28 22.354  0.004      0.001
     V3  left |traffic     T-greedy 28 22.354  0.004      0.001
     V3  left |traffic     Scene-IG 28 22.034  0.323      0.074
     V3  left |traffic      Lane-IG 28 22.188  0.170      0.039
     V3  left |traffic      Static* 28 19.907  2.450      0.558
     V3  left |traffic        X-VAO 28 19.939  2.418      0.551
     V3  left |traffic    Full-info 28 17.968  4.389      1.000
     V3  left   |empty     Ego-only  2 20.225  0.000      0.000
     V3  left   |empty       Escort  2 20.225  0.000      0.000
     V3  left   |empty Hover-center  2 20.275 -0.050     -0.007
     V3  left   |empty      CZ-next  2 20.250 -0.025     -0.004
     V3  left   |empty        CZ-RR  2 20.275 -0.050     -0.007
     V3  left   |empty       CZ-TTC  2 20.250 -0.025     -0.004
     V3  left   |empty     T-greedy  2 20.300 -0.075     -0.011
     V3  left   |empty     Scene-IG  2 20.300 -0.075     -0.011
     V3  left   |empty      Lane-IG  2 19.300  0.925      0.137
     V3  left   |empty      Static*  2 18.300  1.925      0.284
     V3  left   |empty        X-VAO  2 19.300  0.925      0.137
     V3  left   |empty    Full-info  2 13.450  6.775      1.000
```

### information vs time saved (carla)
```
variant route tag                                    measure   n  spearman     p
     V1  left                    scene-wide information gain 400     0.342 0.000
     V1  left     scene-wide information gain (method means)  10     0.673 0.033
     V1  left                    lane-graph information gain 400     0.657 0.000
     V1  left     lane-graph information gain (method means)  10     0.855 0.002
     V1  left                    task-relevant phantom cells 400     0.629 0.000
     V1  left     task-relevant phantom cells (method means)  10     0.758 0.011
     V2  left                    scene-wide information gain 300     0.139 0.016
     V2  left     scene-wide information gain (method means)  10     0.442 0.200
     V2  left                    lane-graph information gain 300     0.275 0.000
     V2  left     lane-graph information gain (method means)  10     0.418 0.229
     V2  left                    task-relevant phantom cells 300     0.336 0.000
     V2  left     task-relevant phantom cells (method means)  10     0.624 0.054
     V3  left                    scene-wide information gain 300     0.038 0.514
     V3  left     scene-wide information gain (method means)  10     0.345 0.328
     V3  left                    lane-graph information gain 300     0.093 0.109
     V3  left     lane-graph information gain (method means)  10    -0.079 0.829
     V3  left                    task-relevant phantom cells 300     0.249 0.000
     V3  left     task-relevant phantom cells (method means)  10     0.176 0.627
```

## main (2d, 150 seeds)
```
variant route tag       method   N  cross  saved  recovered  rec_lo  rec_hi  p_vs_xvao  exposure  hard  collisions  tr_ig  scene_ig  uav_dist  plan_ms
     V1  left         Ego-only 150 22.624  0.000      0.000   0.000   0.000      0.000     0.000 0.160           0  0.000     0.000     0.000    0.000
     V1  left           Escort 150 22.624  0.000      0.000   0.000   0.000      0.000     0.000 0.160           0  1.967   824.860   113.371    0.012
     V1  left     Hover-center 150 22.624  0.000      0.000   0.000   0.000      0.000     0.000 0.160           0  4.213   527.667    65.555    0.002
     V1  left          CZ-next 150 22.625 -0.001     -0.000  -0.001   0.000      0.000     0.000 0.160           0  3.713   537.267    82.778    0.004
     V1  left            CZ-RR 150 22.635 -0.011     -0.002  -0.006   0.000      0.000     0.000 0.153           0 11.707   786.613   142.204    0.004
     V1  left           CZ-TTC 150 22.625 -0.001     -0.000  -0.001   0.000      0.000     0.000 0.160           0  5.340   659.753   129.118    0.010
     V1  left         T-greedy 150 21.924  0.700      0.112   0.079   0.149      0.000     0.000 0.160           0 28.447  1241.313   218.258    0.054
     V1  left         Scene-IG 150 21.393  1.231      0.197   0.139   0.258      0.000     0.000 0.100           0 57.320  1334.027   193.121  139.900
     V1  left          Lane-IG 150 19.320  3.304      0.529   0.485   0.577      0.000     0.000 0.133           0 47.933  1025.180   183.818   69.411
     V1  left          Static* 150 18.215  4.409      0.706   0.654   0.756      0.014     0.000 0.033           0 39.607   831.753   115.743    0.002
     V1  left            X-VAO 150 18.603  4.021      0.644   0.591   0.699        NaN     0.000 0.040           0 65.127   895.187   136.973   62.233
     V1  left        Full-info 150 16.380  6.244      1.000   1.000   1.000      0.000     0.000 0.000           0  0.000     0.000     0.000    0.000
     V2  left         Ego-only 150 22.644  0.000      0.000   0.000   0.000      0.000     0.000 0.173           0  0.000     0.000     0.000    0.000
     V2  left           Escort 150 22.644  0.000      0.000   0.000   0.000      0.000     0.000 0.173           0  1.867   824.760   113.396    0.012
     V2  left     Hover-center 150 22.644  0.000      0.000   0.000   0.000      0.000     0.000 0.173           0  4.140   527.640    65.557    0.002
     V2  left          CZ-next 150 22.637  0.007      0.001  -0.001   0.004      0.000     0.000 0.160           0 52.600   537.233    82.779    0.004
     V2  left            CZ-RR 150 22.656 -0.012     -0.002  -0.006   0.000      0.000     0.000 0.153           0 37.660   785.800   142.104    0.004
     V2  left           CZ-TTC 150 22.638  0.006      0.001  -0.001   0.004      0.000     0.000 0.160           0 43.867   660.047   129.189    0.010
     V2  left         T-greedy 150 22.391  0.253      0.040   0.029   0.052      0.000     0.000 0.160           0 43.720  1235.153   222.772    0.046
     V2  left         Scene-IG 150 22.225  0.419      0.067   0.037   0.101      0.000     0.000 0.147           0 59.893  1375.593   199.692  139.382
     V2  left          Lane-IG 150 20.733  1.911      0.305   0.268   0.342      0.000     0.000 0.160           0 69.173  1031.373   190.589   69.227
     V2  left          Static* 150 19.044  3.600      0.575   0.533   0.622      0.000     0.000 0.133           0 55.240   795.873   110.195    0.002
     V2  left            X-VAO 150 19.373  3.271      0.522   0.480   0.569        NaN     0.000 0.140           0 80.720   871.780   132.920   62.389
     V2  left        Full-info 150 16.380  6.264      1.000   1.000   1.000      0.000     0.000 0.000           0  0.000     0.000     0.000    0.000
     V3  left         Ego-only 150 23.085  0.000      0.000   0.000   0.000      0.000     0.107 0.127           0  0.000     0.000     0.000    0.000
     V3  left           Escort 150 23.085  0.000      0.000   0.000   0.000      0.000     0.107 0.127           0  2.033   824.720   113.472    0.012
     V3  left     Hover-center 150 23.085  0.000      0.000   0.000   0.000      0.000     0.107 0.127           0  4.300   527.653    65.597    0.002
     V3  left          CZ-next 150 23.078  0.007      0.001  -0.001   0.004      0.000     0.108 0.127           0 53.320   537.173    82.820    0.004
     V3  left            CZ-RR 150 23.098 -0.013     -0.002  -0.007  -0.000      0.000     0.106 0.107           0 39.753   782.367   141.558    0.004
     V3  left           CZ-TTC 150 23.078  0.007      0.001  -0.001   0.005      0.000     0.060 0.127           0 55.020   661.160   129.571    0.010
     V3  left         T-greedy 150 23.079  0.006      0.001  -0.001   0.004      0.000     0.014 0.127           0 48.087  1102.973   205.299    0.045
     V3  left         Scene-IG 150 22.869  0.215      0.039   0.016   0.067      0.000     0.097 0.093           0 62.573  1401.753   204.519  139.687
     V3  left          Lane-IG 150 22.662  0.423      0.077   0.047   0.113      0.000     0.038 0.127           0 53.300  1106.800   210.300   82.576
     V3  left          Static* 150 19.648  3.437      0.624   0.577   0.681      0.000     0.000 0.073           0 56.193   795.893   110.272    0.002
     V3  left            X-VAO 150 19.874  3.211      0.583   0.534   0.640        NaN     0.005 0.087           0 95.547   848.747   128.448   68.535
     V3  left        Full-info 150 17.579  5.506      1.000   1.000   1.000      0.000     0.000 0.000           0  0.000     0.000     0.000    0.000
```

### by traffic (2d)
```
variant route      tag       method   N  cross  saved  recovered
     V1  left |traffic     Ego-only 131 22.932  0.000      0.000
     V1  left |traffic       Escort 131 22.932  0.000      0.000
     V1  left |traffic Hover-center 131 22.932  0.000      0.000
     V1  left |traffic      CZ-next 131 22.933 -0.001     -0.000
     V1  left |traffic        CZ-RR 131 22.944 -0.012     -0.002
     V1  left |traffic       CZ-TTC 131 22.934 -0.002     -0.000
     V1  left |traffic     T-greedy 131 22.143  0.789      0.129
     V1  left |traffic     Scene-IG 131 21.947  0.985      0.161
     V1  left |traffic      Lane-IG 131 19.598  3.334      0.543
     V1  left |traffic      Static* 131 18.627  4.305      0.702
     V1  left |traffic        X-VAO 131 19.083  3.849      0.627
     V1  left |traffic    Full-info 131 16.798  6.134      1.000
     V1  left   |empty     Ego-only  19 20.500  0.000      0.000
     V1  left   |empty       Escort  19 20.500  0.000      0.000
     V1  left   |empty Hover-center  19 20.500  0.000      0.000
     V1  left   |empty      CZ-next  19 20.500  0.000      0.000
     V1  left   |empty        CZ-RR  19 20.500  0.000      0.000
     V1  left   |empty       CZ-TTC  19 20.500  0.000      0.000
     V1  left   |empty     T-greedy  19 20.416  0.084      0.012
     V1  left   |empty     Scene-IG  19 17.568  2.932      0.419
     V1  left   |empty      Lane-IG  19 17.400  3.100      0.443
     V1  left   |empty      Static*  19 15.379  5.121      0.732
     V1  left   |empty        X-VAO  19 15.289  5.211      0.744
     V1  left   |empty    Full-info  19 13.500  7.000      1.000
     V2  left |traffic     Ego-only 131 22.955  0.000      0.000
     V2  left |traffic       Escort 131 22.955  0.000      0.000
     V2  left |traffic Hover-center 131 22.955  0.000      0.000
     V2  left |traffic      CZ-next 131 22.947  0.008      0.001
     V2  left |traffic        CZ-RR 131 22.969 -0.014     -0.002
     V2  left |traffic       CZ-TTC 131 22.948  0.007      0.001
     V2  left |traffic     T-greedy 131 22.681  0.274      0.045
     V2  left |traffic     Scene-IG 131 22.565  0.390      0.063
     V2  left |traffic      Lane-IG 131 20.873  2.082      0.338
     V2  left |traffic      Static* 131 19.398  3.556      0.578
     V2  left |traffic        X-VAO 131 19.676  3.279      0.532
     V2  left |traffic    Full-info 131 16.798  6.157      1.000
     V2  left   |empty     Ego-only  19 20.500  0.000      0.000
     V2  left   |empty       Escort  19 20.500  0.000      0.000
     V2  left   |empty Hover-center  19 20.500  0.000      0.000
     V2  left   |empty      CZ-next  19 20.500  0.000      0.000
     V2  left   |empty        CZ-RR  19 20.500  0.000      0.000
     V2  left   |empty       CZ-TTC  19 20.500  0.000      0.000
     V2  left   |empty     T-greedy  19 20.395  0.105      0.015
     V2  left   |empty     Scene-IG  19 19.884  0.616      0.088
     V2  left   |empty      Lane-IG  19 19.774  0.726      0.104
     V2  left   |empty      Static*  19 16.600  3.900      0.557
     V2  left   |empty        X-VAO  19 17.279  3.221      0.460
     V2  left   |empty    Full-info  19 13.500  7.000      1.000
     V3  left |traffic     Ego-only 141 23.250  0.000      0.000
     V3  left |traffic       Escort 141 23.250  0.000      0.000
     V3  left |traffic Hover-center 141 23.250  0.000      0.000
     V3  left |traffic      CZ-next 141 23.243  0.007      0.001
     V3  left |traffic        CZ-RR 141 23.264 -0.014     -0.003
     V3  left |traffic       CZ-TTC 141 23.243  0.007      0.001
     V3  left |traffic     T-greedy 141 23.243  0.006      0.001
     V3  left |traffic     Scene-IG 141 23.048  0.201      0.037
     V3  left |traffic      Lane-IG 141 22.821  0.428      0.079
     V3  left |traffic      Static* 141 19.843  3.407      0.630
     V3  left |traffic        X-VAO 141 20.038  3.212      0.594
     V3  left |traffic    Full-info 141 17.839  5.411      1.000
     V3  left   |empty     Ego-only   9 20.500  0.000      0.000
     V3  left   |empty       Escort   9 20.500  0.000      0.000
     V3  left   |empty Hover-center   9 20.500  0.000      0.000
     V3  left   |empty      CZ-next   9 20.500  0.000      0.000
     V3  left   |empty        CZ-RR   9 20.500  0.000      0.000
     V3  left   |empty       CZ-TTC   9 20.500  0.000      0.000
     V3  left   |empty     T-greedy   9 20.500  0.000      0.000
     V3  left   |empty     Scene-IG   9 20.067  0.433      0.062
     V3  left   |empty      Lane-IG   9 20.167  0.333      0.048
     V3  left   |empty      Static*   9 16.600  3.900      0.557
     V3  left   |empty        X-VAO   9 17.311  3.189      0.456
     V3  left   |empty    Full-info   9 13.500  7.000      1.000
```

### information vs time saved (2d)
```
variant route tag                                    measure    n  spearman     p
     V1  left                    scene-wide information gain 1500     0.297 0.000
     V1  left     scene-wide information gain (method means)   10     0.626 0.053
     V1  left                    lane-graph information gain 1500     0.639 0.000
     V1  left     lane-graph information gain (method means)   10     0.766 0.010
     V1  left                    task-relevant phantom cells 1500     0.593 0.000
     V1  left     task-relevant phantom cells (method means)   10     0.699 0.024
     V2  left                    scene-wide information gain 1500     0.223 0.000
     V2  left     scene-wide information gain (method means)   10     0.511 0.132
     V2  left                    lane-graph information gain 1500     0.540 0.000
     V2  left     lane-graph information gain (method means)   10     0.875 0.001
     V2  left                    task-relevant phantom cells 1500     0.481 0.000
     V2  left     task-relevant phantom cells (method means)   10     0.851 0.002
     V3  left                    scene-wide information gain 1500     0.046 0.078
     V3  left     scene-wide information gain (method means)   10     0.409 0.241
     V3  left                    lane-graph information gain 1500     0.269 0.000
     V3  left     lane-graph information gain (method means)   10     0.652 0.041
     V3  left                    task-relevant phantom cells 1500     0.396 0.000
     V3  left     task-relevant phantom cells (method means)   10     0.835 0.003
```

## intent (carla, 30 seeds)
```
variant    route tag      method  N  cross  saved  recovered  rec_lo  rec_hi  p_vs_xvao  exposure  hard  collisions  tr_ig  scene_ig  uav_dist  plan_ms
     V1     left        Ego-only 30 21.885  0.000      0.000   0.000   0.000      0.000       0.0 0.133           0  0.000     0.000     0.000    0.000
     V1     left         Lane-IG 30 19.355  2.530      0.471   0.362   0.599      0.029       0.0 0.100           0 50.033  1004.200   180.520   55.019
     V1     left        Static-x 30 21.895 -0.010     -0.002  -0.007   0.003      0.000       0.0 0.133           0  0.000   447.400   105.223    0.005
     V1     left         Static* 30 18.227  3.658      0.681   0.563   0.804      0.432       0.0 0.033           0 46.200   826.267   116.074    0.005
     V1     left     X-VAO wrong 30 21.872  0.013      0.002  -0.005   0.012      0.000       0.0 0.133           0  3.300   553.733    98.507   30.511
     V1     left      X-VAO unif 30 19.540  2.345      0.436   0.333   0.562      0.005       0.0 0.100           0 57.000   888.467   163.469   76.736
     V1     left     X-VAO infer 30 19.368  2.517      0.468   0.378   0.582      0.008       0.0 0.100           0 55.167   884.167   162.498   51.515
     V1     left           X-VAO 30 18.440  3.445      0.641   0.536   0.762        NaN       0.0 0.067           0 71.333   867.033   136.156   49.439
     V1     left       Full-info 30 16.510  5.375      1.000   1.000   1.000      0.000       0.0 0.000           0  0.000     0.000     0.000    0.000
     V1 straight        Ego-only 30 17.080  0.000      0.000   0.000   0.000      0.000       0.0 0.033           0  0.000     0.000     0.000    0.000
     V1 straight         Lane-IG 30 16.928  0.152      0.059  -0.007   0.189      0.000       0.0 0.000           0  0.567   983.700   172.388   55.421
     V1 straight        Static-x 30 17.097 -0.017     -0.007  -0.023   0.003      0.001       0.0 0.033           0  0.567   827.667   115.725    0.005
     V1 straight         Static* 30 15.913  1.167      0.458   0.267   0.673      0.007       0.0 0.000           0 20.567   448.633   105.292    0.005
     V1 straight     X-VAO wrong 30 17.102 -0.022     -0.008  -0.024  -0.001      0.000       0.0 0.033           0  0.133   906.967   138.913   48.707
     V1 straight      X-VAO unif 30 16.188  0.892      0.350   0.164   0.551      0.124       0.0 0.000           0 17.967   819.667   145.630   77.193
     V1 straight     X-VAO infer 30 16.182  0.898      0.352   0.166   0.557      0.075       0.0 0.000           0 18.233   737.533   127.705   38.913
     V1 straight           X-VAO 30 16.077  1.003      0.393   0.202   0.610        NaN       0.0 0.000           0 19.533   559.367    99.635   30.743
     V1 straight       Full-info 30 14.530  2.550      1.000   1.000   1.000      0.000       0.0 0.000           0  0.000     0.000     0.000    0.000
```

## intent (2d, 150 seeds)
```
variant    route tag      method   N  cross  saved  recovered  rec_lo  rec_hi  p_vs_xvao  exposure  hard  collisions  tr_ig  scene_ig  uav_dist  plan_ms
     V1     left        Ego-only 150 22.624  0.000      0.000   0.000   0.000      0.000       0.0 0.160           0  0.000     0.000     0.000    0.000
     V1     left         Lane-IG 150 19.320  3.304      0.529   0.487   0.574      0.000       0.0 0.133           0 47.933  1025.180   183.818   68.263
     V1     left        Static-x 150 22.624  0.000      0.000   0.000   0.000      0.000       0.0 0.160           0  0.000   454.353   105.553    0.002
     V1     left         Static* 150 18.215  4.409      0.706   0.655   0.758      0.014       0.0 0.033           0 39.607   831.753   115.743    0.002
     V1     left     X-VAO wrong 150 22.624  0.000      0.000   0.000   0.000      0.000       0.0 0.160           0  0.907   565.613   103.551   38.812
     V1     left      X-VAO unif 150 19.883  2.741      0.439   0.396   0.488      0.000       0.0 0.147           0 58.807   904.387   164.629   96.261
     V1     left     X-VAO infer 150 19.887  2.737      0.438   0.393   0.488      0.000       0.0 0.147           0 59.080   902.767   164.394   64.776
     V1     left           X-VAO 150 18.603  4.021      0.644   0.591   0.698        NaN       0.0 0.040           0 65.127   895.187   136.973   61.886
     V1     left       Full-info 150 16.380  6.244      1.000   1.000   1.000      0.000       0.0 0.000           0  0.000     0.000     0.000    0.000
     V1 straight        Ego-only 150 16.331  0.000      0.000   0.000   0.000      0.000       0.0 0.000           0  0.000     0.000     0.000    0.000
     V1 straight         Lane-IG 150 16.331  0.000      0.000   0.000   0.000      0.000       0.0 0.000           0  0.033   951.820   167.488   68.096
     V1 straight        Static-x 150 16.331  0.000      0.000   0.000   0.000      0.000       0.0 0.000           0  0.000   816.167   116.474    0.002
     V1 straight         Static* 150 15.161  1.170      0.662   0.565   0.752      0.000       0.0 0.000           0 20.860   444.407   105.567    0.002
     V1 straight     X-VAO wrong 150 16.331  0.000      0.000   0.000   0.000      0.000       0.0 0.000           0  0.000   909.020   139.337   61.861
     V1 straight      X-VAO unif 150 15.379  0.952      0.539   0.434   0.642      0.002       0.0 0.000           0 18.467   757.320   139.512   96.783
     V1 straight     X-VAO infer 150 15.379  0.952      0.539   0.430   0.644      0.002       0.0 0.000           0 18.467   701.800   128.413   51.759
     V1 straight           X-VAO 150 15.293  1.038      0.588   0.487   0.684        NaN       0.0 0.000           0 19.293   534.340   104.220   38.187
     V1 straight       Full-info 150 14.564  1.767      1.000   1.000   1.000      0.000       0.0 0.000           0  0.000     0.000     0.000    0.000
```

## abl (carla, 30 seeds)
```
variant route tag           method  N  cross  saved  recovered  rec_lo  rec_hi  p_vs_xvao  exposure  hard  collisions  tr_ig  scene_ig  uav_dist  plan_ms
     V3  left             Ego-only 30 22.215  0.000      0.000   0.000   0.000      0.000     0.508 0.067           0  0.000     0.000     0.000    0.000
     V3  left              X-VAO-S 30 20.733  1.482      0.326   0.217   0.470      0.004     0.235 0.100           0 83.300   982.000   166.610   43.617
     V3  left        X-VAO-S gauss 30 21.128  1.087      0.239   0.143   0.354      0.000     0.312 0.100           0 84.533   999.767   172.602   40.822
     V3  left     X-VAO modes-unif 30 19.873  2.342      0.515   0.411   0.648      0.715     0.100 0.067           0 95.133   818.400   125.593  105.939
     V3  left            X-VAO -TV 30 20.943  1.272      0.280   0.170   0.416      0.001     0.232 0.067           0 84.333   880.800   138.114   52.048
     V3  left         X-VAO -graph 30 20.010  2.205      0.485   0.388   0.612      0.173     0.120 0.067           0 88.333   858.867   134.731   51.880
     V3  left                X-VAO 30 19.897  2.318      0.510   0.408   0.650        NaN     0.102 0.100           0 92.533   824.600   126.344   54.114
     V3  left            Full-info 30 17.667  4.548      1.000   1.000   1.000      0.000     0.000 0.000           0  0.000     0.000     0.000    0.000
```

## abl (2d, 150 seeds)
```
variant route tag           method   N  cross  saved  recovered  rec_lo  rec_hi  p_vs_xvao  exposure  hard  collisions  tr_ig  scene_ig  uav_dist  plan_ms
     V3  left             Ego-only 150 23.085  0.000      0.000   0.000   0.000      0.000     0.107 0.127           0  0.000     0.000     0.000    0.000
     V3  left              X-VAO-S 150 21.245  1.840      0.334   0.276   0.397      0.000     0.051 0.073           0 71.727  1026.693   170.212   64.768
     V3  left        X-VAO-S gauss 150 21.591  1.493      0.271   0.223   0.325      0.000     0.059 0.093           0 74.487  1050.273   178.593   60.098
     V3  left     X-VAO modes-unif 150 19.881  3.203      0.582   0.531   0.637      0.850     0.007 0.080           0 96.453   843.327   127.093  144.083
     V3  left            X-VAO -TV 150 21.407  1.678      0.305   0.258   0.354      0.000     0.060 0.087           0 90.847   917.893   144.322   70.346
     V3  left         X-VAO -graph 150 19.943  3.141      0.571   0.516   0.630      0.062     0.009 0.087           0 90.393   872.147   133.462   69.045
     V3  left                X-VAO 150 19.874  3.211      0.583   0.531   0.640        NaN     0.005 0.087           0 95.547   848.747   128.448   69.259
     V3  left            Full-info 150 17.579  5.506      1.000   1.000   1.000      0.000     0.000 0.000           0  0.000     0.000     0.000    0.000
```

## shift (carla, 20 seeds)
```
variant route tag     method  N  cross  saved  recovered  rec_lo  rec_hi  p_vs_xvao  exposure  hard  collisions  tr_ig  scene_ig  uav_dist  plan_ms
     V1  left r14   Ego-only 20 21.955  0.000      0.000   0.000   0.000      0.138       0.0  0.10           0   0.00      0.00     0.000    0.000
     V1  left r14    CZ-next 20 21.980 -0.025     -0.005  -0.019   0.002      0.180       0.0  0.10           0   4.50    295.25    85.945    0.008
     V1  left r14    Lane-IG 20 21.265  0.690      0.139   0.050   0.270      0.006       0.0  0.10           0  33.35    678.35   198.861   55.693
     V1  left r14 Static-nom 20 21.980 -0.025     -0.005  -0.019   0.002      0.197       0.0  0.10           0  25.90    472.95   117.770    0.005
     V1  left r14    Static* 20 21.583  0.373      0.075   0.013   0.183      0.002       0.0  0.10           0  64.25    451.15   110.604    0.005
     V1  left r14      X-VAO 20 21.872  0.083      0.017  -0.000   0.054        NaN       0.0  0.10           0  17.10    330.95    90.491   51.109
     V1  left r14  Full-info 20 17.000  4.955      1.000   1.000   1.000      0.000       0.0  0.00           0   0.00      0.00     0.000    0.000
     V1  left v10   Ego-only 20 21.950  0.000      0.000   0.000   0.000      0.000       0.0  0.10           0   0.00      0.00     0.000    0.000
     V1  left v10    CZ-next 20 21.980 -0.030     -0.006  -0.018   0.001      0.000       0.0  0.10           0   5.20    496.45    83.607    0.008
     V1  left v10    Lane-IG 20 20.465  1.485      0.300   0.208   0.405      0.037       0.0  0.10           0  45.95    823.05   157.184   57.036
     V1  left v10 Static-nom 20 19.195  2.755      0.556   0.433   0.736      0.110       0.0  0.10           0  54.45    781.45   117.416    0.005
     V1  left v10    Static* 20 19.135  2.815      0.568   0.443   0.753      0.037       0.0  0.10           0  56.35    698.80   104.548    0.005
     V1  left v10      X-VAO 20 19.598  2.352      0.475   0.348   0.657        NaN       0.0  0.10           0  64.30    787.75   132.441   51.225
     V1  left v10  Full-info 20 16.992  4.958      1.000   1.000   1.000      0.002       0.0  0.00           0   0.00      0.00     0.000    0.000
     V1  left far   Ego-only 20 21.965  0.000      0.000   0.000   0.000      0.000       0.0  0.10           0   0.00      0.00     0.000    0.000
     V1  left far    CZ-next 20 21.972 -0.008     -0.002  -0.003   0.000      0.000       0.0  0.10           0  18.40    491.60   117.675    0.008
     V1  left far    Lane-IG 20 20.798  1.167      0.235   0.099   0.397      0.003       0.0  0.05           0  46.05    975.65   216.749   57.132
     V1  left far Static-nom 20 20.528  1.437      0.289   0.155   0.466      0.017       0.0  0.05           0  54.25    655.30   139.391    0.005
     V1  left far    Static* 20 19.402  2.563      0.516   0.348   0.698      0.572       0.0  0.05           0  77.15    518.90   117.137    0.005
     V1  left far      X-VAO 20 19.360  2.605      0.524   0.354   0.709        NaN       0.0  0.05           0  73.85    649.55   156.736   51.284
     V1  left far  Full-info 20 16.995  4.970      1.000   1.000   1.000      0.000       0.0  0.00           0   0.00      0.00     0.000    0.000
```

## shift (2d, 150 seeds)
```
variant route tag     method   N  cross  saved  recovered  rec_lo  rec_hi  p_vs_xvao  exposure  hard  collisions  tr_ig  scene_ig  uav_dist  plan_ms
     V1  left r14   Ego-only 150 22.624  0.000      0.000   0.000   0.000      0.001       0.0 0.160           0  0.000     0.000     0.000    0.000
     V1  left r14    CZ-next 150 22.624  0.000      0.000   0.000   0.000      0.001       0.0 0.160           0  2.020   295.553    84.164    0.004
     V1  left r14    Lane-IG 150 21.097  1.527      0.245   0.208   0.283      0.000       0.0 0.153           0 35.787   692.433   198.899   68.606
     V1  left r14 Static-nom 150 22.515  0.109      0.017  -0.002   0.047      0.044       0.0 0.147           0 22.993   485.247   116.217    0.002
     V1  left r14    Static* 150 21.661  0.963      0.154   0.104   0.209      0.001       0.0 0.100           0 57.087   462.973   109.093    0.002
     V1  left r14      X-VAO 150 22.293  0.331      0.053   0.026   0.084        NaN       0.0 0.147           0 20.380   383.607   100.739   63.185
     V1  left r14  Full-info 150 16.380  6.244      1.000   1.000   1.000      0.000       0.0 0.000           0  0.000     0.000     0.000    0.000
     V1  left v10   Ego-only 150 22.624  0.000      0.000   0.000   0.000      0.000       0.0 0.160           0  0.000     0.000     0.000    0.000
     V1  left v10    CZ-next 150 22.624  0.000      0.000   0.000   0.000      0.000       0.0 0.160           0  1.940   519.067    82.079    0.004
     V1  left v10    Lane-IG 150 20.071  2.553      0.409   0.369   0.453      0.008       0.0 0.160           0 44.273   845.700   155.240   69.469
     V1  left v10 Static-nom 150 19.454  3.170      0.508   0.465   0.553      0.003       0.0 0.160           0 57.853   805.113   115.104    0.002
     V1  left v10    Static* 150 19.385  3.239      0.519   0.475   0.568      0.000       0.0 0.147           0 58.333   723.860   102.152    0.002
     V1  left v10      X-VAO 150 19.731  2.893      0.463   0.423   0.509        NaN       0.0 0.147           0 67.573   820.767   130.762   63.874
     V1  left v10  Full-info 150 16.380  6.244      1.000   1.000   1.000      0.000       0.0 0.000           0  0.000     0.000     0.000    0.000
     V1  left far   Ego-only 150 22.624  0.000      0.000   0.000   0.000      0.000       0.0 0.160           0  0.000     0.000     0.000    0.000
     V1  left far    CZ-next 150 22.631 -0.007     -0.001  -0.003   0.000      0.000       0.0 0.160           0 21.040   538.913   105.778    0.004
     V1  left far    Lane-IG 150 20.728  1.896      0.304   0.255   0.355      0.000       0.0 0.147           0 47.347  1036.547   207.594   69.056
     V1  left far Static-nom 150 21.353  1.271      0.204   0.158   0.253      0.000       0.0 0.153           0 55.420   677.847   123.656    0.002
     V1  left far    Static* 150 18.589  4.035      0.646   0.584   0.712      0.904       0.0 0.067           0 86.273   562.407   102.735    0.002
     V1  left far      X-VAO 150 18.819  3.805      0.609   0.541   0.683        NaN       0.0 0.080           0 75.353   720.867   146.092   62.839
     V1  left far  Full-info 150 16.380  6.244      1.000   1.000   1.000      0.000       0.0 0.000           0  0.000     0.000     0.000    0.000
```

## sweep (2d, 60 seeds)
```
variant route   tag    method  N  cross  saved  recovered  rec_lo  rec_hi  p_vs_xvao  exposure  hard  collisions  tr_ig  scene_ig  uav_dist  plan_ms
     V1  left   nom  Ego-only 60 22.658  0.000      0.000   0.000   0.000      0.000       0.0 0.133           0  0.000     0.000     0.000    0.000
     V1  left   nom   CZ-next 60 22.658  0.000      0.000   0.000   0.000      0.000       0.0 0.133           0  3.750   535.983    83.056    0.004
     V1  left   nom  Scene-IG 60 21.557  1.102      0.178   0.093   0.272      0.000       0.0 0.100           0 58.567  1331.917   193.420  142.237
     V1  left   nom   Lane-IG 60 19.425  3.233      0.521   0.456   0.601      0.002       0.0 0.117           0 48.133  1028.533   185.087   72.668
     V1  left   nom     X-VAO 60 18.525  4.133      0.666   0.590   0.752        NaN       0.0 0.017           0 68.350   886.767   135.620   65.360
     V1  left   nom Full-info 60 16.455  6.203      1.000   1.000   1.000      0.000       0.0 0.000           0  0.000     0.000     0.000    0.000
     V1  left   r10  Ego-only 60 22.658  0.000      0.000   0.000   0.000      0.655       0.0 0.133           0  0.000     0.000     0.000    0.000
     V1  left   r10   CZ-next 60 22.658  0.000      0.000   0.000   0.000      0.655       0.0 0.133           0  0.000   167.250    86.104    0.004
     V1  left   r10  Scene-IG 60 22.420  0.238      0.038   0.009   0.081      0.066       0.0 0.133           0 34.700   567.400   206.635  145.252
     V1  left   r10   Lane-IG 60 22.485  0.173      0.028   0.013   0.045      0.007       0.0 0.133           0 17.200   507.050   214.621   70.762
     V1  left   r10     X-VAO 60 22.603  0.055      0.009  -0.001   0.031        NaN       0.0 0.133           0 16.583   233.667   100.942   65.738
     V1  left   r10 Full-info 60 16.455  6.203      1.000   1.000   1.000      0.000       0.0 0.000           0  0.000     0.000     0.000    0.000
     V1  left   r14  Ego-only 60 22.658  0.000      0.000   0.000   0.000      0.011       0.0 0.133           0  0.000     0.000     0.000    0.000
     V1  left   r14   CZ-next 60 22.658  0.000      0.000   0.000   0.000      0.011       0.0 0.133           0  2.067   294.233    84.365    0.004
     V1  left   r14  Scene-IG 60 22.367  0.292      0.047   0.009   0.096      0.109       0.0 0.117           0 66.267   850.433   212.739  144.251
     V1  left   r14   Lane-IG 60 21.290  1.368      0.221   0.170   0.275      0.003       0.0 0.117           0 35.350   699.167   200.086   72.550
     V1  left   r14     X-VAO 60 22.170  0.488      0.079   0.029   0.140        NaN       0.0 0.117           0 21.183   378.800   100.716   67.752
     V1  left   r14 Full-info 60 16.455  6.203      1.000   1.000   1.000      0.000       0.0 0.000           0  0.000     0.000     0.000    0.000
     V1  left   r18  Ego-only 60 22.658  0.000      0.000   0.000   0.000      0.000       0.0 0.133           0  0.000     0.000     0.000    0.000
     V1  left   r18   CZ-next 60 22.658  0.000      0.000   0.000   0.000      0.000       0.0 0.133           0  2.817   416.750    82.474    0.004
     V1  left   r18  Scene-IG 60 22.315  0.343      0.055   0.017   0.104      0.000       0.0 0.117           0 64.567  1142.017   208.554  144.124
     V1  left   r18   Lane-IG 60 20.008  2.650      0.427   0.360   0.502      0.011       0.0 0.117           0 46.117   871.283   191.779   70.996
     V1  left   r18     X-VAO 60 21.042  1.617      0.261   0.171   0.360        NaN       0.0 0.083           0 49.383   690.350   139.944   64.534
     V1  left   r18 Full-info 60 16.455  6.203      1.000   1.000   1.000      0.000       0.0 0.000           0  0.000     0.000     0.000    0.000
     V1  left   r26  Ego-only 60 22.658  0.000      0.000   0.000   0.000      0.000       0.0 0.133           0  0.000     0.000     0.000    0.000
     V1  left   r26   CZ-next 60 22.658  0.000      0.000   0.000   0.000      0.000       0.0 0.133           0  7.917   688.117    87.651    0.004
     V1  left   r26  Scene-IG 60 19.387  3.272      0.527   0.410   0.648      0.000       0.0 0.017           0 46.283  1422.900   174.834  143.968
     V1  left   r26   Lane-IG 60 19.372  3.287      0.530   0.461   0.609      0.000       0.0 0.100           0 43.267  1225.083   186.095   69.502
     V1  left   r26     X-VAO 60 17.863  4.795      0.773   0.692   0.856        NaN       0.0 0.017           0 53.983  1064.400   126.941   62.527
     V1  left   r26 Full-info 60 16.455  6.203      1.000   1.000   1.000      0.000       0.0 0.000           0  0.000     0.000     0.000    0.000
     V1  left   r30  Ego-only 60 22.658  0.000      0.000   0.000   0.000      0.000       0.0 0.133           0  0.000     0.000     0.000    0.000
     V1  left   r30   CZ-next 60 22.660 -0.002     -0.000  -0.001   0.000      0.000       0.0 0.133           0 12.150   874.783    93.082    0.004
     V1  left   r30  Scene-IG 60 19.880  2.778      0.448   0.316   0.571      0.000       0.0 0.017           0 53.833  1304.950   136.134  141.125
     V1  left   r30   Lane-IG 60 19.605  3.053      0.492   0.410   0.580      0.000       0.0 0.083           0 48.167  1396.967   184.208   69.555
     V1  left   r30     X-VAO 60 17.497  5.162      0.832   0.756   0.906        NaN       0.0 0.000           0 47.700  1195.000   117.095   62.294
     V1  left   r30 Full-info 60 16.455  6.203      1.000   1.000   1.000      0.000       0.0 0.000           0  0.000     0.000     0.000    0.000
     V1  left   r38  Ego-only 60 22.658  0.000      0.000   0.000   0.000      0.000       0.0 0.133           0  0.000     0.000     0.000    0.000
     V1  left   r38   CZ-next 60 22.660 -0.002     -0.000  -0.001   0.000      0.000       0.0 0.133           0 23.467  1244.967   105.311    0.004
     V1  left   r38  Scene-IG 60 19.152  3.507      0.565   0.441   0.676      0.000       0.0 0.000           0 61.583  1267.433    99.825  144.387
     V1  left   r38   Lane-IG 60 18.435  4.223      0.681   0.600   0.770      0.000       0.0 0.033           0 63.450  1637.883   175.867   70.348
     V1  left   r38     X-VAO 60 17.180  5.478      0.883   0.811   0.948        NaN       0.0 0.000           0 51.750  1410.250   106.003   62.701
     V1  left   r38 Full-info 60 16.455  6.203      1.000   1.000   1.000      0.000       0.0 0.000           0  0.000     0.000     0.000    0.000
     V1  left    v6  Ego-only 60 22.658  0.000      0.000   0.000   0.000      0.000       0.0 0.133           0  0.000     0.000     0.000    0.000
     V1  left    v6   CZ-next 60 22.658  0.000      0.000   0.000   0.000      0.000       0.0 0.133           0  1.850   471.783    81.295    0.004
     V1  left    v6  Scene-IG 60 22.658  0.000      0.000   0.000   0.000      0.000       0.0 0.133           0  2.667   650.200   109.938  144.049
     V1  left    v6   Lane-IG 60 22.658  0.000      0.000   0.000   0.000      0.000       0.0 0.133           0  2.400   696.300   124.974   70.061
     V1  left    v6     X-VAO 60 22.167  0.492      0.079   0.043   0.118        NaN       0.0 0.133           0 17.767   513.517    84.182   63.851
     V1  left    v6 Full-info 60 16.455  6.203      1.000   1.000   1.000      0.000       0.0 0.000           0  0.000     0.000     0.000    0.000
     V1  left   v10  Ego-only 60 22.658  0.000      0.000   0.000   0.000      0.000       0.0 0.133           0  0.000     0.000     0.000    0.000
     V1  left   v10   CZ-next 60 22.658  0.000      0.000   0.000   0.000      0.000       0.0 0.133           0  2.067   517.500    82.410    0.004
     V1  left   v10  Scene-IG 60 22.662 -0.003     -0.001  -0.002   0.000      0.000       0.0 0.133           0 31.000  1010.183   152.051  144.571
     V1  left   v10   Lane-IG 60 20.058  2.600      0.419   0.363   0.484      0.056       0.0 0.133           0 44.183   841.083   155.291   70.680
     V1  left   v10     X-VAO 60 19.683  2.975      0.480   0.414   0.561        NaN       0.0 0.117           0 66.083   816.267   130.765   64.271
     V1  left   v10 Full-info 60 16.455  6.203      1.000   1.000   1.000      0.000       0.0 0.000           0  0.000     0.000     0.000    0.000
     V1  left   v20  Ego-only 60 22.658  0.000      0.000   0.000   0.000      0.000       0.0 0.133           0  0.000     0.000     0.000    0.000
     V1  left   v20   CZ-next 60 22.658  0.000      0.000   0.000   0.000      0.000       0.0 0.133           0  3.917   538.983    83.524    0.004
     V1  left   v20  Scene-IG 60 20.127  2.532      0.408   0.307   0.515      0.000       0.0 0.083           0 32.783  1529.667   225.248  142.283
     V1  left   v20   Lane-IG 60 20.568  2.090      0.337   0.258   0.426      0.000       0.0 0.100           0 27.983  1133.883   222.600   70.791
     V1  left   v20     X-VAO 60 17.805  4.853      0.782   0.701   0.863        NaN       0.0 0.000           0 45.700  1024.850   154.999   62.812
     V1  left   v20 Full-info 60 16.455  6.203      1.000   1.000   1.000      0.000       0.0 0.000           0  0.000     0.000     0.000    0.000
     V1  left    p0  Ego-only 60 20.500  0.000      0.000   0.000   0.000      0.000       0.0 0.000           0  0.000     0.000     0.000    0.000
     V1  left    p0   CZ-next 60 20.500  0.000      0.000   0.000   0.000      0.000       0.0 0.000           0  3.133   507.333    84.444    0.004
     V1  left    p0  Scene-IG 60 17.765  2.735      0.391   0.288   0.489      0.000       0.0 0.000           0 38.183  1144.133   169.532  143.558
     V1  left    p0   Lane-IG 60 17.123  3.377      0.482   0.432   0.534      0.000       0.0 0.000           0 32.367   918.133   163.664   70.173
     V1  left    p0     X-VAO 60 15.365  5.135      0.734   0.694   0.768        NaN       0.0 0.000           0 28.017   899.400   141.074   63.136
     V1  left    p0 Full-info 60 13.500  7.000      1.000   1.000   1.000      0.000       0.0 0.000           0  0.000     0.000     0.000    0.000
     V1  left p0.25  Ego-only 60 21.843  0.000      0.000   0.000   0.000      0.000       0.0 0.100           0  0.000     0.000     0.000    0.000
     V1  left p0.25   CZ-next 60 21.843  0.000      0.000   0.000   0.000      0.000       0.0 0.100           0  3.983   537.500    82.037    0.004
     V1  left p0.25  Scene-IG 60 19.858  1.985      0.283   0.189   0.387      0.000       0.0 0.050           0 48.483  1267.250   182.045  144.182
     V1  left p0.25   Lane-IG 60 18.632  3.212      0.458   0.400   0.521      0.000       0.0 0.083           0 41.267  1012.250   177.075   72.664
     V1  left p0.25     X-VAO 60 17.200  4.643      0.662   0.593   0.732        NaN       0.0 0.000           0 52.133   893.817   133.981   65.451
     V1  left p0.25 Full-info 60 14.833  7.010      1.000   1.000   1.000      0.000       0.0 0.000           0  0.000     0.000     0.000    0.000
     V1  left p0.75  Ego-only 60 23.148  0.000      0.000   0.000   0.000      0.000       0.0 0.067           0  0.000     0.000     0.000    0.000
     V1  left p0.75   CZ-next 60 23.150 -0.002     -0.000  -0.001   0.000      0.000       0.0 0.067           0  4.150   530.200    82.912    0.004
     V1  left p0.75  Scene-IG 60 22.683  0.465      0.090   0.031   0.169      0.000       0.0 0.067           0 64.367  1376.817   202.592  143.501
     V1  left p0.75   Lane-IG 60 19.987  3.162      0.609   0.524   0.715      0.091       0.0 0.067           0 53.650  1054.100   191.048   69.845
     V1  left p0.75     X-VAO 60 19.495  3.653      0.703   0.610   0.804        NaN       0.0 0.017           0 82.667   875.300   136.001   61.937
     V1  left p0.75 Full-info 60 17.953  5.195      1.000   1.000   1.000      0.000       0.0 0.000           0  0.000     0.000     0.000    0.000
     V1  left    p1  Ego-only 60 23.497  0.000      0.000   0.000   0.000      0.000       0.0 0.017           0  0.000     0.000     0.000    0.000
     V1  left    p1   CZ-next 60 23.498 -0.002     -0.000  -0.001   0.000      0.000       0.0 0.017           0  3.933   534.933    82.622    0.004
     V1  left    p1  Scene-IG 60 23.285  0.212      0.048   0.000   0.127      0.000       0.0 0.017           0 65.333  1427.983   207.747  142.588
     V1  left    p1   Lane-IG 60 20.367  3.130      0.711   0.606   0.830      0.107       0.0 0.017           0 53.567  1078.400   195.018   70.084
     V1  left    p1     X-VAO 60 19.985  3.512      0.798   0.700   0.906        NaN       0.0 0.000           0 94.183   865.250   132.396   60.376
     V1  left    p1 Full-info 60 19.095  4.402      1.000   1.000   1.000      0.003       0.0 0.000           0  0.000     0.000     0.000    0.000
     V1  left   d30  Ego-only 60 22.658  0.000      0.000   0.000   0.000      0.000       0.0 0.133           0  0.000     0.000     0.000    0.000
     V1  left   d30   CZ-next 60 22.660 -0.002     -0.000  -0.001   0.000      0.000       0.0 0.133           0 12.267   514.033    87.030    0.004
     V1  left   d30  Scene-IG 60 21.555  1.103      0.178   0.087   0.275      0.000       0.0 0.083           0 62.317  1231.100   196.399  141.819
     V1  left   d30   Lane-IG 60 19.987  2.672      0.431   0.355   0.521      0.000       0.0 0.117           0 53.033  1020.433   194.098   69.308
     V1  left   d30     X-VAO 60 18.578  4.080      0.658   0.568   0.752        NaN       0.0 0.067           0 68.683   786.067   137.357   61.883
     V1  left   d30 Full-info 60 16.455  6.203      1.000   1.000   1.000      0.000       0.0 0.000           0  0.000     0.000     0.000    0.000
     V1  left   d60  Ego-only 60 22.658  0.000      0.000   0.000   0.000      0.000       0.0 0.133           0  0.000     0.000     0.000    0.000
     V1  left   d60   CZ-next 60 22.660 -0.002     -0.000  -0.001   0.000      0.000       0.0 0.133           0 20.850   539.083   107.264    0.004
     V1  left   d60  Scene-IG 60 22.013  0.645      0.104   0.057   0.160      0.000       0.0 0.133           0 49.300  1124.517   198.798  143.390
     V1  left   d60   Lane-IG 60 20.850  1.808      0.292   0.219   0.372      0.000       0.0 0.117           0 48.100  1023.850   208.128   70.196
     V1  left   d60     X-VAO 60 18.492  4.167      0.672   0.564   0.780        NaN       0.0 0.050           0 76.650   719.883   148.216   62.908
     V1  left   d60 Full-info 60 16.455  6.203      1.000   1.000   1.000      0.000       0.0 0.000           0  0.000     0.000     0.000    0.000
     V1  left  d100  Ego-only 60 22.658  0.000      0.000   0.000   0.000      0.000       0.0 0.133           0  0.000     0.000     0.000    0.000
     V1  left  d100   CZ-next 60 22.660 -0.002     -0.000  -0.001   0.000      0.000       0.0 0.133           0 23.367   575.817   140.548    0.004
     V1  left  d100  Scene-IG 60 22.492  0.167      0.027   0.008   0.052      0.000       0.0 0.133           0 33.867  1017.000   203.338  142.930
     V1  left  d100   Lane-IG 60 21.372  1.287      0.207   0.118   0.301      0.000       0.0 0.083           0 36.783  1044.333   232.378   70.453
     V1  left  d100     X-VAO 60 20.002  2.657      0.428   0.334   0.529        NaN       0.0 0.083           0 64.367   639.350   160.778   63.667
     V1  left  d100 Full-info 60 16.455  6.203      1.000   1.000   1.000      0.000       0.0 0.000           0  0.000     0.000     0.000    0.000
```

## 2-D reference vs CARLA-Air (same seeds)
```
   set variant    route tag           method  N  carla  sim2d  diff  abs_diff     r
  main      V1     left             Ego-only 40  22.01  22.70 -0.69      0.71  0.84
  main      V1     left               Escort 40  22.02  22.70 -0.68      0.70  0.84
  main      V1     left         Hover-center 40  22.02  22.70 -0.68      0.70  0.84
  main      V1     left              Static* 40  18.48  18.76 -0.28      0.42  0.93
  main      V1     left              CZ-next 40  22.01  22.70 -0.68      0.70  0.84
  main      V1     left                CZ-RR 40  22.02  22.70 -0.68      0.70  0.84
  main      V1     left               CZ-TTC 40  22.02  22.70 -0.68      0.70  0.84
  main      V1     left             T-greedy 40  21.30  21.66 -0.36      1.22  0.37
  main      V1     left             Scene-IG 40  20.82  21.57 -0.75      1.25  0.85
  main      V1     left              Lane-IG 40  19.48  19.48  0.00      0.61  0.77
  main      V1     left                X-VAO 40  18.68  19.03 -0.35      0.59  0.90
  main      V1     left            Full-info 40  16.58  17.02 -0.44      0.49  0.91
  main      V2     left             Ego-only 30  21.91  22.75 -0.84      0.86  0.77
  main      V2     left               Escort 30  21.91  22.75 -0.84      0.86  0.77
  main      V2     left         Hover-center 30  21.92  22.75 -0.83      0.85  0.77
  main      V2     left              Static* 30  19.50  19.10  0.40      0.94  0.70
  main      V2     left              CZ-next 30  21.90  22.72 -0.82      0.83  0.79
  main      V2     left                CZ-RR 30  21.90  22.76 -0.86      0.87  0.77
  main      V2     left               CZ-TTC 30  21.90  22.72 -0.82      0.82  0.79
  main      V2     left             T-greedy 30  21.90  22.49 -0.59      0.71  0.79
  main      V2     left             Scene-IG 30  21.40  22.37 -0.97      1.41  0.62
  main      V2     left              Lane-IG 30  20.79  20.87 -0.09      1.28  0.12
  main      V2     left                X-VAO 30  19.63  19.51  0.12      1.01  0.50
  main      V2     left            Full-info 30  16.51  17.11 -0.60      0.63  0.89
  main      V3     left             Ego-only 30  22.21  23.11 -0.89      0.91  0.70
  main      V3     left               Escort 30  22.21  23.11 -0.90      0.91  0.70
  main      V3     left         Hover-center 30  22.20  23.11 -0.91      0.92  0.70
  main      V3     left              Static* 30  19.80  19.71  0.09      0.75  0.70
  main      V3     left              CZ-next 30  22.22  23.08 -0.86      0.87  0.72
  main      V3     left                CZ-RR 30  22.20  23.12 -0.92      0.93  0.69
  main      V3     left               CZ-TTC 30  22.21  23.07 -0.86      0.87  0.74
  main      V3     left             T-greedy 30  22.22  23.07 -0.86      0.88  0.71
  main      V3     left             Scene-IG 30  21.92  22.87 -0.95      1.27  0.56
  main      V3     left              Lane-IG 30  22.00  22.69 -0.69      1.09  0.56
  main      V3     left                X-VAO 30  19.90  19.86  0.04      0.71  0.55
  main      V3     left            Full-info 30  17.67  18.39 -0.72      0.74  0.86
intent      V1     left             Ego-only 30  21.88  22.67 -0.79      0.80  0.81
intent      V1     left              Static* 30  18.23  18.59 -0.36      0.52  0.93
intent      V1     left             Static-x 30  21.90  22.67 -0.78      0.79  0.82
intent      V1     left              Lane-IG 30  19.36  19.37 -0.01      0.76  0.76
intent      V1     left                X-VAO 30  18.44  18.92 -0.48      0.69  0.91
intent      V1     left          X-VAO infer 30  19.37  19.66 -0.29      1.16  0.48
intent      V1     left           X-VAO unif 30  19.54  19.64 -0.10      1.26  0.30
intent      V1     left          X-VAO wrong 30  21.87  22.67 -0.80      0.80  0.82
intent      V1     left            Full-info 30  16.51  17.11 -0.60      0.63  0.89
intent      V1 straight             Ego-only 30  17.08  16.67  0.41      0.64  0.82
intent      V1 straight              Static* 30  15.91  15.60  0.31      0.41  0.85
intent      V1 straight             Static-x 30  17.10  16.67  0.43      0.63  0.83
intent      V1 straight              Lane-IG 30  16.93  16.67  0.26      0.49  0.97
intent      V1 straight                X-VAO 30  16.08  15.69  0.39      0.49  0.84
intent      V1 straight          X-VAO infer 30  16.18  15.88  0.30      0.46  0.89
intent      V1 straight           X-VAO unif 30  16.19  15.88  0.31      0.44  0.89
intent      V1 straight          X-VAO wrong 30  17.10  16.67  0.43      0.63  0.83
intent      V1 straight            Full-info 30  14.53  14.64 -0.11      0.24  0.93
   abl      V3     left            X-VAO -TV 30  20.94  21.25 -0.31      1.40  0.51
   abl      V3     left         X-VAO -graph 30  20.01  19.94  0.07      0.82  0.46
   abl      V3     left              X-VAO-S 30  20.73  20.99 -0.26      1.30  0.64
   abl      V3     left        X-VAO-S gauss 30  21.13  21.65 -0.52      0.98  0.79
   abl      V3     left     X-VAO modes-unif 30  19.87  19.93 -0.05      0.93  0.48
   abl      V3     left             Ego-only 30  22.21  23.11 -0.89      0.91  0.70
   abl      V3     left                X-VAO 30  19.90  19.86  0.04      0.71  0.55
   abl      V3     left            Full-info 30  17.67  18.39 -0.72      0.74  0.86
 shift      V1     left r14         Ego-only 20  21.96  22.75 -0.79      0.82  0.83
 shift      V1     left r14       Static-nom 20  21.98  22.75 -0.77      0.79  0.82
 shift      V1     left r14          Static* 20  21.58  22.33 -0.75      1.05  0.86
 shift      V1     left r14          CZ-next 20  21.98  22.75 -0.77      0.79  0.81
 shift      V1     left r14          Lane-IG 20  21.26  21.86 -0.59      1.71 -0.03
 shift      V1     left r14            X-VAO 20  21.87  22.40 -0.53      1.02  0.80
 shift      V1     left r14        Full-info 20  17.00  17.83 -0.83      0.86  0.83
 shift      V1     left v10         Ego-only 20  21.95  22.75 -0.80      0.80  0.83
 shift      V1     left v10       Static-nom 20  19.20  19.45 -0.26      0.31  0.90
 shift      V1     left v10          Static* 20  19.14  19.38 -0.25      0.33  0.90
 shift      V1     left v10          CZ-next 20  21.98  22.75 -0.77      0.79  0.82
 shift      V1     left v10          Lane-IG 20  20.47  20.30  0.16      0.37  0.90
 shift      V1     left v10            X-VAO 20  19.60  20.07 -0.47      1.14  0.43
 shift      V1     left v10        Full-info 20  16.99  17.83 -0.83      0.87  0.83
 shift      V1     left far         Ego-only 20  21.96  22.75 -0.78      0.81  0.82
 shift      V1     left far       Static-nom 20  20.53  20.96 -0.43      0.92  0.80
 shift      V1     left far          Static* 20  19.40  19.64 -0.23      0.42  0.98
 shift      V1     left far          CZ-next 20  21.97  22.75 -0.78      0.80  0.82
 shift      V1     left far          Lane-IG 20  20.80  21.51 -0.71      1.04  0.87
 shift      V1     left far            X-VAO 20  19.36  19.81 -0.45      0.69  0.94
 shift      V1     left far        Full-info 20  16.99  17.83 -0.83      0.87  0.83
```

## repeatability (CARLA-Air)
```
  method  seeds  reps  identical  range_max  sd_mean
Ego-only     10     3        0.6       0.40    0.033
   X-VAO     10     3        0.8       0.05    0.006
```
