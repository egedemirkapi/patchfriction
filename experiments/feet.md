MuJoCo 4.2.0

How deep the spheres sink at rest (um).

| solref time constant (s) | 20 g | 100 g | 1 kg |
| --- | --- | --- | --- |
| 0.01 | 27 | 27 | 27 |
| 0.02 | 108 | 108 | 108 |
| 0.04 | 367 | 367 | 367 |

Square face: gap under the face. Held load / (mu m g).

| gap (um) | contacts at rest | mixed pyr | twist pyr | mixed ell | twist ell |
| --- | --- | --- | --- | --- | --- |
| 0 | 8 | 0.873 | 1.305 | 0.996 | 1.432 |
| 20 | 8 | 0.807 | 1.119 | 0.979 | 1.240 |
| 50 | 8 | 0.762 | 0.900 | 0.938 | 1.051 |
| 100 | 8 | 0.725 | 0.803 | 0.852 | 0.906 |
| 200 | 4 | 0.723 | 0.744 | 0.828 | 0.824 |
| 500 | 4 | 0.717 | 0.744 | 0.822 | 0.824 |
| 1000 | 4 | 0.715 | 0.744 | 0.826 | 0.824 |

All three shapes. Mixed and twist: held load / (mu m g). Tipping: largest push that does not topple, 1 = a face supported to its edge.

| shape | cone | mixed | twist | tipping | tilt at 0.9 (deg) |
| --- | --- | --- | --- | --- | --- |
| flat geom | pyramidal | 0.939 | 1.307 | 1.00 | 0.03 |
| flat geom | elliptic | 1.080 | 1.434 | 1.00 | 0.19 |
| inset spheres | pyramidal | 0.717 | 0.744 | 0.57 | topples |
| inset spheres | elliptic | 0.826 | 0.824 | 0.57 | topples |
| geom on 200 um feet | pyramidal | 0.723 | 0.744 | 0.96 | 3.18 |
| geom on 200 um feet | elliptic | 0.828 | 0.824 | 0.98 | 1.82 |
| geom on 500 um feet | pyramidal | 0.717 | 0.744 | 0.90 | 9.32 |
| geom on 500 um feet | elliptic | 0.822 | 0.824 | 0.93 | 6.58 |

Round face (cylinder geom), 4 feet at 0.70 radius.

| shape | cone | mixed | twist |
| --- | --- | --- | --- |
| flat geom | pyramidal | 0.795 | 0.908 |
| flat geom | elliptic | 0.887 | 1.020 |
| geom on 200 um feet | pyramidal | 0.650 | 0.697 |
| geom on 200 um feet | elliptic | 0.762 | 0.721 |

Other friction coefficients, square face on 200 um feet.

| mu | cone | mixed | twist |
| --- | --- | --- | --- |
| 0.2 | pyramidal | 0.756 | 0.738 |
| 0.2 | elliptic | 0.834 | 0.826 |
| 1.0 | pyramidal | 0.730 | 0.750 |
| 1.0 | elliptic | 0.842 | 0.824 |

Pressed down with an extra load (multiple of the weight), 200 um feet.

| extra load | contacts | mixed pyr | twist pyr | mixed ell | twist ell |
| --- | --- | --- | --- | --- | --- |
| 0 | 4 | 0.723 | 0.744 | 0.828 | 0.824 |
| 0.5 | 4 | 0.711 | 0.756 | 0.832 | 0.824 |
| 0.75 | 4 | 0.703 | 0.740 | 0.852 | 0.834 |
| 1 | 8 | 0.703 | 0.781 | 0.852 | 0.861 |
| 2 | 8 | 0.727 | 0.805 | 0.900 | 0.990 |
| 5 | 8 | 0.715 | 0.910 | 0.953 | 1.088 |

Small square face, half side 1 cm, 200 um gap.

| shape | cone | twist | tipping |
| --- | --- | --- | --- |
| inset spheres | pyramidal | 0.736 | 0.57 |
| inset spheres | elliptic | 0.824 | 0.57 |
| geom on 200 um feet | pyramidal | 0.736 | 0.89 |
| geom on 200 um feet | elliptic | 0.824 | 0.95 |

Sinking depth of the pinch pads (20 g, inset spheres).

| grip (N) | depth (mm) |
| --- | --- |
| 2.0 | 0.77 |
| 5.0 | 1.45 |
