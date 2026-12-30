MuJoCo 4.2.0

Held load / (mu m g). beta: 0 push, 45 deg mixed, 90 deg twist.

| face | beta | uniform patch | Coulomb at MuJoCo's points | MuJoCo pyramidal | MuJoCo elliptic |
| --- | --- | --- | --- | --- | --- |
| box | 0 | 1.000 | 1.000 | 1.021 | 1.021 |
| box | 45 | 0.813 | 1.074 | 0.939 | 1.080 |
| box | 90 | 0.765 | 1.414 | 1.307 | 1.434 |
| cylinder | 0 | 1.000 | 1.000 | 1.020 | 1.023 |
| cylinder | 45 | 0.744 | 0.875 | 0.795 | 0.887 |
| cylinder | 90 | 0.667 | 1.000 | 0.908 | 1.020 |

Other knobs, box face.

| cone | condim | torsion coefficient | twist | push at 45 deg heading |
| --- | --- | --- | --- | --- |
| pyramidal | 3 | - | 1.307 | 0.725 |
| pyramidal | 4 | 0.005 | 1.307 | 0.727 |
| pyramidal | 4 | 0.02 | 1.369 | 0.727 |
| elliptic | 3 | - | 1.434 | 1.023 |
| elliptic | 4 | 0.005 | 1.471 | 1.023 |
| elliptic | 4 | 0.02 | 1.965 | 1.023 |

Does the twist error depend on size, mass or friction? Box, elliptic.

| half side (m) | mass (kg) | mu | MuJoCo / uniform patch |
| --- | --- | --- | --- |
| 0.01 | 0.1 | 0.5 | 1.87 |
| 0.03 | 0.02 | 0.5 | 1.87 |
| 0.03 | 1.0 | 0.5 | 1.87 |
| 0.03 | 0.1 | 0.2 | 1.87 |
| 0.03 | 0.1 | 1.0 | 1.87 |
| 0.08 | 0.5 | 0.8 | 1.87 |

Settings, box face: largest change in any of push, mixed, twist and either cone.

| change | largest change |
| --- | --- |
| none | 0.0% |
| time step 0.5 ms | 3.5% |
| time step 5 ms | 0.8% |
| impratio=10 | 0.6% |
| run 0.5 s | 2.7% |
| run 3 s | 2.3% |
| threshold 0.005 | 2.1% |
| threshold 0.04 | 1.9% |

Repair. Worst error in held load over 10 values of beta and 3 headings (theory), and MuJoCo checks.

| face | layout | size | worst error | support radius / face | MuJoCo twist pyr / ell | MuJoCo mixed pyr / ell |
| --- | --- | --- | --- | --- | --- | --- |
| box | flat geom (corners) | - | 84.8% | 1.00 | 1.307 / 1.434 | 0.939 / 1.080 |
| box | 4 inset spheres | 0.570 | 6.3% | 0.57 | 0.744 / 0.824 | 0.717 / 0.826 |
| box | 4 corners + 4 central | - | 12.7% | 1.00 | 1.307 / 1.438 | 0.891 / 0.959 |
| cylinder | flat geom (rim) | - | 50.0% | 0.50 | 0.908 / 1.020 | 0.795 / 0.887 |
| cylinder | 4 inset spheres | 0.700 | 6.3% | 0.49 | 0.697 / 0.721 | 0.666 / 0.764 |
| cylinder | 4 rim + 2 central | - | 11.3% | 0.71 | 0.996 / 1.021 | 0.771 / 0.842 |
