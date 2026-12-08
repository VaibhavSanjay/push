# Scalable Long-Horizon Planning with Staggered Updates for Lifelong MAPF

<table style="border: none;">
<tr>
<td style="vertical-align: middle; border: none;">
  <a href="https://arxiv.org/abs/2608.06702">
    <img src="https://img.shields.io/badge/arxiv-%23B31B1B.svg?&style=for-the-badge&logo=arxiv&logoColor=white" alt="arxiv link">
  </a>
</td>
<td style="vertical-align: middle; border: none;">
  <i>Sanjay, V., Li, J., 2026. <strong>Scalable Long-Horizon Planning with Staggered Updates for Lifelong MAPF</strong>. arXiv preprint arXiv:2608.06702.</i>
</td>
</tr>
</table>

| EPIBT Warehouse | PUSH Warehouse |
| :---: | :---: |
| ![First GIF](media/epibt_warehouse.gif) | ![Second GIF](media/push_warehouse.gif) |

| EPIBT Delivery | PUSH Delivery |
| :---: | :---: |
| ![First GIF](media/epibt_delivery.gif) | ![Second GIF](media/push_delivery.gif) |

This is the implementation for "Scalable Long-Horizon Planning with Staggered Updates for Lifelong MAPF." This codebase contains the code for the Path Updates over Staggered Horizons (PUSH) Algorithm, along with several baselines used in the paper, such as EPIBT. The code is based off the code for "Enhancing PIBT via Multi-Action Operations." Thank you to the authors for making their code available!

## Compiling

This code requires CMake at least version 3.16, and Boost at least version 1.49.0. Build the code using the following commands:

```sh
mkdir build
cd build
cmake -DCMAKE_BUILD_TYPE=Release ..
make
```

### Important CMake Arguments
- `CMAKE_BUILD_TYPE`: Set to `Release` for the optimized version of the code.
- `EPIBT_DEPTH`: This sets the "W" for EPIBT methods.
- `EPIBT_REVISIT`: This sets the "M" for EPIBT methods.

## Example Usage

### Running the Code
This program runs the PUSH algorithm on the warehouse-small map with TCT 20.

```sh
./bin/main example.config
```

This program runs the PUSH algorithm on the delivery map with TCT 0.

```sh
./bin/main example2.config
```

### Output
The output is saved to the `output_path` directory specified in the config file. Within this folder is the results for each of the 50 test cases. Importantly, the results contain `log.csv`, which shows various important information such as the number of tasks completed at each timestep, and the planning time at each timestep. The `metrics.csv` file contains the results for that test case, including average throughput, finished tasks, and planning time.

## Tests
The tests are stored in the tests folder. Each folder has a map.txt, representing the structure of the map, other files representing the tests. Each map contains 5 trials for each agent number count. All 6 maps from the paper along with their test cases are available.

## Configuration
The `example.config` file is an example configuration that can be passed to the program. The file contains comments explaining each argument.
