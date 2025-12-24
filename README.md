# Drone Delivery Simulation — README

This repository implements a synchronous grid-based drone delivery simulation with four task-allocation strategies:
- DSA1 (Distributed Stochastic Algorithm, utility U1)
- DSA2 (Distributed Stochastic Algorithm, utility U2)
- Greedy (nearest store)
- Greedy (nearest total: drone→store + store→nearest-client)

This README explains the simulation components, the four algorithms in depth, configuration options, outputs (including a per-DSA decision log), and how to run experiments.

---

## High-level components

- `Grid` (`drone_sim/grid.py`): discrete N×N grid and `Position` helper (distance, step_towards). Movement respects `allow_diagonal`.

- `Package` (`drone_sim/entities.py`): holds package id, store id, client position, arrival / pickup / delivery times, and delivering drone id.

- `Store` (`drone_sim/entities.py`): fixed position with a FIFO queue of `Package`s. `total_waiting_time(current_time)` returns the sum of waiting times of queued packages.

- `Drone` (`drone_sim/entities.py`): agent with
  - id, start/position, assigned stores list, region id
  - `phase`: IDLE / TO_STORE / TO_CLIENT
  - `intended_store_id`: the current intention (DSA) or chosen store (greedy)
  - `message_box`: map neighbor_id -> Optional[(store_id, eta)] (neighbors share their intended store and ETA)
  - routing state (target_position, current package, etc.)

- `Region` (`drone_sim/entities.py`): logical quadrant group containing store/drone ids.

- `Simulation` (`drone_sim/simulation.py`) orchestrates the discrete synchronous loop:
  1. generate new packages (Bernoulli arrivals per store)
  2. move drones one step toward targets
  3. process arrivals (pickups/deliveries)
  4. run task allocation (DSA or greedy) via `TaskAllocator`

  It collects metrics and can export CSV reports.

- `TaskAllocator` (`drone_sim/dsa.py`): coordinates task allocation. Implements DSA1/DSA2 and the two greedy baselines. It maintains an internal RNG (seeded from configuration) and a `decision_log` capturing per-iteration per-drone/store utilities and choices.

- `scenario.py`: convenience runner to execute all four algorithms on the same environment seed but with an optionally varied `allocator_seed` (so DSA stochasticity can be changed independently of environment randomness). It also writes a summary CSV.

---

## The four algorithms — deep explanation

All algorithms are used to decide which store an idle drone should go to when there are queued packages. Drones are considered neighbors if they share at least one store in their `assigned_store_ids` list (computed once during initialization).

### DSA (Distributed Stochastic Algorithm) — common behavior

Both DSA variants follow a synchronous multi-iteration update inside each global simulation time-step. A single internal DSA iteration does:
1. Snapshot current intentions for every drone: each drone's `intended_store_id` (may be `None`).
2. Each drone publishes a message to its neighbors: (store_id, eta) where `eta` is the drone's estimated time to the store. The `message_box` field of each drone is updated with the neighbors' messages.
3. For each idle drone (in randomized order):
   - Compute utilities for all candidate stores. Utilities depend on local store info and an estimate of `D_s` — how many drones intend to go to that store (derived from neighbor messages and ETAs).
   - Pick the best store (ties broken randomly using the allocator RNG).
   - If best utility improves over the current utility, switch to the new store with probability `dsa_change_probability`.
4. After all internal iterations complete (or early stop), apply final `intended_store_id` for idle drones and set them to `TO_STORE` if the selected store has waiting packages.

Message transfer timing (important)

- Snapshot-and-freeze semantics: at the *start* of each internal DSA iteration the allocator builds a snapshot of every drone's intention and ETA and writes those messages into each drone's `message_box` (neighbor_id -> (store_id, eta) or None). That snapshot is used as the authoritative neighbor view for the entire internal iteration. In other words, while drones loop and make decisions inside the iteration, the `message_box` contents do not change.

- When the iteration finishes, a new snapshot is taken for the next iteration (if any). This design guarantees that each internal iteration sees a consistent, frozen set of neighbor messages while still allowing multiple internal iterations to converge (neighbors will see changed intentions in the *next* iteration).

- Why this matters: this avoids race conditions and makes the synchronous DSA iteration semantics deterministic with respect to the snapshot (but still stochastic across iterations due to shuffling and probabilistic changes). If you prefer to publish messages only after all internal iterations finish (so neighbors never see intermediate intention changes within the same time-step), that behavior can be implemented by moving the snapshot step to the very end of `_run_dsa_multiple_iterations`.

Detailed timeline (per global simulation time-step)

The following illustrates the exact order of actions during a single global time-step when DSA is used (simplified):

- Global simulation time-step t:
  1. Package arrivals are generated.
  2. Drones move one step and pickups/deliveries are processed.
  3. Task allocation: run DSA internal iterations (k = 0..K-1):
     a. At the start of iteration k the allocator creates a snapshot: for every drone i record its current `intended_store_id` (or None) and compute `eta`.
     b. The allocator writes these neighbor messages into each drone's `message_box` (neighbor_id -> (store_id, eta)) — this is the *frozen* view for iteration k.
     c. Drones are processed in a randomized order; each idle drone computes utilities using the frozen `message_box`, possibly updates its local `intended_store_id` (local change), and the decision is logged. *Crucially, these local updates are NOT propagated to neighbors during iteration k.*
     d. End of iteration k. If any drone changed intention, proceed to iteration k+1 (it will start by re-snapshotting and thus neighbors will see the changes at the start of k+1).
  4. After K iterations (or early stop), the final `intended_store_id` values are applied and idle drones depart to their chosen stores.

Note: this timeline ensures that every drone's decision within a given internal iteration is based on the same, consistent neighbor messages. Changes a drone makes during the iteration become visible only in the next iteration's snapshot (or after the DSA run if you choose to move snapshotting to the end).

Greedy baselines and messages

- The two greedy baselines (`GREEDY_NEAREST_STORE` and `GREEDY_NEAREST_TOTAL`) do not rely on inter-drone message passing or `message_box`. They compute their choice deterministically from the current world state (store queues and distances) and immediately set the chosen store as `intended_store_id` and depart.

Message format and storage

- `Drone.message_box` stores messages from neighbors as `neighbor_id -> Optional[(store_id: int, eta: float)]`.
- `store_id` is the neighbor's current intended store (or `None`).
- `eta` is the estimated arrival time (Euclidean distance by default) from the neighbor's current position to the intended store; it's used to discount neighbors arriving much later.

D_s estimation (how neighbor messages are used)

- When computing the utility for drone i and store s, the algorithm estimates D_s as:
  - 1.0 for the drone itself, plus contributions from neighbors whose `message_box` reports `store_id == s`.
  - A neighbor that reports ETA <= self_eta + TIME_WINDOW contributes 1.0; otherwise it contributes 0.5 (partial). This reduces the impact of neighbors that are unlikely to reach the store soon.

Decision logging

- Every candidate evaluation (per drone per store per iteration) is appended to `TaskAllocator.decision_log` with fields:
  `{time, iteration, drone_id, store_id, utility, selected_store_id, changed, current_intended_store, eta}`.
- `Simulation.export_csv()` writes the decision log to `<prefix>_decisions.csv` for DSA runs.

Important implementation details:
- Randomized processing order: the order in which idle drones evaluate and possibly change their intention is shuffled each internal DSA iteration using `TaskAllocator`'s RNG to introduce stochasticity and avoid deterministic ordering effects.
- RNG and reproducibility: `TaskAllocator` uses either `SimulationConfig.allocator_seed` (if provided) or falls back to `random_seed`. The seed is offset deterministically and incorporates the algorithm identity so that DSA1 and DSA2 RNG streams differ even if the base seed is identical.

#### DSA1 — utility U1 (time-to-store)

Utility U1 for drone i and store s is computed as:

  U1(i, s) = W_s / D_s - T(i → s)

Where:
- W_s = total waiting time of all packages in store s (current_time - arrival_time summed)
- D_s = estimated number of drones heading to s (self + neighbors' contributions from messages)
- T(i → s) = estimated time for drone i to reach store s (distance from drone.position to store.position)

Interpretation: allocate drones to stores that maximize waiting-time-per-drone while minimizing the drone's travel time to the store.

#### DSA2 — utility U2 (time-to-client)

Utility U2 for drone i and store s is computed as:

  U2(i, s) = W_s / D_s - T(i → client)

Where T(i → client) = T(i → s) + distance(s.position, oldest_pkg.client_position).
The idea is to account for the time until the package reaches the final client (including store→client leg), favoring assignments that reduce client waiting time.

### Greedy baselines

Both greedy baselines are deterministic given the environment (no stochastic updates):

- `GREEDY_NEAREST_STORE`:
  Each idle drone selects the nearest store (Euclidean distance) that currently has queued packages. Ties are broken by the order of iteration (deterministic in current code).

- `GREEDY_NEAREST_TOTAL`:
  Each idle drone selects the store that minimizes
    time_to_store + nearest_client_distance
  where `nearest_client_distance` is the distance from the store to the nearest client among queued packages at that store. This approximates total time from drone to store and then to the nearest client.

---

## Differences between the algorithms (summary)

This compact comparison highlights exactly how the four task-allocation strategies differ in inputs, decision timing, message passing, stochasticity, and expected outcomes.

- Problem each algorithm solves:
  - DSA1: maximize waiting-time-per-drone at stores while minimizing drone travel-to-store (utility U1 = W_s / D_s - T_drone->store).
  - DSA2: similar but accounts for the store->client leg (utility U2 = W_s / D_s - T_drone->client), prioritizing reductions in client delivery time.
  - GREEDY_NEAREST_STORE: pick the closest store with queued packages (minimize immediate travel time to store).
  - GREEDY_NEAREST_TOTAL: pick the store that minimizes (time_to_store + store->nearest-client), approximating total time-to-client.

- Inputs used when evaluating a candidate store:
  - DSA1/DSA2: local store queue statistics (W_s), neighbor messages (intended store + ETA), estimated travel times (ETA). Uses D_s derived from neighbor messages and a time window discount.
  - Greedy algorithms: only current world state (store queues, distances); no neighbor messages.

- Message passing and neighbors:
  - DSA variants: drones publish messages of the form (store_id, eta) to neighbors. Neighbors are defined as drones that share at least one assigned store (computed at initialization).
  - Greedy variants: do not use message passing.

- When messages are visible (important semantics):
  - Snapshot-and-freeze per internal iteration: at the start of each DSA internal iteration a snapshot of every drone's announced (store_id, eta) is written into each drone's `message_box` and treated as immutable for the duration of that iteration. Drones may update their local `intended_store_id` while iterating, but these changes become visible to neighbors only in the next internal iteration when a fresh snapshot is taken.
  - Initial startup: the allocator takes an initial snapshot and (depending on configuration) runs the DSA inner iterations before drones depart for their first store. This allows DSA to run at simulation start using an initial announced intention (possibly None) so neighbors receive consistent messages.
  - End-of-DSA publish: after the DSA iterations for a global time-step finish, the final intentions are applied and those messages will be the basis of the next snapshot.

- When task allocation runs (timing semantics):
  - By default, task allocation runs once every global simulation time-step after movement and arrival processing.
  - For more accurate, event-driven behavior (e.g., when a drone finishes a delivery at non-integer time), you can change ETA to a continuous model and trigger allocation when a drone completes a delivery (see "ETA model" below). The repository supports configuring ETA and DSA internal iterations per step.

- Stochasticity and determinism:
  - DSA variants are inherently stochastic due to (a) randomized processing order of idle drones inside each internal iteration and (b) probabilistic change (`dsa_change_probability`) when switching to a new store. The allocator uses an RNG seeded from `allocator_seed` (if provided) or `random_seed` otherwise. To get different DSA runs on repeated runs, vary `allocator_seed` or let `scenario.py` choose a different allocator seed per run.
  - Greedy baselines are deterministic given the environment RNG and do not rely on the allocator RNG.

- Expected effects / behavioral differences:
  - DSA1 tends to spread drones to reduce waiting-time-per-drone (load balancing across stores) but may favor nearer stores via the travel-time penalty.
  - DSA2 biases choices toward stores whose delivery path to clients is shorter, improving client experience at the expense of store queue balance in some cases.
  - GREEDY_NEAREST_STORE reduces individual drone travel time but can overload popular stores with long queues.
  - GREEDY_NEAREST_TOTAL reduces total delivery time heuristically and can outperform the simple nearest-store greedy in some scenarios.

- Output and logging differences:
  - DSA1/DSA2: produce `<prefix>_decisions.csv` with per-time-step, per-iteration, per-drone per-store utility evaluations and the chosen store. This log includes the `eta`, `utility`, and `changed` flag for traceability.
  - Greedy baselines: do not produce decision logs (only the final chosen store is reflected via drone/store/package CSVs).

Implementation notes and practical tips

- To get stochastic DSA runs that differ across repeats while keeping the environment identical, call the scenario runner twice with different `allocator_seed` values (or let it auto-generate allocator seeds). Example in PowerShell:

```powershell
$env:PYTHONPATH = '.'; python .\scenario.py --env-seed 42 --allocator-seed 100 --output-prefix outputs\run_a
$env:PYTHONPATH = '.'; python .\scenario.py --env-seed 42 --allocator-seed 200 --output-prefix outputs\run_b
```

- If you want DSA decisions to run exactly when a drone finishes a delivery at fractional times rather than only at integer global time-steps, consider using an ETA model that returns continuous travel times (Euclidean) and trigger the DSA run on delivery completion events. The simulation code provides hooks (ETA model and `dsa_iterations_per_step`) to tune this behavior.

- If you prefer that neighbors never see intermediate intention changes until the entire DSA multi-iteration run completes, move the snapshot step to the very end of the internal-iteration loop. The current default publishes a fresh snapshot at the start of every iteration so iterations can converge faster while retaining consistent per-iteration views.

---

## Configuration (`SimulationConfig`)

Key parameters (see `drone_sim/config.py`):
- `grid_size` (int): grid side length
- `num_stores` (int)
- `drones_per_region` (int)
- `max_time` (int): simulation steps
- `package_arrival_prob` (float): per-store per-step Bernoulli arrival
- `algorithm` (AlgorithmType): one of the four algorithms
- `allow_diagonal` (bool): whether drones can move diagonally
- `random_seed` (int): seed for environment RNG (stores, arrivals)
- `allocator_seed` (int | None): optional separate seed for allocator RNG; if None allocator uses `random_seed`.
- `dsa_change_probability` (float in [0,1])
- `dsa_iterations_per_step` (int): number of internal synchronous iterations per time-step
- `dsa_eta_time_window` (float): window to treat neighbor arrivals as "simultaneous" (default 2.0) — used when computing D_s from neighbor messages.
- `output_prefix` (str): prefix path for CSV outputs

---

## Output files (CSV)

Running a simulation produces per-algorithm CSVs with `output_prefix` as the base name. For a prefix `outputs/run1_dsa1` you will get:
- `<prefix>_drones.csv` — one row per drone with utilization and delivered count
- `<prefix>_stores.csv` — one row per store with generated/delivered package counts
- `<prefix>_packages.csv` — one row per package with arrival/pickup/delivery & delivering drone id
- `<prefix>_decisions.csv` — (DSA1/DSA2 only) per-iteration per-drone/store utility log. Columns:
  `time,iteration,drone_id,store_id,utility,selected_store_id,changed,current_intended_store,eta`

If you use `scenario.py` to run multiple algorithms in sequence, it will also append a human-readable summary CSV next to the outputs directory with aggregated metrics for each algorithm and the `allocator_seed` used.

---

## How to run

Open PowerShell in the repository root (where `main.py` and `scenario.py` live). If you use a virtualenv, activate it first.

Examples:

1. Run a single-algorithm simulation (DSA1) and write outputs to `outputs/sim_dsa1`:

```powershell
$env:PYTHONPATH = '.'; python .\main.py --algorithm dsa1 --grid-size 10 --num-stores 4 --drones-per-region 2 --max-time 200 --arrival-prob 0.3 --seed 42 --output-prefix outputs\sim_dsa1
```

2. Run all four algorithms for the same environment using `scenario.py`. Let `scenario.py` derive an allocator seed from the current time (so DSA stochasticity varies between runs):

```powershell
$env:PYTHONPATH = '.'; python .\scenario.py --env-seed 42 --output-prefix outputs\scenario_run
```

3. Run `scenario.py` with an explicit allocator seed (reproducible DSA allocator RNG):

```powershell
$env:PYTHONPATH = '.'; python .\scenario.py --env-seed 42 --allocator-seed 12345 --output-prefix outputs\scenario_run_fixed
```

After each run, check CSVs under `outputs/` for drone/store/package data and, for DSA runs, `<prefix>_decisions.csv` for per-drone per-store utilities and chosen store.

---

## Example: interpreting the DSA decisions CSV

A CSV row example:

```
time,iteration,drone_id,store_id,utility,selected_store_id,changed,current_intended_store,eta
3,0,2,1,1.000000,1,True,,1.000000
```

- At `time=3` in DSA internal iteration `0`, drone `2` evaluated store `1`.
- `utility=1.0` for that store.
- `selected_store_id=1` indicates store `1` was the best among evaluated candidates for this drone in that iteration.
- `changed=True` indicates the drone updated its `intended_store_id` to the selected store this iteration (the log captures whether a change occurred).
- `current_intended_store` shows the intended store before the change (blank if none).
- `eta=1.0` is the distance proxy used for ETA to the store.

The decisions CSV contains one row per candidate store the drone evaluated; use it to trace why a drone chose a specific store and how neighbor messages influenced D_s and hence the utility.

---

## Extending / tuning

- ETA model: currently Euclidean distance is used as a proxy for ETA. If your experiments require exact discrete time-steps that respect `allow_diagonal`, you can change ETA to `ceil(distance)` or compute exact step counts using `Position.step_towards` repeatedly.
- D_s estimation: currently neighbors arriving later are discounted by 0.5. You can make this weighting configurable or implement a decay function of (n_eta - self_eta).
- Decision logging: `TaskAllocator.decision_log` is a simple list of dicts; you can extend it with more fields (neighbor contributions, W_s, D_s numeric value used, etc.).

---

## Troubleshooting

- If CSVs are missing: ensure you ran from repository root and that `PYTHONPATH` includes `.`. Example:

```powershell
$env:PYTHONPATH = '.'; python .\scenario.py --env-seed 42 --output-prefix outputs\scenario_run
```

- If you get `ModuleNotFoundError: No module named 'drone_sim'` — make sure you run the script from the project root or set `PYTHONPATH` as shown above.

- If DSA decisions CSV is unexpectedly empty: ensure the algorithm run was DSA1 or DSA2 and that `dsa_iterations_per_step` > 0 in config.

---

If you'd like, I can:
- Change ETA to integer step counts that respect movement rules.
- Add a compact decision CSV variant (only final chosen store per drone per time-step).
- Add unit tests to assert that DSA decisions vary when `allocator_seed` changes but environment `random_seed` is fixed.

Which of these would you like next?
