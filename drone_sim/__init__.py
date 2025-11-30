"""
Drone delivery simulation with synchronous time steps and task allocation.

Includes:
- Adaptation of the Distributed Stochastic Algorithm (DSA) as in Zhang et al. (2005)
  with two utility variants (U1, U2) for the drone–store assignment.
- Two greedy baselines:
  * Greedy nearest store.
  * Greedy minimum (drone→store + store→client) distance.
- CSV reporting for drones, stores, and packages after each simulation run.
"""
