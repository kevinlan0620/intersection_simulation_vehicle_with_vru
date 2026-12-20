# Intersection VRU Monte Carlo Simulation

`local_mc_sim.py` runs a command-line Monte Carlo simulation of vehicle and vulnerable road user (VRU) interactions. It compares three driving strategies: `aggressive`, `greedy_safe`, and `overconservative`.

## Requirements

- Windows
- Miniconda (or Anaconda)
- Python 3.10
- NumPy

## Set up the environment

Install Miniconda if it is not already installed. Open **Anaconda Prompt** (or PowerShell after installing Miniconda), then create and activate an environment:

```powershell
conda create --name intersection-sim python=3.10 numpy
conda activate intersection-sim
```

If the environment already exists, activate it with:

```powershell
conda activate intersection-sim
```

## Run the simulation

In the terminal, change to the repository directory (the directory containing `local_mc_sim.py`) and run:

```powershell
python local_mc_sim.py
```

The script runs 10,000 trials for each of the three strategies and prints the collision probability, average minimum distance, and average maximum jerk. This can take some time because it runs 30,000 simulations in total.

## Change the number of trials

To run a smaller or larger number of trials, edit the final line of `local_mc_sim.py`:

```python
evaluate_all_modes(num_trials=10000)
```

For example, set `num_trials=100` for a quicker test run.
