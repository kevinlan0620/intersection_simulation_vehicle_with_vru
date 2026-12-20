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

## Run a CARLA simulation

The CARLA scripts connect to a CARLA server at `localhost:2000`. When the server runs on a remote workstation, use three terminals: one on the workstation for the server, and two on your local computer for the SSH tunnel and Python client.

### 1. Start CARLA on the workstation

On the workstation, go to the CARLA installation directory and start the server on RPC port 2000:

```bash
cd /path/to/CARLA_0.9.x
./CarlaUE4.sh -world-port=2000 -RenderOffScreen
```

`-RenderOffScreen` runs without a visible display. Omit it if you want to use the standard display mode.

### 2. Open an SSH tunnel on your local computer

In a local terminal, forward CARLA's RPC and streaming ports to the workstation. Replace the username and address with your own:

```bash
ssh -L 2000:localhost:2000 -L 2001:localhost:2001 user@your_remote_server_ip
```

Keep this terminal and SSH connection open while the simulation runs.

### 3. Set up and run a CARLA Python script locally

In another local terminal, create and activate a Conda environment, then install the common Python dependencies:

```bash
conda create --name carla_env python=3.10
conda activate carla_env
pip install numpy opencv-python
```

Install the CARLA Python API that matches the server's CARLA version and your Python version. The matching package is included with the CARLA release under `PythonAPI/carla/dist`; follow that release's installation instructions.

From the repository directory, run one of the CARLA scripts:

```bash
python collision_greedy_safe.py
```

Other available strategies are `collision_overconservative.py` and `collision_aggressive.py` . Keep both the CARLA server and SSH tunnel running until the script exits.
