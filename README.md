# Palletizing Robot in Simulation — Viam 101

A simulated palletizing work cell built on the [Viam](https://www.viam.com/) platform as a guided personal project following the **Viam 101: Robotics Fundamentals** course (December 2026).

A simulated UR5e arm with a vacuum gripper picks boxes from a pick-station and packs them onto a pallet — two layers of four boxes in a 2×2 grid — using Python control logic, pose targets, and Viam's motion planning service.

Verified run output:

```
$ python palletizer.py run
packed 8 boxes
```

## What I built / configured

- **Machine configuration (Viam app):** simulated UR5e arm, Robotiq ePick vacuum gripper, floor, pick-station, and pallet, each placed in Viam's frame system (parent frames, translations in mm, geometry), plus the `viam101-workcell` fragment (pallet, pick-station, workcell-scene, pack-sequencer services).
- **Control logic (`palletizer.py`):** a `Palletizer` class that
  - moves the gripper frame to down-pointing pose targets through the motion service, letting the planner handle inverse kinematics and collision-free paths,
  - computes each box's slot from its index (`_place_pose`: integer division/modulo → layer, column, row in a 2×2 grid),
  - models already-placed boxes and the currently held box as planner obstacles (`WorldState`) so carrying and stacking stay collision-aware,
  - sequences approach → descend → grab → lift → carry → lower → release for each box.

## Concepts practiced

- Frame systems and geometry (world/arm/gripper frames, why naming the gripper frame vs. the arm flange changes where the cups end up)
- Poses (position + orientation vector + theta) vs. joint-angle control
- Motion planning with obstacles and world state
- Async Python (`async`/`await`) for robot APIs

## Notes

- This was built by following the Viam 101 course instructions, then debugging and studying the code until I understood each part. It is a learning project, not production robotics software.
- `helpers.py`, machine credentials, and API keys from the course workshop are intentionally **not** included. To run this yourself, take [Viam 101](https://www.viam.com/education/viam-101) (free, simulation-only) and use the workshop environment it provides.

## Usage (inside the Viam 101 workshop)

```bash
./viam-server -config viam.json   # bring the simulated machine online
python palletizer.py resources    # list machine resources
python palletizer.py run          # pack 8 boxes (default step)
```
