from helpers import connect
from viam.components.arm import Arm
from viam.proto.component.arm import JointPositions
import asyncio
import sys
import helpers
from viam.services.motion import MotionClient
from viam.proto.common import (
    Pose,
    PoseInFrame,
    WorldState,
    GeometriesInFrame,
    Geometry,
    RectangularPrism,
    Vector3,
)
from viam.components.gripper import Gripper


BOX_W, BOX_L, BOX_H = 200.0, 150.0, 100.0  # the box the pick-station presents
GRASP_DEPTH = 10.0  # press the cups this far onto the box top so they seat


def down_pose(x, y, z) -> Pose:
    """A pose with the gripper pointing straight down (o_z = -1)."""
    return Pose(x=x, y=y, z=z, o_x=0, o_y=0, o_z=-1, theta=0)


class Palletizer:
    """Packs boxes from the pick-station onto the pallet in a 2x2 grid."""
    def _clear_tip(self, z_tip):
        if not self.placed:
            return z_tip
        max_top = max(z + BOX_H / 2 for (_, _, z) in self.placed)
        return max(z_tip, max_top + BOX_H + 10.0)

    def __init__(self, robot):
        self.robot = robot
        self.arm = Arm.from_robot(robot, helpers.ARM)
        self.gripper = Gripper.from_robot(robot, helpers.GRIPPER)
        self.motion = MotionClient.from_robot(robot, helpers.MOTION)
        self.placed = []  # (x, y, z) center of each placed box, world frame

    def _place_pose(self, i, cx, cy, top):
        """Slot i in a 2x2 grid: where the gripper tip goes to set box i down."""
        layer, slot = divmod(i, 4)
        col, row = slot % 2, slot // 2
        x = cx + (col - 0.5) * BOX_W
        y = cy + (row - 0.5) * BOX_L
        z_tip = top + (layer + 1) * BOX_H + GRASP_DEPTH
        return x, y, z_tip

    def obstacles(self, held=False):
        """Build the planner's obstacle set from the boxes already placed."""
        def cuboid(label, frame, x, y, z):
            return GeometriesInFrame(
                reference_frame=frame,
                geometries=[Geometry(
                    center=Pose(x=x, y=y, z=z, o_x=0, o_y=0, o_z=1, theta=0),
                    box=RectangularPrism(dims_mm=Vector3(x=BOX_W, y=BOX_L, z=BOX_H)),
                    label=label,
                )],
            )
        obs = [cuboid(f"placed-{i}", "world", x, y, z)
               for i, (x, y, z) in enumerate(self.placed)]
        if held:
            obs.append(cuboid("held", helpers.GRIPPER, 0, 0, BOX_H / 2))
        return WorldState(obstacles=obs) if obs else None

    async def _pallet_top(self):
        """Pallet center and top surface, in the world frame."""
        pose = await helpers.pallet_top(self.robot)
        return pose.x, pose.y, pose.z

    async def resources(self):
        print("resources:")
        for name in self.robot.resource_names:
            print(" ", name)

    async def wave(self):
        """Move two joints, then back to zero."""
        await self.arm.move_to_joint_positions(
            JointPositions(values=[0.0, 0.6, -0.6, 0.0, 0.0, 0.0]))
        await self.arm.move_to_joint_positions(JointPositions(values=[0.0] * 6))

    async def zero(self):
        await self.arm.move_to_joint_positions(JointPositions(values=[0.0] * 6))
        print("zeroed")

    async def move(self):
        pose = await helpers.pick_home_pose(self.robot)
        await self.move_gripper(pose)
        print("moved gripper to pick-home")

    async def move_gripper(self, pose, world_state=None):
        return await helpers.retry("move", lambda: self.motion.move(
            component_name=helpers.GRIPPER,
            destination=PoseInFrame(reference_frame="world", pose=pose),
            world_state=world_state,
        ))

    async def pick(self, seq=0):
        """Grab the next box from the pick-station."""
        home = await helpers.pick_home_pose(self.robot)
        await self.gripper.open()
        await self.move_gripper(home)
        grasp = await helpers.grasp_pose(self.robot)
        await self.move_gripper(grasp)
        await self.gripper.grab()
        await helpers.attach_box(self.robot, seq)
        await self.move_gripper(home, self.obstacles(held=True))

    async def place(self):
        # 1) over the slot, held box modeled, so it cannot drag through the stack
        cx, cy, top = await self._pallet_top()
        seq = len(self.placed)
        x, y, z_tip = self._place_pose(seq, cx, cy, top)
        await self.pick(seq)
        await self.move_gripper(
            down_pose(x, y, self._clear_tip(z_tip)), self.obstacles(held=True))
        # 2) straight down into the slot (a vertical lower is not a drag)
        await self.move_gripper(down_pose(x, y, z_tip), self.obstacles())
        await self.gripper.open()
        await helpers.show_box(self.robot, seq, x, y, z_tip - BOX_H / 2)
        self.placed.append((x, y, z_tip - BOX_H / 2))

    async def run(self):
        await helpers.clear_boxes(self.robot)
        self.placed = []
        for _ in range(8):
            await self.place()
        print(f"packed {len(self.placed)} boxes")


STEPS = {
    "resources": Palletizer.resources,
    "wave": Palletizer.wave,
    "zero": Palletizer.zero,
    "move": Palletizer.move,
    "pick": Palletizer.pick,
    "place": Palletizer.place,
    "run": Palletizer.run,
}


async def main(verb):
    robot = await connect()
    try:
        await STEPS[verb](Palletizer(robot))
    finally:
        await robot.close()


if __name__ == "__main__":
    verb = sys.argv[1] if len(sys.argv) > 1 else "run"
    asyncio.run(main(verb))
