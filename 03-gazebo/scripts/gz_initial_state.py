"""gz-sim Python system (loaded by gz-sim-python-system-loader-system inside the Gazebo server).

SPEC: "the robot STARTS at the first keyframe". SDF has no portable initial joint position for
gz-sim 8, so this tiny system writes the home keyframe of common/trajectory.yaml into the joints
(JointPositionReset) whenever the world is at iteration 0, i.e. right after loading and after every
world reset (used by the looping GUI mode). It does nothing else and never touches control.
"""
from pathlib import Path

import yaml
from gz.sim8 import Joint, Model

TRAJ = Path(__file__).resolve().parents[2] / "common" / "trajectory.yaml"


class InitialState:
    def configure(self, entity, sdf, ecm, event_mgr):
        self.model_entity = entity
        self.home = dict(yaml.safe_load(TRAJ.read_text())["keyframes"][0]["q"])

    def pre_update(self, info, ecm):
        # Re-applied on every (paused) tick at iteration 0; harmless and robust to system order.
        if info.iterations != 0:
            return
        model = Model(self.model_entity)
        for name, q in self.home.items():
            j = model.joint_by_name(ecm, name)
            if j is not None:
                Joint(j).reset_position(ecm, [q])
                Joint(j).reset_velocity(ecm, [0.0])


def get_system():
    return InitialState()
