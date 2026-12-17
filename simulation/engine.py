"""Per-tab physics state. No driver constructors or hardware transports."""
import numpy as np
import mujoco

from simulation.controller import trajectory


def matrix(body):
    pose = np.eye(4)
    pose[:3,:3] = body.xmat.reshape(3,3)
    pose[:3,3] = body.xpos
    return pose.round(8).tolist()


class Engine:
    def __init__(self, generator, compiled):
        self.kin = generator.kin
        self.model, self.spec, _ = compiled
        self.data = mujoco.MjData(self.model)
        self.travel = self.model.joint("left_finger_joint").range[1]
        self.arm_links = [*self.kin.geometry, "tool0", "tcp_link"]
        self.objects = [obj["name"] for obj in self.spec["objects"]]
        mujoco.mj_resetDataKeyframe(self.model, self.data, 0)
        self.advance(150)

    def advance(self, n):
        mujoco.mj_step(self.model, self.data, nstep=n)
        mujoco.mj_forward(self.model, self.data)
        if not np.isfinite(self.data.qpos).all() or any(self.data.warning.number):
            raise RuntimeError("Physics could not settle. Reset the scene.")

    def snapshot(self):
        d = self.data
        tcp = d.body("tcp_link")
        contacts = {name: set() for name in self.objects}
        for c in d.contact:
            a, b = (self.model.body(self.model.geom_bodyid[i]).name for i in c.geom)
            for obj, other in ((a,b),(b,a)):
                if obj in contacts and other.endswith("_finger_link"):
                    contacts[obj].add(other)
        return dict(xyz=(tcp.xpos*1000).round(4).tolist(), tcp_quat=np.roll(tcp.xquat,-1).tolist(),
                    grip=round(float(np.clip(1-d.qpos[6:8].mean()/self.travel, 0, 1)), 5),
                    poses={key: matrix(d.body(key)) for key in self.arm_links},
                    objects={key: matrix(d.body(key)) for key in self.objects},
                    pinched=[name for name in self.objects if len(contacts[name]) == 2],
                    time=round(d.time, 3))

    def motion(self, action, step):
        for i, target in enumerate(trajectory(self.kin, self.data, action, step, self.travel)):
            self.data.ctrl[:] = target
            self.advance(5)
            if i % 4 == 3:
                yield self.snapshot()
        yield self.snapshot()

    def execute(self, action, step):
        for state in self.motion(action, step):
            pass
        return state
