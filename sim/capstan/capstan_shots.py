"""The Round I clips of the capstan dog, rendered from one recorded physics run (sim/capstan/capstan_demo.py).

sim/chase/shots.py does the camera work, captions and dialogue bubbles; this file points it at the capstan dog's twin
and says on every frame what is and is not simulated. Same arguments as sim/chase/shots.py:

    .venv/Scripts/python sim/capstan/capstan_shots.py --stills      # one test frame per shot, half size
    .venv/Scripts/python sim/capstan/capstan_shots.py               # all clips, 1920 x 1080, to docs/assignments/round1/media
    .venv/Scripts/python sim/capstan/capstan_shots.py --join        # full.mp4
    .venv/Scripts/python sim/capstan/capstan_shots.py --cards       # cap_go.png, cap_grab.png, cap_identify.png
"""
import numpy as np

from capstan_gait import cm  # noqa: F401   (puts sim/chase on the path and the capstan dog under its names)
import shots as sh

sh.cm = cm
sh.NOTE = ("MuJoCo physics simulation: trained gait on a non-ideal rope drive (latency, friction, slack, sensor noise), friction grasp. "
           "Perception and speech are not simulated.")


class Shots(sh.Shots):
    def robot_speaker(self):
        """Where the robot's speech bubble points: the front of the back, above the camera."""
        d = self.R.d
        return d.xpos[self.R.base] + d.xmat[self.R.base].reshape(3, 3) @ np.array([0.30, 0.0, 0.16])


sh.Shots = Shots

if __name__ == "__main__":
    sh.main()
