import numpy as np
from explab import VelocityCommand

from .report import main


class Rotate:
    def __call__(self, obs):
        return VelocityCommand(np.zeros(3, "f"), 1.0 if obs.scan.valid.any() else 0.0)


if __name__ == "__main__":
    main(Rotate)
