"""Burgers: simulation, kinematics, motion and task stack for the 6-DOF desktop arm.

Importing the package is cheap and does not import MuJoCo (``burgers.runtime`` must be able to
choose the rendering backend first). Main entry points:

* :class:`burgers.robot.BurgersSim`: the simulated arm in the lab world
* :class:`burgers.control.kinematics.Kinematics`: forward / inverse kinematics
* :mod:`burgers.tasks.sort_specimens`: the scripted sorting expert
* ``burgers`` command: :mod:`burgers.cli`
"""

__version__ = "0.4.0"
