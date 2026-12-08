"""Integrate SUMO-MP into a user-owned TraCI simulation loop."""
from pathlib import Path
import traci
from sumo_mp import MPController

if __name__ == '__main__':
    scenario = Path(__file__).with_name('scenario.sumocfg')
    # Batched subscriptions are several times faster than direct getters. They
    # are safe while this script does not subscribe to vehicle variables itself;
    # otherwise use reader_mode='direct'.
    controller = MPController(str(scenario), pressure='cv-mp', reader_mode='subscription')
    traci.start(['sumo', '-c', str(scenario)])
    completed = False
    try:
        controller.initialize(traci, control_start=900, control_end=4500)
        while traci.simulation.getMinExpectedNumber() > 0:
            # Read observations and issue due decisions before advancing SUMO.
            controller.update()
            traci.simulationStep()
        completed = True
    finally:
        try:
            controller.close(completed=completed)
        finally:
            traci.close()
    print(controller.summary())
