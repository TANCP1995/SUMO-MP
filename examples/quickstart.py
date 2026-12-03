"""Run fixed-interval CV-MP on an existing SUMO scenario."""
from pathlib import Path
from sumo_mp import MPController

if __name__ == '__main__':
    scenario = Path(__file__).with_name('scenario.sumocfg')
    controller = MPController(str(scenario), pressure='cv-mp', decision_interval=15)
    controller.run()
