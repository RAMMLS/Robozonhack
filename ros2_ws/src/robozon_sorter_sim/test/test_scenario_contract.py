from pathlib import Path
import unittest

import yaml


class ScenarioContractTest(unittest.TestCase):
    def test_pzpn_scenario_has_required_sections(self) -> None:
        repo_root = Path(__file__).resolve().parents[4]
        scenario_path = repo_root / "simulation" / "scenarios" / "pzpn_warehouse.yaml"

        with scenario_path.open("r", encoding="utf-8") as scenario_file:
            scenario = yaml.safe_load(scenario_file)

        for section in ("scenario", "conveyor", "routes", "product_mix", "faults", "metrics"):
            self.assertIn(section, scenario)

        self.assertGreater(len(scenario["routes"]), 0)
        self.assertGreater(len(scenario["product_mix"]), 0)


if __name__ == "__main__":
    unittest.main()

